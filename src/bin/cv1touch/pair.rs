// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 michaelkrauty

//! `cv1touch pair`: pairing Touch controllers to the CV1 headset or a FreeTouch dongle, with no
//! Oculus software. The protocols live in the library (`cv1touch::pairing`, `cv1touch::dongle`);
//! this is the person's side.

use super::*;
use cv1touch::dongle::{self, Dongle};
use cv1touch::pairing::{self, BootMode, Broadcast, Offer, Record};
use cv1touch::platform::hid::{self, Device as RadioDevice, FeatureDevice, Waker};
use cv1touch::radios::{self, RadioKind};
use cv1touch::settings::{self, RadioMode};

/// Notes in `radios.json` that a controller is paired to `hand` of the radio at `addr`, for the
/// daemon's Automatic radio. Best effort: pairing never fails on it.
fn record_paired(addr: &[u8; 5], kind: RadioKind, hand: usize, radio_id: Option<&str>) {
    let _ = radios::update_file(&radios::default_path(), |r| {
        r.record_paired(addr, kind, hand, radio_id, unix_now())
    });
}

fn device_hand(device: pairing::Device) -> usize {
    match device {
        pairing::Device::LeftTouch => cv1touch::shm::HAND_LEFT,
        pairing::Device::RightTouch => cv1touch::shm::HAND_RIGHT,
    }
}

/// A controller (its radio address `controller`) paired to the headset at `addr`.
fn record_headset(addr: &[u8; 5], device: pairing::Device, controller: u32) {
    record_paired(
        addr,
        RadioKind::Headset,
        device_hand(device),
        Some(&format!("{controller:08x}")),
    );
}

/// Record only the hand and slot. A calibration hash read after pairing does not prove which
/// controller paired, and recording it as observed could move an unrelated radio's identity.
fn record_dongle(dongle: &Dongle, hand: &str, slot: u8) {
    let hand = match hand {
        "left" => cv1touch::shm::HAND_LEFT,
        "right" => cv1touch::shm::HAND_RIGHT,
        _ => return,
    };
    let addr = dongle.identity.address;
    let _ = radios::update_file(&radios::default_path(), |r| {
        r.reconcile_dongle_slot(&addr, slot, hand)
    });
}

const RESERVATION_WARNING: &str = "Paired successfully, but could not save the radio reservation; Automatic radio selection may not recognize this pairing.";

fn reserve_dongle_slot(dongle: &Dongle, slot: u8) -> Result<(), String> {
    reserve_dongle_slot_at(&radios::default_path(), &dongle.identity.address, slot)
}

fn reserve_dongle_slot_at(path: &std::path::Path, addr: &[u8; 5], slot: u8) -> Result<(), String> {
    radios::update_file(path, |r| r.reserve_dongle_slot(addr, slot, unix_now())).map(|_| ())
}

/// The controllers answering the headset in `record`, as `--check` found them.
fn record_checked(record: &Record) {
    let addr: Option<Vec<u8>> = record
        .headset
        .split_whitespace()
        .map(|byte| u8::from_str_radix(byte, 16).ok())
        .collect();
    let Some(addr) = addr.and_then(|a| <[u8; 5]>::try_from(a).ok()) else {
        return;
    };
    let now = unix_now();
    let _ = radios::update_file(&radios::default_path(), |r| {
        let mut changed = false;
        for slot in &record.devices {
            if let Some(info) = &slot.info {
                let rid = format!("{:08x}", info.address);
                changed |= r.record_checked(
                    &addr,
                    RadioKind::Headset,
                    device_hand(slot.device),
                    Some(&rid),
                    now,
                );
            }
        }
        changed
    });
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Mode {
    /// Read and save what is paired; change nothing.
    Check { json: bool },
    /// Pairing mode: list what asks to be paired; pair nothing.
    Listen,
    /// Pairing mode: offer to pair each controller that asks.
    Pair,
    /// Return a headset left in pairing mode back to normal mode.
    Normal,
    /// Pair Touch controllers using commands and JSON events.
    Events,
}

/// Parses `cv1touch pair`'s flags, with any `--radio headset|dongle` among them. An error, with
/// why when there is more to say than the usage, when they do not match.
pub(super) fn flags(args: &[&str]) -> Result<(Mode, Option<Radio>), Option<&'static str>> {
    let Some(at) = args.iter().position(|a| *a == "--radio") else {
        return mode_flags(args).map(|mode| (mode, None)).ok_or(None);
    };
    let radio = match args.get(at + 1) {
        Some(&"headset") => Radio::Headset,
        Some(&"dongle") => Radio::Dongle,
        _ => return Err(Some("--radio takes headset or dongle")),
    };
    let rest: Vec<&str> = args[..at].iter().chain(&args[at + 2..]).copied().collect();
    mode_flags(&rest)
        .map(|mode| (mode, Some(radio)))
        .ok_or(None)
}

fn mode_flags(args: &[&str]) -> Option<Mode> {
    match args {
        [] => Some(Mode::Pair),
        ["--check"] => Some(Mode::Check { json: false }),
        ["--check", "--json"] | ["--json", "--check"] => Some(Mode::Check { json: true }),
        ["--listen"] => Some(Mode::Listen),
        ["--normal"] => Some(Mode::Normal),
        ["--events"] => Some(Mode::Events),
        _ => None,
    }
}

/// How long the headset may take to come back after rebooting into another mode.
const REBOOT_TIMEOUT: Duration = Duration::from_secs(20);
/// How long to wait for the radio input interface (interface 1) after interface 0 comes back.
const RADIO_INTERFACE_TIMEOUT: Duration = Duration::from_secs(5);
/// How long pairing mode listens when nobody ends it.
const LISTEN_LIMIT: Duration = Duration::from_secs(180);

const HOW_TO_ASK: &str = "To put a controller in pairing mode, hold these until its light blinks:
  left controller:   Menu (☰) and Y
  right controller:  Oculus button and B
Keep every other controller asleep or remove its battery: pairing writes this headset's radio
address into the controller without unpairing any previous one, and two controllers of the same
hand awake at the same time will collide on the radio.";

fn open_control() -> Result<FeatureDevice, String> {
    let path =
        hid::headset_interface(0).ok_or("no CV1 headset found on USB (is it plugged in?)")?;
    FeatureDevice::open(&path).map_err(|e| open_error(&path, &e))
}

fn open_radio() -> Result<RadioDevice, String> {
    let start = Instant::now();
    loop {
        match hid::headset_interface(1) {
            Some(path) => match RadioDevice::open(&path) {
                Ok(dev) => return Ok(dev),
                Err(e) if start.elapsed() >= RADIO_INTERFACE_TIMEOUT => {
                    return Err(open_error(&path, &e))
                }
                Err(_) => {}
            },
            None if start.elapsed() >= RADIO_INTERFACE_TIMEOUT => {
                return Err(
                    "the CV1 headset's radio interface did not appear on USB (is it plugged in?)"
                        .into(),
                );
            }
            None => {}
        }
        thread::sleep(Duration::from_millis(150));
    }
}

fn open_error(path: &Path, e: &io::Error) -> String {
    if cfg!(unix) && e.kind() == io::ErrorKind::PermissionDenied {
        format!(
            "{}: {e} (install the udev rule in docs/setup.md#device-access and reconnect the headset)",
            path.display()
        )
    } else {
        format!("{}: {e}", path.display())
    }
}

fn daemon_is_running() -> bool {
    let runtime = control::runtime_dir();
    if locked(&runtime.join("daemon.lock")) || locked(&runtime.join("supervisor.lock")) {
        return true;
    }
    daemon_status(Duration::from_secs(2), DaemonPurpose::Check)
        .ok()
        .flatten()
        .is_some()
}

fn stop_daemon_hint() -> &'static str {
    if cfg!(windows) {
        "cv1touchd is running and uses the controllers' radio; stop it first with cv1touch stop \
         (or Stop daemon in the tray app), then start it again afterwards"
    } else {
        "cv1touchd is running and uses the controllers' radio; stop it first with cv1touch stop \
         (or systemctl --user stop cv1touchd), then start it again afterwards with \
         systemctl --user start cv1touchd"
    }
}

fn start_daemon_hint() -> &'static str {
    if cfg!(windows) {
        "Start the daemon again from the tray app (or cv1touchd-quiet)."
    } else {
        "Start the daemon again: systemctl --user start cv1touchd"
    }
}

/// The radio `cv1touch pair` pairs controllers to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Radio {
    Headset,
    Dongle,
}

/// The radio to pair to under `mode`, given whether a Rift CV1 headset and a FreeTouch dongle
/// are plugged in. Only auto falls back from one to the other.
fn choose_radio(
    mode: RadioMode,
    headset: bool,
    dongle: bool,
    preferred: Option<RadioKind>,
) -> Result<Radio, String> {
    match mode {
        RadioMode::Headset if headset => Ok(Radio::Headset),
        RadioMode::Headset => Err(format!(
            "no Rift CV1 headset found on USB, and the controllers' radio is set to headset \
             (cv1touch radio, or {})",
            settings::RADIO_ENV
        )),
        RadioMode::Dongle if dongle => Ok(Radio::Dongle),
        RadioMode::Dongle => Err(format!(
            "no FreeTouch dongle found on USB, and the controllers' radio is set to dongle \
             (cv1touch radio, or {})",
            settings::RADIO_ENV
        )),
        RadioMode::Auto if headset && dongle && preferred == Some(RadioKind::Freetouch) => {
            Ok(Radio::Dongle)
        }
        RadioMode::Auto if headset => Ok(Radio::Headset),
        RadioMode::Auto if dongle => Ok(Radio::Dongle),
        RadioMode::Auto => Err(
            "no controller radio found: plug in a Rift CV1 headset or a FreeTouch dongle".into(),
        ),
    }
}

/// The ports that name themselves FreeTouch dongles.
fn dongle_ports() -> Vec<platform::serial::Candidate> {
    let mut ports = platform::serial::ports(dongle::VENDOR, dongle::PRODUCT).unwrap_or_default();
    ports.retain(|p| dongle::named_freetouch(&p.name));
    ports
}

/// What `cv1touch pair` pairs to: the radio, the radios on USB as (headset, dongle), and a note
/// when cv1touchd uses the other radio.
struct Chosen {
    radio: Radio,
    usb: (bool, bool),
    note: Option<String>,
}

/// The radio `forced` names, which must be on USB, else the one the effective radio mode picks
/// from what is plugged in.
fn radio(forced: Option<Radio>) -> Result<Chosen, String> {
    let usb = dongle::radios_on_usb();
    let Some(radio) = forced else {
        let preferred = radios::load(&radios::default_path()).preferred_kind();
        let radio = choose_radio(local_radio_mode(), usb.0, usb.1, preferred)?;
        return Ok(Chosen {
            radio,
            usb,
            note: None,
        });
    };
    match radio {
        Radio::Headset if !usb.0 => {
            return Err(
                "--radio headset: no Rift CV1 headset found on USB (is it plugged in?)".into(),
            )
        }
        Radio::Dongle if !usb.1 => {
            return Err(
                "--radio dongle: no FreeTouch dongle found on USB (is it plugged in?)".into(),
            )
        }
        _ => {}
    }
    let mode = daemon_status(Duration::from_secs(2), DaemonPurpose::Check)
        .ok()
        .flatten()
        .and_then(|s| {
            let r = &s["radio"];
            r["mode_override"]
                .as_str()
                .or_else(|| r["mode"].as_str())
                .and_then(RadioMode::parse)
        })
        .unwrap_or_else(local_radio_mode);
    Ok(Chosen {
        radio,
        usb,
        note: other_radio_note(radio, mode),
    })
}

/// The note for pairing to `radio` while cv1touchd is explicitly set to the other radio; None in
/// auto mode (which follows the newly paired radio) or when it already uses this one.
fn other_radio_note(radio: Radio, mode: RadioMode) -> Option<String> {
    let daemon = match mode {
        RadioMode::Headset => Radio::Headset,
        RadioMode::Dongle => Radio::Dongle,
        RadioMode::Auto => return None,
    };
    let name = |r| match r {
        Radio::Headset => "the Rift CV1 headset",
        Radio::Dongle => "the FreeTouch dongle",
    };
    let word = match radio {
        Radio::Headset => "headset",
        Radio::Dongle => "dongle",
    };
    (daemon != radio).then(|| {
        format!(
            "Note: cv1touchd uses {} as the controllers' radio, not {} paired here; to switch it: \
             cv1touch radio {word}, or Settings -> Controller radio.",
            name(daemon),
            name(radio)
        )
    })
}

/// The first FreeTouch dongle that opens, and its port.
fn open_dongle() -> Result<(Dongle, PathBuf), String> {
    let mut refused = Vec::new();
    for port in dongle_ports() {
        let hooks = dongle::Hooks {
            clock: Box::new(|_, _, _| {}),
            exposure: Box::new(|| None),
            log: Box::new(|line| eprintln!("cv1touch: {line}")),
        };
        match Dongle::open(&port.path, hooks) {
            Ok(d) => return Ok((d, port.path)),
            Err(e) => {
                let why = format!("the FreeTouch dongle: {e}");
                if !refused.contains(&why) {
                    refused.push(why);
                }
            }
        }
    }
    Err(if refused.is_empty() {
        "the FreeTouch dongle is gone from USB (is it plugged in?)".into()
    } else {
        refused.join("; ")
    })
}

/// How long a dongle pairing is waited for: its own 60 s window, and some slack.
const DONGLE_PAIR_LIMIT: Duration = Duration::from_secs(65);
/// Slack before `STATUS_PAIRING = 2` when matching a freshly started controller stream, in case
/// its first report arrived just before the status record.
const DONGLE_PAIR_SLACK_NS: u64 = 250_000_000;
/// How long a newly paired controller can take to connect: after a pairing the dongle sweeps
/// its channels for up to about 11 s before it hears a controller again.
const DONGLE_CONNECT_NS: u64 = 15_000_000_000;

const DONGLE_NORMAL: &str = "nothing to do: a FreeTouch dongle does not stay in pairing mode";
const DONGLE_UNLISTED: &str = "A FreeTouch dongle does not list the controllers paired to it.";
const DONGLE_REPLACES: &str = "Pairing a controller to the FreeTouch dongle replaces its pairing \
     to a Rift headset; to use it with the headset again, pair it with cv1touch pair while the \
     headset is the controllers' radio.";
const DONGLE_ASK: &str = "Put the controller in pairing mode: Left = Menu + Y, Right = Oculus + B";
const DONGLE_FAILED: &str =
    "pairing failed: hold the controller closer to the dongle and try again";
const DONGLE_TIMED_OUT: &str = "no controller entered pairing mode within 60 s";
const DONGLE_STILL_LISTENING: &str =
    "The dongle's 60 s pairing window may still be open: a controller put in pairing mode \
     before it ends is still paired.";

/// How one dongle pairing ended.
#[derive(Debug, PartialEq, Eq)]
enum DonglePairing {
    /// Paired, as the dongle said at this host time (`platform::now_ns`).
    Paired(u64),
    Failed(&'static str),
    /// Given up before the dongle said how it ended.
    Cancelled,
}

/// The hand of a dongle session, as the headset numbers them.
fn session_hand(session: u8) -> Option<&'static str> {
    match session {
        2 => Some("left"),
        3 => Some("right"),
        _ => None,
    }
}

/// The hand of the controller paired on `slot` when the dongle said so at `paired_ns`, once it
/// shows up there: the one hand heard on that slot since (`streams` from `Dongle::seen_streams`).
/// No other slot counts, since every controller drops off during a pairing and comes back in its
/// own time, which for the new one can take seconds.
fn hand_on_slot(streams: &[(u8, u8, u64, u64)], slot: u8, paired_ns: u64) -> Option<&'static str> {
    let since = paired_ns.saturating_sub(DONGLE_PAIR_SLACK_NS);
    let mut hands = streams
        .iter()
        .filter(|&&(_, on, started, _)| on == slot && started >= since)
        .filter_map(|&(session, ..)| session_hand(session));
    match (hands.next(), hands.next()) {
        (Some(hand), None) => Some(hand),
        _ => None,
    }
}

/// How long a controller seen on the dongle counts as live when picking a non-colliding reply
/// slot for the next pairing.
const DONGLE_LIVE_SLOT_NS: u64 = 5_000_000_000;

/// Allow a full 750 ms doze beacon interval and time for the reader to process it.
const DONGLE_SLOT_SCAN: Duration = Duration::from_millis(850);

fn dongle_slot_after_scan(
    requested: Option<u8>,
    wait: impl FnOnce(Duration),
    choose: impl FnOnce() -> u8,
) -> u8 {
    if let Some(slot) = requested {
        return slot;
    }
    wait(DONGLE_SLOT_SCAN);
    choose()
}

/// Picks the FreeTouch reply slot (`1..=4`) for the next pairing. Every controller on a dongle,
/// either hand, answers each poll at its slot's delay, so two on one slot drown each other out.
///
/// Slots `given` earlier in this pairing session (oldest first) are taken by the controllers
/// just paired, so pairing up to four in one session gives each its own slot whatever the order.
/// Among the rest: one no controller in `registry_slots` has and none is heard on right now,
/// then one not heard on, least recently recorded first, then one heard on. Only a fifth
/// pairing in one session reuses a slot it gave, the oldest.
fn choose_dongle_slot(
    registry_slots: &std::collections::BTreeMap<u8, u64>,
    seen: &[(u8, u8, u64, u64)],
    given: &[u8],
    now_ns: u64,
) -> u8 {
    let mut live = [false; 5];
    for &(session, slot, _, last_ns) in seen {
        if session_hand(session).is_some()
            && (1..=4).contains(&slot)
            && now_ns.saturating_sub(last_ns) <= DONGLE_LIVE_SLOT_NS
        {
            live[usize::from(slot)] = true;
        }
    }
    (1u8..=4)
        .min_by_key(|&s| {
            (
                given.iter().position(|&g| g == s).map_or(0, |at| at + 1),
                live[usize::from(s)],
                registry_slots.get(&s).map_or((false, 0), |&t| (true, t)),
                s,
            )
        })
        .unwrap_or(1)
}

/// One run of pairings to a dongle: the reply slots it gave, oldest first, and the pairings not
/// yet named, by slot and when each was paired.
#[derive(Default)]
struct DongleSession {
    given: Vec<u8>,
    unnamed: Vec<(u8, u64)>,
    selected: Option<(u8, bool)>,
}

impl DongleSession {
    /// The reply slot for the next pairing: `requested`, else `choose_dongle_slot`'s.
    fn slot(&mut self, dongle: &Dongle, requested: Option<u8>) -> u8 {
        let slot = dongle_slot_after_scan(requested, thread::sleep, || {
            let registry = radios::load(&radios::default_path());
            choose_dongle_slot(
                &registry.dongle_slot_ages(&dongle.identity.address),
                &dongle.seen_streams(),
                &self.given,
                cv1touch::platform::now_ns(),
            )
        });
        let registry = radios::load(&radios::default_path());
        self.select(
            slot,
            &registry.dongle_slot_ages(&dongle.identity.address),
            &dongle.seen_streams(),
        );
        slot
    }

    // A known prior occupant can reconnect after pairing, even with the same hand. Seen streams
    // remain evidence regardless of age. An entirely unseen, unrecorded spare is unavoidable:
    // the protocol provides no unique identity in its pairing confirmation.
    fn select(
        &mut self,
        slot: u8,
        registry: &std::collections::BTreeMap<u8, u64>,
        seen: &[(u8, u8, u64, u64)],
    ) {
        let unshared = !self.given.contains(&slot)
            && !registry.contains_key(&slot)
            && !seen
                .iter()
                .any(|&(session, on, _, _)| on == slot && session_hand(session).is_some());
        self.selected = Some((slot, unshared));
    }

    /// A controller was paired on `slot` at `paired_ns`.
    fn paired(&mut self, slot: u8, paired_ns: u64, streams: &[(u8, u8, u64, u64)]) {
        let unshared = self.selected.take() == Some((slot, true))
            && !streams.iter().any(|&(session, on, start, _)| {
                on == slot && session_hand(session).is_some() && start <= paired_ns
            });
        self.given.retain(|&s| s != slot);
        self.given.push(slot);
        self.unnamed.retain(|&(s, _)| s != slot);
        if unshared {
            self.unnamed.push((slot, paired_ns));
        }
    }

    /// Whether a controller paired less than `DONGLE_CONNECT_NS` before `now_ns` has yet to
    /// connect.
    fn connecting(&self, now_ns: u64) -> bool {
        self.unnamed
            .iter()
            .any(|&(_, at)| now_ns < at.saturating_add(DONGLE_CONNECT_NS))
    }

    /// The pairings whose controller has since shown its hand in `streams`, as (hand, slot).
    fn named(&mut self, streams: &[(u8, u8, u64, u64)]) -> Vec<(&'static str, u8)> {
        let mut named = Vec::new();
        self.unnamed.retain(
            |&(slot, paired_ns)| match hand_on_slot(streams, slot, paired_ns) {
                Some(hand) => {
                    named.push((hand, slot));
                    false
                }
                None => true,
            },
        );
        named
    }

    /// `named` from what `dongle` hears, recorded in `radios.json`.
    fn name(&mut self, dongle: &Dongle) -> Vec<(&'static str, u8)> {
        let named = self.named(&dongle.seen_streams());
        for &(hand, slot) in &named {
            record_dongle(dongle, hand, slot);
        }
        named
    }
}

/// Pairs the next controller put in pairing mode to `dongle`, on reply slot `slot`.
/// `cancelled` is asked every 250 ms; `listening` is told when the dongle starts listening.
/// An error when the dongle is gone.
fn dongle_pair(
    dongle: &Dongle,
    slot: u8,
    mut cancelled: impl FnMut() -> Result<bool, String>,
    mut listening: impl FnMut() -> Result<(), String>,
) -> Result<DonglePairing, String> {
    let gone = |e: io::Error| format!("lost the FreeTouch dongle: {e}");
    dongle.clear_pairing_events();
    dongle.start_pairing(Some(slot)).map_err(gone)?;
    let start = Instant::now();
    while start.elapsed() < DONGLE_PAIR_LIMIT {
        if cancelled()? {
            return Ok(DonglePairing::Cancelled);
        }
        match dongle
            .wait_pairing_outcome(Duration::from_millis(250))
            .map_err(gone)?
        {
            Some((1, _)) => listening()?,
            Some((2, paired_ns)) => return Ok(DonglePairing::Paired(paired_ns)),
            Some((3, _)) => return Ok(DonglePairing::Failed(DONGLE_FAILED)),
            Some((4, _)) => return Ok(DonglePairing::Failed(DONGLE_TIMED_OUT)),
            _ => {}
        }
    }
    Ok(DonglePairing::Failed(DONGLE_TIMED_OUT))
}

fn dongle_summary(dongle: &Dongle) -> String {
    format!(
        "FreeTouch dongle: radio address {}, firmware {}",
        pairing::hex(&dongle.identity.address),
        dongle::firmware_text(dongle.identity.firmware)
    )
}

/// `cv1touch pair` with a FreeTouch dongle.
fn dongle_work(mode: Mode) -> Result<(), String> {
    let (dongle, path) = open_dongle()?;
    match mode {
        Mode::Check { json: true } => {
            println!(
                "{:#}",
                serde_json::json!({
                    "radio": {"kind": "freetouch", "firmware": dongle::firmware_text(dongle.identity.firmware)},
                    "address": pairing::hex(&dongle.identity.address),
                    "path": path,
                    "devices": null,
                    "note": DONGLE_UNLISTED,
                })
            );
            return Ok(());
        }
        Mode::Check { json: false } => {
            println!("{}\n{DONGLE_UNLISTED}", dongle_summary(&dongle));
            return Ok(());
        }
        Mode::Listen => {
            return Err(
                "a FreeTouch dongle pairs each controller that asks: it cannot list them \
                 without pairing; run cv1touch pair"
                    .into(),
            )
        }
        _ => {}
    }
    println!("{}\n{DONGLE_REPLACES}", dongle_summary(&dongle));
    let mut session = DongleSession::default();
    loop {
        human_action("Press Enter to pair a controller (q: quit).");
        let Some(line) = read_prompt_line_with(|| {
            for (hand, slot) in session.name(&dongle) {
                println!("Slot {slot} is the {hand} controller.");
            }
        })?
        else {
            break;
        };
        if line.trim().eq_ignore_ascii_case("q") {
            break;
        }
        let slot = session.slot(&dongle, None);
        println!("Pairing (press Enter to stop)...");
        let cancelled = || {
            Ok(interrupted() || matches!(next_line(Duration::ZERO), Line::Typed(_) | Line::Closed))
        };
        let listening = || {
            human_action(DONGLE_ASK);
            Ok(())
        };
        match dongle_pair(&dongle, slot, cancelled, listening)? {
            DonglePairing::Paired(paired_ns) => {
                session.paired(slot, paired_ns, &dongle.seen_streams());
                let saved = reserve_dongle_slot(&dongle, slot);
                println!("Paired a controller on slot {slot}.");
                if saved.is_err() {
                    eprintln!("Warning: {RESERVATION_WARNING}");
                }
            }
            DonglePairing::Failed(why) => println!("{why}"),
            DonglePairing::Cancelled => {
                println!("{DONGLE_STILL_LISTENING}");
                if interrupted() {
                    return Err("interrupted".into());
                }
            }
        }
    }
    println!("{}", start_daemon_hint());
    Ok(())
}

/// Reads one line from the terminal, returning early on Ctrl+C (`Err`) or EOF (`Ok(None)`).
fn read_prompt_line() -> Result<Option<String>, String> {
    read_prompt_line_with(|| {})
}

/// Like `read_prompt_line`, calling `tick` about every 100 ms while it waits.
fn read_prompt_line_with(mut tick: impl FnMut()) -> Result<Option<String>, String> {
    loop {
        if interrupted() {
            return Err("interrupted".into());
        }
        match next_line(Duration::from_millis(100)) {
            Line::Typed(s) => return Ok(Some(s)),
            Line::Closed => return Ok(None),
            Line::NotYet => tick(),
        }
    }
}

/// Asks the headset to reboot into `mode`, then waits for it to come back in that mode.
fn reboot(mut dev: FeatureDevice, mode: BootMode) -> Result<FeatureDevice, String> {
    // The headset drops off USB at once; the request may report an error for that reason.
    let _ = pairing::FeatureReports::set_feature(&mut dev, &pairing::boot_mode_report(mode));
    drop(dev);
    let start = Instant::now();
    thread::sleep(Duration::from_millis(1000));
    while start.elapsed() < REBOOT_TIMEOUT {
        if let Ok(mut dev) = open_control() {
            if let Ok(Ok(now)) = pairing::boot_mode(&mut dev) {
                if now == mode {
                    return Ok(dev);
                }
            }
        }
        thread::sleep(Duration::from_millis(250));
    }
    Err(
        "the headset did not come back after rebooting: unplug its USB cable, plug it back in, \
         then check pairing again (or run cv1touch pair --check)"
            .into(),
    )
}

/// Puts the headset back in normal mode if it is still in pairing mode when dropped.
struct BackToNormal(Option<FeatureDevice>);
impl Drop for BackToNormal {
    fn drop(&mut self) {
        if let Some(dev) = self.0.take() {
            println!("Returning the headset to normal mode...");
            match reboot(dev, BootMode::Normal) {
                Ok(_) => println!("The headset is back in normal mode."),
                Err(e) => eprintln!("cv1touch: {e}"),
            }
        }
    }
}

fn save(record: &Record, label: &str) -> Result<PathBuf, String> {
    let dir = state_dir().join("pairing");
    std::fs::create_dir_all(&dir).map_err(|e| e.to_string())?;
    let path = dir.join(format!("{}-{label}.json", record.created_unix_s));
    std::fs::write(
        &path,
        serde_json::to_string_pretty(record).map_err(|e| e.to_string())?,
    )
    .map_err(|e| format!("{}: {e}", path.display()))?;
    Ok(path)
}

fn print_record(record: &Record) {
    println!(
        "Headset radio {} ({} mode)",
        record.headset, record.boot_mode
    );
    for slot in &record.devices {
        match &slot.info {
            Some(i) => println!(
                "  {:<17} {:08x}  serial {}  firmware {}",
                slot.device.name(),
                i.address,
                i.serial,
                i.firmware
            ),
            None => println!(
                "  {:<17} no answer (asleep, out of range, or none paired)",
                slot.device.name()
            ),
        }
    }
}

fn read_record(dev: &mut FeatureDevice) -> Result<Record, String> {
    pairing::record(dev, unix_now()).map_err(|e| format!("reading the headset's radio: {e}"))
}

/// Waits for Enter or `limit`, reading pairing broadcasts meanwhile and handing each newly seen
/// device to `seen`.
fn listen(
    radio: &mut RadioDevice,
    limit: Duration,
    mut seen: impl FnMut(&Broadcast) -> Result<bool, String>,
) -> Result<(), String> {
    let waker = Waker::new().map_err(|e| format!("preparing to wait for radio reports: {e}"))?;
    let start = Instant::now();
    let mut known: BTreeMap<(u8, u32), ()> = BTreeMap::new();
    let mut buf = [0u8; pairing::RADIO_REPORT_LEN];
    while start.elapsed() < limit {
        if interrupted() {
            return Err("interrupted".into());
        }
        match next_line(Duration::ZERO) {
            Line::Typed(_) | Line::Closed => return Ok(()),
            Line::NotYet => {}
        }
        let _woke = radio
            .wait(&waker, Some(Duration::from_millis(100)))
            .map_err(|e| format!("reading the headset's radio: {e}"))?;
        // Always drain after wait: on Linux a hung-up hidraw fd wakes poll with
        // POLLHUP/POLLERR rather than POLLIN and reports the disconnect on try_read.
        while let Some(n) = radio
            .try_read(&mut buf)
            .map_err(|e| format!("reading the headset's radio: {e}"))?
        {
            for item in pairing::broadcasts(&buf[..n]) {
                match item {
                    Ok(b) => {
                        if known.insert((b.device.code(), b.address), ()).is_none() && !seen(&b)? {
                            return Ok(());
                        }
                    }
                    Err(e) => eprintln!("cv1touch: ignored a pairing message: {e}"),
                }
            }
        }
    }
    println!("Stopped listening after {} s.", limit.as_secs());
    Ok(())
}

fn describe(b: &Broadcast, headset: &str) -> String {
    let to = pairing::hex(&b.paired_to);
    let whose = if to == headset {
        "this headset".to_string()
    } else {
        format!("another headset ({to})")
    };
    format!(
        "{} {:08x} (firmware {}) asks to be paired; it is paired to {whose}",
        b.device.name(),
        b.address,
        b.firmware
    )
}

fn pair_question(device: pairing::Device, also_paired: Option<u32>) -> String {
    match also_paired {
        Some(old) => format!(
            "  Pair it? Another {} ({old:08x}) is already paired to this headset; pairing does not \
             unpair it, so keep the unused one asleep or remove its battery. Enter: pair  s: skip",
            device.name()
        ),
        None => "  Pair it? Enter: pair  s: skip".into(),
    }
}

pub(super) fn run(mode: Mode, forced: Option<Radio>) -> i32 {
    if mode == Mode::Events {
        return event_mode(forced);
    }
    match work(mode, forced) {
        Ok(()) => 0,
        Err(e) => {
            eprintln!("cv1touch: {e}");
            1
        }
    }
}

fn work(mode: Mode, forced: Option<Radio>) -> Result<(), String> {
    catch_interrupts();
    let Chosen { radio, note, .. } = radio(forced)?;
    if radio == Radio::Dongle && mode == Mode::Normal {
        println!("{DONGLE_NORMAL}");
        return Ok(());
    }
    if daemon_is_running() {
        return Err(stop_daemon_hint().into());
    }
    match note {
        // stdout is the JSON
        Some(note) if mode == (Mode::Check { json: true }) => eprintln!("{note}"),
        Some(note) => println!("{note}"),
        None => {}
    }
    if radio == Radio::Dongle {
        return dongle_work(mode);
    }
    let mut dev = open_control()?;
    if mode == Mode::Normal {
        match pairing::boot_mode(&mut dev)
            .map_err(|e| format!("reading the headset's boot mode: {e}"))?
        {
            Ok(BootMode::Normal) => {
                println!("The headset is already in normal mode.");
            }
            Ok(BootMode::Pairing) => {
                println!("Returning the headset to normal mode...");
                dev = reboot(dev, BootMode::Normal)?;
                println!("The headset is back in normal mode.");
            }
            Err(other) => {
                return Err(format!(
                    "the headset reports an unexpected boot mode ({other}); unplug its USB cable and plug it back in"
                ));
            }
        }
        let rec = read_record(&mut dev)?;
        print_record(&rec);
        println!("{}", start_daemon_hint());
        return Ok(());
    }

    if mode != (Mode::Check { json: true }) {
        human_action("Wake both controllers (press any button on each), then press Enter.");
        if read_prompt_line()?.is_none() {
            return Ok(());
        }
    }
    let before = read_record(&mut dev)?;
    if matches!(mode, Mode::Check { .. }) {
        record_checked(&before);
    }
    let saved = save(
        &before,
        if matches!(mode, Mode::Check { .. }) {
            "check"
        } else {
            "before"
        },
    )?;
    if mode == (Mode::Check { json: true }) {
        println!(
            "{}",
            serde_json::to_string_pretty(&before).map_err(|e| e.to_string())?
        );
        return Ok(());
    }
    print_record(&before);
    println!("Saved to {}", saved.display());
    if matches!(mode, Mode::Check { .. }) {
        if before.boot_mode != "normal" {
            println!(
                "The headset is not in normal mode: run cv1touch pair --normal to return it to \
                 normal mode."
            );
        }
        return Ok(());
    }

    let headset_address = pairing::headset_address(&mut dev)
        .map_err(|e| format!("reading the headset's radio address: {e}"))?;
    let mut current_slots: BTreeMap<u8, u32> = before
        .devices
        .iter()
        .filter_map(|s| s.info.as_ref().map(|i| (s.device.code(), i.address)))
        .collect();
    println!(
        "\nThe headset now restarts in pairing mode{}. Its normal mode comes back at the end, or \
         on Ctrl+C.\n{HOW_TO_ASK}",
        if mode == Mode::Listen {
            " to list what asks to be paired, without pairing anything"
        } else {
            ""
        }
    );
    human_action("Press Enter to start (q: quit).");
    let Some(line) = read_prompt_line()? else {
        return Ok(());
    };
    if line.trim().eq_ignore_ascii_case("q") {
        return Ok(());
    }
    let dev = if pairing::boot_mode(&mut dev).ok() == Some(Ok(BootMode::Pairing)) {
        dev
    } else {
        reboot(dev, BootMode::Pairing)?
    };
    let mut guard = BackToNormal(Some(dev));
    let mut radio = open_radio()?;
    human_action(
        "Pairing mode is on. Put each controller in pairing mode now; press Enter when done.",
    );
    let mut paired = Vec::new();
    let result = listen(&mut radio, LISTEN_LIMIT, |b| {
        println!("{}", describe(b, &before.headset));
        if mode == Mode::Listen {
            return Ok(true);
        }
        let current = current_slots.get(&b.device.code()).copied();
        match pairing::offer(b, headset_address, current) {
            Offer::AlreadyPaired => {
                println!("  already paired to this headset in that place: nothing to do");
                Ok(true)
            }
            Offer::Pair { also_paired } => {
                let question = pair_question(b.device, also_paired);
                human_action(&question);
                let Some(answer) = read_prompt_line()? else {
                    println!("  skipped");
                    return Ok(false);
                };
                if !answer.trim().is_empty() {
                    println!("  skipped");
                    return Ok(true);
                }
                let dev = guard.0.as_mut().ok_or("the headset is gone")?;
                pairing::pair(dev, b, headset_address)
                    .map_err(|e| format!("pairing the {} failed: {e}", b.device.name()))?;
                record_headset(&headset_address, b.device, b.address);
                println!(
                    "  paired (put another controller in pairing mode, or press Enter when done)"
                );
                current_slots.insert(b.device.code(), b.address);
                paired.push(b.clone());
                Ok(true)
            }
        }
    });
    drop(radio);
    // Back to normal mode, then read what is paired now.
    let dev = guard.0.take().ok_or("the headset is gone")?;
    println!("Returning the headset to normal mode...");
    let mut dev = reboot(dev, BootMode::Normal)?;
    result?;
    if !paired.is_empty() {
        let (noun, pron) = if paired.len() == 1 {
            ("controller", "it")
        } else {
            ("controllers", "them")
        };
        human_action(&format!(
            "Press a button on the paired {noun} to wake {pron}, then press Enter to verify."
        ));
        let _ = read_prompt_line();
    }
    let after = read_record(&mut dev)?;
    print_record(&after);
    let saved = save(&after, "after")?;
    println!("Saved to {}", saved.display());
    println!("{}", start_daemon_hint());
    Ok(())
}

#[path = "pair_events.rs"]
mod protocol;
use protocol::event_mode;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pair_flags_parse_all_modes_and_reject_unknown_arguments() {
        let plain = |args: &[&str]| flags(args).ok().map(|(mode, _)| mode);
        assert_eq!(plain(&[]), Some(Mode::Pair));
        assert_eq!(plain(&["--check"]), Some(Mode::Check { json: false }));
        assert_eq!(
            plain(&["--check", "--json"]),
            Some(Mode::Check { json: true })
        );
        assert_eq!(
            plain(&["--json", "--check"]),
            Some(Mode::Check { json: true })
        );
        assert_eq!(plain(&["--listen"]), Some(Mode::Listen));
        assert_eq!(plain(&["--normal"]), Some(Mode::Normal));
        assert_eq!(flags(&["--events"]), Ok((Mode::Events, None)));
        assert_eq!(flags(&["--json"]), Err(None));
        assert_eq!(flags(&["--bogus"]), Err(None));
    }

    #[test]
    fn pair_takes_a_radio_anywhere_and_refuses_a_bad_one() {
        assert_eq!(
            flags(&["--radio", "dongle"]),
            Ok((Mode::Pair, Some(Radio::Dongle)))
        );
        assert_eq!(
            flags(&["--events", "--radio", "headset"]),
            Ok((Mode::Events, Some(Radio::Headset)))
        );
        assert_eq!(
            flags(&["--check", "--radio", "dongle", "--json"]),
            Ok((Mode::Check { json: true }, Some(Radio::Dongle)))
        );
        let bad = Err(Some("--radio takes headset or dongle"));
        assert_eq!(flags(&["--radio"]), bad);
        assert_eq!(flags(&["--radio", "auto"]), bad);
        assert_eq!(flags(&["--radio", "--events"]), bad);
        assert_eq!(
            flags(&["--radio", "dongle", "--radio", "dongle"]),
            Err(None)
        );
        assert_eq!(flags(&["--radio", "dongle", "--bogus"]), Err(None));
    }

    #[test]
    fn a_forced_radio_notes_when_cv1touchd_uses_the_other() {
        use RadioMode::*;
        assert_eq!(other_radio_note(Radio::Headset, Headset), None);
        assert_eq!(other_radio_note(Radio::Headset, Auto), None);
        assert_eq!(other_radio_note(Radio::Dongle, Dongle), None);
        assert_eq!(other_radio_note(Radio::Dongle, Auto), None);
        assert_eq!(
            other_radio_note(Radio::Dongle, Headset).as_deref(),
            Some(
                "Note: cv1touchd uses the Rift CV1 headset as the controllers' radio, not the \
                 FreeTouch dongle paired here; to switch it: cv1touch radio dongle, or Settings \
                 -> Controller radio."
            )
        );
        let note = other_radio_note(Radio::Headset, Dongle).unwrap();
        assert!(
            note.contains("uses the FreeTouch dongle") && note.contains("cv1touch radio headset"),
            "{note}"
        );
    }

    #[test]
    fn radio_choice_falls_back_only_in_auto() {
        use RadioMode::*;
        assert_eq!(choose_radio(Auto, true, true, None), Ok(Radio::Headset));
        assert_eq!(
            choose_radio(Auto, true, true, Some(RadioKind::Headset)),
            Ok(Radio::Headset)
        );
        assert_eq!(
            choose_radio(Auto, true, true, Some(RadioKind::Freetouch)),
            Ok(Radio::Dongle)
        );
        assert_eq!(choose_radio(Auto, false, true, None), Ok(Radio::Dongle));
        assert!(choose_radio(Auto, false, false, None)
            .unwrap_err()
            .starts_with("no controller radio found"));
        assert_eq!(
            choose_radio(Headset, true, true, Some(RadioKind::Freetouch)),
            Ok(Radio::Headset)
        );
        assert!(choose_radio(Headset, false, true, None)
            .unwrap_err()
            .contains("set to headset"));
        assert_eq!(
            choose_radio(Dongle, true, true, Some(RadioKind::Headset)),
            Ok(Radio::Dongle)
        );
        assert!(choose_radio(Dongle, true, false, None)
            .unwrap_err()
            .contains("set to dongle"));
    }

    #[test]
    fn automatic_slot_scan_waits_for_dozing_controller_even_if_another_is_visible() {
        use std::cell::RefCell;
        use std::collections::BTreeMap;

        for initially_visible in [false, true] {
            let streams = RefCell::new(if initially_visible {
                vec![(3, 2, 1, 1)]
            } else {
                vec![]
            });
            let slot = dongle_slot_after_scan(
                None,
                |duration| {
                    assert!(duration > Duration::from_millis(750));
                    streams.borrow_mut().push((2, 1, 1, 1));
                },
                || choose_dongle_slot(&BTreeMap::new(), &streams.borrow(), &[], 1),
            );
            assert_eq!(slot, if initially_visible { 3 } else { 2 });
        }
    }

    #[test]
    fn requested_dongle_slot_does_not_scan() {
        assert_eq!(
            dongle_slot_after_scan(Some(4), |_| panic!("waited"), || panic!("selected")),
            4
        );
    }

    #[test]
    fn a_paired_controller_is_named_by_what_shows_up_on_its_own_slot() {
        let s = 1_000_000_000;
        // Paired on slot 3 at 10 s: a right reconnecting on slot 2 first never names it.
        let right_first = [(3, 2, 10 * s, 10 * s + 50_000_000)];
        assert_eq!(hand_on_slot(&right_first, 3, 10 * s), None);
        // The new controller shows up on slot 3 seconds later, doze beacons or input alike.
        let later = [(3, 2, 10 * s, 15 * s), (2, 3, 18 * s, 18 * s)];
        assert_eq!(hand_on_slot(&later, 3, 10 * s), Some("left"));
        // A stream on the slot from before the pairing is not it; one just before, within the
        // slack, is.
        assert_eq!(hand_on_slot(&[(2, 3, 9 * s, 18 * s)], 3, 10 * s), None);
        let just_before = [(2, 3, 10 * s - 100_000_000, 18 * s)];
        assert_eq!(hand_on_slot(&just_before, 3, 10 * s), Some("left"));
        // Both hands on the slot: unknown.
        let both = [(2, 3, 11 * s, 12 * s), (3, 3, 11 * s, 12 * s)];
        assert_eq!(hand_on_slot(&both, 3, 10 * s), None);
    }

    /// Known occupied slots remain ambiguous even when a stream arrives after pairing.
    #[test]
    fn four_pairings_only_name_the_unshared_slot() {
        use std::collections::BTreeMap;
        let s = 1_000_000_000u64;
        // Recorded: a left on 1, both rights on 2, the other left on 3.
        let registry = BTreeMap::from([(1, 300), (2, 100), (3, 200)]);
        let mut session = DongleSession::default();
        let mut streams: Vec<(u8, u8, u64, u64)> = Vec::new();
        let mut names = Vec::new();
        for (i, hand_session) in [2u8, 3, 2, 3].into_iter().enumerate() {
            let at = (i as u64 + 1) * 20 * s;
            let slot = choose_dongle_slot(&registry, &streams, &session.given, at);
            session.select(slot, &registry, &streams);
            session.paired(slot, at, &streams);
            // Every controller drops off during a pairing: the ones paired before come back now,
            // and this one shows up only after this check.
            for stream in &mut streams {
                stream.2 = at + s;
                stream.3 = at + s;
            }
            names.extend(session.named(&streams));
            streams.push((hand_session, slot, at + 2 * s, at + 2 * s));
        }
        for stream in &mut streams {
            stream.2 = 100 * s;
        }
        assert!(!session.connecting(82 * s));
        names.extend(session.named(&streams));
        assert_eq!(session.given, [4, 2, 3, 1]);
        assert_eq!(names, [("left", 4)]);
        assert!(session.unnamed.is_empty() && !session.connecting(82 * s));
    }

    #[test]
    fn reservation_write_failure_is_reported() {
        let dir = tempfile::tempdir().unwrap();
        let not_directory = dir.path().join("file");
        std::fs::write(&not_directory, "x").unwrap();
        assert!(reserve_dongle_slot_at(&not_directory.join("radios.json"), &[1; 5], 1).is_err());
        assert!(RESERVATION_WARNING.contains("Paired successfully"));
        assert!(!RESERVATION_WARNING.contains("radios.json"));
    }

    #[test]
    fn occupant_seen_during_pairing_prevents_naming() {
        let mut session = DongleSession::default();
        session.select(1, &Default::default(), &[]);
        session.paired(1, 100, &[(2, 1, 90, 90)]);
        assert!(session.named(&[(2, 1, 110, 110)]).is_empty());
        assert!(session.unnamed.is_empty());
    }

    #[test]
    fn reused_slots_never_name_a_prior_dozing_controller() {
        use std::collections::BTreeMap;
        let mut session = DongleSession::default();
        let old = [(2, 1, 1, 1)];
        for (slot, registry, seen) in [
            (1, BTreeMap::from([(1, 1)]), vec![]),
            (1, BTreeMap::new(), old.to_vec()),
        ] {
            session.select(slot, &registry, &seen);
            session.paired(slot, 10_000_000_000, &seen);
            assert!(session
                .named(&[(2, slot, 11_000_000_000, 11_000_000_000)])
                .is_empty());
        }
        // Even without registry or stream evidence, a slot given earlier in this run is shared.
        session.select(1, &BTreeMap::new(), &[]);
        session.paired(1, 20_000_000_000, &[]);
        assert!(session
            .named(&[(2, 1, 21_000_000_000, 21_000_000_000)])
            .is_empty());
    }

    #[test]
    fn pair_question_warns_when_another_controller_shares_the_slot() {
        let plain = pair_question(pairing::Device::LeftTouch, None);
        assert_eq!(plain, "  Pair it? Enter: pair  s: skip");
        let shared = pair_question(pairing::Device::LeftTouch, Some(0xe976_a15d));
        assert!(shared.contains("e976a15d"));
        assert!(shared.contains("does not unpair it"));
    }

    #[test]
    fn choose_dongle_slot_avoids_recorded_and_live_slots() {
        use std::collections::BTreeMap;
        let s = 1_000_000_000u64;
        let now = 20 * s;
        let choose = |registry: &BTreeMap<u8, u64>, seen: &[(u8, u8, u64, u64)]| {
            choose_dongle_slot(registry, seen, &[], now)
        };
        // Fresh dongle with nothing recorded or heard: slot 1.
        assert_eq!(choose(&BTreeMap::new(), &[]), 1);
        // Slot 1 known -> pick 2; slot 2 known -> pick 1.
        assert_eq!(choose(&BTreeMap::from([(1, 10)]), &[]), 2);
        assert_eq!(choose(&BTreeMap::from([(2, 10)]), &[]), 1);
        // First pair on slots 1 and 2 -> third gets slot 3, fourth gets slot 4.
        assert_eq!(choose(&BTreeMap::from([(1, 10), (2, 10)]), &[]), 3);
        assert_eq!(choose(&BTreeMap::from([(1, 10), (2, 10), (3, 20)]), &[]), 4);
        // Live streams also reserve slots even with an empty registry.
        let live = [(2, 1, 10 * s, now - s), (3, 2, 10 * s, now - s)];
        assert_eq!(choose(&BTreeMap::new(), &live), 3);
        // Stale streams older than DONGLE_LIVE_SLOT_NS do not block a slot.
        let stale = [(2, 1, s, now - DONGLE_LIVE_SLOT_NS - 1)];
        assert_eq!(choose(&BTreeMap::new(), &stale), 1);
        // All 4 recorded: prefer a slot not currently heard live, oldest timestamp first.
        let full = BTreeMap::from([(1, 10), (2, 40), (3, 20), (4, 30)]);
        let live_1_2 = [(2, 1, 10 * s, now - s), (3, 2, 10 * s, now - s)];
        assert_eq!(choose(&full, &live_1_2), 3);
        // All 4 live: reuse the oldest timestamp.
        let live_all = [
            (2, 1, 10 * s, now - s),
            (3, 2, 10 * s, now - s),
            (2, 3, 10 * s, now - s),
            (3, 4, 10 * s, now - s),
        ];
        assert_eq!(choose(&full, &live_all), 1);
        // Slots given earlier in the session are never reused while another is left, even a
        // live one; a fifth pairing reuses the oldest given.
        assert_eq!(choose_dongle_slot(&full, &live_1_2, &[3, 4, 1], now), 2);
        assert_eq!(choose_dongle_slot(&full, &[], &[2, 4, 1, 3], now), 2);
    }
}
