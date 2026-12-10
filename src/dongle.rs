// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 michaelkrauty

//! A FreeTouch dongle as the controllers' radio, in place of the Rift headset: found on USB,
//! shown to be one before anything is written to it, read on its own thread, and served to the
//! engine (`engine::Engine::open`) and to the daemon's radio thread as the headset's 64-byte
//! radio reports (`freetouch::radio_report`). Calibration reads, haptics and the radio address
//! go to the dongle's commands; its poll clock goes to the daemon as the radio's clock.

use std::collections::{BTreeMap, VecDeque};
use std::io;
use std::path::Path;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use crate::freetouch::{self, cmd, Event, Identity, Parser, Reply};
use crate::platform::{hid, serial};

/// The dongle's USB ID (FreeTouch's `docs/PROTOCOL.md`). It is TinyUSB's example ID, which other
/// devices use too, so a port on it is only a candidate.
pub const VENDOR: u16 = 0xcafe;
pub const PRODUCT: u16 = 0x4001;

/// The newest firmware this host side is written for: FreeTouch v3.2. Newer firmware is used, and
/// said to be newer.
pub const KNOWN_FIRMWARE: u32 = 0x0302;
/// The oldest firmware used: FreeTouch v3.1. 3.0 (identity firmware 0) is refused, since it parks
/// on one radio channel unless the host fixes the controllers' hop increment, and older firmware
/// has no identity.
pub const OLDEST_FIRMWARE: u32 = 0x0301;

/// How long a dongle is given to show itself: it sends its identity when the port opens and its
/// poll clock every 10 ms.
const IDENTIFY_WAIT: Duration = Duration::from_secs(2);
/// The dongle sends a read once and watches 50 polls (100 ms) for the reply; the host retries.
const REPLY_WAIT: Duration = Duration::from_millis(100);
const READ_TRIES: u32 = 10;
/// Reports kept for a reader that fell behind, about 1.2 s at both controllers' rate.
const QUEUE: usize = 512;
/// A silence longer than this starts a new report stream for a (session, slot) pair, so a
/// controller that went into pairing mode and reconnected on the same slot counts as new.
const STREAM_GAP_NS: u64 = 500_000_000;
/// How long a slot with non-empty IMU reports counts as the active controller of its hand
/// (suppressing dozing spares on other slots and pinning calibration reads to it).
const ACTIVE_SLOT_HOLD_NS: u64 = 2_000_000_000;
/// Maximum interval between opposite report kinds (active vs empty doze) on one `(session, slot)`
/// that counts as a same-slot collision flip.
const COLLISION_FLIP_GAP_NS: u64 = 150_000_000;
/// Window in which `COLLISION_MIN_HITS` rapid active/empty flips on one `(session, slot)` confirm
/// two same-hand controllers are colliding on that reply slot.
const COLLISION_WINDOW_NS: u64 = 2_000_000_000;
const COLLISION_MIN_HITS: u32 = 4;
/// How long a detected same-slot collision stays latched after the last colliding flip.
const COLLISION_HOLD_NS: u64 = 10_000_000_000;
/// Raw gyro count threshold for motion (0.25 rad/s, matching OpenHMD's `CV1TOUCH_MOVING_GYRO`).
const MOVING_GYRO_RAW: u16 = 235;

/// What carries the dongle's bytes: its serial port, or a test's.
pub trait Link: Send + Sync {
    /// Bytes received, waiting up to `timeout` for the first: 0 when none came. An error means
    /// the dongle is gone.
    fn read(&self, buf: &mut [u8], timeout: Duration) -> io::Result<usize>;
    fn write_all(&self, data: &[u8]) -> io::Result<()>;
}

impl Link for serial::Port {
    fn read(&self, buf: &mut [u8], timeout: Duration) -> io::Result<usize> {
        serial::Port::read(self, buf, timeout)
    }

    fn write_all(&self, data: &[u8]) -> io::Result<()> {
        serial::Port::write_all(self, data)
    }
}

/// Whether a device on the dongle's USB ID names itself as FreeTouch does: the product string
/// "FreeTouch dongle", or on Windows the name of its serial interface, "FreeTouch CDC".
pub fn named_freetouch(name: &str) -> bool {
    matches!(name, "FreeTouch dongle" | "FreeTouch CDC")
}

/// A firmware revision as FreeTouch writes it: 0x0301 is 3.1.
pub fn firmware_text(revision: u32) -> String {
    format!("{}.{}", revision >> 8, revision & 0xff)
}

/// Why a port is not used.
#[derive(Debug)]
pub enum Refusal {
    /// No FreeTouch record came: another device on the same USB ID. Nothing was written to it.
    Silent,
    /// A FreeTouch dongle without an identity: firmware before 3.0.
    NoIdentity,
    /// A FreeTouch dongle whose firmware is older than `OLDEST_FIRMWARE`.
    Old(u32),
    Io(io::Error),
}

/// A clause that stands on its own after "the FreeTouch dongle: " or "a port: ", naming no port,
/// with what to do where there is something to do.
impl std::fmt::Display for Refusal {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        const UPDATE: &str = "update it to FreeTouch 3.1 or later as FreeTouch's INSTALL.md says";
        match self {
            Refusal::Silent => write!(f, "it sent nothing a FreeTouch dongle sends within {} s: another device on the same USB ID, so nothing was sent to it", IDENTIFY_WAIT.as_secs()),
            Refusal::NoIdentity => write!(f, "it has FreeTouch firmware older than 3.0, which cv1touch cannot use: {UPDATE}"),
            Refusal::Old(0) => write!(f, "it has FreeTouch firmware 3.0, which cv1touch cannot use (3.0 does not find the controllers' radio hopping by itself): {UPDATE}"),
            Refusal::Old(v) => write!(f, "it has FreeTouch firmware {}, which cv1touch cannot use: {UPDATE}", firmware_text(*v)),
            Refusal::Io(e) => write!(f, "it could not be opened: {e}{}", io_hint(e.kind())),
        }
    }
}

/// What to do about a port that could not be opened, by why.
fn io_hint(kind: io::ErrorKind) -> &'static str {
    match kind {
        #[cfg(unix)]
        io::ErrorKind::PermissionDenied => "; install cv1touch's udev rule (docs/setup.md#device-access), then unplug the dongle and plug it back in",
        #[cfg(windows)]
        io::ErrorKind::PermissionDenied => "; another program has its COM port open (a serial terminal, firmware updater, or another cv1touch): close it",
        io::ErrorKind::ResourceBusy => "; another program holds the port exclusively: close it",
        _ => "",
    }
}

/// Which controller radios are on USB, as (headset, FreeTouch dongle), from the system's device
/// lists alone: no port is opened, so nothing is written to any device and none is held.
pub fn radios_on_usb() -> (bool, bool) {
    let headset = hid::headset_interface(0).is_some() || hid::headset_interface(1).is_some();
    let dongle = serial::ports(VENDOR, PRODUCT)
        .map(|ports| ports.iter().any(|p| named_freetouch(&p.name)))
        .unwrap_or(false);
    (headset, dongle)
}

/// Reads `link` until it shows a FreeTouch status record, writing nothing before that; asks for
/// the identity if half of `wait` passed without one. The identity, if the firmware is usable.
pub fn identify(link: &dyn Link, parser: &mut Parser, wait: Duration) -> Result<Identity, Refusal> {
    let start = Instant::now();
    let (mut identified, mut asked) = (false, false);
    let mut buf = [0u8; 512];
    loop {
        while let Some(event) = parser.next_event() {
            let Event::Status(s) = event else { continue };
            // the codes FreeTouch documents
            if !(1..=9).contains(&s.code) {
                continue;
            }
            identified = true;
            if let Some(id) = s.identity() {
                return match id.firmware {
                    v if v < OLDEST_FIRMWARE => Err(Refusal::Old(v)),
                    _ => Ok(id),
                };
            }
        }
        let elapsed = start.elapsed();
        if elapsed >= wait {
            return Err(if identified {
                Refusal::NoIdentity
            } else {
                Refusal::Silent
            });
        }
        if identified && !asked && elapsed >= wait / 2 {
            link.write_all(&cmd::IDENTITY).map_err(Refusal::Io)?;
            asked = true;
        }
        let n = link
            .read(&mut buf, Duration::from_millis(50))
            .map_err(Refusal::Io)?;
        parser.push(&buf[..n]);
    }
}

/// A camera exposure on the dongle's clock: the poll it was learnt from and the exposure (µs),
/// and its count, as the headset's IMU reports carry them; and the exposure on the host's
/// monotonic clock (0 when unknown).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Exposure {
    pub poll_us: u32,
    pub exposure_us: u32,
    pub count: u16,
    pub host_ns: u64,
}

/// What the dongle hands its owner as it reads.
pub struct Hooks {
    /// The host time a poll timestamp on the dongle's clock arrived and that timestamp (µs), from
    /// every controller record, and from the status record sent every 10 ms with the exposure
    /// period the polls announce (µs): the radio's clock, as the headset's IMU reports are with a
    /// headset.
    pub clock: Box<dyn Fn(u64, u32, Option<u32>) + Send + Sync>,
    /// The sensors' newest exposure the owner has timed from that clock since it was last asked,
    /// for the engine (`Dongle::take_exposure`).
    pub exposure: Box<dyn Fn() -> Option<Exposure> + Send + Sync>,
    pub log: Box<dyn Fn(&str) + Send + Sync>,
}

/// Reports waiting for one reader, and what wakes it.
struct Queue {
    reports: Mutex<VecDeque<[u8; 64]>>,
    ready: Condvar,
    waker: hid::Waker,
}

impl Queue {
    fn new() -> io::Result<Queue> {
        Ok(Queue {
            reports: Mutex::new(VecDeque::new()),
            ready: Condvar::new(),
            waker: hid::Waker::new()?,
        })
    }

    fn push(&self, report: [u8; 64]) {
        let mut q = self.reports.lock().unwrap();
        if q.len() == QUEUE {
            q.pop_front();
        }
        q.push_back(report);
        self.waker.wake();
        drop(q);
        self.ready.notify_all();
    }

    fn wake(&self) {
        let _q = self.reports.lock().unwrap();
        self.waker.wake();
        drop(_q);
        self.ready.notify_all();
    }
}

struct FlashRead {
    request: (u8, u16, u16),
    sent: Instant,
    tries: u32,
}

/// What the dongle's status records have counted.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct DongleStats {
    /// Records the dongle could not queue over USB, since it was opened.
    pub drops: u32,
    /// Radio faults it recovered from, since it was opened.
    pub faults: u32,
}

#[derive(Clone, Copy)]
struct SeenReport {
    started_ns: u64,
    last_ns: u64,
    last_active_ns: u64,
    last_moving_ns: u64,
    last_was_empty: Option<bool>,
    collision_hits: u32,
    collision_window_ns: u64,
    collision_until_ns: u64,
    rssi: u8,
}

/// Whether a decrypted 25-byte Touch report is an empty doze beacon (no timestamp, IMU, or
/// button presses), matching OpenHMD's `touch_message_empty` without dropping button clicks.
fn report_empty(report: &[u8; freetouch::REPORT_SIZE]) -> bool {
    report[..16].iter().all(|&b| b == 0) && (report[16] & 0x0f) == 0
}

/// Whether a non-empty Touch report shows rotation above `MOVING_GYRO_RAW`.
fn report_moving(report: &[u8; freetouch::REPORT_SIZE]) -> bool {
    if report_empty(report) {
        return false;
    }
    (0..3).any(|i| {
        let off = 10 + i * 2;
        let raw = i16::from_le_bytes([report[off], report[off + 1]]);
        raw.unsigned_abs() > MOVING_GYRO_RAW
    })
}

struct Shared {
    link: Box<dyn Link>,
    /// Held over each command, so no two interleave on the port.
    write: Mutex<()>,
    engine: Queue,
    radio: Queue,
    replies: Mutex<VecDeque<Reply>>,
    read: Mutex<Option<FlashRead>>,
    /// Per hand (session 2, 3): the reply slot of the controller its calibration reads answer.
    read_slot: Mutex<[Option<u8>; 2]>,
    /// Pairing outcomes (`freetouch::Status::pairing`) and their arrival time, not yet waited for.
    pairing: Mutex<VecDeque<(u32, u64)>>,
    pairing_ready: Condvar,
    /// Each (session, reply slot) heard from, the host time its newest report arrived and that
    /// report's signal strength (-dBm).
    seen: Mutex<BTreeMap<(u8, u8), SeenReport>>,
    /// The dongle's own drop count counts from its power-up: whether a status record has given
    /// it yet, the last it gave, and what it has added since this host opened the dongle. Written
    /// by the reader thread alone.
    drops_seen: AtomicBool,
    drops_last: AtomicU32,
    drops_session: AtomicU32,
    faults: AtomicU32,
    stop: AtomicBool,
    gone: AtomicBool,
    reply_unread: AtomicBool,
    hooks: Hooks,
}

impl Shared {
    /// Writes each of `commands`, with no other command between them.
    fn send(&self, commands: &[&[u8]]) -> io::Result<()> {
        let _write = self.write.lock().unwrap();
        commands.iter().try_for_each(|c| self.link.write_all(c))
    }

    fn set_gone(&self) {
        self.gone.store(true, Ordering::Release);
        self.engine.wake();
        self.radio.wake();
        let _pairing = self.pairing.lock().unwrap();
        self.pairing_ready.notify_all();
    }

    /// Adds what the dongle's drop count `raw` grew by since its last status record; its first is
    /// a baseline, and a count lower than the last means the dongle restarted counting.
    fn count_drops(&self, raw: u32) {
        if self.drops_seen.swap(true, Ordering::Relaxed) {
            let last = self.drops_last.load(Ordering::Relaxed);
            let added = if raw >= last { raw - last } else { raw };
            self.drops_session.fetch_add(added, Ordering::Relaxed);
        }
        self.drops_last.store(raw, Ordering::Relaxed);
    }

    /// Which reply slot on `session` should answer a new calibration read: the sole active slot
    /// (sending non-empty IMU reports), or among multiple active slots the sole moving one, so a
    /// dozing or parked spare on another slot never hijacks the active controller's calibration.
    fn preferred_read_slot(&self, session: u8, now_ns: u64) -> Option<u8> {
        let seen = self.seen.lock().unwrap();
        let mut active: Vec<(u8, bool)> = seen
            .iter()
            .filter(|((s, _), r)| {
                *s == session
                    && r.last_active_ns != 0
                    && now_ns.saturating_sub(r.last_active_ns) <= ACTIVE_SLOT_HOLD_NS
            })
            .map(|(&(_, slot), r)| {
                let moving = r.last_moving_ns != 0
                    && now_ns.saturating_sub(r.last_moving_ns) <= ACTIVE_SLOT_HOLD_NS;
                (slot, moving)
            })
            .collect();
        if active.len() == 1 {
            return Some(active[0].0);
        }
        active.retain(|(_, moving)| *moving);
        (active.len() == 1).then(|| active[0].0)
    }

    /// One record, read from bytes that arrived at `arrival_ns`.
    fn dispatch(&self, event: Event, arrival_ns: u64) {
        match event {
            Event::Report { input, report } => {
                (self.hooks.clock)(arrival_ns, input.poll_us, None);
                let empty = report_empty(&report);
                let moving = report_moving(&report);
                let suppress = {
                    let mut seen = self.seen.lock().unwrap();
                    let entry = seen
                        .entry((input.session, input.slot))
                        .or_insert(SeenReport {
                            started_ns: arrival_ns,
                            last_ns: arrival_ns,
                            last_active_ns: 0,
                            last_moving_ns: 0,
                            last_was_empty: None,
                            collision_hits: 0,
                            collision_window_ns: 0,
                            collision_until_ns: 0,
                            rssi: input.rssi,
                        });
                    if arrival_ns.saturating_sub(entry.last_ns) > STREAM_GAP_NS {
                        entry.started_ns = arrival_ns;
                    }
                    if entry.last_was_empty.is_some_and(|prev| prev != empty)
                        && arrival_ns.saturating_sub(entry.last_ns) <= COLLISION_FLIP_GAP_NS
                    {
                        if entry.collision_hits == 0
                            || arrival_ns.saturating_sub(entry.collision_window_ns)
                                > COLLISION_WINDOW_NS
                        {
                            entry.collision_window_ns = arrival_ns;
                            entry.collision_hits = 1;
                        } else {
                            entry.collision_hits = entry.collision_hits.saturating_add(1);
                        }
                        if entry.collision_hits >= COLLISION_MIN_HITS {
                            entry.collision_until_ns = arrival_ns.saturating_add(COLLISION_HOLD_NS);
                        }
                    }
                    entry.last_ns = arrival_ns;
                    entry.last_was_empty = Some(empty);
                    entry.rssi = input.rssi;
                    if !empty {
                        entry.last_active_ns = arrival_ns;
                    }
                    if moving {
                        entry.last_moving_ns = arrival_ns;
                    }
                    let same_slot_colliding = arrival_ns <= entry.collision_until_ns
                        && entry.last_active_ns != 0
                        && arrival_ns.saturating_sub(entry.last_active_ns) <= ACTIVE_SLOT_HOLD_NS;
                    let other_slot_active = seen.iter().any(|(&(s, slot), other)| {
                        s == input.session
                            && slot != input.slot
                            && other.last_active_ns != 0
                            && arrival_ns.saturating_sub(other.last_active_ns)
                                <= ACTIVE_SLOT_HOLD_NS
                    });
                    empty && (other_slot_active || same_slot_colliding)
                };
                if !suppress {
                    if let Some(r) = freetouch::radio_report(input.session, &report) {
                        self.engine.push(r);
                        self.radio.push(r);
                    }
                }
            }
            Event::Status(s) => {
                self.count_drops(s.drops);
                if let Some((poll_us, period_us)) = s.poll_clock() {
                    (self.hooks.clock)(arrival_ns, poll_us, Some(period_us));
                } else if let Some(code) = s.fault() {
                    self.faults.fetch_add(1, Ordering::Relaxed);
                    (self.hooks.log)(&format!(
                        "FreeTouch dongle: its radio faulted (code {code:#x}) and was restarted"
                    ));
                } else if let Some(outcome) = s.pairing() {
                    self.pairing
                        .lock()
                        .unwrap()
                        .push_back((outcome, arrival_ns));
                    self.pairing_ready.notify_all();
                }
            }
            Event::Reply(r) => {
                let mut replies = self.replies.lock().unwrap();
                if replies.len() == 16 {
                    replies.pop_front();
                }
                replies.push_back(r);
            }
        }
    }
}

fn read_loop(shared: Arc<Shared>, mut parser: Parser) {
    let mut buf = [0u8; 4096];
    while !shared.stop.load(Ordering::Acquire) {
        match shared.link.read(&mut buf, Duration::from_millis(100)) {
            Ok(n) => parser.push(&buf[..n]),
            Err(e) => {
                (shared.hooks.log)(&format!("FreeTouch dongle: it stopped answering ({e})"));
                shared.set_gone();
                return;
            }
        }
        // the records of one read arrived together, whatever their decryption takes
        let arrival_ns = crate::platform::now_ns();
        while let Some(event) = parser.next_event() {
            shared.dispatch(event, arrival_ns);
        }
    }
}

/// How a calibration read stands.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Flash {
    Pending,
    Done,
    Failed,
}

/// Where a controller's reply frame to a config read carries the read's argument, after its
/// 5-byte header; the data follows it.
const REPLY_ARG_AT: usize = 5;

/// The `length` bytes of flash in a controller's reply to the config read (`offset`, `length`):
/// a reply frame on the read's session (byte 2) in which the read's argument, offset and length
/// as the request carried them, follows the header and comes before the data, as the headset's
/// radio passes them on (offset and length, then the data: `encode_radio_data_read_cmd` and
/// `rift_radio_read_flash`).
pub fn flash_reply(frame: &[u8], session: u8, offset: u16, length: u16) -> Option<&[u8]> {
    if frame.get(2) != Some(&session) {
        return None;
    }
    let arg = (u32::from(offset) | (u32::from(length) << 16)).to_le_bytes();
    if frame.get(REPLY_ARG_AT..REPLY_ARG_AT + 4)? != arg {
        return None;
    }
    frame.get(REPLY_ARG_AT + 4..REPLY_ARG_AT + 4 + usize::from(length))
}

/// The offset of the calibration hash, the first read of every calibration read.
const CALIBRATION_HASH_AT: u16 = 0x1bf0;

pub struct Dongle {
    shared: Arc<Shared>,
    reader: Option<JoinHandle<()>>,
    pub identity: Identity,
}

impl Dongle {
    /// Opens the serial port at `path` and uses it once it shows itself to be a usable FreeTouch
    /// dongle (`identify`).
    pub fn open(path: &Path, hooks: Hooks) -> Result<Dongle, Refusal> {
        let port = serial::Port::open(path).map_err(Refusal::Io)?;
        Dongle::start(Box::new(port), hooks, IDENTIFY_WAIT)
    }

    pub fn start(link: Box<dyn Link>, hooks: Hooks, wait: Duration) -> Result<Dongle, Refusal> {
        let mut parser = Parser::new();
        let identity = identify(link.as_ref(), &mut parser, wait)?;
        // A FreeTouch dongle from here on: stop any vibration a host that crashed left on
        // (firmware 3.1 repeats the last) and clear the firmware's default keep-alive so
        // opening or pairing does not extend controllers' idle timeout to an hour.
        [
            &cmd::haptic(2, 0, 160)[..],
            &cmd::haptic(3, 0, 160),
            &cmd::keep_awake(false),
        ]
        .iter()
        .try_for_each(|c| link.write_all(c))
        .map_err(Refusal::Io)?;
        let shared = Arc::new(Shared {
            link,
            write: Mutex::new(()),
            engine: Queue::new().map_err(Refusal::Io)?,
            radio: Queue::new().map_err(Refusal::Io)?,
            replies: Mutex::new(VecDeque::new()),
            read: Mutex::new(None),
            read_slot: Mutex::new([None; 2]),
            pairing: Mutex::new(VecDeque::new()),
            pairing_ready: Condvar::new(),
            seen: Mutex::new(BTreeMap::new()),
            drops_seen: AtomicBool::new(false),
            drops_last: AtomicU32::new(0),
            drops_session: AtomicU32::new(0),
            faults: AtomicU32::new(0),
            stop: AtomicBool::new(false),
            gone: AtomicBool::new(false),
            reply_unread: AtomicBool::new(false),
            hooks,
        });
        let reader = {
            let shared = shared.clone();
            std::thread::Builder::new()
                .name("cv1t-dongle".into())
                .spawn(move || read_loop(shared, parser))
                .map_err(Refusal::Io)?
        };
        Ok(Dongle {
            shared,
            reader: Some(reader),
            identity,
        })
    }

    /// The engine's next report into `buf` (its length), waiting up to `wait` for one: None when
    /// none came. An error once the dongle is gone and nothing is left.
    pub fn read_report(&self, buf: &mut [u8], wait: Duration) -> io::Result<Option<usize>> {
        let q = &self.shared.engine;
        let mut reports = q.reports.lock().unwrap();
        let deadline = Instant::now() + wait;
        loop {
            if let Some(r) = reports.pop_front() {
                let n = r.len().min(buf.len());
                buf[..n].copy_from_slice(&r[..n]);
                return Ok(Some(n));
            }
            if self.shared.gone.load(Ordering::Acquire) {
                return Err(io::ErrorKind::BrokenPipe.into());
            }
            let left = deadline.saturating_duration_since(Instant::now());
            if left.is_zero() {
                return Ok(None);
            }
            reports = q.ready.wait_timeout(reports, left).unwrap().0;
        }
    }

    /// One calibration read of `length` bytes at `offset` from the controller of session
    /// `device_type` (2 left, 3 right, as the headset numbers them), polled with the same
    /// arguments until it ends. The request is sent again after `REPLY_WAIT` without a reply, up
    /// to `READ_TRIES` times. With two controllers of one hand paired, the reads of one
    /// calibration (from its hash on) take the replies of the one that answered first; a failed
    /// or cancelled read lets another answer.
    pub fn read_flash(&self, device_type: u8, offset: u16, length: u16, out: &mut [u8]) -> Flash {
        let request = (device_type, offset, length);
        let send = || {
            self.shared
                .send(&[&cmd::config_read(device_type, offset, length)])
        };
        let hand = usize::from(device_type.wrapping_sub(2)).min(1);
        let mut read = self.shared.read.lock().unwrap();
        let Some(r) = read.as_mut().filter(|r| r.request == request) else {
            // no older reply may answer this one
            self.shared.replies.lock().unwrap().clear();
            if offset == CALIBRATION_HASH_AT {
                self.shared.read_slot.lock().unwrap()[hand] = self
                    .shared
                    .preferred_read_slot(device_type, crate::platform::now_ns());
            }
            if send().is_err() {
                *read = None;
                return Flash::Failed;
            }
            *read = Some(FlashRead {
                request,
                sent: Instant::now(),
                tries: 1,
            });
            return Flash::Pending;
        };
        let replies: Vec<Reply> = self.shared.replies.lock().unwrap().drain(..).collect();
        let mut slots = self.shared.read_slot.lock().unwrap();
        for reply in &replies {
            if let Some(data) = flash_reply(reply.frame(), device_type, offset, length) {
                if *slots[hand].get_or_insert(reply.slot) != reply.slot {
                    continue;
                }
                out[..data.len()].copy_from_slice(data);
                *read = None;
                return Flash::Done;
            }
            if reply.frame().get(2) == Some(&device_type)
                && !self.shared.reply_unread.swap(true, Ordering::Relaxed)
            {
                let hex: Vec<String> = reply.frame().iter().map(|b| format!("{b:02x}")).collect();
                (self.shared.hooks.log)(&format!("FreeTouch dongle: a controller's reply to a calibration read is not laid out as cv1touch expects ({}); run cv1touch report and attach the file it writes to your bug report", hex.join(" ")));
            }
        }
        if r.sent.elapsed() >= REPLY_WAIT {
            if r.tries >= READ_TRIES || send().is_err() {
                *read = None;
                slots[hand] = None;
                return Flash::Failed;
            }
            r.tries += 1;
            r.sent = Instant::now();
        }
        Flash::Pending
    }

    /// The sensors' newest exposure, once, for the engine's tracker (`Hooks::exposure`).
    pub fn take_exposure(&self) -> Option<Exposure> {
        (self.shared.hooks.exposure)()
    }

    /// Reads the 16-byte calibration hash (`0x1bf0`) from the controller on `(session, slot)` and
    /// formats it as the 32 lowercase hex digits `Engine::controller_identity` uses. Returns None
    /// when the controller does not answer within `wait` or the dongle disconnects.
    pub fn read_controller_identity(
        &self,
        session: u8,
        slot: u8,
        wait: Duration,
    ) -> Option<String> {
        self.shared.replies.lock().unwrap().clear();
        let req = cmd::config_read(session, CALIBRATION_HASH_AT, 16);
        let start = Instant::now();
        let mut last_send: Option<Instant> = None;
        loop {
            if self.shared.gone.load(Ordering::Acquire) {
                return None;
            }
            if last_send.is_none_or(|t| t.elapsed() >= REPLY_WAIT) {
                if self.shared.send(&[&req]).is_err() {
                    return None;
                }
                last_send = Some(Instant::now());
            }
            let replies: Vec<Reply> = self.shared.replies.lock().unwrap().drain(..).collect();
            for reply in &replies {
                if reply.slot == slot {
                    if let Some(data) = flash_reply(reply.frame(), session, CALIBRATION_HASH_AT, 16)
                    {
                        use std::fmt::Write;
                        return Some(data.iter().fold(String::with_capacity(32), |mut s, b| {
                            let _ = write!(s, "{b:02x}");
                            s
                        }));
                    }
                }
            }
            if start.elapsed() >= wait {
                return None;
            }
            std::thread::sleep(Duration::from_millis(10));
        }
    }

    /// Gives up the calibration read under way.
    pub fn cancel_read(&self) {
        let mut read = self.shared.read.lock().unwrap();
        *read = None;
        *self.shared.read_slot.lock().unwrap() = [None; 2];
    }

    /// Vibrates the controllers of session `device_type` at `amplitude` (0 stops), 160 Hz when
    /// `low_freq`, else 320 Hz. The dongle sends it three times; it confirms nothing. A command
    /// is a few bytes to the port: the write does not wait on the radio.
    pub fn haptic(&self, device_type: u8, low_freq: bool, amplitude: u8) -> io::Result<()> {
        let hz = if low_freq { 160 } else { 320 };
        self.shared
            .send(&[&cmd::haptic(device_type, amplitude, hz)])
    }

    /// Keeps the controllers from powering off when idle (the dongle's default), or lets them.
    pub fn set_keep_awake(&self, keep_awake: bool) -> io::Result<()> {
        self.shared.send(&[&cmd::keep_awake(keep_awake)])
    }

    /// Asks the controllers on the dongle to power off (`Z`); a button wakes each.
    pub fn sleep_controllers(&self) -> io::Result<()> {
        self.shared.send(&[&cmd::SLEEP])
    }

    /// The dongle's counts of lost records and radio faults.
    pub fn stats(&self) -> DongleStats {
        DongleStats {
            drops: self.shared.drops_session.load(Ordering::Relaxed),
            faults: self.shared.faults.load(Ordering::Relaxed),
        }
    }

    /// Forgets the pairing outcomes not yet waited for.
    pub fn clear_pairing_events(&self) {
        self.shared.pairing.lock().unwrap().clear();
    }

    /// Pairs the next controller put in pairing mode within 60 s, on reply slot `slot` if given;
    /// the outcomes come to `wait_pairing_event`.
    /// Always sends `Q` before `P` because FreeTouch keeps its last `pair_slot` across pairings.
    pub fn start_pairing(&self, slot: Option<u8>) -> io::Result<()> {
        self.shared
            .send(&[&cmd::pair_slot(slot.unwrap_or(0)), &cmd::PAIR])
    }

    /// The next pairing outcome (`freetouch::Status::pairing`: 1 started, 2 paired, 3 failed,
    /// 4 timed out), waiting up to `timeout`: None when none came. An error once the dongle is
    /// gone.
    pub fn wait_pairing_event(&self, timeout: Duration) -> io::Result<Option<u32>> {
        Ok(self.wait_pairing_outcome(timeout)?.map(|(o, _)| o))
    }

    /// Like `wait_pairing_event`, also returning the host time (`platform::now_ns`) when the
    /// outcome arrived.
    pub fn wait_pairing_outcome(&self, timeout: Duration) -> io::Result<Option<(u32, u64)>> {
        let deadline = Instant::now() + timeout;
        let mut events = self.shared.pairing.lock().unwrap();
        loop {
            if self.shared.gone.load(Ordering::Acquire) {
                return Err(io::ErrorKind::BrokenPipe.into());
            }
            if let Some(e) = events.pop_front() {
                return Ok(Some(e));
            }
            let left = deadline.saturating_duration_since(Instant::now());
            if left.is_zero() {
                return Ok(None);
            }
            events = self
                .shared
                .pairing_ready
                .wait_timeout(events, left)
                .unwrap()
                .0;
        }
    }

    /// Each controller heard from, as (session, reply slot), with the host time
    /// (`platform::now_ns`) its newest report arrived: after a pairing, the one that just came.
    pub fn seen(&self) -> Vec<(u8, u8, u64)> {
        let seen = self.shared.seen.lock().unwrap();
        seen.iter()
            .map(|(&(s, slot), r)| (s, slot, r.last_ns))
            .collect()
    }

    /// Each controller heard from, as `(session, reply slot, stream_start_ns, last_ns)`, where
    /// `stream_start_ns` resets after a silence longer than `STREAM_GAP_NS`.
    pub fn seen_streams(&self) -> Vec<(u8, u8, u64, u64)> {
        let seen = self.shared.seen.lock().unwrap();
        seen.iter()
            .map(|(&(s, slot), r)| (s, slot, r.started_ns, r.last_ns))
            .collect()
    }

    /// The reply slot and signal strength (-dBm) of the newest report from the controllers of
    /// `session` (2 left, 3 right), if one arrived within `max_age_ns` of `now_ns`.
    /// Prefers an active (non-empty IMU) slot over a dozing spare when both are heard.
    pub fn newest(&self, session: u8, now_ns: u64, max_age_ns: u64) -> Option<(u8, u8)> {
        let seen = self.shared.seen.lock().unwrap();
        if let Some(active) = seen
            .iter()
            .filter(|((s, _), r)| {
                *s == session
                    && r.last_active_ns != 0
                    && now_ns.saturating_sub(r.last_active_ns) <= max_age_ns
            })
            .max_by_key(|(_, r)| r.last_active_ns)
            .map(|(&(_, slot), r)| (slot, r.rssi))
        {
            return Some(active);
        }
        seen.iter()
            .filter(|((s, _), r)| *s == session && now_ns.saturating_sub(r.last_ns) <= max_age_ns)
            .max_by_key(|(_, r)| r.last_ns)
            .map(|(&(_, slot), r)| (slot, r.rssi))
    }

    /// If two controllers of `session` (2 left, 3 right) were recently heard colliding on the
    /// same reply slot, returns that slot.
    pub fn slot_collision(&self, session: u8, now_ns: u64) -> Option<u8> {
        let seen = self.shared.seen.lock().unwrap();
        seen.iter()
            .filter(|((s, _), r)| *s == session && now_ns <= r.collision_until_ns)
            .max_by_key(|(_, r)| r.collision_until_ns)
            .map(|(&(_, slot), _)| slot)
    }

    /// The radio thread's reader: its own copy of every report.
    pub fn radio_port(&self) -> RadioPort {
        RadioPort(self.shared.clone())
    }
}

impl Drop for Dongle {
    fn drop(&mut self) {
        // Leave no vibration on (firmware 3.1 repeats the last), and let the controllers power
        // off once idle rather than stay awake for a host that is gone.
        if !self.shared.gone.load(Ordering::Acquire) {
            let _ = self.shared.send(&[
                &cmd::haptic(2, 0, 160),
                &cmd::haptic(3, 0, 160),
                &cmd::keep_awake(false),
            ]);
        }
        self.shared.stop.store(true, Ordering::Release);
        if let Some(reader) = self.reader.take() {
            let _ = reader.join();
        }
    }
}

/// The radio thread's copy of the dongle's reports, read as the headset's radio interface is.
pub struct RadioPort(Arc<Shared>);

impl hid::RadioPort for RadioPort {
    fn wait(&mut self, waker: &hid::Waker, timeout: Option<Duration>) -> io::Result<hid::Woke> {
        let q = &self.0.radio;
        {
            let reports = q.reports.lock().unwrap();
            if !reports.is_empty() || self.0.gone.load(Ordering::Acquire) {
                return Ok(hid::Woke {
                    report: true,
                    waker: false,
                });
            }
            // Empty and not gone under `reports`: clear any wakeup left by a report read after a
            // fast-path wait; any later `push` or `gone` wake acquires `reports` first.
            q.waker.clear();
        }
        q.waker.wait_with(waker, timeout)
    }

    fn try_read(&mut self, buf: &mut [u8]) -> io::Result<Option<usize>> {
        match self.0.radio.reports.lock().unwrap().pop_front() {
            Some(r) => {
                let n = r.len().min(buf.len());
                buf[..n].copy_from_slice(&r[..n]);
                Ok(Some(n))
            }
            None if self.0.gone.load(Ordering::Acquire) => Err(io::ErrorKind::BrokenPipe.into()),
            None => Ok(None),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::platform::hid::RadioPort as _;
    use freetouch::RECORD_SIZE;

    const KEY: [u8; 16] = *b"fictional key 02";
    const ADDRESS: [u8; 5] = [0x0a, 0x0b, 0x0c, 0x0d, 0x0e];

    /// A serial link that hands out queued bytes and keeps what is written.
    /// What a fake answers a write with, given what was written.
    type Answer = fn(&[u8]) -> Vec<u8>;
    type Seen<T> = Arc<Mutex<Vec<T>>>;

    #[derive(Default)]
    struct Fake {
        inbox: Mutex<VecDeque<u8>>,
        written: Mutex<Vec<u8>>,
        gone: AtomicBool,
        answer: Option<Answer>,
    }

    impl Fake {
        fn feed(&self, bytes: &[u8]) {
            self.inbox.lock().unwrap().extend(bytes);
        }
    }

    impl Link for Arc<Fake> {
        fn read(&self, buf: &mut [u8], timeout: Duration) -> io::Result<usize> {
            if self.gone.load(Ordering::Acquire) {
                return Err(io::ErrorKind::BrokenPipe.into());
            }
            let mut inbox = self.inbox.lock().unwrap();
            if inbox.is_empty() {
                drop(inbox);
                std::thread::sleep(timeout.min(Duration::from_millis(5)));
                return Ok(0);
            }
            let n = buf.len().min(inbox.len());
            for b in &mut buf[..n] {
                *b = inbox.pop_front().unwrap();
            }
            Ok(n)
        }

        fn write_all(&self, data: &[u8]) -> io::Result<()> {
            self.written.lock().unwrap().extend_from_slice(data);
            if let Some(answer) = self.answer {
                self.feed(&answer(data));
            }
            Ok(())
        }
    }

    fn status(code: u32, a: u32, b: u32, raw: &[u8]) -> [u8; RECORD_SIZE] {
        let mut r = [0u8; RECORD_SIZE];
        r[..4].copy_from_slice(b"CV1S");
        r[4..8].copy_from_slice(&code.to_le_bytes());
        r[8..12].copy_from_slice(&a.to_le_bytes());
        r[12..16].copy_from_slice(&b.to_le_bytes());
        r[20..20 + raw.len()].copy_from_slice(raw);
        r
    }

    fn identity(firmware: u32) -> [u8; RECORD_SIZE] {
        status(9, 21, firmware, &[&ADDRESS[..], &KEY[..]].concat())
    }

    /// Each clock sample the hook was given: the poll stamp and the period with it.
    type Clock = Seen<(u32, Option<u32>)>;

    fn hooks() -> (Hooks, Clock, Seen<String>) {
        let clock = Arc::new(Mutex::new(Vec::new()));
        let logs = Arc::new(Mutex::new(Vec::new()));
        let (c, l) = (clock.clone(), logs.clone());
        let hooks = Hooks {
            clock: Box::new(move |_, us, period| c.lock().unwrap().push((us, period))),
            exposure: Box::new(|| None),
            log: Box::new(move |s| l.lock().unwrap().push(s.to_owned())),
        };
        (hooks, clock, logs)
    }

    /// What a dongle is sent once it has shown itself: both hands' vibration stopped and
    /// keep-alive cleared.
    fn start_commands() -> Vec<u8> {
        [
            &cmd::haptic(2, 0, 160)[..],
            &cmd::haptic(3, 0, 160),
            &cmd::keep_awake(false),
        ]
        .concat()
    }

    /// A started dongle, with what its start wrote forgotten.
    fn started(fake: &Arc<Fake>) -> Dongle {
        fake.feed(&identity(KNOWN_FIRMWARE));
        let dongle = Dongle::start(
            Box::new(fake.clone()),
            hooks().0,
            Duration::from_millis(400),
        )
        .unwrap();
        assert_eq!(*fake.written.lock().unwrap(), start_commands());
        fake.written.lock().unwrap().clear();
        dongle
    }

    fn until(what: impl Fn() -> bool) {
        let start = Instant::now();
        while !what() {
            assert!(start.elapsed() < Duration::from_secs(5), "timed out");
            std::thread::sleep(Duration::from_millis(1));
        }
    }

    /// Another device on TinyUSB's example ID, streaming text or nothing, gets not one byte.
    #[test]
    fn a_foreign_device_on_the_same_id_receives_nothing() {
        for bytes in [
            &b""[..],
            b"hello from another TinyUSB gadget\r\n",
            b"CV1Xjunk",
        ] {
            let fake = Arc::new(Fake::default());
            fake.feed(&bytes.repeat(20));
            // the status magic with a code FreeTouch never sends is not a FreeTouch record
            fake.feed(&status(0x4141_4141, 0, 0, &[]));
            let result = Dongle::start(
                Box::new(fake.clone()),
                hooks().0,
                Duration::from_millis(300),
            );
            assert!(matches!(result, Err(Refusal::Silent)));
            assert!(fake.written.lock().unwrap().is_empty());
        }
        assert!(!named_freetouch("TinyUSB Device") && named_freetouch("FreeTouch dongle"));
    }

    /// The identity sent when the port opens is enough: nothing is written to identify it, and
    /// once identified, the first write stops both hands' vibration.
    #[test]
    fn a_dongle_is_known_by_its_identity_without_a_write() {
        let fake = Arc::new(Fake::default());
        fake.feed(&identity(KNOWN_FIRMWARE));
        let dongle = Dongle::start(
            Box::new(fake.clone()),
            hooks().0,
            Duration::from_millis(400),
        )
        .unwrap();
        assert_eq!(dongle.identity.address, ADDRESS);
        assert_eq!(*fake.written.lock().unwrap(), start_commands());
    }

    /// A dongle whose first write fails is refused as unreadable.
    #[test]
    fn a_failed_first_write_refuses_the_dongle() {
        struct Unwritable(Arc<Fake>);
        impl Link for Unwritable {
            fn read(&self, buf: &mut [u8], timeout: Duration) -> io::Result<usize> {
                self.0.read(buf, timeout)
            }
            fn write_all(&self, _: &[u8]) -> io::Result<()> {
                Err(io::ErrorKind::BrokenPipe.into())
            }
        }
        let fake = Arc::new(Fake::default());
        fake.feed(&identity(KNOWN_FIRMWARE));
        let result = Dongle::start(
            Box::new(Unwritable(fake)),
            hooks().0,
            Duration::from_millis(400),
        );
        assert!(matches!(result, Err(Refusal::Io(_))));
    }

    /// Each refusal reads as a clause of its own, names no port, and says what to do.
    #[test]
    fn refusals_name_no_port_and_say_what_to_do() {
        let texts = [
            Refusal::Silent.to_string(),
            Refusal::NoIdentity.to_string(),
            Refusal::Old(0).to_string(),
            Refusal::Old(0x0300).to_string(),
            Refusal::Io(io::ErrorKind::PermissionDenied.into()).to_string(),
            Refusal::Io(io::ErrorKind::ResourceBusy.into()).to_string(),
            Refusal::Io(io::ErrorKind::NotFound.into()).to_string(),
        ];
        for t in &texts {
            assert!(t.starts_with("it "), "{t}");
            assert!(
                !t.contains("/dev/")
                    && !t.contains("\\\\.\\")
                    && !t
                        .as_bytes()
                        .windows(4)
                        .any(|w| &w[..3] == b"COM" && w[3].is_ascii_digit()),
                "{t}"
            );
            assert!(!t.contains('\u{2014}') && !t.contains('\u{2013}'), "{t}");
        }
        assert!(texts[0].contains("nothing was sent to it"));
        for t in &texts[1..4] {
            assert!(t.contains("FreeTouch 3.1 or later"), "{t}");
        }
        assert!(texts[3].contains("firmware 3.0,"), "{}", texts[3]);
        #[cfg(unix)]
        assert!(texts[4].ends_with("then unplug the dongle and plug it back in"));
        #[cfg(windows)]
        assert!(texts[4].ends_with("another cv1touch): close it"));
        assert!(texts[5].ends_with("holds the port exclusively: close it"));
        assert!(texts[6].starts_with("it could not be opened: ") && !texts[6].contains(';'));
    }

    /// A dongle that has shown a FreeTouch status but no identity is asked for it, once.
    #[test]
    fn the_identity_is_asked_for_only_after_a_status_record() {
        let fake = Arc::new(Fake {
            answer: Some(|w| {
                if w == b"I" {
                    identity(KNOWN_FIRMWARE).to_vec()
                } else {
                    Vec::new()
                }
            }),
            ..Default::default()
        });
        fake.feed(&status(7, 1000, 19200, &[]));
        let dongle = Dongle::start(
            Box::new(fake.clone()),
            hooks().0,
            Duration::from_millis(200),
        );
        assert!(dongle.is_ok());
        assert_eq!(
            *fake.written.lock().unwrap(),
            [&b"I"[..], &start_commands()].concat()
        );
        // without an identity ever: firmware before 3.0
        let fake = Arc::new(Fake::default());
        fake.feed(&status(2, 0, 0, &[]));
        let result = Dongle::start(
            Box::new(fake.clone()),
            hooks().0,
            Duration::from_millis(200),
        );
        assert!(matches!(result, Err(Refusal::NoIdentity)));
    }

    /// Firmware 3.0 reports 0 in its identity and is refused, saying why; newer firmware is used.
    #[test]
    fn the_firmware_is_checked() {
        for (firmware, usable) in [
            (0, false),
            (0x0300, false),
            (0x0301, true),
            (0x0302, true),
            (0x0402, true),
        ] {
            let fake = Arc::new(Fake::default());
            fake.feed(&identity(firmware));
            let result = Dongle::start(
                Box::new(fake.clone()),
                hooks().0,
                Duration::from_millis(200),
            );
            assert_eq!(result.is_ok(), usable, "firmware {firmware:#x}");
            if let Err(e) = result {
                assert!(e.to_string().contains("3.1 or later"), "{e}");
            }
        }
        assert!(Refusal::Old(0).to_string().contains("firmware 3.0"));
        assert_eq!(firmware_text(0x0301), "3.1");
    }

    /// Each report reaches the engine and the radio thread as the headset's report, and the poll
    /// clock reaches its hook.
    #[test]
    fn reports_reach_both_readers_and_the_clock_its_hook() {
        let fake = Arc::new(Fake::default());
        fake.feed(&identity(KNOWN_FIRMWARE));
        let (hooks, clock, _) = hooks();
        let dongle =
            Dongle::start(Box::new(fake.clone()), hooks, Duration::from_millis(400)).unwrap();
        let report: [u8; freetouch::REPORT_SIZE] = std::array::from_fn(|i| i as u8 + 1);
        fake.feed(&freetouch::encode_input(&KEY, 1, 5000, 1, 3, 1, &report));
        fake.feed(&status(7, 7000, 19200, &[]));
        let want = freetouch::radio_report(3, &report).unwrap();
        let mut buf = [0u8; 64];
        assert_eq!(
            dongle
                .read_report(&mut buf, Duration::from_secs(5))
                .unwrap(),
            Some(64)
        );
        assert_eq!(buf, want);
        let mut port = dongle.radio_port();
        let waker = hid::Waker::new().unwrap();
        assert!(
            port.wait(&waker, Some(Duration::from_secs(5)))
                .unwrap()
                .report
        );
        assert_eq!(port.try_read(&mut buf).unwrap(), Some(64));
        assert_eq!(buf, want);
        until(|| clock.lock().unwrap().len() == 2);
        // the controller record's poll, then the status record's with the period
        assert_eq!(*clock.lock().unwrap(), [(5000, None), (7000, Some(19200))]);
        // nothing more: the engine's wait ends empty
        assert_eq!(
            dongle
                .read_report(&mut buf, Duration::from_millis(20))
                .unwrap(),
            None
        );
        // a report consumed after a fast-path wait leaves no stale report wakeup:
        // waiting with no waker times out, and waiting with a waker reports only the waker
        assert_eq!(
            port.wait(&waker, Some(Duration::from_millis(20))).unwrap(),
            hid::Woke::default()
        );
        // the radio thread's wait still ends on its waker
        waker.wake();
        assert_eq!(
            port.wait(&waker, Some(Duration::from_secs(5))).unwrap(),
            hid::Woke {
                report: false,
                waker: true,
            }
        );
    }

    fn reply(session: u8, offset: u16, length: u16, data: &[u8]) -> [u8; RECORD_SIZE] {
        let mut frame = vec![37, 1, session, 0x0a, 0x12];
        frame.extend((u32::from(offset) | (u32::from(length) << 16)).to_le_bytes());
        frame.extend(data);
        let mut r = [0u8; RECORD_SIZE];
        r[..4].copy_from_slice(b"CV1R");
        r[4] = frame.len() as u8;
        r[5..5 + frame.len()].copy_from_slice(&frame);
        r
    }

    /// A calibration read sends the config read, takes the data after its own echoed argument,
    /// ignores another session's and an older request's replies, and is sent again when no reply
    /// comes.
    #[test]
    fn calibration_reads_go_to_the_dongle_and_are_retried() {
        let fake = Arc::new(Fake::default());
        let dongle = started(&fake);
        let mut out = [0u8; 16];
        // a reply left from an earlier request does not answer this one
        fake.feed(&reply(3, 0x1bf0, 16, &[0xee; 16]));
        until(|| !dongle.shared.replies.lock().unwrap().is_empty());
        assert_eq!(dongle.read_flash(3, 0x1bf0, 16, &mut out), Flash::Pending);
        assert_eq!(
            &*fake.written.lock().unwrap(),
            &cmd::config_read(3, 0x1bf0, 16)
        );
        assert_eq!(dongle.read_flash(3, 0x1bf0, 16, &mut out), Flash::Pending);
        // no reply within REPLY_WAIT: the read goes out again
        std::thread::sleep(REPLY_WAIT + Duration::from_millis(10));
        assert_eq!(dongle.read_flash(3, 0x1bf0, 16, &mut out), Flash::Pending);
        assert_eq!(
            fake.written.lock().unwrap().len(),
            2 * cmd::config_read(3, 0, 0).len()
        );
        fake.feed(&reply(2, 0x1bf0, 16, &[0x11; 16]));
        fake.feed(&reply(3, 0x1bf0, 16, &[0x5a; 16]));
        until(|| dongle.shared.replies.lock().unwrap().len() == 2);
        assert_eq!(dongle.read_flash(3, 0x1bf0, 16, &mut out), Flash::Done);
        assert_eq!(out, [0x5a; 16]);
        assert_eq!(
            flash_reply(&reply(3, 20, 20, &[1; 20])[5..54], 3, 20, 20),
            Some(&[1u8; 20][..])
        );
        assert_eq!(
            flash_reply(&reply(3, 20, 20, &[1; 10])[5..33], 3, 20, 20),
            None
        );
    }

    /// A read nobody answers ends as failed after its tries.
    #[test]
    fn an_unanswered_read_fails() {
        let fake = Arc::new(Fake::default());
        let dongle = started(&fake);
        let mut out = [0u8; 20];
        let start = Instant::now();
        while dongle.read_flash(2, 0, 20, &mut out) == Flash::Pending {
            assert!(start.elapsed() < Duration::from_secs(5));
            std::thread::sleep(Duration::from_millis(5));
        }
        let sent = fake.written.lock().unwrap().len() / cmd::config_read(2, 0, 0).len();
        assert_eq!(sent, READ_TRIES as usize);
    }

    #[test]
    fn haptics_go_to_the_dongle() {
        let fake = Arc::new(Fake::default());
        let dongle = started(&fake);
        dongle.haptic(2, true, 200).unwrap();
        dongle.haptic(3, false, 0).unwrap();
        let want = [cmd::haptic(2, 200, 160), cmd::haptic(3, 0, 320)].concat();
        assert_eq!(&*fake.written.lock().unwrap(), &want);
    }

    /// Commands go out whole, the pair's slot before the pair; dropped, the dongle is left with
    /// no vibration and the controllers free to power off.
    #[test]
    fn commands_and_what_a_drop_leaves() {
        let fake = Arc::new(Fake::default());
        let dongle = started(&fake);
        dongle.set_keep_awake(true).unwrap();
        dongle.start_pairing(Some(3)).unwrap();
        dongle.start_pairing(None).unwrap();
        let want = [
            &cmd::keep_awake(true)[..],
            &cmd::pair_slot(3),
            &cmd::PAIR,
            &cmd::pair_slot(0),
            &cmd::PAIR,
        ]
        .concat();
        assert_eq!(&*fake.written.lock().unwrap(), &want);
        fake.written.lock().unwrap().clear();
        drop(dongle);
        let want = [cmd::haptic(2, 0, 160), cmd::haptic(3, 0, 160)].concat();
        assert_eq!(
            &*fake.written.lock().unwrap(),
            &[&want[..], &cmd::keep_awake(false)].concat()
        );
        // a dongle already gone is not written to
        let fake = Arc::new(Fake::default());
        let dongle = started(&fake);
        fake.gone.store(true, Ordering::Release);
        until(|| dongle.shared.gone.load(Ordering::Acquire));
        drop(dongle);
        assert!(fake.written.lock().unwrap().is_empty());
    }

    /// Pairing outcomes wait for the pairing, in order; an unplug ends a wait at once.
    #[test]
    fn pairing_outcomes_are_waited_for_and_an_unplug_ends_the_wait() {
        let fake = Arc::new(Fake::default());
        let dongle = Arc::new(started(&fake));
        fake.feed(&status(6, 1, 0, &[]));
        until(|| dongle.shared.pairing.lock().unwrap().len() == 1);
        dongle.clear_pairing_events();
        assert_eq!(
            dongle
                .wait_pairing_event(Duration::from_millis(10))
                .unwrap(),
            None
        );
        let waiter = {
            let dongle = dongle.clone();
            std::thread::spawn(move || dongle.wait_pairing_event(Duration::from_secs(5)))
        };
        std::thread::sleep(Duration::from_millis(20));
        fake.feed(&freetouch::encode_input(&KEY, 1, 5000, 0, 3, 2, &[0; 25]));
        fake.feed(&status(6, 2, 0, &[]));
        assert_eq!(waiter.join().unwrap().unwrap(), Some(2));
        let seen = dongle.seen();
        assert_eq!(
            seen.iter().map(|s| (s.0, s.1)).collect::<Vec<_>>(),
            [(3, 2)]
        );
        let waiter = {
            let dongle = dongle.clone();
            std::thread::spawn(move || {
                let start = Instant::now();
                (
                    dongle.wait_pairing_event(Duration::from_secs(5)),
                    start.elapsed(),
                )
            })
        };
        std::thread::sleep(Duration::from_millis(20));
        fake.gone.store(true, Ordering::Release);
        let (result, waited) = waiter.join().unwrap();
        assert!(result.is_err());
        assert!(waited < Duration::from_secs(2), "{waited:?}");
    }

    /// `seen_streams` keeps the stream start across steady reports and resets it after a gap.
    #[test]
    fn seen_streams_resets_start_after_a_silence() {
        let fake = Arc::new(Fake::default());
        let dongle = started(&fake);
        let report = |seq: u32| freetouch::encode_input(&KEY, seq, 5000, 0, 3, 2, &[0; 25]);
        let s = 1_000_000_000;
        // drive dispatch directly for deterministic timestamps
        let mut p = Parser::new();
        p.push(&identity(KNOWN_FIRMWARE));
        assert!(p.next_event().is_some());
        p.push(&report(1));
        dongle.shared.dispatch(p.next_event().unwrap(), 10 * s);
        p.push(&report(2));
        dongle
            .shared
            .dispatch(p.next_event().unwrap(), 10 * s + 100_000_000);
        assert_eq!(
            dongle.seen_streams(),
            [(3, 2, 10 * s, 10 * s + 100_000_000)]
        );
        // silence > STREAM_GAP_NS starts a fresh stream on the same slot
        p.push(&report(3));
        dongle.shared.dispatch(p.next_event().unwrap(), 12 * s);
        assert_eq!(dongle.seen_streams(), [(3, 2, 12 * s, 12 * s)]);
    }

    /// A status record carrying the dongle's drop count `drops`.
    fn with_drops(mut record: [u8; RECORD_SIZE], drops: u32) -> [u8; RECORD_SIZE] {
        record[16..20].copy_from_slice(&drops.to_le_bytes());
        record
    }

    /// Faults the radio recovered from are counted and logged; drops count from the first status
    /// record, not from the dongle's power-up.
    #[test]
    fn faults_and_drops_are_counted() {
        let fake = Arc::new(Fake::default());
        fake.feed(&identity(KNOWN_FIRMWARE));
        let (hooks, _, logs) = hooks();
        let dongle =
            Dongle::start(Box::new(fake.clone()), hooks, Duration::from_millis(400)).unwrap();
        // the first status record's count is the baseline
        fake.feed(&with_drops(status(1, 0, 3, &[]), 5));
        fake.feed(&with_drops(status(1, 1, 0, &[]), 7)); // not a fault
        fake.feed(&with_drops(status(1, 0, 4, &[]), 7));
        until(|| dongle.stats().faults == 2);
        assert_eq!(
            dongle.stats(),
            DongleStats {
                drops: 2,
                faults: 2
            }
        );
        fake.feed(&with_drops(status(7, 1000, 19200, &[]), 9));
        until(|| dongle.stats().drops == 4);
        let logs = logs.lock().unwrap();
        assert_eq!(
            logs.iter().filter(|l| l.contains("faulted")).count(),
            2,
            "{logs:?}"
        );
    }

    /// Drops the dongle counted before this host opened it are not this session's, and a count
    /// that falls (the dongle restarted counting) adds what it has counted since.
    #[test]
    fn drops_are_this_sessions_across_a_counter_reset() {
        let fake = Arc::new(Fake::default());
        let dongle = started(&fake);
        for (i, drops) in [100, 103, 2, 6, 6].into_iter().enumerate() {
            fake.feed(&with_drops(status(7, 1000 + i as u32, 19200, &[]), drops));
        }
        until(|| dongle.shared.drops_last.load(Ordering::Relaxed) == 6);
        until(|| dongle.stats().drops == 3 + 2 + 4);
        assert!(dongle.shared.drops_seen.load(Ordering::Relaxed));
    }

    /// The freshest report of a hand gives its slot and signal strength; older reports than the
    /// age asked for, and the other hand's, do not.
    #[test]
    fn the_newest_report_of_a_hand_is_found() {
        let fake = Arc::new(Fake::default());
        let dongle = started(&fake);
        let input = |slot: u8, rssi: u8| {
            let mut r = freetouch::encode_input(&KEY, 1, 5000, 0, 3, slot, &[0; 25]);
            r[15] = rssi;
            fake.feed(&r);
            until(|| dongle.seen().iter().any(|s| s.1 == slot));
            let ns = dongle.seen().iter().find(|s| s.1 == slot).unwrap().2;
            std::thread::sleep(Duration::from_millis(2));
            ns
        };
        let first = input(1, 60);
        let second = input(2, 45);
        assert!(second > first);
        let now = second + 1_000;
        assert_eq!(dongle.newest(3, now, 1_000_000_000), Some((2, 45)));
        assert_eq!(dongle.newest(2, now, 1_000_000_000), None);
        assert_eq!(
            dongle.newest(3, second + 2_000_000_000, 1_000_000_000),
            None
        );
        assert_eq!(dongle.newest(3, now, now - first - 1), Some((2, 45)));
        assert_eq!(dongle.seen().len(), 2);
    }

    /// With two controllers of one hand, a calibration's reads keep to the one that answered its
    /// first; a failed read lets the other answer.
    #[test]
    fn a_calibration_keeps_to_one_controller_of_a_hand() {
        let fake = Arc::new(Fake::default());
        let dongle = started(&fake);
        let on_slot = |slot: u8, offset: u16, data: &[u8]| {
            let mut r = reply(2, offset, data.len() as u16, data);
            r[53] = slot;
            r
        };
        let mut out = [0u8; 16];
        let read = |out: &mut [u8], offset: u16| {
            let start = Instant::now();
            loop {
                match dongle.read_flash(2, offset, out.len() as u16, out) {
                    Flash::Pending => {
                        assert!(start.elapsed() < Duration::from_secs(5));
                        std::thread::sleep(Duration::from_millis(1));
                    }
                    done => return done,
                }
            }
        };
        assert_eq!(dongle.read_flash(2, 0x1bf0, 16, &mut out), Flash::Pending);
        fake.feed(&on_slot(1, 0x1bf0, &[0x11; 16]));
        fake.feed(&on_slot(2, 0x1bf0, &[0x22; 16]));
        assert_eq!(read(&mut out, 0x1bf0), Flash::Done);
        assert_eq!(out, [0x11; 16]);
        // the next read: the other controller answers first, and is passed over
        assert_eq!(dongle.read_flash(2, 0, 16, &mut out), Flash::Pending);
        fake.feed(&on_slot(2, 0, &[0x22; 16]));
        fake.feed(&on_slot(1, 0, &[0x11; 16]));
        assert_eq!(read(&mut out, 0), Flash::Done);
        assert_eq!(out, [0x11; 16]);
        // the first goes quiet: the read fails, and the next calibration may take the other
        assert_eq!(read(&mut out, 20), Flash::Failed);
        assert_eq!(dongle.read_flash(2, 20, 16, &mut out), Flash::Pending);
        fake.feed(&on_slot(2, 20, &[0x22; 16]));
        assert_eq!(read(&mut out, 20), Flash::Done);
        assert_eq!(out, [0x22; 16]);
    }

    /// `read_controller_identity` reads the calibration hash of the requested slot only.
    #[test]
    fn controller_identity_reads_the_requested_slot_only() {
        let fake = Arc::new(Fake::default());
        let dongle = started(&fake);
        let on_slot = |slot: u8, hash: &[u8; 16]| {
            let mut r = reply(2, 0x1bf0, 16, hash);
            r[53] = slot;
            r
        };
        // a reply on another slot arrives first and is ignored; the requested slot answers
        let reader = Arc::clone(&fake);
        let t = std::thread::spawn(move || {
            std::thread::sleep(Duration::from_millis(20));
            reader.feed(&on_slot(1, &[0x11; 16]));
            reader.feed(&on_slot(2, &[0xab; 16]));
        });
        let id = dongle.read_controller_identity(2, 2, Duration::from_secs(1));
        t.join().unwrap();
        assert_eq!(id.as_deref(), Some("abababababababababababababababab"));
        // no answer within the timeout returns None
        assert_eq!(
            dongle.read_controller_identity(2, 3, Duration::from_millis(25)),
            None
        );
    }

    /// The read's argument is where the header ends: data that happens to hold it is no reply.
    #[test]
    fn a_reply_is_read_at_its_header_only() {
        let mut data = [0u8; 30];
        data[4..8].copy_from_slice(&(20u32 | (16 << 16)).to_le_bytes());
        let r = reply(3, 0x40, 30, &data);
        assert_eq!(flash_reply(&r[5..5 + usize::from(r[4])], 3, 20, 16), None);
        assert_eq!(
            flash_reply(&r[5..5 + usize::from(r[4])], 3, 0x40, 30),
            Some(&data[..])
        );
    }

    /// On a real dongle: it is found and identified, and reports come.
    ///
    /// Needs a FreeTouch dongle (firmware 3.1 or later) with a paired controller, and no Rift
    /// headset or running cv1touchd. Install `udev/70-cv1touch.rules` (or run as a user with
    /// access to the ttyACM node), plug the dongle in, wake the controller, then run
    /// `cargo test --lib dongle::tests::a_real_dongle -- --ignored --nocapture`. It prints the
    /// port, the firmware and the number of reports in 5 s: about 1000 to 2500 per controller.
    #[test]
    #[ignore = "needs a FreeTouch dongle"]
    fn a_real_dongle() {
        let ports = serial::ports(VENDOR, PRODUCT).unwrap();
        let port = ports
            .iter()
            .find(|p| named_freetouch(&p.name))
            .expect("no FreeTouch dongle");
        let dongle = Dongle::open(&port.path, hooks().0).unwrap();
        let mut reports = 0;
        let start = Instant::now();
        while start.elapsed() < Duration::from_secs(5) {
            if dongle
                .read_report(&mut [0; 64], Duration::from_millis(100))
                .unwrap()
                .is_some()
            {
                reports += 1;
            }
        }
        println!(
            "{} firmware {} reports {reports}",
            port.path.display(),
            firmware_text(dongle.identity.firmware)
        );
        assert!(reports > 0);
    }

    /// Unplugged, both readers see it, the engine's after what was left.
    #[test]
    fn an_unplugged_dongle_ends_both_readers() {
        let fake = Arc::new(Fake::default());
        let dongle = started(&fake);
        let mut port = dongle.radio_port();
        fake.gone.store(true, Ordering::Release);
        let mut buf = [0u8; 64];
        until(|| {
            dongle
                .read_report(&mut [0; 64], Duration::from_millis(1))
                .is_err()
        });
        assert!(port.try_read(&mut buf).is_err());
        let waker = hid::Waker::new().unwrap();
        assert!(port.wait(&waker, None).unwrap().report);
    }

    /// Build a non-empty Touch report (`dev_ts != 0`) with optional gyro motion.
    fn active_report(dev_ts: u32, gyro_x: i16) -> [u8; freetouch::REPORT_SIZE] {
        let mut r = [0u8; freetouch::REPORT_SIZE];
        r[..4].copy_from_slice(&dev_ts.to_le_bytes());
        r[10..12].copy_from_slice(&gyro_x.to_le_bytes());
        r
    }

    /// Build a raw `CV1R` flash reply from `slot`.
    fn reply_on_slot(
        session: u8,
        slot: u8,
        offset: u16,
        length: u16,
        data: &[u8],
    ) -> [u8; RECORD_SIZE] {
        let mut r = reply(session, offset, length, data);
        r[53] = slot;
        r
    }

    /// A dozing spare on another reply slot is dropped while the active controller streams,
    /// never overrides `newest()`, and cannot hijack calibration flash reads even if its slot
    /// replies earlier.
    #[test]
    fn dozing_spare_on_another_slot_is_suppressed_and_does_not_hijack_flash_reads() {
        let fake = Arc::new(Fake::default());
        let dongle = started(&fake);
        let active = active_report(100_000, 0);
        let empty = [0u8; freetouch::REPORT_SIZE];
        // Slot 2 is active right controller; slot 4 is a dozing spare on the same hand.
        fake.feed(&freetouch::encode_input(&KEY, 1, 5000, 0, 3, 2, &active));
        let mut buf = [0u8; 64];
        assert!(dongle
            .read_report(&mut buf, Duration::from_secs(1))
            .unwrap()
            .is_some());
        // Dozing spare on slot 4 should be recorded in seen_streams but suppressed from engine/radio.
        fake.feed(&freetouch::encode_input(&KEY, 2, 7000, 0, 3, 4, &empty));
        until(|| {
            dongle
                .seen_streams()
                .iter()
                .any(|&(s, slot, _, _)| s == 3 && slot == 4)
        });
        assert_eq!(
            dongle
                .read_report(&mut buf, Duration::from_millis(40))
                .unwrap(),
            None
        );
        let now = crate::platform::now_ns();
        assert_eq!(
            dongle.newest(3, now, 1_000_000_000).map(|(s, _)| s),
            Some(2)
        );
        assert_eq!(dongle.slot_collision(3, now), None);
        // Start a calibration hash read: spare on slot 4 replies first (750 us), active on slot 2
        // replies second (1250 us); slot 2 must win.
        let mut out = [0u8; 16];
        assert_eq!(
            dongle.read_flash(3, CALIBRATION_HASH_AT, 16, &mut out),
            Flash::Pending
        );
        fake.feed(&reply_on_slot(3, 4, CALIBRATION_HASH_AT, 16, &[0xaa; 16]));
        fake.feed(&reply_on_slot(3, 2, CALIBRATION_HASH_AT, 16, &[0xbb; 16]));
        until(|| dongle.shared.replies.lock().unwrap().len() == 2);
        assert_eq!(
            dongle.read_flash(3, CALIBRATION_HASH_AT, 16, &mut out),
            Flash::Done
        );
        assert_eq!(out, [0xbb; 16]);
    }

    /// When two controllers of one hand are both awake on different slots during a hot-swap,
    /// the moving one wins calibration flash reads.
    #[test]
    fn moving_slot_wins_calibration_read_when_two_slots_are_active() {
        let fake = Arc::new(Fake::default());
        let dongle = started(&fake);
        let still = active_report(100_000, 0);
        let moving = active_report(200_000, 500);
        fake.feed(&freetouch::encode_input(&KEY, 1, 5000, 0, 2, 1, &still));
        fake.feed(&freetouch::encode_input(&KEY, 2, 7000, 0, 2, 3, &moving));
        until(|| dongle.seen_streams().len() == 2);
        let mut out = [0u8; 16];
        assert_eq!(
            dongle.read_flash(2, CALIBRATION_HASH_AT, 16, &mut out),
            Flash::Pending
        );
        fake.feed(&reply_on_slot(2, 1, CALIBRATION_HASH_AT, 16, &[0x11; 16]));
        fake.feed(&reply_on_slot(2, 3, CALIBRATION_HASH_AT, 16, &[0x33; 16]));
        until(|| dongle.shared.replies.lock().unwrap().len() == 2);
        assert_eq!(
            dongle.read_flash(2, CALIBRATION_HASH_AT, 16, &mut out),
            Flash::Done
        );
        assert_eq!(out, [0x33; 16]);
    }

    /// Rapid active/empty interleaving on one `(session, slot)` detects a same-slot collision and
    /// suppresses the spare's empty doze packets; a single controller going to sleep does not.
    #[test]
    fn same_slot_collision_is_detected_and_suppresses_interleaved_doze_packets() {
        let fake = Arc::new(Fake::default());
        let dongle = started(&fake);
        let active = active_report(100_000, 400);
        let empty = [0u8; freetouch::REPORT_SIZE];
        let t0 = 1_000_000_000_000u64;
        // Single controller transitioning active -> empty once: no collision.
        let input = |seq, poll_us| freetouch::Input {
            sequence: seq,
            poll_us,
            rssi: 50,
            slot: 1,
            session: 2,
            uplink: [0; 34],
        };
        dongle.shared.dispatch(
            Event::Report {
                input: input(1, 1000),
                report: active,
            },
            t0,
        );
        dongle.shared.dispatch(
            Event::Report {
                input: input(2, 3000),
                report: empty,
            },
            t0 + 2_000_000,
        );
        assert_eq!(dongle.slot_collision(2, t0 + 2_000_000), None);
        // Interleave active and empty on the same slot 4 more times (two controllers colliding).
        let mut t = t0 + 4_000_000;
        for i in 0..6u32 {
            let rep = if i % 2 == 0 { active } else { empty };
            dongle.shared.dispatch(
                Event::Report {
                    input: input(3 + i, 5000 + i * 2000),
                    report: rep,
                },
                t,
            );
            t += 2_000_000;
        }
        assert_eq!(dongle.slot_collision(2, t), Some(1));
        // Drain queued reports, then verify another empty packet while active is fresh is dropped.
        while dongle
            .read_report(&mut [0; 64], Duration::ZERO)
            .unwrap()
            .is_some()
        {}
        dongle.shared.dispatch(
            Event::Report {
                input: input(20, 40_000),
                report: empty,
            },
            t + 2_000_000,
        );
        assert_eq!(
            dongle.read_report(&mut [0; 64], Duration::ZERO).unwrap(),
            None
        );
        // Once the active controller stops for > ACTIVE_SLOT_HOLD_NS, empty packets pass again so
        // standby/sleep still works, and collision clears after COLLISION_HOLD_NS.
        dongle.shared.dispatch(
            Event::Report {
                input: input(21, 50_000),
                report: empty,
            },
            t + ACTIVE_SLOT_HOLD_NS + 10_000_000,
        );
        assert!(dongle
            .read_report(&mut [0; 64], Duration::ZERO)
            .unwrap()
            .is_some());
        assert_eq!(dongle.slot_collision(2, t + COLLISION_HOLD_NS + 1), None);
    }
}
