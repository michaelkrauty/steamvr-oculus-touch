// SPDX-License-Identifier: Apache-2.0

use crate::{actions, client};
use actions::ServiceAction;
use eframe::egui;
use serde_json::Value;
use std::{
    io::{self, BufRead, BufReader, Read, Write},
    process::{Command, Stdio},
    sync::mpsc::{self, Receiver, Sender, TryRecvError},
    thread::{self, JoinHandle},
    time::{Duration, Instant},
};

#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct Controller {
    pub hand: &'static str,
    pub address: String,
}

fn hand(v: &Value) -> Option<&'static str> {
    match v.as_str()? {
        "left" => Some("left"),
        "right" => Some("right"),
        _ => None,
    }
}

impl Controller {
    fn parse(v: &Value) -> Option<Self> {
        let hand = hand(&v["device"])?;
        let address = v["address"].as_str()?;
        (address.len() == 8 && address.bytes().all(|b| b.is_ascii_hexdigit())).then(|| Self {
            hand,
            address: address.to_ascii_lowercase(),
        })
    }
}

/// The radio a pairing session pairs the controllers to.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Radio {
    /// The Rift CV1 headset, with its radio address when known.
    Headset(Option<String>),
    /// A FreeTouch USB dongle, with its firmware version when known.
    Dongle(Option<String>),
}

impl Radio {
    /// From a snapshot: `radio.kind`, or the headset of a CLI that predates `radio`.
    fn parse(v: &Value) -> Self {
        let text = |v: &Value| v.as_str().map(str::to_owned);
        if v["radio"]["kind"] == "freetouch" {
            Self::Dongle(text(&v["radio"]["firmware"]))
        } else {
            Self::Headset(text(&v["headset"]))
        }
    }

    pub fn label(&self) -> String {
        match self {
            Self::Headset(Some(address)) => format!("Rift CV1 headset ({address})"),
            Self::Headset(None) => "Rift CV1 headset".into(),
            Self::Dongle(Some(firmware)) => format!("FreeTouch dongle (firmware {firmware})"),
            Self::Dongle(None) => "FreeTouch dongle".into(),
        }
    }
}

/// A radio a pairing session can be asked to use.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RadioChoice {
    Headset,
    Dongle,
}

impl RadioChoice {
    /// The CLI's name for it, in `--radio` and `detected`.
    fn arg(self) -> &'static str {
        match self {
            Self::Headset => "headset",
            Self::Dongle => "dongle",
        }
    }

    fn parse(v: &Value) -> Option<Self> {
        [Self::Headset, Self::Dongle]
            .into_iter()
            .find(|c| v.as_str() == Some(c.arg()))
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::Headset => "Rift CV1 headset",
            Self::Dongle => "FreeTouch dongle",
        }
    }
}

/// Which snapshot of the radio's pairings an event carries.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stage {
    /// The session is ready; the radio only.
    Ready,
    Before,
    After,
}

/// A pairing's result. A dongle may name the hand and slot rather than the controller.
#[derive(Debug, PartialEq)]
pub struct Paired {
    pub controller: Option<Controller>,
    pub hand: Option<&'static str>,
    pub slot: Option<u64>,
    pub connecting: bool,
    pub result: Result<(), String>,
}

#[derive(Debug, PartialEq)]
pub enum Event {
    Status(String),
    Snapshot {
        stage: Stage,
        radio: Radio,
        controllers: Vec<Controller>,
        /// The radios plugged in, from `ready`; None from an older CLI.
        detected: Option<Vec<RadioChoice>>,
    },
    /// Listening for controllers in pairing mode, with what to do when the CLI says.
    Listening(Option<String>),
    Broadcast(Controller, String, bool, bool),
    Paired(Paired),
    /// The controller a dongle paired on this slot connected and showed its hand.
    Named(&'static str, u64),
    Error(String, bool),
    Done,
    Finished,
}

fn parse_event(line: &str) -> Option<Event> {
    let v: Value = serde_json::from_str(line).ok()?;
    let text = |key: &str| v[key].as_str().map(str::to_owned);
    Some(match v["event"].as_str()? {
        "status" => Event::Status(text("message")?),
        name @ ("ready" | "before" | "after") => Event::Snapshot {
            stage: match name {
                "ready" => Stage::Ready,
                "before" => Stage::Before,
                _ => Stage::After,
            },
            radio: Radio::parse(&v),
            controllers: match v["devices"].as_array() {
                Some(devices) => devices.iter().filter_map(Controller::parse).collect(),
                None if name == "ready" => Vec::new(),
                None => return None,
            },
            detected: v["detected"]
                .as_array()
                .map(|d| d.iter().filter_map(RadioChoice::parse).collect()),
        },
        "listening" => Event::Listening(text("message")),
        "broadcast" => Event::Broadcast(
            Controller::parse(&v)?,
            text("firmware")?,
            v["already_paired"].as_bool()?,
            v["also_paired"].as_bool()?,
        ),
        "paired" => {
            let controller = Controller::parse(&v);
            Event::Paired(Paired {
                hand: controller.as_ref().map(|c| c.hand).or(hand(&v["hand"])),
                controller,
                slot: v["slot"].as_u64(),
                connecting: v["connecting"].as_bool().unwrap_or(true),
                result: if v["ok"].as_bool()? {
                    Ok(())
                } else {
                    Err(text("error")
                        .or(text("reason"))
                        .unwrap_or_else(|| "Pairing failed.".into()))
                },
            })
        }
        "error" => Event::Error(text("message")?, v["recovery"].as_bool().unwrap_or(false)),
        "named" => Event::Named(hand(&v["hand"])?, v["slot"].as_u64()?),
        "done" => Event::Done,
        _ => return None,
    })
}

#[derive(Debug, PartialEq)]
pub enum Request {
    Pair(Controller),
    /// A dongle: pair the next controller put in pairing mode.
    PairNext,
    /// Switch the session to another radio, when `ready` detected both: this radio's CLI ends
    /// as with `Done`, and one for the other starts while the daemon stays stopped.
    Radio(RadioChoice),
    Done,
    Cancel,
}

impl Request {
    fn command(&self) -> String {
        match self {
            Self::Pair(c) => format!("pair {} {}", c.hand, c.address),
            Self::PairNext => "pair".into(),
            Self::Radio(_) | Self::Done => "done".into(),
            Self::Cancel => "cancel".into(),
        }
    }
}

pub struct Client {
    send: Sender<Request>,
    pub events: Receiver<Event>,
    worker: Option<JoinHandle<()>>,
}

impl Client {
    /// Starts a session, on `radio` when given, else on the one the CLI picks.
    pub fn start(recovery: bool, radio: Option<RadioChoice>, ctx: egui::Context) -> Self {
        let (send, commands) = mpsc::channel();
        let (events, receive) = mpsc::channel();
        let worker = thread::spawn(move || {
            let emit = |event| {
                let _ = events.send(event);
                ctx.request_repaint();
            };
            let result = with_daemon_stopped(
                &emit,
                || running(client::status()),
                actions::service,
                || {
                    let mut radio = radio;
                    while let Some(next) = run(recovery, radio, &commands, &emit)? {
                        radio = Some(next);
                    }
                    Ok(())
                },
            );
            if let Err(error) = result {
                emit(Event::Error(error, false));
            }
            emit(Event::Finished);
        });
        Self {
            send,
            events: receive,
            worker: Some(worker),
        }
    }

    pub fn request(&self, request: Request) {
        let _ = self.send.send(request);
    }
}

impl Drop for Client {
    fn drop(&mut self) {
        self.request(Request::Cancel);
        if let Some(worker) = self.worker.take() {
            let _ = worker.join();
        }
    }
}

/// Whether pairing must stop the daemon first. A supervisor waiting to restart it counts as
/// running: Stop reaches the supervisor, and Start brings the daemon back afterwards.
fn running(status: client::StatusResult) -> Result<bool, String> {
    match status {
        Ok(_) => Ok(true),
        Err(error) if error.down => Ok(false),
        Err(error) if error.message == client::SUPERVISOR_WAITING => Ok(true),
        Err(error) => Err(error.message),
    }
}

fn with_daemon_stopped(
    emit: &impl Fn(Event),
    probe: impl Fn() -> Result<bool, String>,
    service: impl Fn(ServiceAction) -> std::io::Result<()>,
    work: impl FnOnce() -> Result<(), String>,
) -> Result<(), String> {
    emit(Event::Status(
        "Checking whether the daemon is running…".into(),
    ));
    let was_running = probe()?;
    let result = (|| {
        if was_running {
            emit(Event::Status("Stopping the daemon for pairing…".into()));
            service(ServiceAction::Stop).map_err(|e| format!("Could not stop the daemon: {e}"))?;
            let deadline = Instant::now() + Duration::from_secs(5);
            loop {
                if probe() == Ok(false) {
                    break;
                }
                if Instant::now() >= deadline {
                    return Err("The daemon did not stop. Pairing did not start.".into());
                }
                thread::sleep(Duration::from_millis(100));
            }
        }
        work()
    })();
    if was_running {
        emit(Event::Status("Starting the daemon again…".into()));
        if let Err(error) = service(ServiceAction::Start) {
            emit(Event::Error(
                format!("Could not start the daemon again: {error}"),
                false,
            ));
        }
    }
    result
}

/// The CLI's arguments. `--radio` is passed only when chosen, so older CLIs keep working.
fn args(recovery: bool, radio: Option<RadioChoice>) -> Vec<&'static str> {
    if recovery {
        return vec!["pair", "--radio", "headset", "--normal"];
    }
    let mut args = vec!["pair"];
    if let Some(radio) = radio {
        args.extend(["--radio", radio.arg()]);
    }
    args.push("--events");
    args
}

/// One CLI session, and the radio to switch to when it ended for that.
fn run(
    recovery: bool,
    radio: Option<RadioChoice>,
    commands: &Receiver<Request>,
    emit: &impl Fn(Event),
) -> Result<Option<RadioChoice>, String> {
    if matches!(
        commands.try_recv(),
        Ok(Request::Cancel | Request::Done) | Err(TryRecvError::Disconnected)
    ) {
        return Ok(None);
    }
    emit(Event::Status(
        if recovery {
            "Returning the headset to normal mode…"
        } else {
            "Reading the Touch controllers…"
        }
        .into(),
    ));
    let mut command = Command::new(client::executable());
    command
        .args(args(recovery, radio))
        .stdin(if recovery {
            Stdio::null()
        } else {
            Stdio::piped()
        })
        .stdout(if recovery {
            Stdio::null()
        } else {
            Stdio::piped()
        })
        .stderr(Stdio::piped());
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        command.creation_flags(0x0800_0000); // CREATE_NO_WINDOW
    }
    let mut child = command
        .spawn()
        .map_err(|e| format!("Could not run cv1touch pair: {e}"))?;
    let stderr = child.stderr.take().expect("piped stderr");
    let stderr = thread::spawn(move || read_stderr(stderr));
    let mut stdin = child.stdin.take();
    let (send, output) = mpsc::channel();
    if let Some(stdout) = child.stdout.take() {
        thread::spawn(move || {
            for line in BufReader::new(stdout).lines().map_while(Result::ok) {
                if let Some(event) = parse_event(&line) {
                    if send.send(event).is_err() {
                        break;
                    }
                }
            }
        });
    } else {
        drop(send);
    }
    let mut reported = false;
    let mut done = false;
    let dongle = std::cell::Cell::new(false);
    let switch = std::cell::Cell::new(None);
    let mut forward = |event| {
        reported |= matches!(event, Event::Error(..));
        done |= matches!(event, Event::Done);
        // The session goes on with the other radio.
        if switch.get().is_some() && event == Event::Done {
            return;
        }
        if let Event::Snapshot { radio, .. } = &event {
            dongle.set(matches!(radio, Radio::Dongle(_)));
        }
        emit(event);
    };
    // Allow for headset reboots, radio timeouts, and restoration after a failed reboot.
    let cleanup = Duration::from_secs(120);
    let mut deadline = Instant::now()
        + if recovery {
            cleanup
        } else {
            Duration::from_secs(180) + cleanup
        };
    let mut stopping = recovery;
    let mut warned_slow_cleanup = false;
    loop {
        match output.recv_timeout(Duration::from_millis(50)) {
            Ok(event) => forward(event),
            Err(mpsc::RecvTimeoutError::Disconnected) => thread::sleep(Duration::from_millis(50)),
            Err(mpsc::RecvTimeoutError::Timeout) => {}
        }
        if let Some(status) = child.try_wait().map_err(|e| e.to_string())? {
            output.into_iter().for_each(forward);
            if status.success() {
                if recovery {
                    emit(Event::Done);
                } else if !done {
                    return Err("cv1touch did not confirm that pairing ended. Check that the command-line tool is up to date.".into());
                }
                return Ok(switch.get());
            }
            if !reported {
                let message = stderr.join().unwrap_or_default();
                let message = if message.is_empty() {
                    "cv1touch could not complete pairing or restore normal mode.".into()
                } else {
                    message
                };
                emit(Event::Error(message, true));
            }
            return Ok(None);
        }
        if !stopping {
            let request = match commands.try_recv() {
                Ok(request) => Some(request),
                Err(TryRecvError::Disconnected) => Some(Request::Cancel),
                Err(TryRecvError::Empty) if Instant::now() >= deadline => Some(Request::Cancel),
                Err(TryRecvError::Empty) => None,
            };
            if let Some(request) = request {
                let sent = stdin.as_mut().is_some_and(|input| {
                    writeln!(input, "{}", request.command())
                        .and_then(|()| input.flush())
                        .is_ok()
                });
                if let Request::Radio(radio) = request {
                    switch.set(sent.then_some(radio));
                }
                if !sent || matches!(request, Request::Done | Request::Cancel | Request::Radio(_)) {
                    stopping = true;
                    stdin.take();
                    deadline = Instant::now() + cleanup;
                } else if dongle.get() {
                    // A dongle has no listening limit: its session ends once left idle, never
                    // while controllers are still being paired.
                    deadline = Instant::now() + Duration::from_secs(180) + cleanup;
                }
            }
        } else if !warned_slow_cleanup && Instant::now() >= deadline {
            // Never kill or detach the CLI while it may still be returning the headset to normal
            // mode, and keep the daemon stopped until it exits so nothing touches the headset
            // concurrently.
            warned_slow_cleanup = true;
            emit(Event::Status(
                if dongle.get() {
                    "Still waiting for pairing to end…"
                } else {
                    "Still waiting for the headset to return to normal mode…"
                }
                .into(),
            ));
        }
    }
}

// Retain the diagnostic prefix but keep draining so a noisy child cannot block on the pipe.
fn read_stderr(mut pipe: impl Read) -> String {
    let mut bytes = Vec::new();
    let _ = (&mut pipe).take(4096).read_to_end(&mut bytes);
    let _ = io::copy(&mut pipe, &mut io::sink());
    String::from_utf8_lossy(&bytes).trim().to_owned()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stderr_is_trimmed_and_bounded() {
        assert_eq!(
            read_stderr(&b"  headset is not connected\n"[..]),
            "headset is not connected"
        );
        assert_eq!(read_stderr(&[b'x'; 8192][..]).len(), 4096);
    }

    #[test]
    fn a_waiting_supervisor_is_stopped_for_pairing() {
        let error = |down, message: &str| {
            Err(client::StatusError {
                down,
                message: message.into(),
            })
        };
        assert_eq!(running(error(false, client::SUPERVISOR_WAITING)), Ok(true));
        assert_eq!(running(error(true, "down")), Ok(false));
        assert_eq!(running(error(false, "denied")), Err("denied".into()));
    }

    #[test]
    fn daemon_is_restored_after_pairing_fails_but_not_started_if_it_was_down() {
        use std::cell::{Cell, RefCell};

        for was_running in [false, true] {
            let running = Cell::new(was_running);
            let calls = RefCell::new(Vec::new());
            let result = with_daemon_stopped(
                &|_| {},
                || Ok(running.get()),
                |action| {
                    calls.borrow_mut().push(action);
                    running.set(action == ServiceAction::Start);
                    Ok(())
                },
                || {
                    assert!(!running.get());
                    Err("pairing failed".into())
                },
            );
            assert_eq!(result, Err("pairing failed".into()));
            assert_eq!(running.get(), was_running);
            assert_eq!(
                *calls.borrow(),
                if was_running {
                    vec![ServiceAction::Stop, ServiceAction::Start]
                } else {
                    vec![]
                }
            );
        }
    }

    #[test]
    fn parses_touch_broadcast_and_builds_the_matching_command() {
        let line = r#"{"event":"broadcast","device":"right","address":"000000AB","firmware":"1.0","already_paired":false,"also_paired":true}"#;
        let Some(Event::Broadcast(controller, firmware, false, true)) = parse_event(line) else {
            panic!("invalid event")
        };
        assert_eq!(firmware, "1.0");
        assert_eq!(Request::Pair(controller).command(), "pair right 000000ab");
        assert_eq!(parse_event(&line.replace("right", "other")), None);
        assert_eq!(parse_event(&line.replace("000000AB", "00\nquit")), None);
    }

    #[test]
    fn parses_headset_and_dongle_snapshots() {
        let devices = r#""devices":[{"device":"left","address":"0000000A"},{"device":"right","address":null}]"#;
        let left = Controller {
            hand: "left",
            address: "0000000a".into(),
        };
        // A CLI without `radio`, and one with it.
        for line in [
            format!(r#"{{"event":"before","headset":"aa bb cc dd ee",{devices}}}"#),
            format!(
                r#"{{"event":"before","radio":{{"kind":"headset"}},"headset":"aa bb cc dd ee","recovery":false,{devices}}}"#
            ),
        ] {
            assert_eq!(
                parse_event(&line),
                Some(Event::Snapshot {
                    stage: Stage::Before,
                    radio: Radio::Headset(Some("aa bb cc dd ee".into())),
                    controllers: vec![left.clone()],
                    detected: None,
                })
            );
        }
        for headset in [r#""headset":null,"#, ""] {
            let line = format!(
                r#"{{"event":"after","radio":{{"kind":"freetouch","firmware":"3.1"}},{headset}"recovery":false,{devices}}}"#
            );
            let radio = Radio::Dongle(Some("3.1".into()));
            assert_eq!(radio.label(), "FreeTouch dongle (firmware 3.1)");
            assert_eq!(
                parse_event(&line),
                Some(Event::Snapshot {
                    stage: Stage::After,
                    radio,
                    controllers: vec![left.clone()],
                    detected: None,
                })
            );
        }
        assert_eq!(
            parse_event(
                r#"{"event":"ready","radio":{"kind":"freetouch"},"headset":null,"recovery":false}"#
            ),
            Some(Event::Snapshot {
                stage: Stage::Ready,
                radio: Radio::Dongle(None),
                controllers: vec![],
                detected: None,
            })
        );
        assert_eq!(parse_event(r#"{"event":"before","headset":"aa"}"#), None);
    }

    #[test]
    fn a_chosen_radio_is_passed_and_switched_in_the_session() {
        assert_eq!(args(false, None), ["pair", "--events"]);
        assert_eq!(
            args(false, Some(RadioChoice::Dongle)),
            ["pair", "--radio", "dongle", "--events"]
        );
        assert_eq!(
            args(false, Some(RadioChoice::Headset)),
            ["pair", "--radio", "headset", "--events"]
        );
        // Only the headset has a normal mode to return to, so recovery forces it.
        assert_eq!(args(true, None), ["pair", "--radio", "headset", "--normal"]);
        assert_eq!(
            args(true, Some(RadioChoice::Dongle)),
            ["pair", "--radio", "headset", "--normal"]
        );
        // A switch ends this radio's CLI as Done does; the next one starts with `--radio`.
        assert_eq!(Request::Radio(RadioChoice::Dongle).command(), "done");
    }

    #[test]
    fn ready_reports_the_detected_radios_unless_the_cli_is_older() {
        let detected = |line: &str| match parse_event(line) {
            Some(Event::Snapshot { detected, .. }) => detected,
            other => panic!("{other:?}"),
        };
        assert_eq!(
            detected(
                r#"{"event":"ready","radio":{"kind":"headset"},"detected":["headset","dongle"]}"#
            ),
            Some(vec![RadioChoice::Headset, RadioChoice::Dongle])
        );
        assert_eq!(
            detected(
                r#"{"event":"ready","radio":{"kind":"freetouch"},"detected":["dongle","other"]}"#
            ),
            Some(vec![RadioChoice::Dongle])
        );
        assert_eq!(
            detected(r#"{"event":"ready","radio":{"kind":"headset"}}"#),
            None
        );
    }

    #[test]
    fn parses_paired_events_with_or_without_the_controller() {
        let paired = |line: &str| match parse_event(line) {
            Some(Event::Paired(paired)) => paired,
            other => panic!("{other:?}"),
        };
        let p = paired(r#"{"event":"paired","device":"right","address":"000000AB","ok":true}"#);
        assert_eq!(
            (
                p.controller.unwrap().address.as_str(),
                p.hand,
                p.slot,
                p.result
            ),
            ("000000ab", Some("right"), None, Ok(()))
        );
        let p = paired(r#"{"event":"paired","ok":true,"hand":"left","slot":2}"#);
        assert!(p.connecting);
        assert!(!paired(r#"{"event":"paired","ok":true,"slot":2,"connecting":false}"#).connecting);
        assert_eq!(
            (p.controller, p.hand, p.slot, p.result),
            (None, Some("left"), Some(2), Ok(()))
        );
        let p = paired(r#"{"event":"paired","ok":false,"reason":"no free slot"}"#);
        assert_eq!((p.hand, p.result), (None, Err("no free slot".into())));
        let p = paired(
            r#"{"event":"paired","device":"left","address":"0000000A","ok":false,"error":"timed out"}"#,
        );
        assert_eq!(p.result, Err("timed out".into()));
        assert_eq!(parse_event(r#"{"event":"paired","hand":"left"}"#), None);
        assert_eq!(
            parse_event(r#"{"event":"named","hand":"left","slot":3}"#),
            Some(Event::Named("left", 3))
        );
        assert_eq!(
            parse_event(r#"{"event":"named","hand":"up","slot":3}"#),
            None
        );
    }
}
