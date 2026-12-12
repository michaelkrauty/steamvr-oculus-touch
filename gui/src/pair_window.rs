// SPDX-License-Identifier: Apache-2.0

use crate::pair_client::{Client, Controller, Event, Paired, Radio, RadioChoice, Request, Stage};
use crate::{
    client, model,
    model::Level,
    window::{card, color, dot, title},
};
use eframe::egui::{self, RichText, Ui};
use std::{
    collections::BTreeMap,
    sync::mpsc::{self, Receiver},
    thread,
    time::{Duration, Instant},
};

pub const SIZE: [f32; 2] = [560.0, 400.0];
pub const MIN_SIZE: [f32; 2] = [460.0, 340.0];
/// How long a dongle waits for a controller in pairing mode.
const DONGLE_WAIT: Duration = Duration::from_secs(60);
/// How long a controller a dongle paired is shown connecting: it connects within seconds, or
/// once the next pairing ends.
const DONGLE_CONNECTING: Duration = Duration::from_secs(30);
/// How long the headset listens before the session ends by itself.
const HEADSET_LISTEN: Duration = Duration::from_secs(180);

const DONGLE_NOTE: &str = concat!(
    "Pairing to the dongle replaces the controller's headset pairing. To pair back to a Rift ",
    "headset later, set Controller radio to Rift CV1 headset (or Automatic) in Settings and ",
    "open this window again."
);

/// What the daemon said before pairing, for the confirmation.
#[derive(Default)]
struct Plan {
    /// The daemon's status came in, or failed.
    checked: bool,
    /// Tracking runs, so pairing pauses it.
    tracking: bool,
    radio: Option<Radio>,
    /// Both radios are plugged in, so the user picks one.
    both: bool,
}

impl Plan {
    fn new(status: &client::StatusResult) -> Self {
        let Ok(status) = status else {
            return Self {
                checked: true,
                ..Self::default()
            };
        };
        let detected = model::radio_detected(status);
        let headset = || Some(Radio::Headset(None));
        let dongle = || Some(Radio::Dongle(None));
        // The open radio, else the one the saved choice or the plugged-in radio names.
        let radio = match (
            model::radio_kind(status),
            model::effective_radio_mode(status),
        ) {
            (Some("freetouch"), _) => Some(Radio::Dongle(
                model::radio_firmware(status).map(str::to_owned),
            )),
            (Some("headset"), _) | (_, Some("headset")) => headset(),
            (_, Some("dongle")) => dongle(),
            _ => match detected {
                Some((true, _)) => headset(),
                Some((false, true)) => dongle(),
                _ => None,
            },
        };
        Self {
            checked: true,
            tracking: true,
            radio,
            both: detected == Some((true, true)),
        }
    }
}

#[derive(Default)]
pub(crate) struct State {
    plan: Plan,
    /// The radio picked when both are plugged in.
    choice: Option<RadioChoice>,
    started: bool,
    status: String,
    errors: Vec<String>,
    radio: Option<Radio>,
    /// The session's CLI found both radios, so it can switch.
    both: bool,
    before: Option<(Radio, Vec<Controller>)>,
    after: Option<(Radio, Vec<Controller>)>,
    offers: BTreeMap<Controller, Offer>,
    listening: bool,
    /// When the headset stops listening by itself.
    listen_until: Option<Instant>,
    finishing: bool,
    recovery: bool,
    done: bool,
    pending: bool,
    /// When the dongle stops waiting for a controller in pairing mode.
    wait_until: Option<Instant>,
    /// Controllers paired to a dongle in this session: their hands once known, slots, and when.
    paired: Vec<(Option<&'static str>, Option<u64>, Option<Instant>)>,
}

struct Offer {
    firmware: String,
    paired: bool,
    also_paired: bool,
}

/// A controller a dongle paired, by its hand once known, or as `connecting` until then.
fn paired_line(hand: Option<&str>, connecting: bool) -> &'static str {
    match hand {
        Some("left") => "Left controller paired",
        Some(_) => "Right controller paired",
        None if connecting => "Controller paired, connecting…",
        None => "Controller paired",
    }
}

fn choice(radio: &Radio) -> RadioChoice {
    match radio {
        Radio::Headset(_) => RadioChoice::Headset,
        Radio::Dongle(_) => RadioChoice::Dongle,
    }
}

fn other(radio: RadioChoice) -> RadioChoice {
    match radio {
        RadioChoice::Headset => RadioChoice::Dongle,
        RadioChoice::Dongle => RadioChoice::Headset,
    }
}

/// Whole seconds left until `until`, rounded up.
fn left(until: Instant) -> u64 {
    until
        .saturating_duration_since(Instant::now())
        .as_secs_f32()
        .ceil() as u64
}

impl State {
    fn dongle(&self) -> bool {
        matches!(self.radio, Some(Radio::Dongle(_)))
    }

    pub(crate) fn set_plan(&mut self, status: &client::StatusResult) {
        self.plan = Plan::new(status);
        self.choice = self.plan.both.then(|| match &self.plan.radio {
            Some(radio) => choice(radio),
            None => RadioChoice::Headset,
        });
    }

    /// The radio pairing uses, as far as is known.
    fn target(&self) -> Option<String> {
        if let Some(radio) = &self.radio {
            return Some(radio.label());
        }
        match (self.choice, &self.plan.radio) {
            (Some(choice), _) => Some(choice.label().into()),
            (None, radio) => radio.as_ref().map(Radio::label),
        }
    }

    pub(crate) fn start(&mut self) -> Option<RadioChoice> {
        self.started = true;
        self.status = "Starting…".into();
        self.choice
    }

    /// Updates the state for `request`, which the caller sends.
    pub(crate) fn send(&mut self, request: Request) -> Request {
        match &request {
            Request::Pair(_) => self.pending = true,
            Request::PairNext => {
                self.pending = true;
                self.status = "Pairing a controller…".into();
                self.errors.clear();
                self.wait_until = Some(Instant::now() + DONGLE_WAIT);
            }
            Request::Radio(radio) => {
                self.listening = false;
                self.status = format!("Switching to the {}…", radio.label());
            }
            Request::Done | Request::Cancel => {
                self.listening = false;
                self.finishing = true;
                self.status = "Ending the pairing session…".into();
            }
        }
        request
    }

    fn ready_for_dongle(&mut self) {
        if !self.finishing {
            self.listening = true;
            self.status = "Ready to pair a controller.".into();
        }
    }

    pub(crate) fn receive(&mut self, event: Event) {
        match event {
            // The window explains this itself, without the CLI's commands.
            Event::Status(status) if self.dongle() && status.contains("replaces") => {}
            Event::Status(status) => {
                // A dongle keeps taking commands between its notes.
                self.listening &= self.dongle();
                self.status = status;
            }
            Event::Snapshot {
                stage,
                radio,
                controllers,
                detected,
            } => {
                if stage == Stage::Ready {
                    // A session switched to the other radio starts afresh.
                    if self.radio.as_ref().map(choice) != Some(choice(&radio)) {
                        *self = Self {
                            plan: std::mem::take(&mut self.plan),
                            choice: self.choice,
                            started: true,
                            finishing: self.finishing,
                            status: std::mem::take(&mut self.status),
                            ..Self::default()
                        };
                    }
                    self.both = detected.is_some_and(|d| {
                        d.contains(&RadioChoice::Headset) && d.contains(&RadioChoice::Dongle)
                    });
                }
                self.radio = Some(radio.clone());
                match stage {
                    // A dongle pairs one controller per request from now on.
                    Stage::Ready if self.dongle() => self.ready_for_dongle(),
                    Stage::Ready => {}
                    Stage::Before => self.before = Some((radio, controllers)),
                    Stage::After => self.after = Some((radio, controllers)),
                }
            }
            Event::Listening(message) => {
                self.listening = !self.finishing;
                if self.dongle() && self.pending {
                    self.wait_until = Some(Instant::now() + DONGLE_WAIT);
                }
                if !self.dongle() && self.listen_until.is_none() {
                    self.listen_until = Some(Instant::now() + HEADSET_LISTEN);
                }
                // A dongle's steps are on screen already.
                if !self.finishing && !self.dongle() {
                    self.status =
                        message.unwrap_or_else(|| "Listening for Touch controllers…".into());
                }
            }
            Event::Broadcast(controller, firmware, paired, also_paired) => {
                self.offers.insert(
                    controller,
                    Offer {
                        firmware,
                        paired,
                        also_paired,
                    },
                );
            }
            Event::Paired(Paired {
                controller,
                hand,
                slot,
                connecting,
                result,
            }) => {
                self.pending = false;
                self.wait_until = None;
                match (result, controller) {
                    (Ok(()), Some(controller)) => {
                        for (key, offer) in &mut self.offers {
                            if key.hand == controller.hand {
                                if key == &controller {
                                    offer.paired = true;
                                } else {
                                    offer.also_paired = true;
                                }
                            }
                        }
                    }
                    (Ok(()), None) => {
                        for (_, on, at) in &mut self.paired {
                            if *on == slot {
                                *at = None;
                            }
                        }
                        self.paired
                            .push((hand, slot, connecting.then(Instant::now)));
                    }
                    (Err(error), _) => self.errors.push(error),
                }
                if self.dongle() && self.finishing {
                    self.status = "Ending the pairing session…".into();
                } else if self.dongle() {
                    self.ready_for_dongle();
                }
            }
            Event::Named(hand, slot) => {
                if let Some(line) = self
                    .paired
                    .iter_mut()
                    .rev()
                    .find(|(named, on, _)| named.is_none() && *on == Some(slot))
                {
                    line.0 = Some(hand);
                }
            }
            Event::Error(error, recovery) => {
                self.errors.push(error);
                // Only the headset has a normal mode to return to.
                self.recovery |= recovery && !self.dongle();
            }
            Event::Done => self.done = true,
            Event::Finished => {
                self.listening = false;
                self.pending = false;
                self.status = if self.done && self.dongle() {
                    "Finished."
                } else if self.done {
                    "Finished. The headset is in normal mode."
                } else {
                    "Pairing did not complete."
                }
                .into();
            }
        }
    }
}

#[derive(Debug, PartialEq)]
pub(crate) enum PairAction {
    Start(Option<RadioChoice>),
    Send(Request),
    Recover,
    Close,
}

/// Draws the window. `session` is whether a pairing session runs.
pub(crate) fn draw(ui: &mut Ui, state: &mut State, session: bool) -> Option<PairAction> {
    let mut action = None;
    egui::Panel::top("pair-header")
        .frame(egui::Frame::side_top_panel(ui.style()).inner_margin(egui::Margin::symmetric(12, 8)))
        .show(ui, |ui| header(ui, state, session, &mut action));
    egui::Panel::bottom("pair-footer")
        .frame(egui::Frame::side_top_panel(ui.style()).inner_margin(egui::Margin::symmetric(12, 8)))
        .show(ui, |ui| footer(ui, state, session, &mut action));
    egui::CentralPanel::default().show(ui, |ui| {
        egui::ScrollArea::vertical()
            .auto_shrink([false, false])
            .show(ui, |ui| {
                if state.started {
                    body(ui, state, session, &mut action);
                } else {
                    confirm(ui, state);
                }
            });
    });
    action
}

fn header(ui: &mut Ui, state: &mut State, session: bool, action: &mut Option<PairAction>) {
    ui.horizontal_wrapped(|ui| {
        if !state.started && !state.plan.checked {
            ui.add(egui::Spinner::new());
            ui.label("Looking for the controller radio…");
            return;
        }
        ui.label("Pairing to:");
        match (&state.choice, state.started) {
            (Some(picked), false) => {
                let mut picked = *picked;
                for radio in [RadioChoice::Headset, RadioChoice::Dongle] {
                    ui.selectable_value(&mut picked, radio, radio.label());
                }
                state.choice = Some(picked);
            }
            _ => match state.target() {
                Some(target) => {
                    ui.strong(target);
                }
                None => {
                    ui.label(note("the Controller radio set in Settings"));
                }
            },
        }
        let switch = state.radio.as_ref().map(|radio| other(choice(radio)));
        if let Some(switch) = switch.filter(|_| {
            session && state.both && state.listening && !state.pending && !state.finishing
        }) {
            if ui
                .button(format!("Switch to {}", switch.label()))
                .on_hover_text("End this session and pair to the other radio instead.")
                .clicked()
            {
                *action = Some(PairAction::Send(state.send(Request::Radio(switch))));
            }
        }
    });
}

fn footer(ui: &mut Ui, state: &mut State, session: bool, action: &mut Option<PairAction>) {
    ui.horizontal(|ui| {
        if !state.started {
            if ui
                .add_enabled(
                    state.plan.checked,
                    egui::Button::new(RichText::new("Start pairing").strong()),
                )
                .clicked()
            {
                *action = Some(PairAction::Start(state.start()));
            }
        } else if session {
            if !state.finishing {
                for request in [Request::Done, Request::Cancel] {
                    let done = request == Request::Done;
                    let label = if done {
                        "Done"
                    } else if state.dongle() && state.pending {
                        "Finish when listening ends"
                    } else {
                        "Cancel"
                    };
                    if ui
                        .add_enabled(
                            !done || (state.listening && !state.pending),
                            egui::Button::new(label),
                        )
                        .clicked()
                    {
                        *action = Some(PairAction::Send(state.send(request)));
                    }
                }
            }
            return;
        } else if state.recovery && ui.button("Return headset to normal mode").clicked() {
            state.recovery = false;
            state.done = false;
            state.errors.clear();
            state.finishing = true;
            *action = Some(PairAction::Recover);
        }
        if ui.button("Close").clicked() {
            *action = Some(PairAction::Close);
        }
    });
}

/// Before pairing: what happens, and nothing stopped yet.
fn confirm(ui: &mut Ui, state: &State) {
    card(ui, |ui| {
        if state.plan.tracking {
            ui.label("Tracking pauses while pairing and resumes when you finish.");
        }
        ui.label(concat!(
            "To put a controller in pairing mode, hold Menu + Y on the left one or ",
            "Oculus + B on the right one until its light blinks."
        ));
        if state.choice.is_some() {
            ui.label(note(
                "Both radios are plugged in: pick the one to pair to above.",
            ));
        } else if state.plan.checked && state.plan.radio.is_none() {
            ui.label(note(
                "No controller radio was reported. Pairing looks for one when it starts.",
            ));
        }
    });
}

/// Secondary text, at body size.
fn note(text: impl Into<String>) -> RichText {
    RichText::new(text).weak()
}

/// Text with bold parts, wrapped as one paragraph.
fn rich(ui: &mut Ui, parts: &[(&str, bool)]) {
    let mut job = egui::text::LayoutJob::default();
    let style = ui.style().clone();
    for (text, strong) in parts {
        let text = RichText::new(*text);
        let text = if *strong { text.strong() } else { text };
        text.append_to(
            &mut job,
            &style,
            egui::FontSelection::Default,
            egui::Align::Center,
        );
    }
    ui.label(job);
}

fn body(ui: &mut Ui, state: &mut State, session: bool, action: &mut Option<PairAction>) {
    card(ui, |ui| {
        let level = if !state.errors.is_empty() {
            Level::Bad
        } else if state.done || state.listening {
            Level::Good
        } else if session {
            Level::Warning
        } else {
            Level::Quiet
        };
        ui.horizontal(|ui| {
            dot(ui, level);
            ui.colored_label(color(ui, level), &state.status);
        });
        for error in &state.errors {
            ui.colored_label(color(ui, Level::Bad), error);
        }
        if let Some(until) = state
            .listen_until
            .filter(|_| session && state.listening && !state.finishing && !state.dongle())
        {
            let left = left(until);
            ui.label(note(format!(
                "Session ends automatically in {}:{:02}",
                left / 60,
                left % 60
            )));
        }
    });
    if state.dongle() {
        dongle(ui, state, session, action);
        return;
    }
    // The steps, while they can be followed.
    let steps = session && !state.finishing;
    if steps && state.radio.is_some() {
        card(ui, |ui| {
            rich(
                ui,
                &[
                    ("Hold ", false),
                    ("Menu + Y", true),
                    (" (left) or ", false),
                    ("Oculus + B", true),
                    (" (right) until the light blinks, then click ", false),
                    ("Pair", true),
                    (" next to the controller below.", false),
                ],
            );
            ui.label(note(
                "Keep other controllers asleep or remove their batteries while pairing.",
            ));
        });
    }
    if !state.offers.is_empty() {
        let mut pair = None;
        card(ui, |ui| {
            title(ui, "Controllers ready to pair");
            for (controller, offer) in &state.offers {
                ui.horizontal_wrapped(|ui| {
                    let label = if controller.hand == "left" {
                        "Left"
                    } else {
                        "Right"
                    };
                    ui.label(format!("{label}: {}", controller.address));
                    ui.label(note(format!("Firmware {}", offer.firmware)));
                    if offer.paired {
                        ui.strong("Already paired");
                    } else if session
                        && ui
                            .add_enabled(
                                state.listening && !state.pending,
                                egui::Button::new("Pair"),
                            )
                            .clicked()
                    {
                        pair = Some(controller.clone());
                    }
                });
                if offer.also_paired && !offer.paired {
                    ui.label(note(concat!(
                        "A controller already answered for this hand. Pairing does not unpair it. ",
                        "Keep the unused controller asleep or remove its battery."
                    )));
                }
            }
        });
        if let Some(controller) = pair {
            *action = Some(PairAction::Send(state.send(Request::Pair(controller))));
        }
    }
    match (&state.before, &state.after) {
        (Some(before), Some(after)) => {
            ui.columns(2, |columns| {
                card(&mut columns[0], |ui| {
                    snapshot(ui, "Paired before", before, &[])
                });
                card(&mut columns[1], |ui| {
                    snapshot(ui, "Paired after", after, &before.1)
                });
            });
        }
        (Some(only), None) | (None, Some(only)) => {
            let heading = if state.after.is_some() {
                "Paired after"
            } else {
                "Paired before"
            };
            card(ui, |ui| snapshot(ui, heading, only, &[]));
        }
        (None, None) => {}
    }
}

/// A radio's pairings, highlighting the ones not in `before` when it is given.
fn snapshot(ui: &mut Ui, heading: &str, data: &(Radio, Vec<Controller>), before: &[Controller]) {
    title(ui, heading);
    for (hand, label) in [("left", "Left"), ("right", "Right")] {
        ui.horizontal_wrapped(|ui| {
            ui.label(format!("{label}:"));
            match data.1.iter().find(|c| c.hand == hand) {
                Some(c) if !before.is_empty() && !before.contains(c) => {
                    ui.label(
                        RichText::new(&c.address)
                            .monospace()
                            .strong()
                            .color(color(ui, Level::Good)),
                    )
                    .on_hover_text("Newly paired in this session.");
                    ui.colored_label(color(ui, Level::Good), "new");
                }
                Some(c) => {
                    ui.label(RichText::new(&c.address).monospace());
                }
                None => {
                    ui.label(note("No reply"))
                        .on_hover_text("Asleep, out of range, or not paired.");
                }
            }
        });
    }
}

fn dongle(ui: &mut Ui, state: &mut State, session: bool, action: &mut Option<PairAction>) {
    if !session && state.paired.is_empty() {
        return;
    }
    card(ui, |ui| {
        if session && !state.finishing {
            rich(
                ui,
                &[
                    ("1. Click ", false),
                    ("Pair controller", true),
                    (".", false),
                ],
            );
            rich(
                ui,
                &[
                    ("2. Hold ", false),
                    ("Menu + Y", true),
                    (" (left) or ", false),
                    ("Oculus + B", true),
                    (" (right) until the light blinks.", false),
                ],
            );
            ui.add_space(4.0);
        } else if !session {
            title(ui, "Paired in this session");
        }
        if let Some(until) = state.wait_until.filter(|_| state.pending && session) {
            ui.horizontal_wrapped(|ui| {
                ui.add(egui::Spinner::new());
                let seconds = left(until);
                ui.label(if seconds == 0 {
                    "Waiting for the dongle's result…".to_owned()
                } else if state.finishing {
                    format!("Listening ends in {seconds} s.")
                } else {
                    format!("Waiting for a controller in pairing mode ({seconds} s)…")
                });
            });
        } else if session
            && !state.finishing
            && ui
                .add_enabled(
                    state.listening && !state.pending,
                    egui::Button::new(RichText::new("Pair controller").strong()),
                )
                .on_hover_text("Pair the next controller put in pairing mode.")
                .clicked()
        {
            *action = Some(PairAction::Send(state.send(Request::PairNext)));
        }
        for &(hand, slot, at) in &state.paired {
            let connecting =
                hand.is_none() && session && at.is_some_and(|at| at.elapsed() < DONGLE_CONNECTING);
            let row = ui.horizontal(|ui| {
                dot(ui, Level::Good);
                ui.label(paired_line(hand, connecting));
                if connecting {
                    ui.add(egui::Spinner::new());
                }
            });
            if let Some(slot) = slot {
                row.response.on_hover_text(format!("Radio slot {slot}"));
            }
        }
    });
    card(ui, |ui| ui.label(note(DONGLE_NOTE)));
}

struct App {
    client: Option<Client>,
    close_when_finished: bool,
    state: State,
    plan: Option<Receiver<client::StatusResult>>,
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut Ui, _frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();
        if let Some(status) = self.plan.as_ref().and_then(|plan| plan.try_recv().ok()) {
            self.state.set_plan(&status);
            self.plan = None;
        }
        if let Some(client) = &self.client {
            // FreeTouch cannot cancel a running window. Keep painting the countdown
            // instead of blocking in the client's destructor on a window close.
            if self.state.dongle() && ctx.input(|i| i.viewport().close_requested()) {
                ctx.send_viewport_cmd(egui::ViewportCommand::CancelClose);
                self.close_when_finished = true;
                if !self.state.finishing {
                    client.request(self.state.send(Request::Cancel));
                }
            }
            let mut finished = false;
            for event in client.events.try_iter() {
                finished |= matches!(event, Event::Finished);
                self.state.receive(event);
            }
            if finished {
                self.client = None;
                if self.close_when_finished && self.state.errors.is_empty() {
                    ctx.send_viewport_cmd(egui::ViewportCommand::Close);
                }
            }
        }
        // The countdowns tick.
        if self.client.is_some()
            && (self.state.wait_until.is_some() || self.state.listen_until.is_some())
        {
            ctx.request_repaint_after(Duration::from_millis(250));
        }
        match draw(ui, &mut self.state, self.client.is_some()) {
            Some(PairAction::Start(radio)) => {
                self.client = Some(Client::start(false, radio, ctx.clone()));
            }
            Some(PairAction::Send(request)) => {
                if let Some(client) = &self.client {
                    client.request(request);
                }
            }
            Some(PairAction::Recover) => {
                self.client = Some(Client::start(true, None, ctx.clone()));
            }
            Some(PairAction::Close) => ctx.send_viewport_cmd(egui::ViewportCommand::Close),
            None => {}
        }
    }
}

pub fn run() {
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_app_id(crate::window::APP_ID)
            .with_inner_size(SIZE)
            .with_min_inner_size(MIN_SIZE)
            .with_icon(crate::window::icon_data(crate::icon::Tint::Ready)),
        ..Default::default()
    };
    if let Err(error) = eframe::run_native(
        "Pair Touch controllers",
        options,
        Box::new(|cc| {
            crate::window::configure_style(&cc.egui_ctx);
            crate::tray::listen_for_activation(&cc.egui_ctx);
            // Nothing stops until the user starts pairing; meanwhile learn which radio it uses.
            let (send, plan) = mpsc::channel();
            let ctx = cc.egui_ctx.clone();
            thread::spawn(move || {
                let _ = send.send(client::status());
                ctx.request_repaint();
            });
            Ok(Box::new(App {
                client: None,
                close_when_finished: false,
                state: State::default(),
                plan: Some(plan),
            }))
        }),
    ) {
        eprintln!("cv1touch-gui: {error}");
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn pairing_updates_badges_and_same_hand_warning() {
        let mut state = State::default();
        let first = Controller {
            hand: "left",
            address: "12345678".into(),
        };
        let second = Controller {
            hand: "left",
            address: "12345679".into(),
        };
        state.receive(Event::Broadcast(first.clone(), "1".into(), false, false));
        state.receive(Event::Broadcast(second.clone(), "1".into(), false, false));
        state.receive(Event::Paired(Paired {
            connecting: false,
            controller: Some(first.clone()),
            hand: Some("left"),
            slot: None,
            result: Ok(()),
        }));
        assert!(state.offers[&first].paired);
        assert!(state.offers[&second].also_paired);
        state.receive(Event::Error("Could not enter pairing mode".into(), true));
        state.receive(Event::Finished);
        assert!(state.recovery);
        assert!(!state.listening);
    }

    fn ready(radio: Radio, detected: Option<Vec<RadioChoice>>) -> Event {
        Event::Snapshot {
            stage: Stage::Ready,
            radio,
            controllers: vec![],
            detected,
        }
    }

    /// A dongle pairs whichever controller is in pairing mode, one per request, and has no
    /// normal mode to return to.
    #[test]
    fn dongle_pairing_lists_results_and_never_offers_recovery() {
        let mut state = State::default();
        state.receive(ready(Radio::Dongle(Some("3.1".into())), None));
        assert!(state.dongle() && state.listening && !state.both);
        state.receive(Event::Status(
            "Pairing a controller to the FreeTouch dongle replaces its pairing.".into(),
        ));
        assert_eq!(state.status, "Ready to pair a controller.");
        state.receive(Event::Status("A note.".into()));
        assert!(state.listening, "a note does not stop the session");
        state.errors.push("No controller in pairing mode.".into());
        assert_eq!(state.send(Request::PairNext), Request::PairNext);
        assert!(state.pending && state.errors.is_empty());
        assert!((59..=60).contains(&left(state.wait_until.unwrap())));
        state.receive(Event::Listening(Some(
            "Put the controller in pairing mode".into(),
        )));
        assert_eq!(state.status, "Pairing a controller…");
        assert_eq!(state.listen_until, None, "a dongle has no session limit");
        state.receive(Event::Paired(Paired {
            connecting: false,
            controller: None,
            hand: Some("right"),
            slot: Some(1),
            result: Ok(()),
        }));
        assert!(!state.pending && state.listening && state.wait_until.is_none());
        let lines = |state: &State| -> Vec<_> {
            state
                .paired
                .iter()
                .map(|&(hand, slot, _)| (hand, slot))
                .collect()
        };
        assert_eq!(lines(&state), [(Some("right"), Some(1))]);
        // A controller is paired before it connects; its line names its hand once it does,
        // even after later pairings, and only the line of its own slot.
        for slot in [2, 3] {
            state.receive(Event::Paired(Paired {
                connecting: true,
                controller: None,
                hand: None,
                slot: Some(slot),
                result: Ok(()),
            }));
        }
        state.receive(Event::Named("left", 2));
        state.receive(Event::Named("left", 4));
        assert_eq!(
            lines(&state),
            [
                (Some("right"), Some(1)),
                (Some("left"), Some(2)),
                (None, Some(3))
            ]
        );
        assert_eq!(paired_line(None, true), "Controller paired, connecting…");
        assert_eq!(paired_line(None, false), "Controller paired");
        state.receive(Event::Paired(Paired {
            connecting: false,
            controller: None,
            hand: None,
            slot: None,
            result: Err("No controller in pairing mode.".into()),
        }));
        assert_eq!(state.errors, ["No controller in pairing mode."]);
        state.receive(Event::Error("The dongle stopped answering".into(), true));
        state.receive(Event::Done);
        state.receive(Event::Finished);
        assert!(!state.recovery);
        assert_eq!(state.status, "Finished.");
    }

    #[test]
    fn finishing_a_dongle_window_keeps_the_countdown_and_any_late_success() {
        let mut state = State::default();
        state.receive(ready(Radio::Dongle(None), None));
        state.send(Request::PairNext);
        state.send(Request::Cancel);
        let warning = "The dongle is still listening.";
        state.receive(Event::Status(warning.into()));
        assert!(state.finishing && state.wait_until.is_some());
        assert_eq!(state.status, warning);
        state.receive(Event::Paired(Paired {
            connecting: false,
            controller: None,
            hand: None,
            slot: Some(2),
            result: Ok(()),
        }));
        assert!(!state.pending && !state.listening && state.wait_until.is_none());
        assert_eq!(state.paired, [(None, Some(2), None)]);
        state.receive(Event::Status("Starting the daemon again…".into()));
        assert_eq!(state.status, "Starting the daemon again…");
        state.receive(Event::Done);
        state.receive(Event::Finished);
        assert_eq!(state.status, "Finished.");
    }

    #[test]
    fn a_session_switched_to_the_other_radio_starts_afresh() {
        let mut state = State::default();
        state.start();
        state.receive(ready(
            Radio::Headset(None),
            Some(vec![RadioChoice::Headset, RadioChoice::Dongle]),
        ));
        assert!(state.both);
        state.receive(Event::Listening(None));
        assert!((179..=180).contains(&left(state.listen_until.unwrap())));
        state.send(Request::Radio(RadioChoice::Dongle));
        assert!(!state.listening && !state.finishing);
        state.receive(Event::Snapshot {
            stage: Stage::After,
            radio: Radio::Headset(None),
            controllers: vec![],
            detected: None,
        });
        state.receive(ready(Radio::Dongle(None), Some(vec![RadioChoice::Dongle])));
        assert!(state.started && state.dongle() && state.listening);
        assert!(state.after.is_none() && state.listen_until.is_none() && !state.both);
    }

    #[test]
    fn the_confirmation_names_the_radio_or_offers_both() {
        let plan = |status: serde_json::Value| {
            let mut state = State::default();
            state.set_plan(&Ok(status));
            (state.target(), state.choice)
        };
        assert_eq!(
            plan(json!({"radio": {"kind": "freetouch", "firmware": "3.1"}})),
            (Some("FreeTouch dongle (firmware 3.1)".into()), None)
        );
        assert_eq!(
            plan(json!({"radio": {"kind": null, "mode": "auto", "detected": ["dongle"]}})),
            (Some("FreeTouch dongle".into()), None)
        );
        assert_eq!(
            plan(json!({"radio": {"kind": "freetouch", "detected": ["headset", "dongle"]}})),
            (Some("FreeTouch dongle".into()), Some(RadioChoice::Dongle))
        );
        // An older daemon, without `radio`.
        assert_eq!(plan(json!({})), (None, None));
        let mut state = State::default();
        state.set_plan(&Err(client::StatusError {
            down: true,
            message: "down".into(),
        }));
        assert!(state.plan.checked && !state.plan.tracking);
        assert_eq!(state.start(), None);
    }
}
