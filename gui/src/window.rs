// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 michaelkrauty

use crate::{
    actions::{self, Finish, Saved, ServiceAction},
    client::Client,
    config_stats::ConfigStats,
    icon::{self, Tint},
    model::{self, Daemon, Level, Snapshot},
    setup_client::{Request, Stage},
};
use eframe::egui::{self, Color32, RichText, Ui};
use serde_json::Value;
use std::time::{Duration, Instant};

#[path = "settings_tab.rs"]
mod settings_tab;
#[path = "stats.rs"]
mod stats;

pub use settings_tab::Local;

/// The window's app ID, which Wayland compositors match to a desktop entry of that name.
pub const APP_ID: &str = "cv1touch-gui";

/// The installed GUI version, prefixed with `v` for display.
pub const VERSION: &str = concat!("v", env!("CARGO_PKG_VERSION"));

/// The default window fits a healthy setup's overview snugly; it grows to fit more.
pub const SIZE: [f32; 2] = [660.0, 410.0];
/// The heights between which the window follows its overview, and the least for the
/// Stats and Settings tabs.
const FIT: (f32, f32) = (320.0, 620.0);
const TALL_HEIGHT: f32 = 560.0;

/// The window height at which the overview, `content` tall and seen through `visible` of a
/// window `window` tall, fits with a little room to spare.
pub fn fit_height(window: f32, (content, visible): (f32, f32)) -> f32 {
    (window - visible + content + 10.0).clamp(FIT.0, FIT.1)
}

pub(crate) fn color(ui: &Ui, level: Level) -> Color32 {
    let dark = ui.visuals().dark_mode;
    match (level, dark) {
        (Level::Good, true) => Color32::from_rgb(52, 199, 123),
        (Level::Good, false) => Color32::from_rgb(10, 135, 80),
        (Level::Warning, true) => Color32::from_rgb(240, 170, 40),
        (Level::Warning, false) => Color32::from_rgb(178, 105, 0),
        (Level::Bad, true) => Color32::from_rgb(248, 96, 88),
        (Level::Bad, false) => Color32::from_rgb(196, 40, 40),
        (Level::Quiet, _) => ui.visuals().weak_text_color(),
    }
}

pub(crate) fn dot(ui: &mut Ui, level: Level) {
    let (rect, _) = ui.allocate_exact_size(egui::vec2(10.0, 10.0), egui::Sense::hover());
    ui.painter()
        .circle_filled(rect.center(), 4.5, color(ui, level));
}

pub(crate) fn card<R>(ui: &mut Ui, add: impl FnOnce(&mut Ui) -> R) -> egui::InnerResponse<R> {
    let visuals = ui.visuals();
    egui::Frame::new()
        .fill(visuals.faint_bg_color)
        .stroke(visuals.widgets.noninteractive.bg_stroke)
        .corner_radius(8)
        .inner_margin(egui::Margin::symmetric(12, 7))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            add(ui)
        })
}

pub(crate) fn title(ui: &mut Ui, text: &str) {
    ui.label(RichText::new(text).strong());
}

pub(crate) fn weak(text: impl Into<String>) -> RichText {
    RichText::new(text.into()).small().weak()
}

fn mono(text: impl Into<String>) -> RichText {
    RichText::new(text.into()).monospace()
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Tab {
    #[default]
    Overview,
    Stats,
    Settings,
}

impl Tab {
    // A later tab is one more entry here.
    const ALL: [(Tab, &'static str); 3] = [
        (Tab::Overview, "Overview"),
        (Tab::Stats, "Stats"),
        (Tab::Settings, "Settings"),
    ];
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Action {
    Service(ServiceAction),
    /// Open the setup window, at a stage if one is named.
    Setup(Request),
    Pair,
    Report,
    OpenFolder,
    DismissReport,
    Sensors,
    /// Windows: `finish-setup`.
    FinishSetup,
    /// Show another tab of this window.
    Tab(Tab),
    Tilt(f64),
    /// Change the sleep settings from the first to the second.
    Sleep(actions::Sleep, actions::Sleep),
    Radio(actions::RadioMode),
    Autostart(bool),
    /// Linux: add or remove the desktop entry and icons.
    Desktop(bool),
}

/// The diagnostic report saved from the footer.
#[derive(Clone, Debug, PartialEq)]
pub enum ReportState {
    Saving,
    Saved(Saved),
    Failed(String),
}

/// A one-click fix the "What to do" card offers with its first alert.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fix {
    StartDaemon,
    FinishWindowsSetup,
    OpenSetup,
    LineUpHeadset,
    CalibrateSensors,
    OpenSettings,
    PairControllers,
}

impl Fix {
    fn label(self) -> &'static str {
        match self {
            Self::StartDaemon => "Start daemon",
            Self::FinishWindowsSetup => "Finish driver & SteamVR setup",
            Self::OpenSetup => "Set up…",
            Self::LineUpHeadset => "Align controllers to headset (15 s)…",
            Self::CalibrateSensors => "Calibrate sensors",
            Self::OpenSettings => "Controller radio…",
            Self::PairControllers => "Pair controllers…",
        }
    }

    fn tooltip(self) -> &'static str {
        match self {
            Self::StartDaemon => ServiceAction::Start.tooltip(),
            Self::FinishWindowsSetup => "Give the sensors their driver and add cv1touch to SteamVR, as the installer does. Close SteamVR first.",
            Self::OpenSetup => "Open the guided setup, which walks you through the steps that are not done yet.",
            Self::LineUpHeadset => "Wear the headset and hold both controllers to it for about 15 seconds to align the controllers with SteamVR's headset tracking.",
            Self::CalibrateSensors => "Work out where every sensor is again, so that a moved or new sensor is used for tracking. Takes about 2 minutes.",
            Self::OpenSettings => "Choose which radio the controllers use, in Settings.",
            Self::PairControllers => "Pair a controller again so each controller uses its own FreeTouch dongle slot.",
        }
    }

    pub fn action(self) -> Action {
        match self {
            Self::StartDaemon => Action::Service(ServiceAction::Start),
            Self::FinishWindowsSetup => Action::FinishSetup,
            Self::OpenSetup => Action::Setup(Request::default()),
            Self::LineUpHeadset => Action::Setup(Request::HEADSET),
            Self::CalibrateSensors => Action::Setup(Request::stage(Stage::Sensors)),
            Self::OpenSettings => Action::Tab(Tab::Settings),
            Self::PairControllers => Action::Pair,
        }
    }
}

/// One line of the "What to do" card: how pressing it is, what to do, and the button that
/// does it.
pub type Alert = (Level, String, Option<Fix>);

const STOPPED: &str = "Tracking service is stopped.";

/// Everything that needs the user, most pressing first: problems before warnings before
/// notes, and within each, one a button fixes first, so the card's button always fits its
/// first line. `windows` is whether the Windows-only steps apply.
pub fn alerts(snap: &Snapshot, daemon: Daemon, windows: bool) -> Vec<Alert> {
    let status = snap.status.as_ref();
    let checks = snap
        .doctor
        .as_ref()
        .and_then(|d| d["checks"].as_array())
        .map_or(&[][..], Vec::as_slice);
    let radio = status.and(model::radio_problem(snap));
    let recalibrate = status.is_some_and(needs_calibration);
    let mut out: Vec<Alert> = Vec::new();
    match &snap.status_error {
        Some(error) if error.down => {
            out.push((Level::Bad, STOPPED.into(), Some(Fix::StartDaemon)));
        }
        Some(error) => out.push((Level::Bad, error.message.clone(), None)),
        None => {}
    }
    if let (Some(problem), Some(status)) = (radio, status) {
        out.push((Level::Bad, radio_advice(status, problem), radio_fix(status)));
    }
    if let Some(error) = &snap.doctor_error {
        out.push((Level::Warning, format!("Checks unavailable: {error}"), None));
    }
    let problems = snap
        .doctor
        .as_ref()
        .map(|doctor| model::problems(doctor, status))
        .unwrap_or_default();
    for (level, text) in problems {
        let check = checks.iter().find(|c| {
            c["detail"]
                .as_str()
                .is_some_and(|d| d.ends_with(text.as_str()))
        });
        let name = check.and_then(|c| c["name"].as_str()).unwrap_or("");
        let detail = check.and_then(|c| c["detail"].as_str()).unwrap_or("");
        let text = plain(&text);
        let fix = match name {
            _ if out.iter().any(|(_, said, _)| *said == text) => continue,
            // Said from the live status instead.
            "headset" | "headset_usb" if radio.is_some() => continue,
            "headset" | "headset_alignment" if level == Level::Warning => continue,
            "radio_slots" => continue,
            "daemon" => (daemon == Daemon::Stopped).then_some(Fix::StartDaemon),
            _ if detail.starts_with("todo: ") => Some(Fix::OpenSetup),
            // The installer helps a sensor only when it lacks a driver it can bind, not when
            // none is plugged in or one is merely not ready.
            "driver_assets" | "input_profile" if windows && level == Level::Bad => {
                Some(Fix::FinishWindowsSetup)
            }
            "sensor_drivers" if windows && detail.contains("the WinUSB driver") => {
                Some(Fix::FinishWindowsSetup)
            }
            "sensor_poses" if recalibrate => Some(Fix::CalibrateSensors),
            _ => None,
        };
        out.push((level, text, fix));
    }
    if let Some(status) = status {
        for (name, text) in alignment_warnings(status) {
            if name != "Waiting for base" {
                out.push((Level::Warning, text, Some(Fix::LineUpHeadset)));
            }
        }
        if recalibrate
            && !out
                .iter()
                .any(|a| matches!(a.2, Some(Fix::CalibrateSensors | Fix::OpenSetup)))
        {
            out.push((
                Level::Warning,
                "A sensor is left out of tracking until the sensors are calibrated again.".into(),
                Some(Fix::CalibrateSensors),
            ));
        }
        if let Some(faults) = model::radio_faults(status).filter(|n| *n > 0) {
            out.push((
                Level::Warning,
                format!(
                    "FreeTouch dongle recovered from {faults} radio fault{}. Replug the dongle if this keeps rising.",
                    if faults == 1 { "" } else { "s" }
                ),
                None,
            ));
        }
        let colliding: Vec<String> = (0..2)
            .filter_map(|i| {
                let hand = &status["hands"][i];
                model::hand_slot_collision(hand).then(|| {
                    let name = if i == 0 { "left" } else { "right" };
                    match model::hand_slot(hand) {
                        Some(slot) => format!("{name} (slot {slot})"),
                        None => name.to_owned(),
                    }
                })
            })
            .collect();
        if !colliding.is_empty() {
            let colliding = colliding.join(" and ");
            out.push(if status["radio"]["slots_shared"] == true {
                (
                    Level::Warning,
                    format!(
                        "Two controllers are awake on the same FreeTouch dongle slot ({colliding}). The dongle has more controllers than its four slots, so some share one; tracking settles once one of them sleeps (~1 min)."
                    ),
                    None,
                )
            } else {
                (
                    Level::Warning,
                    format!(
                        "Two controllers are awake on the same FreeTouch dongle slot ({colliding}). Tracking settles once the spare sleeps (~1 min), or re-pair one so each gets its own slot."
                    ),
                    Some(Fix::PairControllers),
                )
            });
        }
    }
    out.sort_by_key(|(level, _, fix)| {
        let rank = match level {
            Level::Bad => 0,
            Level::Warning => 1,
            _ => 2,
        };
        (rank, fix.is_none())
    });
    out
}

/// Whether a sensor is out of tracking until the sensors are calibrated again.
fn needs_calibration(status: &Value) -> bool {
    status["sensors"].as_array().is_some_and(|sensors| {
        sensors
            .iter()
            .any(|s| s["pose"]["state"] == "given_up" || s["placed"].as_u64() == Some(0))
    })
}

/// The doctor's advice in the window's words, which name buttons rather than commands.
fn plain(text: &str) -> String {
    if text.starts_with("cv1touchd isn't running") {
        return STOPPED.into();
    }
    let text = text
        .replace(" (or run cv1touch setup)", "")
        .replace("Run cv1touch setup", "Open Set up…")
        .replace("run cv1touch setup", "open Set up…");
    let mut out = if text.starts_with("cv1touch") {
        text
    } else {
        let mut chars = text.chars();
        let first: String = chars
            .next()
            .map(|c| c.to_uppercase().collect())
            .unwrap_or_default();
        first + chars.as_str()
    };
    if !out.ends_with(['.', '!', '?', '…']) {
        out.push('.');
    }
    out
}

/// What to do when no controller radio can be used, for `model::radio_problem`'s `problem`.
fn radio_advice(status: &Value, problem: &str) -> String {
    let mut text = match (problem, model::radio_dongle_error(status), status["rift"]["error"].as_str()) {
        ("Dongle unplugged", ..) => "The FreeTouch dongle is not plugged in. Plug it in, or choose another controller radio.".into(),
        ("Dongle unavailable", Some(error), _) => format!("The FreeTouch dongle could not be opened: {error}"),
        ("Dongle unavailable", ..) => "The FreeTouch dongle could not be opened. Unplug it and plug it in again.".into(),
        ("No controller radio", ..) => "No controller radio is plugged in. Plug in the Rift CV1 headset or a FreeTouch dongle.".into(),
        ("Headset unplugged", ..) => "The Rift CV1 headset is not plugged in. Plug in its USB cable.".into(),
        (_, _, Some(error)) => format!("The Rift CV1 headset could not be opened: {error}."),
        _ => "The Rift CV1 headset could not be opened. Unplug it and plug it in again.".into(),
    };
    if problem.starts_with("Headset") && model::radio_detected(status) == Some((false, true)) {
        text += " Or choose the FreeTouch dongle that is plugged in as the controller radio.";
    }
    text
}

/// Settings' radio choice, when choosing another radio there would help.
fn radio_fix(status: &Value) -> Option<Fix> {
    let only_dongle = model::radio_detected(status) == Some((false, true));
    match model::effective_radio_mode(status) {
        Some("dongle") => Some(Fix::OpenSettings),
        Some("headset") if only_dongle => Some(Fix::OpenSettings),
        _ => None,
    }
}

/// The status icon in each colour, for the header.
pub struct Icons([egui::TextureHandle; 3]);

impl Icons {
    pub fn load(ctx: &egui::Context) -> Self {
        Self([Tint::Ready, Tint::Warning, Tint::Stopped].map(|tint| {
            let rgba = icon::rgba(tint, 64);
            ctx.load_texture(
                format!("icon-{tint:?}"),
                egui::ColorImage::from_rgba_unmultiplied([64, 64], &rgba),
                egui::TextureOptions::LINEAR,
            )
        }))
    }

    fn get(&self, tint: Tint) -> &egui::TextureHandle {
        &self.0[tint as usize]
    }
}

/// Everything one frame of the window shows.
pub struct View<'a> {
    pub snap: &'a Snapshot,
    pub config: &'a ConfigStats,
    pub daemon: Daemon,
    pub notice: Option<&'a (Level, String)>,
    pub icons: &'a Icons,
    pub report: Option<&'a ReportState>,
    pub local: &'a Local,
}

/// What one frame did: the button pressed, the icon's tint, and the tab's content and
/// visible heights.
pub struct Drawn {
    pub action: Option<Action>,
    pub tint: Tint,
    pub content: (f32, f32),
}

struct Pending {
    action: ServiceAction,
    done: Option<Instant>,
}

/// How long a finished service command may take to show in the status.
const CONFIRM: Duration = Duration::from_secs(15);

/// The window size last asked for, and whether the user has since sized it themselves.
struct Fit {
    requested: egui::Vec2,
    at: Instant,
    by_user: bool,
}

/// How long a requested size may take to apply before a different size counts as the user's.
const SETTLE: Duration = Duration::from_millis(500);

struct App {
    client: Client,
    snapshot: Snapshot,
    config: ConfigStats,
    tab: Tab,
    icons: Icons,
    pending: Option<Pending>,
    notice: Option<(Level, String)>,
    status_at: Option<Instant>,
    doctor_at: Option<Instant>,
    action_tx: std::sync::mpsc::Sender<Result<(), String>>,
    action_rx: std::sync::mpsc::Receiver<Result<(), String>>,
    report: Option<ReportState>,
    local: Local,
    done_tx: std::sync::mpsc::Sender<Done>,
    done_rx: std::sync::mpsc::Receiver<Done>,
    tint: Tint,
    fit: Fit,
}

/// A background command's result.
enum Done {
    Report(Result<Saved, String>),
    Finish(Finish),
    Tilt(Result<(), String>),
    Sleep(Result<(), String>),
    Radio(Result<(), String>),
    Desktop(Result<(), String>),
}

fn finish_notice(finish: &Finish) -> (Level, String) {
    match (&finish.error, finish.remaining.first()) {
        (Some(error), _) => (
            Level::Bad,
            format!("Driver & SteamVR setup failed: {error}"),
        ),
        (None, Some(first)) => (
            if finish.reboot_needed && finish.remaining.len() == 1 {
                Level::Warning
            } else {
                Level::Bad
            },
            first.clone(),
        ),
        (None, None) if finish.ok => (Level::Good, "Driver & SteamVR setup finished.".into()),
        (None, None) => (
            Level::Bad,
            "Driver & SteamVR setup did not complete.".into(),
        ),
    }
}

impl App {
    fn receive(&mut self) {
        while let Ok(done) = self.done_rx.try_recv() {
            let local = &mut self.local;
            match done {
                Done::Report(result) => {
                    self.report = Some(match result {
                        Ok(saved) => ReportState::Saved(saved),
                        Err(error) => ReportState::Failed(error),
                    })
                }
                Done::Finish(finish) => {
                    self.notice = Some(finish_notice(&finish));
                    local.finish = Some(Some(finish));
                    self.client.refresh();
                }
                Done::Tilt(result) => {
                    if let Err(error) = result {
                        local.tilt = None;
                        local.message = Some((Level::Bad, error));
                    }
                    self.client.poll();
                }
                Done::Sleep(result) => {
                    if let Err(error) = result {
                        local.sleep = None;
                        local.message = Some((Level::Bad, error));
                    }
                    self.client.poll();
                }
                Done::Radio(result) => {
                    if let Err(error) = &result {
                        local.message = Some((Level::Bad, error.clone()));
                    }
                    // With the daemon stopped the CLI saved the choice: show the saved file.
                    if result.is_err() || self.snapshot.status.is_none() {
                        local.radio = None;
                        self.config.settings = ConfigStats::load().settings;
                    }
                    self.client.poll();
                }
                Done::Desktop(result) => {
                    local.desktop = settings_tab::desktop_installed();
                    if let Err(error) = result {
                        local.message = Some((Level::Bad, error));
                    }
                }
            }
        }
        while let Ok(result) = self.action_rx.try_recv() {
            match (result, &mut self.pending) {
                (Ok(()), Some(pending)) => {
                    pending.done = Some(Instant::now());
                    self.client.poll();
                }
                (Err(error), pending) => {
                    let label = pending
                        .as_ref()
                        .map_or("Service action", |p| p.action.label());
                    self.notice = Some((Level::Bad, format!("{label} failed: {error}")));
                    *pending = None;
                }
                (Ok(()), None) => {}
            }
        }
        if let Some((result, at)) = self.client.status.take() {
            self.status_at = Some(at);
            self.local.confirm(result.as_ref().ok());
            self.snapshot.status(result, at);
            if self.snapshot.doctor_outdated() {
                self.snapshot.doctor = None;
                self.doctor_at = None;
                self.client.refresh();
            }
            if let Some(Pending {
                action,
                done: Some(done),
            }) = self.pending
            {
                if at > done && confirmed(action, &self.snapshot) {
                    self.pending = None;
                }
            }
        }
        if let Some((config, result)) = self.client.doctor.take() {
            self.config = config;
            self.doctor_at = Some(Instant::now());
            self.snapshot.doctor(result);
        }
        let now = Instant::now();
        if let Some(Pending {
            action,
            done: Some(done),
        }) = self.pending
        {
            if now.saturating_duration_since(done) >= CONFIRM {
                self.pending = None;
                self.notice = Some((
                    Level::Warning,
                    format!(
                        "{} finished, but the status did not confirm it within {} s",
                        action.label(),
                        CONFIRM.as_secs()
                    ),
                ));
            }
        }
        if self
            .status_at
            .is_some_and(|at| now.saturating_duration_since(at).as_secs() >= 6)
        {
            self.snapshot.status(Err("Status is stale".into()), now);
            self.status_at = None;
        }
        if self
            .doctor_at
            .is_some_and(|at| now.saturating_duration_since(at).as_secs() >= 45)
        {
            self.snapshot.doctor(Err("Checks are stale".into()));
            self.doctor_at = None;
        }
    }

    /// Runs `work` off the GUI thread and receives its result as `done`.
    fn background<T: Send + 'static>(
        &self,
        work: impl FnOnce() -> T + Send + 'static,
        done: impl FnOnce(T) -> Done + Send + 'static,
        ctx: &egui::Context,
    ) {
        let tx = self.done_tx.clone();
        let ctx = ctx.clone();
        actions::background(work, move |result| {
            let _ = tx.send(done(result));
            ctx.request_repaint();
        });
    }

    fn act(&mut self, action: Action, ctx: &egui::Context) {
        if matches!(
            action,
            Action::Service(_) | Action::Setup(_) | Action::Sensors | Action::Pair
        ) {
            self.notice = None;
        }
        let started = match action {
            Action::Service(service) => {
                let tx = self.action_tx.clone();
                let ctx = ctx.clone();
                let result = actions::control(service, move |result| {
                    let _ = tx.send(result.map_err(|e| e.to_string()));
                    ctx.request_repaint();
                });
                if result.is_ok() {
                    self.pending = Some(Pending {
                        action: service,
                        done: None,
                    });
                }
                result
            }
            Action::Setup(request) => crate::tray::show_setup(request),
            Action::Pair => crate::tray::show(crate::tray::Kind::Pair),
            Action::Sensors => crate::tray::show(crate::tray::Kind::Sensors),
            Action::Report => {
                if self.report != Some(ReportState::Saving) {
                    self.report = Some(ReportState::Saving);
                    self.background(actions::report, Done::Report, ctx);
                }
                Ok(())
            }
            Action::OpenFolder => match &self.report {
                Some(ReportState::Saved(saved)) => actions::open_folder(&saved.path),
                _ => Ok(()),
            },
            Action::DismissReport => {
                self.report = None;
                Ok(())
            }
            Action::Tab(tab) => {
                self.tab = tab;
                Ok(())
            }
            Action::FinishSetup => {
                if self.local.finish != Some(None) {
                    self.local.finish = Some(None);
                    self.notice = Some((Level::Quiet, "Finishing driver & SteamVR setup…".into()));
                    self.background(actions::finish_setup, Done::Finish, ctx);
                }
                Ok(())
            }
            Action::Tilt(deg) => {
                self.local.message = None;
                self.local.tilt = Some((deg, Instant::now()));
                self.background(move || actions::set_tilt(deg), Done::Tilt, ctx);
                Ok(())
            }
            Action::Sleep(from, to) => {
                if let Some(line) = from.command(to) {
                    self.local.message = None;
                    self.local.sleep = Some((to, Instant::now()));
                    self.background(move || actions::set_sleep(&line), Done::Sleep, ctx);
                }
                Ok(())
            }
            Action::Radio(mode) => {
                self.local.message = None;
                self.local.radio = Some((mode, Instant::now()));
                self.background(move || actions::set_radio_mode(mode), Done::Radio, ctx);
                Ok(())
            }
            Action::Autostart(on) => {
                self.local.message = settings_tab::autostart::set(on)
                    .err()
                    .map(|e| (Level::Bad, format!("Could not change start at login: {e}")));
                self.local.autostart = settings_tab::autostart::enabled();
                Ok(())
            }
            Action::Desktop(on) => {
                self.local.message = None;
                self.background(move || settings_tab::set_desktop(on), Done::Desktop, ctx);
                Ok(())
            }
        };
        if let Err(error) = started {
            self.notice = Some((Level::Bad, format!("Could not start that: {error}")));
        }
    }
}

/// Whether status polling should run: while the window is visible, or while a
/// service action still awaits confirmation so it can finish before its timeout.
fn polls(hidden: bool, pending: Option<&Pending>) -> bool {
    !hidden || pending.is_some()
}

/// Whether the platform reports the window minimized or fully covered.
pub fn hidden(ctx: &egui::Context) -> bool {
    ctx.input(|i| {
        let viewport = i.viewport();
        viewport.minimized == Some(true) || viewport.occluded == Some(true)
    })
}

/// Whether the status shows a finished service action's effect.
fn confirmed(action: ServiceAction, snap: &Snapshot) -> bool {
    match action {
        ServiceAction::Start | ServiceAction::Restart => snap.status.is_some(),
        ServiceAction::Stop => snap.status_error.as_ref().is_some_and(|e| e.down),
    }
}

impl eframe::App for App {
    fn logic(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        self.client
            .set_shown(polls(hidden(ctx), self.pending.as_ref()));
        self.receive();
    }

    fn ui(&mut self, ui: &mut Ui, _frame: &mut eframe::Frame) {
        ui.ctx().request_repaint_after(Duration::from_secs(1));
        let view = View {
            snap: &self.snapshot,
            config: &self.config,
            daemon: Daemon::from(&self.snapshot, self.pending.as_ref().map(|p| p.action)),
            notice: self.notice.as_ref(),
            icons: &self.icons,
            report: self.report.as_ref(),
            local: &self.local,
        };
        let checking = view.daemon == Daemon::Checking;
        let drawn = draw(ui, &view, &mut self.tab);
        let ctx = ui.ctx().clone();
        if drawn.tint != self.tint {
            // Windows and X11 show this icon; Wayland takes the desktop entry's.
            self.tint = drawn.tint;
            ctx.send_viewport_cmd(egui::ViewportCommand::Icon(Some(
                icon_data(self.tint).into(),
            )));
        }
        if !checking {
            self.fit(&ctx, drawn.content);
        }
        if let Some(action) = drawn.action {
            self.act(action, &ctx);
        }
    }
}

impl App {
    /// Sizes the window to its overview, and taller for Stats, until the user sizes it.
    fn fit(&mut self, ctx: &egui::Context, content: (f32, f32)) {
        let size = window_size(ctx);
        let now = Instant::now();
        if self.fit.by_user || now.saturating_duration_since(self.fit.at) < SETTLE {
            return;
        }
        if (size - self.fit.requested).abs().max_elem() > 6.0 {
            self.fit.by_user = true;
            return;
        }
        let height = match self.tab {
            Tab::Overview => fit_height(size.y, content),
            Tab::Stats | Tab::Settings => size.y.max(TALL_HEIGHT),
        };
        if (height - size.y).abs() > 6.0 {
            let requested = egui::vec2(size.x, height);
            ctx.send_viewport_cmd(egui::ViewportCommand::InnerSize(requested));
            self.fit = Fit {
                requested,
                at: now,
                by_user: false,
            };
        }
    }
}

/// The window's size: its content rect, which unlike the viewport's inner rect is also known on
/// Wayland.
fn window_size(ctx: &egui::Context) -> egui::Vec2 {
    ctx.content_rect().size()
}

pub(crate) fn icon_data(tint: Tint) -> egui::IconData {
    egui::IconData {
        rgba: icon::rgba(tint, 64),
        width: 64,
        height: 64,
    }
}

/// The icon's tint for the headline's level: grey while nothing is known or the daemon is
/// stopped, as in the tray.
fn tint(snap: &Snapshot, level: Level) -> Tint {
    match level {
        Level::Good => Tint::Ready,
        Level::Bad if snap.status_error.as_ref().is_some_and(|e| e.down) => Tint::Stopped,
        Level::Warning | Level::Bad => Tint::Warning,
        Level::Quiet => Tint::Stopped,
    }
}

/// The headline and its level, which agree with the first of `alerts`.
fn headline(snap: &Snapshot, alerts: &[Alert]) -> (&'static str, Level) {
    let first = alerts.first().map(|a| a.0);
    if let Some(error) = &snap.status_error {
        if error.down {
            ("Daemon stopped", Level::Bad)
        } else {
            ("Daemon not responding", Level::Bad)
        }
    } else if snap.status.is_none() {
        ("Checking…", Level::Quiet)
    } else if let Some(headset) = model::radio_problem(snap) {
        (headset, Level::Bad)
    } else if first == Some(Level::Bad) {
        ("Needs attention", Level::Bad)
    } else if alerts.iter().any(|a| a.2 == Some(Fix::OpenSetup)) {
        ("Not set up yet", Level::Warning)
    } else if first == Some(Level::Warning) {
        ("Needs attention", Level::Warning)
    } else if snap.doctor.is_none() {
        ("Checking setup…", Level::Quiet)
    } else if snap
        .status
        .as_ref()
        .is_some_and(|s| (0..2).any(|i| hand_state(s, i) == Some(model::NOT_PAIRED)))
    {
        ("Controllers not paired", Level::Warning)
    } else {
        match live_level(snap) {
            Level::Good => ("Ready to play", Level::Good),
            Level::Quiet => ("Checking tracking…", Level::Quiet),
            _ => ("Needs attention", Level::Warning),
        }
    }
}

fn live_level(snap: &Snapshot) -> Level {
    let Some(status) = &snap.status else {
        return Level::Quiet;
    };
    match status["engine_ready"].as_bool() {
        Some(false) => return Level::Warning,
        None => return Level::Quiet,
        Some(true) => {}
    }
    let Some(sensors) = status["sensors"].as_array() else {
        return Level::Quiet;
    };
    if sensors.is_empty() {
        return Level::Warning;
    }
    let Some(hands) = status["hands"].as_array() else {
        return Level::Quiet;
    };
    if hands.len() != 2 {
        return Level::Quiet;
    }
    let mut unknown = false;
    for hand in hands {
        match hand["flags"].as_u64() {
            Some(flags) if matches!(model::controller(flags).2, Level::Good | Level::Quiet) => {}
            Some(_) => return Level::Warning,
            None => unknown = true,
        }
    }
    for sensor in sensors {
        if sensor["placed"].as_u64().is_none() {
            unknown = true;
            continue;
        }
        match sensor_state(snap, sensor).2 {
            Level::Bad | Level::Warning => return Level::Warning,
            Level::Quiet => unknown = true,
            Level::Good => {}
        }
    }
    if unknown {
        Level::Quiet
    } else {
        Level::Good
    }
}

fn key(sensor: &Value) -> String {
    sensor["serial"].as_str().unwrap_or("").to_ascii_uppercase()
}

fn sensor_state(snap: &Snapshot, sensor: &Value) -> (&'static str, &'static str, Level) {
    let key = key(sensor);
    model::sensor(
        sensor,
        snap.rates.get(&key).copied(),
        snap.video_rates.get(&key).copied(),
    )
}

/// The alignment notes that need the user, from the live status.
fn alignment_warnings(status: &Value) -> Vec<(&'static str, String)> {
    let alignment = &status["alignment"];
    let mut out = Vec::new();
    if alignment["headset"] == "other" {
        out.push((
            "Other headset",
            "SteamVR is using a different headset than the one cv1touch was aligned with. Run Align controllers to headset to realign.".to_owned(),
        ));
    } else if alignment["headset"] == "universe_changed" {
        out.push((
            "Tracking space changed",
            "SteamVR started a new tracking space for this headset, so the controllers may appear offset from your hands. Align controllers to headset if they do not line up.".to_owned(),
        ));
    }
    if let Some(base) = alignment["unmeasured_base"].as_str() {
        out.push((
            "Base not measured",
            format!("SteamVR is tracking from base station {base}, which Headset alignment did not measure. Run Align controllers to headset to measure it."),
        ));
    }
    if let Some(base) = alignment["base_pin"]["waiting_for"].as_str() {
        out.push((
            "Waiting for base",
            format!("Waiting for SteamVR to see base station {base}."),
        ));
    }
    out
}

pub fn draw(ui: &mut Ui, view: &View, tab: &mut Tab) -> Drawn {
    let alerts = alerts(view.snap, view.daemon, cfg!(windows));
    let headline = headline(view.snap, &alerts);
    let mut action = None;
    egui::Panel::top("header")
        .frame(egui::Frame::side_top_panel(ui.style()).inner_margin(egui::Margin::symmetric(12, 8)))
        .show(ui, |ui| header(ui, view, headline, tab));
    egui::Panel::bottom("footer")
        .frame(egui::Frame::side_top_panel(ui.style()).inner_margin(egui::Margin::symmetric(12, 8)))
        .show(ui, |ui| footer(ui, view, &mut action));
    let content = egui::CentralPanel::default()
        .show(ui, |ui| {
            let scroll = egui::ScrollArea::vertical()
                .auto_shrink([false, false])
                .show(ui, |ui| match tab {
                    Tab::Overview => overview_tab(ui, view, &alerts, &mut action),
                    Tab::Stats => stats::tab(ui, view),
                    Tab::Settings => settings_tab::tab(ui, view, &mut action),
                });
            (scroll.content_size.y, scroll.inner_rect.height())
        })
        .inner;
    Drawn {
        action,
        tint: tint(view.snap, headline.1),
        content,
    }
}

fn header(ui: &mut Ui, view: &View, (text, level): (&str, Level), tab: &mut Tab) {
    let size = egui::vec2(ui.available_width(), 40.0);
    let layout = egui::Layout::right_to_left(egui::Align::Center);
    // The tabs first, so that the headline and subtitle shorten to the room left of them.
    ui.allocate_ui_with_layout(size, layout, |ui| {
        egui::Frame::new()
            .fill(ui.visuals().extreme_bg_color)
            .corner_radius(8)
            .inner_margin(egui::Margin::same(3))
            .show(ui, |ui| {
                ui.spacing_mut().item_spacing.x = 2.0;
                // Right to left: add the tabs in reverse so they read left to right.
                for (value, label) in Tab::ALL.iter().rev() {
                    let mut text = RichText::new(*label).size(14.0);
                    if tab == value {
                        text = text.color(ui.visuals().strong_text_color());
                    }
                    ui.selectable_value(tab, *value, text);
                }
            });
        ui.with_layout(egui::Layout::left_to_right(egui::Align::Center), |ui| {
            ui.add(egui::Image::new((
                view.icons.get(tint(view.snap, level)).id(),
                egui::vec2(32.0, 32.0),
            )));
            ui.vertical(|ui| {
                ui.spacing_mut().item_spacing.y = 0.0;
                let headline = RichText::new(text).size(18.0).strong();
                ui.add(egui::Label::new(headline.color(color(ui, level))).truncate());
                let subtitle = ui.add(egui::Label::new(weak(subtitle(view))).truncate());
                if let Some(tip) = view.snap.status.as_ref().and_then(radio_tip) {
                    subtitle.on_hover_text(tip);
                }
            });
        });
    });
}

fn subtitle(view: &View) -> String {
    let state = match (&view.snap.status, view.daemon) {
        (_, Daemon::Busy(action)) => action.progress().to_owned(),
        (Some(status), _) => match model::radio_kind(status) {
            Some("headset") => "Daemon running · via Rift headset".to_owned(),
            Some("freetouch") => "Daemon running · via FreeTouch dongle".to_owned(),
            _ => "Daemon running".to_owned(),
        },
        (None, Daemon::Stopped) => "Daemon stopped".to_owned(),
        (None, Daemon::Running) => "Daemon not answering".to_owned(),
        (None, _) => "Looking for daemon".to_owned(),
    };
    format!("{VERSION} · {state}")
}

/// The controller radio's details, for the subtitle's tooltip; None from a daemon that does
/// not report its radio.
fn radio_tip(status: &Value) -> Option<String> {
    if !status["radio"].is_object() {
        return None;
    }
    let mut tip = format!(
        "Controller radio: {}",
        model::radio_name(status).unwrap_or("none in use")
    );
    if let Some(firmware) = model::radio_firmware(status) {
        tip += &format!(", firmware {firmware}");
        if model::radio_firmware_newer(status) {
            tip += " (newer than cv1touch was tested with)";
        }
    }
    if let Some(mode) = model::effective_radio_mode(status) {
        tip += &format!("\nRadio choice: {}", model::radio_mode_label(mode));
        if model::radio_mode_override(status).is_some() {
            tip += " (set by CV1TOUCH_RADIO)";
        }
    }
    Some(tip)
}

/// The saved report's banner above the footer's buttons.
fn report_banner(ui: &mut Ui, report: &ReportState, action: &mut Option<Action>) {
    let (level, text) = match report {
        ReportState::Saving => {
            ui.horizontal(|ui| {
                ui.add(egui::Spinner::new());
                ui.label("Saving diagnostic report…");
            });
            return;
        }
        ReportState::Saved(saved) => (Level::Good, saved.summary()),
        ReportState::Failed(error) => (Level::Bad, format!("Could not save the report: {error}")),
    };
    let tint = color(ui, level);
    egui::Frame::new()
        .fill(tint.gamma_multiply(0.12))
        .corner_radius(6)
        .inner_margin(egui::Margin::symmetric(8, 4))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            let saved = matches!(report, ReportState::Saved(_));
            let height = ui.text_style_height(&egui::TextStyle::Body)
                + if saved {
                    ui.text_style_height(&egui::TextStyle::Small)
                } else {
                    0.0
                };
            let size = egui::vec2(ui.available_width(), height);
            let layout = egui::Layout::right_to_left(egui::Align::Center);
            // The buttons first, so that the text shortens to the room left of them.
            ui.allocate_ui_with_layout(size, layout, |ui| {
                if ui
                    .small_button("×")
                    .on_hover_text("Dismiss this message")
                    .clicked()
                {
                    *action = Some(Action::DismissReport);
                }
                if saved
                    && ui
                        .button("Open folder")
                        .on_hover_text("Show the report in your file manager")
                        .clicked()
                {
                    *action = Some(Action::OpenFolder);
                }
                ui.with_layout(egui::Layout::left_to_right(egui::Align::Center), |ui| {
                    dot(ui, level);
                    ui.vertical(|ui| {
                        ui.spacing_mut().item_spacing.y = 0.0;
                        let label = RichText::new(&text).color(tint);
                        let label = ui.add(egui::Label::new(label).truncate());
                        if let ReportState::Saved(saved) = report {
                            label.on_hover_text(saved.path.display().to_string());
                            let note =
                                weak("Contains calibration and logs; review before sharing.");
                            ui.add(egui::Label::new(note).truncate())
                                .on_hover_text(&saved.notice);
                        }
                    });
                });
            });
        });
}

fn footer(ui: &mut Ui, view: &View, action: &mut Option<Action>) {
    if let Some(report) = view.report {
        report_banner(ui, report, action);
    }
    if let Some((level, text)) = view.notice {
        ui.horizontal(|ui| {
            dot(ui, *level);
            ui.add(egui::Label::new(RichText::new(text).color(color(ui, *level))).wrap());
        });
    }
    let fitted = ui.horizontal(|ui| {
        match view.daemon {
            Daemon::Checking => {
                ui.add_enabled(false, egui::Button::new("Checking daemon…"));
            }
            Daemon::Busy(service) => {
                ui.add(egui::Spinner::new());
                ui.label(service.progress());
            }
            daemon => {
                for service in [
                    ServiceAction::Start,
                    ServiceAction::Restart,
                    ServiceAction::Stop,
                ] {
                    if daemon.allows(service)
                        && ui
                            .button(service.label())
                            .on_hover_text(service.tooltip())
                            .clicked()
                    {
                        *action = Some(Action::Service(service));
                    }
                }
            }
        }
        // The tools go on a row of their own when they do not fit beside the service buttons.
        let fits = ui.available_width() >= tools_width(ui);
        if fits {
            tools(ui, view, action);
        }
        fits
    });
    if !fitted.inner {
        ui.horizontal(|ui| tools(ui, view, action));
    }
}

const TOOLS: [&str; 3] = ["Save report", "Set up…", "Sensor views"];

fn tools_width(ui: &Ui) -> f32 {
    let spacing = ui.spacing();
    TOOLS
        .iter()
        .map(|label| {
            let text = egui::WidgetText::from(*label).into_galley(
                ui,
                Some(egui::TextWrapMode::Extend),
                f32::INFINITY,
                egui::TextStyle::Button,
            );
            text.size().x + 2.0 * spacing.button_padding.x + spacing.item_spacing.x
        })
        .sum()
}

/// The footer's buttons at the right edge.
fn tools(ui: &mut Ui, view: &View, action: &mut Option<Action>) {
    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
        let saving = view.report == Some(&ReportState::Saving);
        for (label, value, tip, enabled) in [
            (
                TOOLS[0],
                Action::Report,
                "Save one zip file with cv1touch's logs, settings and status, for someone helping you. Nothing is sent anywhere.",
                !saving,
            ),
            (
                TOOLS[1],
                Action::Setup(Request::default()),
                "Open the guided setup: Sensor positions, Floor level, Controller model, Buttons and sticks, and Headset alignment.",
                true,
            ),
            (
                TOOLS[2],
                Action::Sensors,
                "Show what each sensor sees, live, to aim the sensors and check that they see the controllers.",
                true,
            ),
        ] {
            if ui
                .add_enabled(enabled, egui::Button::new(label))
                .on_hover_text(tip)
                .clicked()
            {
                *action = Some(value);
            }
        }
    });
}

fn overview_tab(ui: &mut Ui, view: &View, alerts: &[Alert], action: &mut Option<Action>) {
    let snap = view.snap;
    if let Some((level, text, fix)) = alerts.first() {
        let level = *level;
        let tint = color(ui, level);
        egui::Frame::new()
            .fill(tint.gamma_multiply(0.14))
            .stroke(egui::Stroke::new(1.0, tint.gamma_multiply(0.6)))
            .corner_radius(8)
            .inner_margin(egui::Margin::symmetric(12, 8))
            .show(ui, |ui| {
                ui.set_width(ui.available_width());
                let id = ui.make_persistent_id("more-problems");
                let mut more = ui.data(|d| d.get_temp(id).unwrap_or(false));
                ui.horizontal(|ui| {
                    dot(ui, level);
                    ui.label(RichText::new("What to do").strong().color(tint));
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if let Some(fix) = *fix {
                            let running =
                                fix == Fix::FinishWindowsSetup && view.local.finish == Some(None);
                            if ui
                                .add_enabled(!running, egui::Button::new(fix.label()).small())
                                .on_hover_text(fix.tooltip())
                                .clicked()
                            {
                                *action = Some(fix.action());
                            }
                        }
                        if alerts.len() > 1 {
                            let label = if more {
                                "Show less".to_owned()
                            } else {
                                format!("{} more", alerts.len() - 1)
                            };
                            if ui.link(RichText::new(label).small()).clicked() {
                                more = !more;
                                ui.data_mut(|d| d.insert_temp(id, more));
                            }
                        }
                    });
                });
                ui.label(text);
                if more {
                    for (level, text, _) in &alerts[1..] {
                        ui.horizontal_wrapped(|ui| {
                            dot(ui, *level);
                            ui.label(text);
                        });
                    }
                }
            });
    }
    match &snap.status {
        Some(status) => {
            ui.columns(2, |columns| {
                for (i, ui) in columns.iter_mut().enumerate() {
                    controller_card(ui, snap, status, i, action);
                }
            });
            sensors_card(ui, snap, status);
        }
        None => {
            card(ui, |ui| {
                title(ui, "Controllers and sensors");
                ui.label(
                    RichText::new(match view.daemon {
                        Daemon::Stopped => {
                            "No live status while the daemon is stopped. Start it below."
                        }
                        Daemon::Checking => "Waiting for the first status…",
                        _ => "No live status from the daemon right now.",
                    })
                    .weak(),
                );
            });
        }
    }
    calibration_card(ui, view);
}

/// The state of hand `i`, as its controller card shows it.
fn hand_state(status: &Value, i: usize) -> Option<(&'static str, &'static str, Level)> {
    model::hand_state(&status["hands"][i], status, status["mode"] == "calibrated")
}

fn controller_card(
    ui: &mut Ui,
    snap: &Snapshot,
    status: &Value,
    i: usize,
    action: &mut Option<Action>,
) {
    let name = if i == 0 { "Left" } else { "Right" };
    let hand = &status["hands"][i];
    let flags = hand["flags"].as_u64();
    let (state, hint, level) =
        hand_state(status, i).unwrap_or(("Unknown", "No status yet.", Level::Quiet));
    let asleep = flags.is_some_and(|f| f & 1 == 0 || f & 16 != 0);
    card(ui, |ui| {
        ui.horizontal(|ui| {
            dot(ui, level);
            ui.label(RichText::new(name).strong());
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.label(RichText::new(state).color(color(ui, level)));
                // The rate and loss shorten to the room the state leaves them.
                let rate = snap.hand_rates[i].map(|r| format!("{r:.0} Hz"));
                let loss = hand["radio_lost_percent"].as_f64();
                let meta = [rate, loss.map(|l| format!("{l:.1}% loss"))]
                    .into_iter()
                    .flatten()
                    .collect::<Vec<_>>()
                    .join(" · ");
                if !asleep && !meta.is_empty() {
                    let text = weak(meta);
                    let text = if loss.is_some_and(|l| l > 20.0) {
                        text.color(color(ui, Level::Warning))
                    } else {
                        text
                    };
                    ui.with_layout(egui::Layout::left_to_right(egui::Align::Center), |ui| {
                        ui.add(egui::Label::new(text).truncate());
                    });
                }
            });
        });
        // One row as tall for the battery as for the hint, so both cards match.
        let row = egui::vec2(ui.available_width(), ui.spacing().interact_size.y);
        let layout = egui::Layout::left_to_right(egui::Align::Center);
        ui.allocate_ui_with_layout(row, layout, |ui| {
            ui.set_min_height(row.y);
            match hand["battery_percent"]
                .as_i64()
                .filter(|v| (0..=100).contains(v) && !asleep)
            {
                Some(battery) => {
                    ui.label(weak("Battery"));
                    let fill = color(
                        ui,
                        if battery <= 15 {
                            Level::Warning
                        } else {
                            Level::Good
                        },
                    );
                    ui.scope(|ui| {
                        ui.visuals_mut().extreme_bg_color = if ui.visuals().dark_mode {
                            Color32::from_gray(42)
                        } else {
                            Color32::from_gray(222)
                        };
                        ui.add(
                            egui::ProgressBar::new(battery as f32 / 100.0)
                                .desired_width(ui.available_width() - 44.0)
                                .desired_height(8.0)
                                .corner_radius(4)
                                .fill(fill),
                        );
                    });
                    ui.label(mono(format!("{battery:>3}%")));
                }
                None => {
                    let pair = (state, hint, level) == model::NOT_PAIRED;
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if pair
                            && ui
                                .link(RichText::new("Pair…").small())
                                .on_hover_text("Pair a controller to this radio.")
                                .clicked()
                        {
                            *action = Some(Action::Pair);
                        }
                        ui.with_layout(egui::Layout::left_to_right(egui::Align::Center), |ui| {
                            ui.add(egui::Label::new(weak(hint)).truncate());
                        });
                    });
                }
            }
        });
    })
    .response
    .on_hover_text(hand_tooltip(hand, hint));
}

fn hand_tooltip(hand: &Value, hint: &str) -> String {
    let t = &hand["tracker"];
    let mut text = format!(
        "{hint}\nTracker: {} updates, {} acquisitions, {} wrong locks, {} refused",
        t["updates"], t["acquisitions"], t["wrong_locks"], t["refused"]
    );
    if let (Some(slot), Some(rssi)) = (model::hand_slot(hand), model::hand_rssi(hand)) {
        text += &format!("\nFreeTouch dongle slot {slot}, signal {rssi} dBm");
    }
    if let Some(bias) = vec3(&t["accel_bias"]) {
        text += &format!("\nAccelerometer bias: {:.3} m/s²", norm(bias));
    }
    text
}

fn vec3(value: &Value) -> Option<[f64; 3]> {
    let a = value.as_array()?;
    Some([
        a.first()?.as_f64()?,
        a.get(1)?.as_f64()?,
        a.get(2)?.as_f64()?,
    ])
}

fn norm(v: [f64; 3]) -> f64 {
    v.iter().map(|x| x * x).sum::<f64>().sqrt()
}

fn agreement_level(median_px: f64) -> Level {
    if median_px <= 0.35 {
        Level::Good
    } else if median_px <= 0.60 {
        Level::Warning
    } else {
        Level::Bad
    }
}

fn badge(ui: &mut Ui, level: Level, text: impl Into<String>) -> egui::Response {
    let tint = color(ui, level);
    egui::Frame::new()
        .fill(tint.gamma_multiply(0.16))
        .corner_radius(6)
        .inner_margin(egui::Margin::symmetric(6, 0))
        .show(ui, |ui| {
            ui.label(RichText::new(text.into()).monospace().color(tint))
        })
        .response
}

fn short_serial(serial: &str) -> String {
    let tail: String = serial
        .chars()
        .rev()
        .take(4)
        .collect::<Vec<_>>()
        .into_iter()
        .rev()
        .collect();
    format!("…{tail}")
}

/// The sensors table's name, rate and agreement widths; the status takes the rest.
const SENSOR_COLUMNS: [f32; 3] = [132.0, 72.0, 76.0];

/// One cell of the sensors table, `width` wide, its content from the right if `right`.
fn cell(ui: &mut Ui, width: f32, right: bool, add: impl FnOnce(&mut Ui)) -> egui::Response {
    let layout = if right {
        egui::Layout::right_to_left(egui::Align::Center)
    } else {
        egui::Layout::left_to_right(egui::Align::Center)
    };
    let size = egui::vec2(width, ui.spacing().interact_size.y);
    ui.allocate_ui_with_layout(size, layout, |ui| {
        ui.set_min_size(size);
        add(ui)
    })
    .response
}

/// One row of the sensors table: name and status from the left, rate and agreement at the
/// right edge.
fn sensor_row(
    ui: &mut Ui,
    name: impl FnOnce(&mut Ui),
    status: impl FnOnce(&mut Ui),
    rate: impl FnOnce(&mut Ui),
    agreement: impl FnOnce(&mut Ui),
) -> egui::Response {
    ui.horizontal(|ui| {
        let [name_w, rate_w, agreement_w] = SENSOR_COLUMNS;
        let gaps = 3.0 * ui.spacing().item_spacing.x;
        let status_w = (ui.available_width() - name_w - rate_w - agreement_w - gaps).max(0.0);
        let response = cell(ui, name_w, false, name);
        cell(ui, status_w, false, status);
        cell(ui, rate_w, true, rate);
        cell(ui, agreement_w, true, agreement);
        response
    })
    .inner
}

fn sensors_card(ui: &mut Ui, snap: &Snapshot, status: &Value) {
    card(ui, |ui| {
        ui.spacing_mut().item_spacing.y = 3.0;
        let sensors = status["sensors"].as_array().cloned().unwrap_or_default();
        let inactive = model::inactive_sensors(status);
        let none = sensors.is_empty() && inactive.is_empty();
        sensor_row(
            ui,
            |ui| title(ui, "Sensors"),
            |ui| {
                if !none {
                    ui.label(weak("Status"));
                }
            },
            |ui| {
                if !none {
                    ui.label(weak("Rate"));
                }
            },
            |ui| {
                if !none {
                    ui.label(weak("Agreement")).on_hover_text(
                        "How closely each sensor agrees with the others on the controllers' positions.",
                    );
                }
            },
        );
        if none {
            ui.label(RichText::new("No sensors found. Check that they are plugged in.").weak());
            return;
        }
        let name = |ui: &mut Ui, level: Level, n: usize, serial: &str| {
            dot(ui, level);
            ui.label(format!("Sensor {n}"));
            ui.label(weak(short_serial(serial)));
        };
        let status = |ui: &mut Ui, level: Level, state: &str, hint: &str| {
            let text = RichText::new(state).color(color(ui, level));
            ui.add(egui::Label::new(text).truncate())
                .on_hover_text(hint);
        };
        for (i, sensor) in sensors.iter().enumerate() {
            let serial = sensor["serial"].as_str().unwrap_or("unknown");
            let (state, hint, level) = sensor_state(snap, sensor);
            let fps = snap
                .rates
                .get(&key(sensor))
                .map_or("–".to_owned(), |r| format!("{r:.1} fps"));
            let a = &sensor["agreement"];
            sensor_row(
                ui,
                |ui| name(ui, level, i + 1, serial),
                |ui| status(ui, level, state, hint),
                |ui| {
                    ui.label(mono(fps));
                },
                |ui| match a["median_px"].as_f64() {
                    Some(median) => {
                        badge(ui, agreement_level(median), format!("{median:.2} px")).on_hover_text(format!(
                            "How closely this sensor agrees with the others on the controllers' positions.\nMedian {median:.2} px, bias {:.2} px over {} checks.\nOptical fixes: left {}, right {}",
                            a["bias_px"].as_f64().unwrap_or(f64::NAN),
                            a["checks"],
                            sensor["fixes"][0],
                            sensor["fixes"][1],
                        ));
                    }
                    None => {
                        ui.label(weak("–")).on_hover_text("No agreement checks yet.");
                    }
                },
            )
            .on_hover_text(format!("Serial {serial}"));
        }
        for (i, sensor) in inactive.iter().enumerate() {
            sensor_row(
                ui,
                |ui| name(ui, sensor.level, sensors.len() + i + 1, sensor.serial),
                |ui| status(ui, sensor.level, sensor.label, &sensor.detail),
                |ui| {
                    ui.label(weak("–"));
                },
                |ui| {
                    ui.label(weak("–"));
                },
            )
            .on_hover_text(format!("Serial {}", sensor.serial));
        }
    });
}

/// A "● name value" pill, sized before it is placed so that it wraps whole and reads left to
/// right in any layout.
fn chip(ui: &mut Ui, level: Level, name: &str, value: &str, tip: String) {
    let tint = color(ui, level);
    let galley = |text: RichText| {
        egui::WidgetText::from(text).into_galley(
            ui,
            Some(egui::TextWrapMode::Extend),
            f32::INFINITY,
            egui::TextStyle::Body,
        )
    };
    let mut texts = vec![galley(RichText::new(name).strong())];
    if !value.is_empty() {
        texts.push(galley(RichText::new(value).color(tint)));
    }
    let (pad, gap) = (egui::vec2(8.0, 3.0), 5.0);
    let width = texts.iter().map(|g| gap + g.size().x).sum::<f32>();
    let height = texts.iter().map(|g| g.size().y).fold(0.0, f32::max);
    let size = egui::vec2(2.0 * pad.x + 10.0 + width, 2.0 * pad.y + height);
    let (rect, response) = ui.allocate_exact_size(size, egui::Sense::hover());
    let visuals = ui.visuals();
    let painter = ui.painter();
    painter.rect(
        rect,
        12,
        visuals.extreme_bg_color,
        visuals.widgets.noninteractive.bg_stroke,
        egui::StrokeKind::Inside,
    );
    let mut x = rect.left() + pad.x;
    painter.circle_filled(egui::pos2(x + 5.0, rect.center().y), 4.5, tint);
    x += 10.0;
    for text in texts {
        x += gap;
        let width = text.size().x;
        let top = rect.center().y - text.size().y / 2.0;
        painter.galley(egui::pos2(x, top), text, visuals.text_color());
        x += width;
    }
    let label = format!("{name} {value}");
    response.widget_info(|| egui::WidgetInfo::labeled(egui::Role::Label, true, label.trim_end()));
    response.on_hover_text(tip);
}

fn calibration_card(ui: &mut Ui, view: &View) {
    let status = view.snap.status.as_ref();
    let config = view.config;
    card(ui, |ui| {
        ui.horizontal(|ui| {
            title(ui, "Calibration and alignment");
            // One chip for any alignment notes keeps the card one row of chips tall.
            let warnings = status.map(alignment_warnings).unwrap_or_default();
            if let Some((name, _)) = warnings.first() {
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let more = match warnings.len() {
                        1 => String::new(),
                        n => format!("+{}", n - 1),
                    };
                    let tip = warnings
                        .iter()
                        .map(|(_, tip)| tip.as_str())
                        .collect::<Vec<_>>()
                        .join("\n");
                    chip(ui, Level::Warning, name, &more, tip);
                });
            }
        });
        ui.horizontal_wrapped(|ui| {
            // Sensors.
            let calibrated = status.map(|s| s["mode"] == "calibrated");
            match (config.sensor_fit(), calibrated) {
                (Some((median, n)), _) => {
                    let stats = &config.calibration.as_ref().unwrap()["stats"];
                    chip(ui, Level::Good, "Sensors", &format!("{median:.2} px"), format!(
                        "Room calibration of {n} sensors: median LED fit error {median:.2} px.\nGravity spread {:.2}°, {} samples.",
                        stats["gravity_spread_deg"].as_f64().unwrap_or(f64::NAN),
                        stats["samples"],
                    ));
                }
                (None, Some(true)) => chip(ui, Level::Good, "Sensors", "Calibrated", "The daemon tracks with a saved room calibration.".into()),
                (None, _) => chip(ui, Level::Warning, "Sensors", "Not calibrated", "Run setup to calibrate the sensors.".into()),
            }
            // Headset.
            let registered = status.and_then(|s| s["alignment"]["registration"].as_bool());
            match (config.headset_fit(), registered) {
                (Some((mm, deg)), _) => {
                    let r = config.registration.as_ref().unwrap();
                    let measured = r["measured"].as_array().map_or(0, Vec::len);
                    let stations = r["stations"].as_array().map_or(0, Vec::len);
                    let mut tip = format!(
                        "Headset alignment: {mm:.1} mm and {deg:.1}° RMS over {} pairs ({} tracking).",
                        r["pairs"],
                        r["reference_system"].as_str().unwrap_or("SteamVR"),
                    );
                    if stations > 0 {
                        tip.push_str(&format!("\n{measured} of {stations} base stations measured."));
                    }
                    chip(ui, Level::Good, "Headset", &format!("{mm:.1} mm · {deg:.1}°"), tip);
                }
                (None, Some(true)) => chip(ui, Level::Good, "Headset", "Aligned", "cv1touch is aligned with SteamVR's headset tracking.".into()),
                (None, _) => chip(ui, Level::Warning, "Headset", "Not aligned", "Run setup to align cv1touch with the headset.".into()),
            }
            // Controllers.
            let fits = [config.render_fit("left"), config.render_fit("right")];
            let render = status.map(|s| [0, 1].map(|i| s["alignment"]["render"][i] == true));
            if let [Some((l, ln)), Some((r, rn))] = fits {
                chip(ui, Level::Good, "Controllers", &format!("{:.2} mm", l.max(r)), format!(
                    "Controller model offsets: left {l:.2} mm ({ln} LEDs), right {r:.2} mm ({rn} LEDs)."
                ));
            } else if render == Some([true, true]) {
                chip(ui, Level::Good, "Controllers", "Aligned", "Both controller models are aligned with their tracked LEDs.".into());
            } else if config.aligned_through_openxr() {
                chip(ui, Level::Good, "Controllers", "Monado", "Aligned through OpenXR: Monado shows the controllers, so SteamVR's controller model fit isn't needed.".into());
            } else {
                chip(ui, Level::Warning, "Controllers", "Not aligned", "Run setup to align the controller models.".into());
            }
        });
    });
}

pub(crate) fn configure_style(ctx: &egui::Context) {
    ctx.all_styles_mut(|s| {
        s.spacing.item_spacing = egui::vec2(8.0, 5.0);
        s.spacing.button_padding = egui::vec2(10.0, 4.0);
        s.text_styles
            .insert(egui::TextStyle::Body, egui::FontId::proportional(14.0));
        s.text_styles
            .insert(egui::TextStyle::Button, egui::FontId::proportional(14.0));
        s.text_styles
            .insert(egui::TextStyle::Monospace, egui::FontId::monospace(13.0));
        s.text_styles
            .insert(egui::TextStyle::Small, egui::FontId::proportional(12.0));
        // egui's dim grey text is hard to read on both themes: brighten it in the dark one,
        // and give secondary text a fixed grey that still reads as text.
        let visuals = &mut s.visuals;
        if visuals.dark_mode {
            visuals.widgets.noninteractive.fg_stroke.color = Color32::from_gray(175);
            visuals.weak_text_color = Some(Color32::from_gray(135));
        } else {
            visuals.weak_text_color = Some(Color32::from_gray(105));
        }
    });
}

pub fn run() {
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_app_id(APP_ID)
            .with_inner_size(SIZE)
            .with_min_inner_size([480.0, FIT.0])
            .with_icon(icon_data(Tint::Stopped)),
        ..Default::default()
    };
    if let Err(error) = eframe::run_native(
        "cv1touch",
        options,
        Box::new(|cc| {
            configure_style(&cc.egui_ctx);
            crate::tray::listen_for_activation(&cc.egui_ctx);
            let (action_tx, action_rx) = std::sync::mpsc::channel();
            let (done_tx, done_rx) = std::sync::mpsc::channel();
            Ok(Box::new(App {
                client: Client::start(cc.egui_ctx.clone()),
                snapshot: Snapshot::default(),
                config: ConfigStats::default(),
                tab: Tab::Overview,
                icons: Icons::load(&cc.egui_ctx),
                pending: None,
                notice: None,
                status_at: None,
                doctor_at: None,
                action_tx,
                action_rx,
                report: None,
                local: Local::load(),
                done_tx,
                done_rx,
                tint: Tint::Stopped,
                fit: Fit {
                    requested: SIZE.into(),
                    at: Instant::now(),
                    by_user: false,
                },
            }))
        }),
    ) {
        eprintln!("cv1touch-gui: {error}");
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::client::StatusError;
    use serde_json::json;

    #[test]
    fn hidden_window_polls_until_pending_action_settles() {
        let pending = Pending {
            action: ServiceAction::Restart,
            done: None,
        };
        assert!(polls(false, None));
        assert!(!polls(true, None));
        assert!(polls(true, Some(&pending)));
    }

    #[test]
    fn sensors_card_shows_inactive_and_active_rows() {
        for (status, expected) in [
            (
                json!({"sensor_hotplug":{"pending":[{"serial":"TEST0001","state":"waiting_usb"}]}}),
                vec!["Sensor 1", "Waiting for USB"],
            ),
            (
                json!({"sensor_streams":[{"serial":"TEST0001","error_kind":"sensor_init"}]}),
                vec!["Sensor 1", "Init failed"],
            ),
            (
                json!({"sensors":[{"serial":"TEST0001"}],"sensor_streams":[{"serial":"TEST0002","error_kind":"other"}]}),
                vec!["Sensor 1", "Sensor 2", "Start failed"],
            ),
        ] {
            let ctx = egui::Context::default();
            let mut out = ctx.run_ui(egui::RawInput::default(), |ui| {
                sensors_card(ui, &Snapshot::default(), &status)
            });
            let texts: Vec<_> = out
                .shapes
                .iter()
                .filter_map(|shape| match &shape.shape {
                    egui::Shape::Text(text) => Some(text.galley.text().to_owned()),
                    _ => None,
                })
                .collect();
            out.textures_delta.clear();
            for text in expected {
                assert!(texts.iter().any(|t| t == text), "missing {text}: {texts:?}");
            }
            assert!(!texts.iter().any(|t| t.contains("No sensors found")));
        }
    }

    #[test]
    fn subtitle_includes_version_in_every_state() {
        let icons = Icons::load(&egui::Context::default());
        let config = ConfigStats::default();
        let local = Local::default();
        let make = |snap: &Snapshot, daemon: Daemon| {
            subtitle(&View {
                snap,
                config: &config,
                daemon,
                notice: None,
                icons: &icons,
                report: None,
                local: &local,
            })
        };
        let mut snap = Snapshot::default();
        assert_eq!(
            make(&snap, Daemon::Checking),
            format!("{VERSION} · Looking for daemon")
        );
        assert_eq!(
            make(&snap, Daemon::Stopped),
            format!("{VERSION} · Daemon stopped")
        );
        assert_eq!(
            make(&snap, Daemon::Busy(ServiceAction::Restart)),
            format!("{VERSION} · Restarting daemon…")
        );
        snap.status = Some(json!({"mode": "calibrated", "sensors": [{}, {}]}));
        assert_eq!(
            make(&snap, Daemon::Running),
            format!("{VERSION} · Daemon running")
        );
        snap.status = Some(json!({"radio": {"kind": "freetouch", "mode": "auto"}}));
        assert_eq!(
            make(&snap, Daemon::Running),
            format!("{VERSION} · Daemon running · via FreeTouch dongle")
        );
        snap.status = Some(json!({"radio": {"kind": "headset", "mode": "auto"}}));
        assert_eq!(
            make(&snap, Daemon::Running),
            format!("{VERSION} · Daemon running · via Rift headset")
        );
        let tip = |status: Value| radio_tip(&status);
        assert_eq!(tip(json!({})), None, "an older daemon reports no radio");
        assert_eq!(
            tip(json!({"radio": {"kind": "freetouch", "mode": "auto", "mode_override": "dongle",
                "firmware": "3.3", "firmware_newer": true}})),
            Some("Controller radio: FreeTouch dongle, firmware 3.3 (newer than cv1touch was tested with)\nRadio choice: FreeTouch dongle (set by CV1TOUCH_RADIO)".into())
        );
    }

    #[test]
    fn live_summary_is_conservative() {
        let mut snap = Snapshot::default();
        snap.status =
            Some(json!({"engine_ready": true, "hands": [{"flags":7},{"flags":7}], "sensors": []}));
        assert!(live_level(&snap) == Level::Warning);
        snap.status.as_mut().unwrap()["engine_ready"] = json!(false);
        assert!(live_level(&snap) == Level::Warning);
        snap.status = Some(json!({}));
        assert!(live_level(&snap) == Level::Quiet);
        snap.status = Some(
            json!({"engine_ready":true,"hands":[{"flags":7},{"flags":7}],"sensors":[{"serial":"a","placed":1,"pose":{"state":"given_up"}}]}),
        );
        snap.doctor = Some(json!({"checks":[]}));
        assert!(live_level(&snap) == Level::Warning);
        snap.status.as_mut().unwrap()["sensors"][0]["pose"] = json!(null);
        snap.rates.insert("A".into(), 60.0);
        assert!(live_level(&snap) == Level::Quiet);
        snap.video_rates.insert("A".into(), 60.0);
        assert!(live_level(&snap) == Level::Good);
    }

    /// Sensors asleep with suspended video are green; an unplugged calibrated sensor is still
    /// listed unplugged.
    #[test]
    fn suspended_sensors_are_ready_and_unplugged_ones_are_listed() {
        let mut snap = Snapshot::default();
        snap.status = Some(json!({"engine_ready": true, "video_suspended": true,
            "hands": [{"flags": 17}, {"flags": 17}],
            "calibrated_sensors": ["A", "B"],
            "sensors": [{"serial": "a", "placed": 1, "video_suspended": true}]}));
        snap.doctor = Some(json!({"checks": []}));
        snap.rates.insert("A".into(), 0.0);
        snap.video_rates.insert("A".into(), 0.0);
        let status = snap.status.clone().unwrap();
        let (label, hint, level) = sensor_state(&snap, &status["sensors"][0]);
        assert_eq!((label, level), ("Asleep", Level::Good));
        assert!(hint.contains("controllers idle"));
        assert_eq!(headline(&snap, &[]), ("Ready to play", Level::Good));
        let rows = model::inactive_sensors(&status);
        assert_eq!(
            rows.iter().map(|r| (r.serial, r.label)).collect::<Vec<_>>(),
            [("B", "Unplugged")]
        );
        // Without the daemon's mark, stopped video is no video.
        snap.status.as_mut().unwrap()["sensors"][0]["video_suspended"] = json!(null);
        let status = snap.status.clone().unwrap();
        assert_eq!(sensor_state(&snap, &status["sensors"][0]).0, "No video");
    }

    /// Sleeping controllers (including not yet heard from after a boot or daemon restart) are no
    /// fault, matching the tray; awake faults still need attention.
    #[test]
    fn asleep_controllers_leave_the_headline_ready() {
        let mut snap = Snapshot::default();
        snap.status = Some(
            json!({"engine_ready":true,"hands":[{"flags":7},{"flags":17}],"sensors":[{"serial":"a","placed":1}]}),
        );
        snap.doctor = Some(json!({"checks":[]}));
        snap.rates.insert("A".into(), 60.0);
        snap.video_rates.insert("A".into(), 60.0);
        assert_eq!(headline(&snap, &[]), ("Ready to play", Level::Good));
        snap.status.as_mut().unwrap()["hands"][1]["flags"] = json!(0);
        assert_eq!(headline(&snap, &[]), ("Ready to play", Level::Good));
        snap.status.as_mut().unwrap()["hands"][0]["flags"] = json!(0);
        assert_eq!(headline(&snap, &[]), ("Ready to play", Level::Good));
        // Awake but out of range or rotation-only still warns.
        snap.status.as_mut().unwrap()["hands"][1]["flags"] = json!(1);
        assert_eq!(headline(&snap, &[]), ("Needs attention", Level::Warning));
        snap.status.as_mut().unwrap()["hands"][1]["flags"] = json!(3);
        assert_eq!(headline(&snap, &[]), ("Needs attention", Level::Warning));
    }

    #[test]
    fn an_unplugged_headset_is_the_headline() {
        let mut snap = Snapshot::default();
        snap.status = Some(
            json!({"engine_ready": false, "rift": {"open": false, "error": "no Rift CV1 found"}}),
        );
        snap.doctor = Some(
            json!({"checks":[{"name":"headset_usb","ok":false,"detail":"The Rift CV1 headset is not connected. Plug in its USB cable."}]}),
        );
        let found = alerts(&snap, Daemon::Running, false);
        assert_eq!(headline(&snap, &found), ("Headset unplugged", Level::Bad));
        assert_eq!(found.len(), 1, "said once: {found:?}");
        assert_eq!(found[0].0, Level::Bad);
        let status = snap.status.as_mut().unwrap();
        status["radio"] = json!({"kind": "freetouch", "mode": "auto", "firmware": "3.1"});
        let found = alerts(&snap, Daemon::Running, false);
        assert!(found.is_empty(), "{found:?}");
        assert_ne!(headline(&snap, &found).0, "Headset unplugged");
    }

    /// The card leads with the most pressing alert, one with a button before one without, and
    /// the headline agrees with it.
    #[test]
    fn alerts_sort_by_severity_and_lead_with_their_fix() {
        let mut snap = Snapshot::default();
        snap.status = Some(json!({"engine_ready": true,
            "alignment": {"headset": "other"},
            "hands": [{"flags": 0}, {"flags": 7}],
            "radio": {"kind": "freetouch", "mode": "auto", "faults": 1, "firmware_newer": true}}));
        snap.doctor = Some(json!({"checks": [
            {"name": "sensor_streams", "ok": true, "detail": "warning: Sensor 3 shares a USB 2 controller"},
            {"name": "headset", "ok": true, "detail": "warning: SteamVR's headset is not the one; run cv1touch setup --stage headset"},
            {"name": "radio", "ok": true, "detail": "the FreeTouch dongle (firmware 3.3) is the controllers' radio; its firmware is newer"}]}));
        let all = alerts(&snap, Daemon::Running, false);
        let levels: Vec<_> = all.iter().map(|a| (a.0, a.2)).collect();
        assert_eq!(
            levels,
            [
                (Level::Warning, Some(Fix::LineUpHeadset)),
                (Level::Warning, None),
                (Level::Warning, None),
            ],
            "{all:?}"
        );
        assert!(all[0].1.starts_with("SteamVR is using a different headset"));
        assert_eq!(all[1].1, "Sensor 3 shares a USB 2 controller.");
        assert_eq!(
            all[2].1,
            "FreeTouch dongle recovered from 1 radio fault. Replug the dongle if this keeps rising."
        );
        assert!(
            !all.iter().any(|a| a.1.contains("firmware")),
            "passive notes stay out"
        );
        assert_eq!(headline(&snap, &all), ("Needs attention", Level::Warning));
        // A problem goes first, even one without a button, and turns the headline red.
        snap.doctor.as_mut().unwrap()["checks"][0] = json!({"name": "steamvr_driver", "ok": false, "detail": "cv1touch is not registered with SteamVR"});
        let all = alerts(&snap, Daemon::Running, false);
        assert_eq!(
            (all[0].0, all[0].1.as_str(), all[0].2),
            (Level::Bad, "cv1touch is not registered with SteamVR.", None)
        );
        assert_eq!(headline(&snap, &all), ("Needs attention", Level::Bad));
        // Silent controllers, paired or not, are no alert, and the setup stays ready.
        snap.doctor = Some(json!({"checks": []}));
        let status = snap.status.as_mut().unwrap();
        status["alignment"] = json!({});
        status["radio"]["faults"] = json!(0);
        status["hands"][1]["flags"] = json!(0);
        // The headline alone says when this radio has none paired.
        for paired in [json!(true), json!(false), Value::Null] {
            let status = snap.status.as_mut().unwrap();
            status["hands"][0]["paired"] = paired.clone();
            status["hands"][1]["paired"] = paired.clone();
            status["radio"]["paired_radios"] = json!(["headset"]);
            let all = alerts(&snap, Daemon::Running, false);
            assert!(all.is_empty(), "{all:?}");
            let (text, level) = headline(&snap, &all);
            assert_eq!(text == "Controllers not paired", paired == false);
            assert_eq!(level == Level::Warning, paired == false);
        }
    }

    /// The doctor's command-line advice reads as the window's own.
    #[test]
    fn doctor_advice_names_buttons_not_commands() {
        assert_eq!(
            plain("cv1touchd isn't running. Choose Start daemon in cv1touch (or run systemctl --user start cv1touchd)."),
            STOPPED
        );
        assert_eq!(
            plain("not set up yet (no sensor calibration): open Set up… (or run cv1touch setup)"),
            "Not set up yet (no sensor calibration): open Set up…"
        );
        assert_eq!(
            plain("Run cv1touch setup to calibrate the sensors."),
            "Open Set up… to calibrate the sensors."
        );
        // A stopped daemon is said once, with its button.
        let mut snap = Snapshot::default();
        snap.status(
            Err(StatusError {
                down: true,
                message: "cv1touchd isn't running".into(),
            }),
            Instant::now(),
        );
        snap.doctor = Some(json!({"checks": [{"name": "daemon", "ok": false,
            "detail": "cv1touchd isn't running. Choose Start daemon in cv1touch."}]}));
        assert_eq!(
            alerts(&snap, Daemon::Stopped, false),
            [(Level::Bad, STOPPED.to_owned(), Some(Fix::StartDaemon))]
        );
    }

    /// A missing radio is the first alert; Settings is offered when another radio choice helps.
    #[test]
    fn missing_radios_offer_the_radio_choice_when_it_helps() {
        let case = |radio: Value| {
            let mut snap = Snapshot::default();
            snap.status = Some(json!({"engine_ready": false, "radio": radio,
                "rift": {"open": false, "error": "no Rift CV1 found"}}));
            snap.doctor = Some(json!({"checks": [{"name": "headset", "ok": false,
                "detail": "cv1touchd cannot open the FreeTouch dongle: no dongle found"}]}));
            let all = alerts(&snap, Daemon::Running, false);
            assert_eq!(all.len(), 1, "said once: {all:?}");
            let (level, text, fix) = all[0].clone();
            assert_eq!(level, Level::Bad);
            assert_eq!(headline(&snap, &all).1, Level::Bad);
            (headline(&snap, &all).0, text, fix)
        };
        let (head, text, fix) =
            case(json!({"kind": null, "mode": "dongle", "detected": ["headset"]}));
        assert_eq!(head, "Dongle unplugged");
        assert!(text.starts_with("The FreeTouch dongle is not plugged in."));
        assert_eq!(fix, Some(Fix::OpenSettings));
        assert_eq!(Fix::OpenSettings.action(), Action::Tab(Tab::Settings));
        let (head, text, fix) = case(
            json!({"kind": null, "mode": "auto", "mode_override": "dongle",
            "detected": ["dongle"], "dongle_error": "permission denied"}),
        );
        assert_eq!(head, "Dongle unavailable");
        assert_eq!(
            text,
            "The FreeTouch dongle could not be opened: permission denied"
        );
        assert_eq!(fix, Some(Fix::OpenSettings));
        let (head, _, fix) = case(json!({"kind": null, "mode": "auto", "detected": []}));
        assert_eq!((head, fix), ("No controller radio", None));
        let (_, text, fix) = case(json!({"kind": null, "mode": "headset", "detected": ["dongle"]}));
        assert!(text.contains("choose the FreeTouch dongle"), "{text}");
        assert_eq!(fix, Some(Fix::OpenSettings));
    }

    /// The size comes from the content rect, so it is known without a viewport inner rect, as on
    /// Wayland.
    #[test]
    fn window_size_needs_no_viewport_inner_rect() {
        let ctx = egui::Context::default();
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                egui::vec2(480.0, 600.0),
            )),
            ..Default::default()
        };
        let mut size = None;
        ctx.run_ui(input, |ui| size = Some(window_size(ui.ctx())))
            .textures_delta
            .clear();
        assert_eq!(size, Some(egui::vec2(480.0, 600.0)));
    }

    #[test]
    fn service_actions_follow_the_daemon_state() {
        use ServiceAction::*;
        let mut snap = Snapshot::default();
        let offered = |daemon: Daemon| {
            [Start, Restart, Stop]
                .into_iter()
                .filter(|a| daemon.allows(*a))
                .collect::<Vec<_>>()
        };
        assert_eq!(Daemon::from(&snap, None), Daemon::Checking);
        assert!(offered(Daemon::Checking).is_empty());
        snap.status(Ok(json!({"generation":1})), Instant::now());
        assert_eq!(Daemon::from(&snap, None), Daemon::Running);
        assert_eq!(offered(Daemon::Running), [Restart, Stop]);
        snap.status(
            Err(StatusError {
                down: true,
                message: "cv1touchd isn't running".into(),
            }),
            Instant::now(),
        );
        assert_eq!(Daemon::from(&snap, None), Daemon::Stopped);
        assert_eq!(offered(Daemon::Stopped), [Start]);
        // A daemon that does not answer can still be restarted or stopped.
        snap.status(Err("timed out".into()), Instant::now());
        assert_eq!(Daemon::from(&snap, None), Daemon::Running);
        let busy = Daemon::from(&snap, Some(Restart));
        assert_eq!(busy, Daemon::Busy(Restart));
        assert!(offered(busy).is_empty());
        assert!(!confirmed(Stop, &snap));
        snap.status(
            Err(StatusError {
                down: true,
                message: String::new(),
            }),
            Instant::now(),
        );
        assert!(confirmed(Stop, &snap) && !confirmed(Start, &snap));
    }

    #[test]
    fn alignment_warnings_only_when_needed() {
        assert!(
            alignment_warnings(&json!({"alignment":{"headset":null,"base_pin":{}}})).is_empty()
        );
        assert_eq!(
            alignment_warnings(&json!({"alignment":{"headset":"other","unmeasured_base":"LHB-1","base_pin":{"waiting_for":"LHB-2"}}})).len(),
            3
        );
        assert_eq!(
            alignment_warnings(&json!({"alignment":{"headset":"universe_changed","base_pin":{}}})),
            vec![(
                "Tracking space changed",
                "SteamVR started a new tracking space for this headset, so the controllers may appear offset from your hands. Align controllers to headset if they do not line up.".to_owned()
            )]
        );
    }

    #[test]
    fn inline_fixes_follow_the_most_pressing_problem() {
        let healthy = || {
            let mut snap = Snapshot::default();
            snap.status = Some(json!({"generation": 1, "engine_ready": true,
                "alignment": {"headset": null, "unmeasured_base": null},
                "hands": [], "sensors": [{"serial": "a", "placed": 1, "pose": null}]}));
            snap.doctor = Some(json!({"daemon": {}, "checks": [
                {"name": "daemon", "ok": true, "detail": "running"},
                {"name": "sensor_streams", "ok": true, "detail": "fine"}]}));
            snap
        };
        let fix = |snap: &Snapshot, windows| {
            alerts(snap, Daemon::from(snap, None), windows)
                .first()
                .and_then(|a| a.2)
        };
        assert_eq!(fix(&healthy(), true), None);
        let mut snap = healthy();
        snap.status(
            Err(StatusError {
                down: true,
                message: "cv1touchd isn't running".into(),
            }),
            Instant::now(),
        );
        assert_eq!(fix(&snap, true), Some(Fix::StartDaemon));
        let mut snap = healthy();
        snap.doctor.as_mut().unwrap()["checks"][1]["ok"] = json!(false);
        assert_eq!(
            fix(&snap, true),
            None,
            "stream failures alone need no setup"
        );
        for (name, detail) in [
            ("driver_assets", "x"),
            ("input_profile", "x"),
            (
                "sensor_drivers",
                "1 sensor needs the WinUSB driver: choose Finish",
            ),
        ] {
            let mut snap = healthy();
            snap.doctor.as_mut().unwrap()["checks"][1] =
                json!({"name": name, "ok": false, "detail": detail});
            assert_eq!(fix(&snap, true), Some(Fix::FinishWindowsSetup), "{name}");
            assert_eq!(fix(&snap, false), None, "Linux has no finish-setup");
        }
        for detail in [
            "No Rift sensors are plugged in.",
            "1 sensor is not ready: check the sensor USB connection",
        ] {
            let mut snap = healthy();
            snap.doctor.as_mut().unwrap()["checks"][1] =
                json!({"name": "sensor_drivers", "ok": false, "detail": detail});
            assert_eq!(fix(&snap, true), None, "{detail}");
        }
        let mut snap = healthy();
        snap.doctor.as_mut().unwrap()["checks"][1]["detail"] = json!("todo: run setup");
        assert_eq!(fix(&snap, true), Some(Fix::OpenSetup));
        let mut snap = healthy();
        snap.status.as_mut().unwrap()["alignment"]["headset"] = json!("other");
        assert_eq!(fix(&snap, false), Some(Fix::LineUpHeadset));
        let mut snap = healthy();
        snap.status.as_mut().unwrap()["alignment"]["headset"] = json!("universe_changed");
        assert_eq!(fix(&snap, false), Some(Fix::LineUpHeadset));
        let mut snap = healthy();
        snap.status.as_mut().unwrap()["alignment"]["unmeasured_base"] = json!("LHB-TEST0002");
        assert_eq!(fix(&snap, false), Some(Fix::LineUpHeadset));
        assert_eq!(Fix::LineUpHeadset.action(), Action::Setup(Request::HEADSET));
        for sensor in [
            json!({"serial": "a", "placed": 1, "pose": {"state": "given_up"}}),
            json!({"serial": "a", "placed": 0, "pose": null}),
        ] {
            let mut snap = healthy();
            snap.status.as_mut().unwrap()["sensors"][0] = sensor;
            assert_eq!(fix(&snap, false), Some(Fix::CalibrateSensors));
        }
        assert_eq!(
            Fix::CalibrateSensors.action(),
            Action::Setup(Request::stage(Stage::Sensors))
        );
        // A sensor that is only being placed again needs nothing from the user.
        let mut snap = healthy();
        snap.status.as_mut().unwrap()["sensors"][0]["pose"] = json!({"state": "moved"});
        assert_eq!(fix(&snap, false), None);
    }

    #[test]
    fn agreement_badge_thresholds() {
        assert_eq!(agreement_level(0.35), Level::Good);
        assert_eq!(agreement_level(0.36), Level::Warning);
        assert_eq!(agreement_level(0.61), Level::Bad);
        assert_eq!(short_serial("SENSOR-0001"), "…0001");
    }

    #[test]
    fn finish_notice_treats_reboot_plus_other_failure_as_bad() {
        let reboot_only = Finish {
            ok: false,
            reboot_needed: true,
            remaining: vec!["Restart Windows.".into()],
            ..Default::default()
        };
        assert_eq!(finish_notice(&reboot_only).0, Level::Warning);
        let reboot_and_failed = Finish {
            ok: false,
            reboot_needed: true,
            remaining: vec![
                "Restart Windows.".into(),
                "cv1touch could not add itself to SteamVR.".into(),
            ],
            ..Default::default()
        };
        assert_eq!(finish_notice(&reboot_and_failed).0, Level::Bad);
    }

    #[test]
    fn selecting_what_to_do_text_and_copying_writes_clipboard_command() {
        let mut snap = Snapshot::default();
        snap.doctor = Some(json!({
            "checks": [
                {"name": "sensor_streams", "ok": false, "detail": "Sensor 1 has no video"},
            ]
        }));
        let config = ConfigStats::default();
        let local = Local::default();
        let ctx = egui::Context::default();
        configure_style(&ctx);
        let icons = Icons::load(&ctx);
        let view = View {
            snap: &snap,
            config: &config,
            daemon: Daemon::from(&snap, None),
            notice: None,
            icons: &icons,
            report: None,
            local: &local,
        };
        let screen = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(SIZE[0], SIZE[1]));
        let run_frame = |events: Vec<egui::Event>| {
            let mut tab = Tab::Overview;
            let mut out = ctx.run_ui(
                egui::RawInput {
                    screen_rect: Some(screen),
                    events,
                    ..Default::default()
                },
                |ui| {
                    draw(ui, &view, &mut tab);
                },
            );
            out.textures_delta.clear();
            out
        };
        let mut alert_rect = None;
        for _ in 0..2 {
            let out = run_frame(Vec::new());
            alert_rect = out.shapes.iter().find_map(|clipped| {
                if let egui::Shape::Text(text) = &clipped.shape {
                    (text.galley.text() == "Sensor 1 has no video.")
                        .then_some(clipped.shape.visual_bounding_rect())
                } else {
                    None
                }
            });
        }
        let rect = alert_rect.expect("alert text on What to do card");
        let start = egui::pos2(rect.left() + 1.0, rect.center().y);
        let end = egui::pos2(rect.right() - 1.0, rect.center().y);
        let _ = run_frame(vec![
            egui::Event::PointerMoved(start),
            egui::Event::PointerButton {
                pos: start,
                button: egui::PointerButton::Primary,
                pressed: true,
                modifiers: egui::Modifiers::NONE,
            },
        ]);
        let _ = run_frame(vec![
            egui::Event::PointerMoved(end),
            egui::Event::PointerButton {
                pos: end,
                button: egui::PointerButton::Primary,
                pressed: false,
                modifiers: egui::Modifiers::NONE,
            },
        ]);
        let out = run_frame(vec![egui::Event::Copy]);
        let selected = out
            .platform_output
            .commands
            .iter()
            .find_map(|cmd| match cmd {
                egui::OutputCommand::CopyText(text) => Some(text.as_str()),
                _ => None,
            });
        assert!(
            selected.is_some_and(|text| text.contains("Sensor 1")),
            "expected selected alert text on Copy event, got {selected:?}"
        );
    }

    #[test]
    fn dongle_slot_collision_surfaces_warning_state_and_pair_fix() {
        let mut snap = Snapshot::default();
        snap.status = Some(json!({
            "mode": "calibrated",
            "engine_ready": true,
            "radio": {"kind": "freetouch", "firmware": "3.1"},
            "hands": [
                {"hand": "left", "flags": 7, "slot": 1, "slot_collision": true},
                {"hand": "right", "flags": 7, "slot": 2, "slot_collision": false},
            ],
            "sensors": [],
        }));
        snap.doctor = Some(json!({
            "checks": [
                {"name": "radio_slots", "ok": true, "detail": "warning: two controllers are awake on the same FreeTouch dongle slot (left (slot 1))"}
            ]
        }));
        let status = snap.status.as_ref().unwrap();
        assert_eq!(hand_state(status, 0), Some(model::SLOT_COLLISION));
        let list = alerts(&snap, Daemon::Running, false);
        assert_eq!(
            list.len(),
            1,
            "doctor radio_slots check must not duplicate live alert: {list:?}"
        );
        assert_eq!(list[0].0, Level::Warning);
        assert!(list[0].1.contains("left (slot 1)"), "{}", list[0].1);
        assert_eq!(list[0].2, Some(Fix::PairControllers));
        assert_eq!(Fix::PairControllers.action(), Action::Pair);
        // With more controllers than slots, re-pairing cannot help: no Pair fix.
        snap.status.as_mut().unwrap()["radio"]["slots_shared"] = json!(true);
        let list = alerts(&snap, Daemon::Running, false);
        assert!(list[0].1.contains("four slots"), "{}", list[0].1);
        assert_eq!(list[0].2, None);
    }
}
