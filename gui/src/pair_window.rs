// SPDX-License-Identifier: Apache-2.0

use crate::pair_client::{Client, Controller, Event, Paired, Radio, Request, Stage};
use crate::{
    model::Level,
    window::{card, color, dot, title, weak},
};
use eframe::egui;
use std::collections::BTreeMap;

#[derive(Default)]
struct State {
    status: String,
    errors: Vec<String>,
    radio: Option<Radio>,
    before: Option<(Radio, Vec<Controller>)>,
    after: Option<(Radio, Vec<Controller>)>,
    offers: BTreeMap<Controller, Offer>,
    listening: bool,
    finishing: bool,
    recovery: bool,
    done: bool,
    pending: bool,
    /// Controllers paired to a dongle in this session.
    paired: Vec<String>,
}

struct Offer {
    firmware: String,
    paired: bool,
    also_paired: bool,
}

/// A controller a dongle paired, by the hand and slot it names when it does.
fn paired_line(hand: Option<&str>, slot: Option<u64>) -> String {
    let controller = match hand {
        Some("left") => "Left controller",
        Some(_) => "Right controller",
        None => "Controller",
    };
    match slot {
        Some(slot) => format!("{controller} paired, slot {slot}"),
        None => format!("{controller} paired"),
    }
}

impl State {
    fn dongle(&self) -> bool {
        matches!(self.radio, Some(Radio::Dongle(_)))
    }

    fn ready_for_dongle(&mut self) {
        if !self.finishing {
            self.listening = true;
            self.status = "Ready to pair a controller.".into();
        }
    }

    fn receive(&mut self, event: Event) {
        match event {
            Event::Status(status) => {
                // A dongle keeps taking commands between its notes.
                self.listening &= self.dongle();
                self.status = status;
            }
            Event::Snapshot {
                stage,
                radio,
                controllers,
            } => {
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
                if !self.finishing {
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
                result,
            }) => {
                self.pending = false;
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
                    (Ok(()), None) => self.paired.push(paired_line(hand, slot)),
                    (Err(error), _) => self.errors.push(error),
                }
                if self.dongle() {
                    self.ready_for_dongle();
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

struct App {
    client: Option<Client>,
    state: State,
}

fn snapshot(ui: &mut egui::Ui, heading: &str, data: &(Radio, Vec<Controller>)) {
    title(ui, heading);
    ui.label(weak(format!("Radio: {}", data.0.label())));
    for (hand, label) in [("left", "Left"), ("right", "Right")] {
        let address = data
            .1
            .iter()
            .find(|c| c.hand == hand)
            .map_or("No reply (asleep, out of range, or not paired)", |c| {
                c.address.as_str()
            });
        ui.label(format!("{label}: {address}"));
    }
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();
        if let Some(client) = &self.client {
            let mut finished = false;
            for event in client.events.try_iter() {
                finished |= matches!(event, Event::Finished);
                self.state.receive(event);
            }
            if finished {
                self.client = None;
            }
        }
        let state = &mut self.state;
        egui::CentralPanel::default().show(ui, |ui| {
            egui::ScrollArea::vertical().show(ui, |ui| {
                card(ui, |ui| {
                title(ui, "Pair Touch controllers");
                ui.label("Left controller: Hold the Menu button (☰) and Y until the light blinks.");
                ui.label("Right controller: Hold the Oculus button and B until the light blinks.");
                ui.label(weak("Keep the other controllers asleep or remove their batteries while pairing."));
                });
                card(ui, |ui| {
                    let level = if !state.errors.is_empty() { Level::Bad }
                        else if state.done || state.listening { Level::Good }
                        else if self.client.is_some() { Level::Warning }
                        else { Level::Quiet };
                    ui.horizontal(|ui| {
                        dot(ui, level);
                        ui.colored_label(color(ui, level), &state.status);
                    });
                    for error in &state.errors { ui.colored_label(color(ui, Level::Bad), error); }
                });
                if state.dongle() {
                    card(ui, |ui| {
                        title(ui, "FreeTouch dongle");
                        ui.label(weak(concat!(
                            "Pairing a controller to the dongle replaces its headset pairing. ",
                            "You can pair it back to a headset anytime in this window while the headset is plugged in."
                        )));
                        for line in &state.paired {
                            ui.label(line);
                        }
                        if let Some(client) = &self.client {
                            if ui.add_enabled(state.listening && !state.pending && !state.finishing, egui::Button::new("Pair controller"))
                                .on_hover_text("Pair the next controller put in pairing mode.")
                                .clicked()
                            {
                                state.pending = true;
                                client.request(Request::PairNext);
                            }
                        }
                    });
                }
                if let Some(before) = &state.before {
                    card(ui, |ui| snapshot(ui, "Paired before", before));
                }
                if !state.offers.is_empty() {
                    card(ui, |ui| {
                    title(ui, "Controllers ready to pair");
                    for (controller, offer) in &state.offers {
                        ui.horizontal_wrapped(|ui| {
                            let label = if controller.hand == "left" { "Left" } else { "Right" };
                            ui.label(format!("{label}: {}", controller.address));
                            ui.label(weak(format!("Firmware {}", offer.firmware)));
                            if offer.paired {
                                ui.strong("Already paired");
                            } else if let Some(client) = &self.client {
                                if ui.add_enabled(state.listening && !state.pending, egui::Button::new("Pair")).clicked() {
                                    state.pending = true;
                                    client.request(Request::Pair(controller.clone()));
                                }
                            }
                        });
                        if offer.also_paired && !offer.paired {
                            ui.label(weak(concat!(
                                "A controller already answered for this hand. Pairing does not unpair it. ",
                                "Keep the unused controller asleep or remove its battery."
                            )));
                        }
                    }
                    });
                }
                if let Some(after) = &state.after {
                    card(ui, |ui| snapshot(ui, "Paired after", after));
                }
                ui.separator();
                ui.horizontal(|ui| {
                    if let Some(client) = &self.client {
                        if !state.finishing {
                            for (label, request) in [("Done", Request::Done), ("Cancel", Request::Cancel)] {
                                if ui.add_enabled(label == "Cancel" || (state.listening && !state.pending), egui::Button::new(label)).clicked() {
                                    client.request(request);
                                    state.listening = false;
                                    state.finishing = true;
                                    state.status = "Ending the pairing session…".into();
                                }
                            }
                        }
                    } else {
                        if state.recovery && !state.dongle() && ui.button("Return headset to normal mode").clicked() {
                            state.recovery = false;
                            state.done = false;
                            state.errors.clear();
                            state.finishing = true;
                            self.client = Some(Client::start(true, ctx.clone()));
                        }
                        if ui.button("Close").clicked() {
                            ctx.send_viewport_cmd(egui::ViewportCommand::Close);
                        }
                    }
                });
            });
        });
    }
}

pub fn run() {
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_app_id(crate::window::APP_ID)
            .with_inner_size([620.0, 525.0])
            .with_icon(crate::window::icon_data(crate::icon::Tint::Ready)),
        ..Default::default()
    };
    if let Err(error) = eframe::run_native(
        "Pair Touch controllers",
        options,
        Box::new(|cc| {
            crate::window::configure_style(&cc.egui_ctx);
            crate::tray::listen_for_activation(&cc.egui_ctx);
            Ok(Box::new(App {
                client: Some(Client::start(false, cc.egui_ctx.clone())),
                state: State::default(),
            }))
        }),
    ) {
        eprintln!("cv1touch-gui: {error}");
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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

    /// A dongle pairs whichever controller is in pairing mode, one per request, and has no
    /// normal mode to return to.
    #[test]
    fn dongle_pairing_lists_results_and_never_offers_recovery() {
        let mut state = State::default();
        state.receive(Event::Snapshot {
            stage: Stage::Ready,
            radio: Radio::Dongle(Some("3.1".into())),
            controllers: vec![],
        });
        assert!(state.dongle() && state.listening);
        state.receive(Event::Status(
            "Pairing replaces the headset pairing.".into(),
        ));
        assert!(state.listening, "a note does not stop the session");
        state.pending = true;
        state.receive(Event::Listening(Some(
            "Put the controller in pairing mode".into(),
        )));
        assert_eq!(state.status, "Put the controller in pairing mode");
        state.receive(Event::Paired(Paired {
            controller: None,
            hand: Some("right"),
            slot: Some(1),
            result: Ok(()),
        }));
        assert!(!state.pending && state.listening);
        assert_eq!(state.paired, ["Right controller paired, slot 1"]);
        state.receive(Event::Paired(Paired {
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
}
