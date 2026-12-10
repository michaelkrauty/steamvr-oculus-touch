// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 michaelkrauty

//! cv1touch: Rift CV1 Touch controller tracking daemon library.

#[cfg(test)]
#[path = "../tests/support/socket_dir.rs"]
mod socket_dir;

pub mod align;
pub mod base_pin;
pub mod calendar;
pub mod calib;
pub mod clock_map;
pub mod config_file;
pub mod control;
pub mod dongle;
pub mod engine;
pub mod eval;
pub mod ffi;
pub mod flight;
pub mod flight_writer;
pub mod freetouch;
pub mod hand;
pub mod headset_watch;
pub mod input_calibration;
mod log_lines;
pub mod modes;
#[cfg(target_os = "linux")]
pub mod monado;
#[cfg(target_os = "linux")]
pub mod openxr;
pub mod pairing;
pub mod platform;
pub mod preview;
pub mod radios;
pub mod recorder;
pub mod register;
pub mod rendermodel;
pub mod sensor_hotplug;
pub mod settings;
pub mod setup;
pub mod shm;
pub mod status;
pub mod steamvr;
pub mod steamvr_log;
pub mod summary;
pub mod supervise;
pub mod track;
pub mod vr;
pub mod zip;

pub mod frame_queue;
