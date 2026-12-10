// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 michaelkrauty

//! Camera exposures timed from a FreeTouch dongle, which, unlike the headset, reports no exposure
//! stamps: only its clock (`poll_us` in every controller record and in the status record sent
//! every 10 ms) and the exposure period. The grid is anchored to frame arrivals: on the dongle
//! clock a sensor's frames arrive a short, varying USB delay after their exposure, and the lower
//! edge of those arrivals, folded on the period, sits `LOWER_EDGE_NS` after it. The clock fit
//! supplies only the stable period, so which poll starts an exposure never enters. What remains is
//! the difference between the delay floors of the two USB paths, which the stored exposure offset
//! (`Settings::dongle_exposure_offset_ns`) absorbs as the pipeline applies it.
//!
//! Because `2^32` us is not a multiple of the 19200 us exposure period (`2^32 mod 19200 = 4096` us),
//! each 32-bit wrap of the dongle's clock (every 71.6 minutes) shifts the dongle's exposure phase
//! by `+4096` us on the extended clock. Real CV1 sensors hold their pre-wrap exposure phase for
//! roughly 5 s after the wrap before stepping once by `+4096` us onto the post-wrap grid (other
//! hardware may step at the wrap itself). Keeping the grid continuous on the extended clock and
//! watching for the expected `+(2^32 mod period)` step after each wrap keeps exposures accurate
//! across the hold period and snaps within ~150 ms once the sensors step, with zero spurious jumps.
//!
//! The anchor is constant between changes and depends only on the order of the input, so a replay
//! gives the same exposures. It changes when the clock fit has spent a full window in a new regime
//! (its start, a reset, controller records starting or stopping), when the sensors complete a
//! 32-bit clock-wrap phase step, and when the earliest lower edge leaves the grid (a jump).

use std::collections::{BTreeMap, VecDeque};

use serde::Serialize;

use super::clock::{LinearClock, Unwrap32};

/// Frame arrivals per sensor whose lower edge anchors the grid: about 2.5 s of a sensor.
pub const WINDOW: usize = 128;
/// The lower edge: this quantile of a window's folded arrivals.
pub const EDGE_QUANTILE: f64 = 0.02;
/// Where the lower edge of frame arrivals sits after the exposure.
pub const LOWER_EDGE_NS: i64 = 70_000;
/// An earliest lower edge this far from the anchored grid is a jump of the grid.
pub const JUMP_NS: i64 = 500_000;
/// Controller records this recent put the clock fit in its dense regime.
const DENSE_GAP_NS: u64 = 100_000_000;
/// How long the clock fit takes to reflect a new regime: its window of one-second bins.
const SETTLE_NS: u64 = 20_000_000_000;
/// A sensor with no frame for this long is dropped from anchoring so it cannot pin the grid.
const STALE_NS: u64 = 1_000_000_000;
/// The dongle clock wraps every 2^32 us (71.6 minutes).
const WRAP_NS: u64 = (1 << 32) * 1000;
/// How long after a 32-bit clock wrap to watch for the sensors' `+(2^32 mod period)` step.
const WRAP_RESYNC_WINDOW_NS: u64 = 15_000_000_000;
/// Consecutive frames per active sensor at the expected wrap shift before stepping the grid (~154 ms).
const WRAP_CONFIRM_FRAMES: u32 = 8;
/// Maximum stagger grace after the first sensor snaps before stepping the grid anyway.
const WRAP_STAGGER_GRACE_NS: u64 = 1_000_000_000;
/// Positive USB arrival slack above the lower edge when classifying frames during a wrap step.
const WRAP_ARRIVAL_SLACK_NS: i64 = 1_000_000;
/// How far before the grid's exposure a frame may arrive (for arrival jitter below the lower edge).
const EARLY_NS: u64 = 500_000;

/// One exposure: its index on the unwrapped dongle clock, counting on across wraps, and when it
/// happened there and on the host's clock (the clock fit's lower envelope).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Exposure {
    pub count: u64,
    pub device_ns: u64,
    pub host_ns: u64,
}

impl Exposure {
    /// The stamp as the engine and `Pipeline::frame` take it: the dongle clock's microseconds.
    pub fn stamp_us(&self) -> u32 {
        (self.device_ns / 1000) as u32
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub enum Why {
    /// The first anchor, or one taken after the clock fit settled in a new regime.
    Settled,
    /// The sensors stepped onto the post-wrap phase after the dongle's 32-bit clock wrapped.
    Wrap,
    /// The earliest lower edge left the grid unexpectedly.
    Jump,
}

/// A change of the anchor, for the log.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub struct Anchor {
    pub why: Why,
    /// The dongle clock at the arrival that set it.
    pub device_ns: u64,
    /// How far the grid moved, within half a period (0 for the first).
    pub moved_ns: i64,
}

/// For `cv1touch report`, through the daemon's status.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Report {
    pub period_us: u64,
    pub jumps: u64,
    pub anchors: u64,
    /// Each sensor's lower edge behind the earliest, microseconds; None before a full window.
    pub sensors: BTreeMap<String, Option<f64>>,
}

#[derive(Debug, Clone, Default)]
struct Window {
    /// Arrivals on the dongle clock minus the reference, folded into one period.
    lags: VecDeque<i64>,
    /// Dongle clock of the newest frame in `lags`, for excluding stopped sensors.
    last_ns: Option<u64>,
    behind_us: Option<f64>,
}

#[derive(Debug, Clone)]
struct WrapPending {
    /// Stop watching for the wrap step after this dongle time.
    deadline_ns: u64,
    /// Expected signed grid shift, in `(-period/2, period/2]`.
    shift_ns: i64,
    /// Dongle time when the first sensor was observed on the shifted phase.
    first_snap_ns: Option<u64>,
    /// Consecutive frames matching the shifted phase per sensor.
    shifted: BTreeMap<String, u32>,
}

#[derive(Debug, Clone, Default)]
pub struct DongleExposures {
    clock: LinearClock,
    stamps: Unwrap32,
    newest_ns: u64,
    last_wrap: Option<u64>,
    period_ns: u64,
    dense_until: Option<u64>,
    in_dense: bool,
    settle_at: Option<u64>,
    /// Arrivals are folded against this: the grid's origin once anchored, before that the first
    /// arrival's.
    reference: Option<i64>,
    /// The grid origin on the extended dongle clock, once anchored (`exposures = t0 + k * period`).
    /// Adjusted incrementally by `moved_ns` on each anchor change so `count` steps cleanly by +1
    /// across wrap steps and refinements.
    t0: Option<i64>,
    /// Pending sensor resync after a 32-bit wrap of the dongle clock.
    wrap_pending: Option<WrapPending>,
    /// The next full window replaces the anchor.
    fresh: bool,
    /// The last full window's edge left the grid.
    suspect: bool,
    sensors: BTreeMap<String, Window>,
    jumps: u64,
    anchor_count: u64,
    anchors: Vec<Anchor>,
}

fn fold_signed(x: i64, p: i64) -> i64 {
    (x + p / 2).rem_euclid(p) - p / 2
}

impl DongleExposures {
    /// A status record: a poll's stamp and the exposure period, both microseconds.
    pub fn status(&mut self, poll_us: u32, period_us: u16, host_ns: u64) {
        let period_ns = period_us as u64 * 1000;
        if period_ns != self.period_ns {
            self.period_ns = period_ns;
            self.clear();
            self.reference = None;
            self.t0 = None;
            self.wrap_pending = None;
        }
        self.sample(poll_us, host_ns, false);
    }

    /// A controller record's `poll_us`.
    pub fn poll(&mut self, poll_us: u32, host_ns: u64) {
        self.sample(poll_us, host_ns, true);
    }

    fn sample(&mut self, us: u32, host_ns: u64, dense: bool) {
        // the two kinds of record interleave, so a stamp can be a little older than the newest
        let device_ns = match self.stamps.relative(us) {
            Some(r) if r < self.newest_ns => r,
            _ => self.stamps.extend(us),
        };
        self.newest_ns = self.newest_ns.max(device_ns);
        let wrap = self.newest_ns / WRAP_NS;
        if let Some(prev) = self.last_wrap {
            if wrap > prev && self.period_ns > 0 {
                let p = self.period_ns as i64;
                let shift_ns = fold_signed((WRAP_NS % self.period_ns) as i64, p);
                if shift_ns != 0 {
                    self.wrap_pending = Some(WrapPending {
                        deadline_ns: self.newest_ns + WRAP_RESYNC_WINDOW_NS,
                        shift_ns,
                        first_snap_ns: None,
                        shifted: BTreeMap::new(),
                    });
                }
            }
        }
        self.last_wrap = Some(wrap);

        let was_dense = self.in_dense;
        if dense {
            let until = device_ns + DENSE_GAP_NS;
            self.dense_until = Some(self.dense_until.map_or(until, |u| u.max(until)));
        }
        let reset = self.clock.observe(device_ns, host_ns);
        if reset {
            self.clear();
        }
        let now_dense = self.dense_until.is_some_and(|u| self.newest_ns < u);
        self.in_dense = now_dense;
        if reset || was_dense != now_dense || self.settle_at.is_none() {
            self.settle_at = Some(device_ns + SETTLE_NS);
        } else if self.settle_at.is_some_and(|s| device_ns >= s) {
            self.settle_at = Some(u64::MAX);
            self.clear();
            self.fresh = true;
        }
    }

    fn clear(&mut self) {
        for w in self.sensors.values_mut() {
            w.lags.clear();
        }
    }

    /// A sensor's frame arrived at `host_ns`: the exposure it shows, once the grid is anchored.
    pub fn frame(&mut self, serial: &str, host_ns: u64) -> Option<Exposure> {
        if self.period_ns == 0 {
            return None;
        }
        let d = self.clock.to_device(host_ns)?;
        let p = self.period_ns as i64;
        let reference = *self.reference.get_or_insert((d as i64).rem_euclid(p));
        let w = self.sensors.entry(serial.to_owned()).or_default();
        if w.last_ns.is_some_and(|t| d.saturating_sub(t) > STALE_NS) {
            w.lags.clear();
            w.behind_us = None;
        }
        w.last_ns = Some(d);
        w.lags.push_back((d as i64 - reference).rem_euclid(p));
        if w.lags.len() > WINDOW {
            w.lags.pop_front();
        }

        // Check if active sensors have completed an expected 32-bit wrap phase step.
        let mut hold_check = false;
        if let Some(t0) = self.t0 {
            if let Some(mut wp) = self.wrap_pending.take() {
                if d <= wp.deadline_ns {
                    let lag = (d as i64 - t0).rem_euclid(p);
                    let delta_shifted = fold_signed(lag - LOWER_EDGE_NS - wp.shift_ns, p);
                    let delta_old = fold_signed(lag - LOWER_EDGE_NS, p);
                    let in_shifted =
                        (-JUMP_NS..=JUMP_NS + WRAP_ARRIVAL_SLACK_NS).contains(&delta_shifted);
                    let in_old = (-JUMP_NS..=JUMP_NS + WRAP_ARRIVAL_SLACK_NS).contains(&delta_old);
                    if in_shifted && !in_old {
                        let count = wp.shifted.entry(serial.to_owned()).or_insert(0);
                        *count = count.saturating_add(1);
                        wp.first_snap_ns.get_or_insert(d);
                    } else if in_old && !in_shifted {
                        wp.shifted.insert(serial.to_owned(), 0);
                    }
                    let active_serials: Vec<&String> = self
                        .sensors
                        .iter()
                        .filter(|(_, sw)| {
                            sw.last_ns.is_some_and(|t| d.saturating_sub(t) <= STALE_NS)
                        })
                        .map(|(s, _)| s)
                        .collect();
                    let all_confirmed = !active_serials.is_empty()
                        && active_serials.iter().all(|s| {
                            wp.shifted.get(*s).copied().unwrap_or(0) >= WRAP_CONFIRM_FRAMES
                        });
                    let any_confirmed_past_grace = wp.first_snap_ns.is_some_and(|first| {
                        d.saturating_sub(first) >= WRAP_STAGGER_GRACE_NS
                            && wp.shifted.values().any(|&c| c >= WRAP_CONFIRM_FRAMES)
                    });
                    if all_confirmed || any_confirmed_past_grace {
                        let new_t0 = t0 + wp.shift_ns;
                        self.t0 = Some(new_t0);
                        self.reference = Some(new_t0.rem_euclid(p));
                        self.suspect = false;
                        self.anchor_count += 1;
                        self.anchors.push(Anchor {
                            why: Why::Wrap,
                            device_ns: d,
                            moved_ns: wp.shift_ns,
                        });
                        self.clear();
                    } else {
                        // While sensors are mid-stagger (between first sensor snap and all confirmed),
                        // let wrap confirmation finish before triggering a generic Jump re-anchor.
                        if wp.first_snap_ns.is_some() {
                            hold_check = true;
                        }
                        self.wrap_pending = Some(wp);
                    }
                }
            }
        }

        if !hold_check
            && self
                .sensors
                .get(serial)
                .is_some_and(|w| w.lags.len() == WINDOW)
        {
            self.check(d);
        }
        self.at_or_before(d + EARLY_NS)
    }

    /// The newest exposure at or before `host_ns`, once the grid is anchored: for the engine,
    /// which is told of each exposure as the headset's IMU reports tell it.
    pub fn latest(&self, host_ns: u64) -> Option<Exposure> {
        if self.period_ns == 0 {
            return None;
        }
        self.at_or_before(self.clock.to_device(host_ns)?)
    }

    /// The host time `device_ns` on the dongle clock maps to (lower envelope).
    pub fn host_ns(&self, device_ns: u64) -> Option<u64> {
        self.clock.to_host(device_ns)
    }

    /// The newest exposure at or before `device_ns` on the anchored continuous grid.
    fn at_or_before(&self, device_ns: u64) -> Option<Exposure> {
        let t0 = self.t0?;
        let p = self.period_ns as i64;
        let k = (device_ns as i64 - t0).div_euclid(p);
        if k < 0 {
            return None;
        }
        let exp_ns = (t0 + k * p) as u64;
        Some(Exposure {
            count: k as u64,
            device_ns: exp_ns,
            host_ns: self.clock.to_host(exp_ns)?,
        })
    }

    /// The earliest full window's lower edge places the grid: anchor on it when there is no
    /// anchor, when the fit has settled, or when the grid has left it.
    fn check(&mut self, device_ns: u64) {
        for w in self.sensors.values_mut() {
            if w.last_ns
                .is_none_or(|t| device_ns.saturating_sub(t) > STALE_NS)
            {
                w.lags.clear();
                w.behind_us = None;
            }
        }
        let p = self.period_ns as i64;
        let edges: Vec<(&String, i64)> = self
            .sensors
            .iter()
            .filter(|(_, w)| w.lags.len() == WINDOW)
            .map(|(s, w)| {
                let mut v: Vec<i64> = w.lags.iter().copied().collect();
                v.sort_unstable();
                // the arrivals fill a few ms of the period wherever the fold cuts them: they
                // start after the widest gap
                let start = (0..v.len())
                    .max_by_key(|&i| v[i] - if i == 0 { v[v.len() - 1] - p } else { v[i - 1] })
                    .unwrap_or(0);
                let q = start + (EDGE_QUANTILE * (WINDOW - 1) as f64).round() as usize;
                (s, v[q % v.len()] + if q >= v.len() { p } else { 0 })
            })
            .collect();
        let first = edges.first().map_or(0, |e| e.1);
        let earliest = first
            + edges
                .iter()
                .map(|e| fold_signed(e.1 - first, p))
                .min()
                .unwrap_or(0);
        let behind: Vec<(String, f64)> = edges
            .iter()
            .map(|(s, e)| ((*s).clone(), fold_signed(e - earliest, p) as f64 / 1000.0))
            .collect();
        for (s, b) in behind {
            if let Some(w) = self.sensors.get_mut(&s) {
                w.behind_us = Some(b);
            }
        }
        let candidate = (self.reference.unwrap_or(0) + earliest - LOWER_EDGE_NS).rem_euclid(p);
        let moved = self
            .t0
            .map_or(0, |t0| fold_signed(candidate - t0.rem_euclid(p), p));
        let why = match self.t0 {
            Some(_) if !self.fresh && moved.abs() <= JUMP_NS => {
                self.suspect = false;
                return;
            }
            // a window that straddles the jump shows part of it: confirm on one wholly after it
            Some(_) if !self.fresh && !self.suspect => {
                self.suspect = true;
                self.clear();
                return;
            }
            Some(_) if !self.fresh => Why::Jump,
            _ => Why::Settled,
        };
        self.jumps += (why == Why::Jump) as u64;
        self.anchor_count += 1;
        self.anchors.push(Anchor {
            why,
            device_ns,
            moved_ns: moved,
        });
        self.fresh = false;
        self.suspect = false;
        let new_t0 = match self.t0 {
            Some(t0) => t0 + moved,
            None => candidate,
        };
        self.t0 = Some(new_t0);
        self.reference = Some(new_t0.rem_euclid(p));
        self.clear();
    }

    /// Anchor changes since the last call, for the log.
    pub fn take_anchors(&mut self) -> Vec<Anchor> {
        std::mem::take(&mut self.anchors)
    }

    pub fn report(&self) -> Report {
        Report {
            period_us: self.period_ns / 1000,
            jumps: self.jumps,
            anchors: self.anchor_count,
            sensors: self
                .sensors
                .iter()
                .map(|(s, w)| (s.clone(), w.behind_us))
                .collect(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const PERIOD_US: u16 = 19_200;
    /// Host = dongle clock + this, with every record delayed 0.2 to 1.2 ms.
    const HOST_FROM_DEVICE_NS: u64 = 7_000_000_000;

    struct Rig {
        ex: DongleExposures,
        seed: u64,
        /// Dongle clock, microseconds, unwrapped.
        now_us: u64,
        /// Current true exposure grid origin (us) on the unwrapped dongle clock.
        origin_us: u64,
        /// Optional pending wrap snap: `(sensor_a_snap_us, sensor_b_snap_us, shift_us)`.
        wrap_snaps: Vec<(u64, u64, u64)>,
        /// Each poll's `latest` exposure against the true one: (poll us, count, error ns).
        latest: Vec<(u64, u64, i64)>,
        controllers: bool,
        sensor_b: bool,
    }

    impl Rig {
        fn new(start_us: u64) -> Rig {
            Rig::with_origin(start_us, (start_us - 5_123) % PERIOD_US as u64)
        }

        fn with_origin(start_us: u64, origin_us: u64) -> Rig {
            Rig {
                ex: DongleExposures::default(),
                seed: 9,
                now_us: start_us,
                origin_us,
                wrap_snaps: vec![],
                latest: vec![],
                controllers: true,
                sensor_b: true,
            }
        }

        /// Moves the sensors' grid later by `us`.
        fn shift(&mut self, us: u64) {
            self.origin_us += us;
        }

        /// Effective origin for `sensor` at `us` (modeling real CV1 sensors' staggered snap after a wrap).
        fn sensor_origin(&self, sensor: &str, us: u64) -> u64 {
            let mut o = self.origin_us;
            for &(sa, sb, shift) in &self.wrap_snaps {
                let snap_at = if sensor == "A" { sa } else { sb };
                if us >= snap_at {
                    o += shift;
                }
            }
            o
        }

        /// True newest exposure at or before `us` for `sensor`.
        fn exposure_at_or_before(&self, sensor: &str, us: u64) -> Option<u64> {
            let p = PERIOD_US as u64;
            let o = self.sensor_origin(sensor, us);
            if us < o {
                return None;
            }
            Some(o + (us - o) / p * p)
        }

        fn delay_ns(&mut self, max_ns: u64) -> u64 {
            self.seed = self
                .seed
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            (self.seed >> 33) % max_ns
        }

        fn host(&mut self, us: u64) -> u64 {
            us * 1000 + HOST_FROM_DEVICE_NS + 200_000 + self.delay_ns(1_000_000)
        }

        /// Runs for `seconds`; returns each frame's error against the true exposure, ns.
        fn run(&mut self, seconds: u64) -> Vec<(u64, i64)> {
            let mut errors = vec![];
            let end = self.now_us + seconds * 1_000_000;
            while self.now_us < end {
                self.now_us += 2_000;
                let us = self.now_us;
                let mut h = None;
                if self.controllers {
                    h = Some(self.host(us));
                    self.ex.poll(us as u32, h.unwrap());
                }
                if us % 10_000 == 0 {
                    h = Some(self.host(us));
                    self.ex.status(us as u32, PERIOD_US, h.unwrap());
                }
                if let Some(e) = h.and_then(|h| self.ex.latest(h)) {
                    let at_us = (e.device_ns / 1000).saturating_sub(1 << 32);
                    if let Some(truth) = self.exposure_at_or_before("A", at_us + 300) {
                        assert!(at_us < us + 1_500, "{at_us} after the poll at {us}");
                        let error = e.device_ns as i64 - (truth + (1 << 32)) as i64 * 1000;
                        self.latest.push((us, e.count, error));
                    }
                }
                for sensor in ["A", "B"] {
                    if sensor == "B" && !self.sensor_b {
                        continue;
                    }
                    let next = self
                        .exposure_at_or_before(sensor, us + 1_999)
                        .filter(|&e| e >= us);
                    if let Some(next) = next {
                        let extra = if sensor == "B" { 35_000 } else { 0 };
                        let arrival = next * 1000
                            + HOST_FROM_DEVICE_NS
                            + 50_000
                            + extra
                            + self.delay_ns(900_000);
                        if let Some(got) = self.ex.frame(sensor, arrival) {
                            let error = got.device_ns as i64 - (next + (1 << 32)) as i64 * 1000;
                            errors.push((next, error));
                        }
                    }
                }
            }
            errors
        }
    }

    fn worst(errors: &[(u64, i64)]) -> i64 {
        errors.iter().map(|e| e.1.abs()).max().unwrap_or(0)
    }

    #[test]
    fn anchors_from_frame_arrivals_and_tracks_exposures_within_300_us() {
        let mut rig = Rig::new(1_000_000_000);
        let errors = rig.run(40);
        assert!(errors.len() > 3000, "got {}", errors.len());
        let settled: Vec<_> = errors
            .iter()
            .filter(|e| e.0 > 1_025_000_000)
            .copied()
            .collect();
        assert!(worst(&settled) < 300_000, "{}", worst(&settled));
        let r = rig.ex.report();
        assert_eq!((r.period_us, r.jumps), (19_200, 0));
        assert_eq!(r.sensors.len(), 2);
        assert!(
            r.sensors.values().all(|b| b.is_some_and(|b| b < 100.0)),
            "{r:?}"
        );
    }

    #[test]
    fn a_replay_gives_the_same_exposures_and_the_anchor_holds_between_changes() {
        let (mut a, mut b) = (Rig::new(1_000_000_000), Rig::new(1_000_000_000));
        let ea = a.run(90);
        assert_eq!(ea, b.run(90));
        let anchors = a.ex.take_anchors();
        // the first, then the one after the fit's window: nothing moves it in steady state
        assert_eq!(anchors.len(), 2, "{anchors:?}");
        assert!(anchors.iter().all(|a| a.why == Why::Settled));
        let t0 = a.ex.t0;
        a.run(30);
        assert_eq!(a.ex.t0, t0);
    }

    #[test]
    fn a_jump_of_the_grid_is_followed_within_seconds_and_counted() {
        let mut rig = Rig::new(1_000_000_000);
        rig.run(40);
        rig.shift(7_000);
        let start = rig.now_us;
        let errors = rig.run(20);
        let late: Vec<_> = errors
            .iter()
            .filter(|e| e.0 > start + 5_000_000)
            .copied()
            .collect();
        assert!(worst(&late) < 300_000, "{}", worst(&late));
        let r = rig.ex.report();
        assert_eq!(r.jumps, 1, "{:?}", rig.ex.anchors);
        let anchors = rig.ex.take_anchors();
        let jump = anchors.last().unwrap();
        assert_eq!(jump.why, Why::Jump);
        assert!((jump.moved_ns - 7_000_000).abs() < 300_000, "{jump:?}");
    }

    /// Real CV1 sensors hold their pre-wrap phase for ~5 s after a 32-bit wrap of the dongle clock,
    /// then step once by +(2^32 mod 19200) = +4096 us (with a short stagger across sensors).
    /// Also covers sensors that step immediately at the wrap (0 s delay).
    #[test]
    fn handles_32_bit_wrap_step_for_both_delayed_cv1_sensors_and_instant_snap() {
        const WRAP: u64 = 1 << 32;
        const SHIFT: u64 = WRAP % PERIOD_US as u64; // 4096 us
        for (name, delay_a, delay_b) in [
            ("cv1_delayed_staggered", 4_991_000u64, 5_298_000u64),
            ("instant_snap", 0u64, 0u64),
        ] {
            let start = 4_254_960_000u64;
            let mut rig = Rig::with_origin(start, 18_380);
            rig.wrap_snaps.push((WRAP + delay_a, WRAP + delay_b, SHIFT));
            let errors = rig.run(80);
            let before_snap: Vec<_> = errors
                .iter()
                .filter(|e| e.0 > start + 25_000_000 && e.0 + PERIOD_US as u64 <= WRAP + delay_a)
                .copied()
                .collect();
            let after_snap: Vec<_> = errors
                .iter()
                .filter(|e| e.0 > WRAP + delay_b + 500_000)
                .copied()
                .collect();
            assert!(!before_snap.is_empty(), "{name}");
            assert!(!after_snap.is_empty(), "{name}");
            assert!(
                worst(&before_snap) < 300_000,
                "{name} before: {}",
                worst(&before_snap)
            );
            assert!(
                worst(&after_snap) < 300_000,
                "{name} after: {}",
                worst(&after_snap)
            );
            assert_eq!(rig.ex.report().jumps, 0, "{name}: {:?}", rig.ex.anchors);
            let anchors = rig.ex.take_anchors();
            let wraps: Vec<_> = anchors.iter().filter(|a| a.why == Why::Wrap).collect();
            assert_eq!(wraps.len(), 1, "{name}: {anchors:?}");
            assert_eq!(wraps[0].moved_ns, (SHIFT * 1000) as i64, "{name}");
            // Count increases monotonically with step <= 1 across the entire run.
            let settled_latest: Vec<_> = rig
                .latest
                .iter()
                .filter(|l| l.0 > start + 25_000_000)
                .collect();
            for pair in settled_latest.windows(2) {
                assert!(pair[1].1 >= pair[0].1, "{name}: rewind {pair:?}");
                assert!(pair[1].1 - pair[0].1 <= 1, "{name}: skip {pair:?}");
            }
        }
    }

    #[test]
    fn starting_and_stopping_controllers_keeps_the_grid_accurate() {
        let mut rig = Rig::new(1_000_000_000);
        rig.controllers = false;
        let e1 = rig.run(35);
        rig.controllers = true;
        let e2 = rig.run(35);
        rig.controllers = false;
        let e3 = rig.run(35);
        for (name, e) in [("idle", &e1), ("active", &e2), ("idle2", &e3)] {
            let tail: Vec<_> = e.iter().skip(e.len() / 2).copied().collect();
            assert!(worst(&tail) < 300_000, "{name}: {}", worst(&tail));
        }
        assert_eq!(rig.ex.report().jumps, 0);
    }

    #[test]
    fn a_stopped_sensor_is_excluded_from_anchoring() {
        let mut rig = Rig::new(1_000_000_000);
        rig.run(40);
        rig.sensor_b = false;
        rig.shift(6_000);
        let start = rig.now_us;
        let errors = rig.run(20);
        let late: Vec<_> = errors
            .iter()
            .filter(|e| e.0 > start + 5_000_000)
            .copied()
            .collect();
        assert!(worst(&late) < 300_000, "{}", worst(&late));
        assert_eq!(rig.ex.report().sensors["B"], None);
    }

    #[test]
    fn no_exposure_before_period_or_anchor() {
        let mut ex = DongleExposures::default();
        assert_eq!(ex.frame("A", HOST_FROM_DEVICE_NS + 1_000_000), None);
        assert_eq!(ex.latest(HOST_FROM_DEVICE_NS + 1_000_000), None);
        ex.status(10_000, 0, HOST_FROM_DEVICE_NS + 10_000_000);
        assert_eq!(ex.frame("A", HOST_FROM_DEVICE_NS + 10_000_000), None);
    }

    #[test]
    fn host_ns_matches_exposure_and_lower_envelope() {
        let mut rig = Rig::new(1_000_000_000);
        rig.run(30);
        let h = rig.host(rig.now_us);
        let e = rig.ex.latest(h).unwrap();
        assert_eq!(rig.ex.host_ns(e.device_ns), Some(e.host_ns));
        let expected_host = (e.device_ns - WRAP_NS) + HOST_FROM_DEVICE_NS + 200_000;
        assert!((e.host_ns as i64 - expected_host as i64).abs() < 300_000);
    }
}
