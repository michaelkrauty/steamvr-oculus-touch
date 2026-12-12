// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 michaelkrauty

//! Which Touch controllers are paired to which radio: the Rift headset's, or a FreeTouch
//! dongle's. Kept in `radios.json` in the state directory, so the daemon's Automatic radio can
//! choose the radio the controllers answer to. Radio addresses and controller IDs stay in this
//! private file: nothing else reports them.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

use serde::{Deserialize, Serialize};

pub const FORMAT: &str = "cv1touch-radios";

/// How old a controller's record may get before seeing it again is written down.
const REFRESH_S: u64 = 3600;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum RadioKind {
    Headset,
    Freetouch,
}

/// One controller paired to a radio on one hand: known by its identity once the daemon has seen
/// it (`controller`), by its radio ID once a headset pairing named it (`radio_id`), or by neither
/// while a dongle pairing waits for the daemon to see it.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PairedController {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub controller: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub radio_id: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub slot: Option<u8>,
    pub updated_unix_s: u64,
}

/// A radio and the controllers paired to it on each hand (a daily one and a spare, say).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct RadioEntry {
    pub kind: RadioKind,
    /// Successful dongle pairings whose hand is not yet known, keyed by reply slot.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub reserved_slots: BTreeMap<u8, u64>,
    #[serde(default)]
    pub left: Vec<PairedController>,
    #[serde(default)]
    pub right: Vec<PairedController>,
}

impl RadioEntry {
    fn new(kind: RadioKind) -> Self {
        RadioEntry {
            kind,
            reserved_slots: BTreeMap::new(),
            left: Vec::new(),
            right: Vec::new(),
        }
    }

    fn hand(&self, hand: usize) -> Option<&Vec<PairedController>> {
        match hand {
            crate::shm::HAND_LEFT => Some(&self.left),
            crate::shm::HAND_RIGHT => Some(&self.right),
            _ => None,
        }
    }

    fn hand_mut(&mut self, hand: usize) -> Option<&mut Vec<PairedController>> {
        match hand {
            crate::shm::HAND_LEFT => Some(&mut self.left),
            crate::shm::HAND_RIGHT => Some(&mut self.right),
            _ => None,
        }
    }

    fn is_empty(&self) -> bool {
        self.left.is_empty() && self.right.is_empty() && self.reserved_slots.is_empty()
    }

    /// Drops the controllers `matches` picks from both hands; true if any was dropped.
    fn remove(&mut self, matches: impl Fn(&PairedController) -> bool) -> bool {
        let before = self.left.len() + self.right.len();
        self.left.retain(|p| !matches(p));
        self.right.retain(|p| !matches(p));
        before != self.left.len() + self.right.len()
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct RadioRegistry {
    pub format: String,
    pub version: u32,
    /// The radio kind most recently paired to or seen with a live controller; `Automatic` uses it
    /// when both a Rift headset and a FreeTouch dongle have paired controllers recorded.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub last_kind: Option<RadioKind>,
    /// Keyed by `address_key`.
    #[serde(default)]
    pub radios: BTreeMap<String, RadioEntry>,
}

impl Default for RadioRegistry {
    fn default() -> Self {
        RadioRegistry {
            format: FORMAT.into(),
            version: 1,
            last_kind: None,
            radios: BTreeMap::new(),
        }
    }
}

/// A radio's 5-byte address as 10 lowercase hex digits.
pub fn address_key(addr: &[u8; 5]) -> String {
    use std::fmt::Write;
    addr.iter().fold(String::with_capacity(10), |mut s, b| {
        let _ = write!(s, "{b:02x}");
        s
    })
}

pub fn default_path() -> PathBuf {
    crate::platform::dirs::get().state.join("radios.json")
}

impl RadioRegistry {
    /// Record a successful dongle pairing when its hand is unknown. Several controllers may
    /// share a slot, so existing occupants remain recorded.
    pub fn reserve_dongle_slot(&mut self, addr: &[u8; 5], slot: u8, now_unix_s: u64) -> bool {
        if !(1..=4).contains(&slot) {
            return false;
        }
        let mut changed = false;
        self.set_last_kind(RadioKind::Freetouch, &mut changed);
        let entry = self.radios.entry(address_key(addr)).or_insert_with(|| {
            changed = true;
            RadioEntry::new(RadioKind::Freetouch)
        });
        if entry.kind != RadioKind::Freetouch {
            *entry = RadioEntry::new(RadioKind::Freetouch);
            changed = true;
        }
        changed |= entry.reserved_slots.insert(slot, now_unix_s) != Some(now_unix_s);
        changed
    }

    /// Assign an existing reservation to a learned hand, without guessing a controller identity.
    pub fn reconcile_dongle_slot(&mut self, addr: &[u8; 5], slot: u8, hand: usize) -> bool {
        if hand > 1 || !(1..=4).contains(&slot) {
            return false;
        }
        let Some(entry) = self.radios.get_mut(&address_key(addr)) else {
            return false;
        };
        if entry.kind != RadioKind::Freetouch {
            return false;
        }
        // A live observation may have recorded an occupant before this reconciliation.
        // It does not establish whether that occupant is the newly paired controller.
        if entry
            .hand(hand)
            .expect("known hand")
            .iter()
            .any(|p| p.slot == Some(slot))
        {
            return false;
        }
        let Some(updated_unix_s) = entry.reserved_slots.remove(&slot) else {
            return false;
        };
        entry
            .hand_mut(hand)
            .expect("known hand")
            .push(PairedController {
                controller: None,
                radio_id: None,
                slot: Some(slot),
                updated_unix_s,
            });
        true
    }

    /// A new active stream and two matching reads identified the controller after pairing.
    /// Consume its reservation even if this was a re-pair on the same slot.
    pub fn confirm_dongle_slot(
        &mut self,
        addr: &[u8; 5],
        slot: u8,
        hand: usize,
        id: &str,
        now: u64,
    ) -> bool {
        if hand > 1 || !(1..=4).contains(&slot) {
            return false;
        }
        let reserved = self
            .radios
            .get_mut(&address_key(addr))
            .and_then(|e| e.reserved_slots.remove(&slot))
            .is_some();
        self.record_observed_slot(addr, RadioKind::Freetouch, hand, id, Some(slot), now) || reserved
    }

    /// `hand`'s list on the radio at `addr`, which is made `kind`; None for an unknown hand.
    fn hand_list(
        &mut self,
        addr: &[u8; 5],
        kind: RadioKind,
        hand: usize,
        changed: &mut bool,
    ) -> Option<&mut Vec<PairedController>> {
        let entry = self.radios.entry(address_key(addr)).or_insert_with(|| {
            *changed = true;
            RadioEntry::new(kind)
        });
        if entry.kind != kind {
            entry.kind = kind;
            *changed = true;
        }
        entry.hand_mut(hand)
    }

    /// Drops the controllers `matches` picks from every radio but `key`, and radios left with
    /// none; true if any was dropped.
    fn remove_elsewhere(&mut self, key: &str, matches: impl Fn(&PairedController) -> bool) -> bool {
        let mut changed = false;
        for (k, e) in &mut self.radios {
            if k != key {
                changed |= e.remove(&matches);
            }
        }
        self.radios.retain(|k, e| k == key || !e.is_empty());
        changed
    }

    fn set_last_kind(&mut self, kind: RadioKind, changed: &mut bool) {
        if self.last_kind != Some(kind) {
            self.last_kind = Some(kind);
            *changed = true;
        }
    }

    /// The daemon saw controller `controller_id` on `hand` of the radio at `addr`. A controller
    /// is paired to one radio at a time, so it leaves any other. A placeholder a pairing left on
    /// that hand takes its identity. False when nothing changed, or only a timestamp less than
    /// `REFRESH_S` old would have.
    pub fn record_observed(
        &mut self,
        addr: &[u8; 5],
        kind: RadioKind,
        hand: usize,
        controller_id: &str,
        now_unix_s: u64,
    ) -> bool {
        self.record_observed_slot(addr, kind, hand, controller_id, None, now_unix_s)
    }

    /// Like `record_observed`, also recording a FreeTouch dongle reply slot (`1..=4`) when known.
    pub fn record_observed_slot(
        &mut self,
        addr: &[u8; 5],
        kind: RadioKind,
        hand: usize,
        controller_id: &str,
        slot: Option<u8>,
        now_unix_s: u64,
    ) -> bool {
        if hand > 1 {
            return false;
        }
        let slot = slot.filter(|&s| (1..=4).contains(&s));
        let key = address_key(addr);
        let mut changed =
            self.remove_elsewhere(&key, |p| p.controller.as_deref() == Some(controller_id));
        let switched = self.last_kind != Some(kind);
        self.set_last_kind(kind, &mut changed);
        let list = self
            .hand_list(addr, kind, hand, &mut changed)
            .expect("a known hand");
        if let Some(p) = list
            .iter_mut()
            .find(|p| p.controller.as_deref() == Some(controller_id))
        {
            if let Some(s) = slot {
                if p.slot != Some(s) {
                    p.slot = Some(s);
                    p.updated_unix_s = now_unix_s;
                    changed = true;
                }
            }
            if switched || now_unix_s.saturating_sub(p.updated_unix_s) >= REFRESH_S {
                p.updated_unix_s = now_unix_s;
                changed = true;
            }
            // Pairing may have learned the hand and slot before it could read this ID.
            // Keep other occupants and reservations whose hand is still unknown.
            if kind == RadioKind::Freetouch && slot.is_some() {
                let before = list.len();
                list.retain(|p| p.slot != slot || p.controller.is_some() || p.radio_id.is_some());
                changed |= list.len() != before;
            }
        } else if let Some(idx) = list
            .iter()
            .position(|p| p.controller.is_none() && p.slot == slot)
            .or_else(|| {
                list.iter()
                    .position(|p| p.controller.is_none() && p.slot.is_none())
            })
        {
            let p = &mut list[idx];
            p.controller = Some(controller_id.to_owned());
            if slot.is_some() {
                p.slot = slot;
            }
            p.updated_unix_s = now_unix_s;
            changed = true;
        } else {
            list.push(PairedController {
                controller: Some(controller_id.to_owned()),
                radio_id: None,
                slot,
                updated_unix_s: now_unix_s,
            });
            changed = true;
        }
        changed
    }

    /// `cv1touch pair` paired a controller to `hand` of the radio at `addr`: known by its radio
    /// ID on a headset (`radio_id`), which then leaves any other radio, and by nothing on a
    /// dongle, where re-pairing a hand already listed only refreshes it. True when changed.
    pub fn record_paired(
        &mut self,
        addr: &[u8; 5],
        kind: RadioKind,
        hand: usize,
        radio_id: Option<&str>,
        now_unix_s: u64,
    ) -> bool {
        self.record_pairing((addr, kind), hand, radio_id, None, now_unix_s, true)
    }

    /// Like `record_paired`, also recording a FreeTouch dongle reply slot (`1..=4`) when known.
    pub fn record_paired_slot(
        &mut self,
        addr: &[u8; 5],
        kind: RadioKind,
        hand: usize,
        radio_id: Option<&str>,
        slot: Option<u8>,
        now_unix_s: u64,
    ) -> bool {
        self.record_pairing((addr, kind), hand, radio_id, slot, now_unix_s, true)
    }

    /// Passive check (`cv1touch pair --check`): records what answers `addr` without overriding a
    /// preferred radio kind already set by an active pairing or daemon session.
    pub fn record_checked(
        &mut self,
        addr: &[u8; 5],
        kind: RadioKind,
        hand: usize,
        radio_id: Option<&str>,
        now_unix_s: u64,
    ) -> bool {
        self.record_pairing((addr, kind), hand, radio_id, None, now_unix_s, false)
    }

    fn record_pairing(
        &mut self,
        (addr, kind): (&[u8; 5], RadioKind),
        hand: usize,
        radio_id: Option<&str>,
        slot: Option<u8>,
        now_unix_s: u64,
        make_preferred: bool,
    ) -> bool {
        if hand > 1 {
            return false;
        }
        let slot = slot.filter(|&s| (1..=4).contains(&s));
        let key = address_key(addr);
        let mut changed = match radio_id {
            Some(rid) => self.remove_elsewhere(&key, |p| p.radio_id.as_deref() == Some(rid)),
            None => false,
        };
        if make_preferred || self.last_kind.is_none() {
            self.set_last_kind(kind, &mut changed);
        }
        let list = self
            .hand_list(addr, kind, hand, &mut changed)
            .expect("a known hand");
        let existing = match radio_id {
            Some(rid) => list
                .iter()
                .position(|p| p.radio_id.as_deref() == Some(rid))
                .or_else(|| {
                    (!make_preferred && list.len() == 1 && list[0].radio_id.is_none()).then_some(0)
                }),
            None => match slot {
                Some(s) => list.iter().position(|p| p.slot == Some(s)),
                None => list
                    .iter()
                    .enumerate()
                    .max_by_key(|(_, p)| p.updated_unix_s)
                    .map(|(i, _)| i),
            },
        };
        match existing.map(|i| &mut list[i]) {
            Some(p) => {
                if let Some(rid) = radio_id {
                    if p.radio_id.is_none() {
                        p.radio_id = Some(rid.to_owned());
                        changed = true;
                    }
                }
                if let Some(s) = slot {
                    if p.slot != Some(s) {
                        p.slot = Some(s);
                        changed = true;
                    }
                }
                if make_preferred && p.updated_unix_s != now_unix_s {
                    p.updated_unix_s = now_unix_s;
                    changed = true;
                }
            }
            None => {
                list.push(PairedController {
                    controller: None,
                    radio_id: radio_id.map(str::to_owned),
                    slot,
                    updated_unix_s: now_unix_s,
                });
                changed = true;
            }
        }
        changed
    }

    /// How many controllers, known by their ID, are paired to the FreeTouch dongle at `addr`.
    pub fn dongle_controllers(&self, addr: &[u8; 5]) -> usize {
        self.radios
            .get(&address_key(addr))
            .filter(|e| e.kind == RadioKind::Freetouch)
            .map_or(0, |e| {
                e.left
                    .iter()
                    .chain(&e.right)
                    .filter(|p| p.controller.is_some())
                    .count()
            })
    }

    /// Reply slots (`1..=4`) known to be in use on the FreeTouch dongle at `addr`, mapped to each
    /// slot's newest update timestamp. Legacy entries with no recorded slot imply FreeTouch's
    /// hand defaults (slot 1 for left, slot 2 for right).
    pub fn dongle_slot_ages(&self, addr: &[u8; 5]) -> BTreeMap<u8, u64> {
        let mut slots = BTreeMap::new();
        let Some(entry) = self.radios.get(&address_key(addr)) else {
            return slots;
        };
        if entry.kind != RadioKind::Freetouch {
            return slots;
        }
        for (&slot, &timestamp) in &entry.reserved_slots {
            if (1..=4).contains(&slot) {
                slots.insert(slot, timestamp);
            }
        }
        for (default_slot, list) in [(1u8, &entry.left), (2u8, &entry.right)] {
            for p in list {
                let slot = p
                    .slot
                    .filter(|&s| (1..=4).contains(&s))
                    .unwrap_or(default_slot);
                slots
                    .entry(slot)
                    .and_modify(|t: &mut u64| *t = (*t).max(p.updated_unix_s))
                    .or_insert(p.updated_unix_s);
            }
        }
        slots
    }

    /// Whether any controller is paired to `hand` of the radio at `addr`.
    pub fn is_hand_paired(&self, addr: &[u8; 5], hand: usize) -> bool {
        self.radios
            .get(&address_key(addr))
            .and_then(|e| e.hand(hand))
            .is_some_and(|l| !l.is_empty())
    }

    /// History for another device of the same kind does not belong to this radio.
    pub fn known_radio(&self, addr: &[u8; 5], kind: RadioKind) -> bool {
        self.radios
            .get(&address_key(addr))
            .is_some_and(|e| e.kind == kind && !e.is_empty())
    }

    /// With both radios connected, check a preferred headset only if there is a paired
    /// dongle to try instead. A failed read leaves the original preference intact. The
    /// dongle's own address is checked when its port identifies itself.
    pub fn preference_on_usb(&self) -> Option<RadioKind> {
        self.preference_with_headset(|| {
            use crate::platform::hid;
            let mut dev = hid::FeatureDevice::open(&hid::headset_interface(0)?).ok()?;
            crate::pairing::headset_address(&mut dev).ok()
        })
    }

    fn preference_with_headset(&self, read: impl FnOnce() -> Option<[u8; 5]>) -> Option<RadioKind> {
        let preferred = self.preferred_kind();
        if preferred == Some(RadioKind::Headset)
            && self.paired_kinds().1
            && read().is_some_and(|addr| !self.known_radio(&addr, RadioKind::Headset))
        {
            Some(RadioKind::Freetouch)
        } else {
            preferred
        }
    }

    /// Whether any headset, and whether any FreeTouch dongle, has a controller paired to it.
    pub fn paired_kinds(&self) -> (bool, bool) {
        let paired = |kind| {
            self.radios
                .values()
                .any(|e| e.kind == kind && !e.is_empty())
        };
        (paired(RadioKind::Headset), paired(RadioKind::Freetouch))
    }

    /// Which radio kind `Automatic` tries first when both a Rift headset and a FreeTouch dongle
    /// are plugged in: the only kind with paired controllers, else the kind most recently paired
    /// to or seen with a live controller (`last_kind`, falling back to the newest timestamp), or
    /// None when no paired controllers are recorded.
    pub fn preferred_kind(&self) -> Option<RadioKind> {
        match self.paired_kinds() {
            (true, false) => Some(RadioKind::Headset),
            (false, true) => Some(RadioKind::Freetouch),
            (false, false) => None,
            (true, true) => self.last_kind.or_else(|| {
                let newest = |kind| {
                    self.radios
                        .values()
                        .filter(|e| e.kind == kind)
                        .flat_map(|e| e.left.iter().chain(&e.right))
                        .map(|p| p.updated_unix_s)
                        .max()
                        .unwrap_or(0)
                };
                if newest(RadioKind::Freetouch) > newest(RadioKind::Headset) {
                    Some(RadioKind::Freetouch)
                } else {
                    Some(RadioKind::Headset)
                }
            }),
        }
    }
}

/// The registry at `path`; empty when it is missing or unreadable.
pub fn load(path: &Path) -> RadioRegistry {
    std::fs::read_to_string(path)
        .ok()
        .and_then(|t| serde_json::from_str::<RadioRegistry>(&t).ok())
        .filter(|r| r.format == FORMAT)
        .unwrap_or_default()
}

/// Writes `registry` to `path` through a temporary file under the registry's lock.
pub fn save(path: &Path, registry: &RadioRegistry) -> Result<(), String> {
    with_lock(path, || save_unlocked(path, registry))
}

/// Applies `f` to the registry on disk at `path` under its lock, saving it when `f` says it
/// changed, so the daemon and `cv1touch pair` never undo each other. The registry as it is now.
pub fn update_file(
    path: &Path,
    f: impl FnOnce(&mut RadioRegistry) -> bool,
) -> Result<RadioRegistry, String> {
    with_lock(path, || {
        let mut registry = load(path);
        if f(&mut registry) {
            save_unlocked(path, &registry)?;
        }
        Ok(registry)
    })
}

static NEXT_TMP_ID: AtomicU64 = AtomicU64::new(0);

fn with_lock<T>(path: &Path, f: impl FnOnce() -> Result<T, String>) -> Result<T, String> {
    use crate::platform::fs;
    if let Some(dir) = path.parent().filter(|d| !d.as_os_str().is_empty()) {
        fs::create_private_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    }
    let mut lock = path.as_os_str().to_os_string();
    lock.push(".lock");
    let lock = PathBuf::from(lock);
    let _guard = fs::lock_file(&lock).map_err(|e| format!("{}: {e}", lock.display()))?;
    f()
}

fn save_unlocked(path: &Path, registry: &RadioRegistry) -> Result<(), String> {
    use crate::platform::fs;
    use std::io::Write;
    let name = path
        .file_name()
        .and_then(|n| n.to_str())
        .unwrap_or("radios.json");
    let seq = NEXT_TMP_ID.fetch_add(1, Ordering::Relaxed);
    let tmp = path.with_file_name(format!(".{name}.{}.{seq}.tmp", std::process::id()));
    let text = serde_json::to_string_pretty(registry).map_err(|e| e.to_string())?;
    let write = || -> std::io::Result<()> {
        let mut f = fs::create_private(&tmp)?;
        f.write_all(text.as_bytes())?;
        f.sync_all()?;
        fs::rename_replacing(&tmp, path)
    };
    write().map_err(|e| {
        let _ = std::fs::remove_file(&tmp);
        format!("{}: {e}", path.display())
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::shm::{HAND_LEFT, HAND_RIGHT};
    use RadioKind::{Freetouch, Headset};

    const HMD: [u8; 5] = [0x01, 0x02, 0x03, 0x04, 0xab];
    const DONGLE: [u8; 5] = [0xf0, 0x0d, 0, 0, 0x01];

    fn controllers(r: &RadioRegistry, addr: &[u8; 5], hand: usize) -> Vec<PairedController> {
        r.radios
            .get(&address_key(addr))
            .and_then(|e| e.hand(hand))
            .cloned()
            .unwrap_or_default()
    }

    #[test]
    fn addresses_are_ten_lowercase_hex_digits() {
        assert_eq!(address_key(&HMD), "01020304ab");
    }

    #[test]
    fn an_observed_controller_is_recorded_once_and_refreshed_hourly() {
        let mut r = RadioRegistry::default();
        assert!(r.record_observed(&HMD, Headset, HAND_LEFT, "aa", 1000));
        assert!(r.is_hand_paired(&HMD, HAND_LEFT));
        assert!(!r.is_hand_paired(&HMD, HAND_RIGHT));
        assert!(!r.is_hand_paired(&DONGLE, HAND_LEFT));
        // seen again within the hour: nothing to write
        assert!(!r.record_observed(&HMD, Headset, HAND_LEFT, "aa", 1000 + REFRESH_S - 1));
        assert!(r.record_observed(&HMD, Headset, HAND_LEFT, "aa", 1000 + REFRESH_S));
        let list = controllers(&r, &HMD, HAND_LEFT);
        assert_eq!(list.len(), 1);
        assert_eq!(list[0].updated_unix_s, 1000 + REFRESH_S);
        assert!(!r.record_observed(&HMD, Headset, 2, "aa", 1000));
    }

    #[test]
    fn a_controller_moves_between_headset_and_dongle() {
        let mut r = RadioRegistry::default();
        r.record_observed(&HMD, Headset, HAND_RIGHT, "aa", 10);
        r.record_observed(&HMD, Headset, HAND_LEFT, "bb", 10);
        assert_eq!(r.paired_kinds(), (true, false));
        // the right controller is paired to the dongle
        assert!(r.record_observed(&DONGLE, Freetouch, HAND_RIGHT, "aa", 20));
        assert!(!r.is_hand_paired(&HMD, HAND_RIGHT));
        assert!(r.is_hand_paired(&HMD, HAND_LEFT));
        assert!(r.is_hand_paired(&DONGLE, HAND_RIGHT));
        assert_eq!(r.paired_kinds(), (true, true));
        // then the left one: the headset is left with none and dropped
        r.record_observed(&DONGLE, Freetouch, HAND_LEFT, "bb", 30);
        assert_eq!(r.paired_kinds(), (false, true));
        assert!(!r.radios.contains_key(&address_key(&HMD)));
        // and back
        r.record_observed(&HMD, Headset, HAND_RIGHT, "aa", 40);
        assert!(!r.is_hand_paired(&DONGLE, HAND_RIGHT));
        assert!(r.is_hand_paired(&DONGLE, HAND_LEFT));
        assert_eq!(r.paired_kinds(), (true, true));
    }

    #[test]
    fn a_hand_may_have_several_controllers() {
        let mut r = RadioRegistry::default();
        r.record_observed(&DONGLE, Freetouch, HAND_LEFT, "daily", 10);
        assert!(r.record_observed(&DONGLE, Freetouch, HAND_LEFT, "spare", 20));
        let ids: Vec<_> = controllers(&r, &DONGLE, HAND_LEFT)
            .into_iter()
            .map(|p| p.controller.unwrap())
            .collect();
        assert_eq!(ids, ["daily", "spare"]);
    }

    #[test]
    fn a_pairing_placeholder_takes_the_identity_the_daemon_sees() {
        let mut r = RadioRegistry::default();
        // a headset pairing names the controller's radio ID
        assert!(r.record_paired(&HMD, Headset, HAND_LEFT, Some("1234abcd"), 10));
        assert!(r.is_hand_paired(&HMD, HAND_LEFT));
        assert!(r.record_observed(&HMD, Headset, HAND_LEFT, "aa", 20));
        assert_eq!(
            controllers(&r, &HMD, HAND_LEFT),
            [PairedController {
                controller: Some("aa".into()),
                radio_id: Some("1234abcd".into()),
                slot: None,
                updated_unix_s: 20,
            }]
        );
        // a dongle pairing names nothing; re-pairing the hand refreshes it
        assert!(r.record_paired(&DONGLE, Freetouch, HAND_RIGHT, None, 30));
        assert!(!r.record_paired(&DONGLE, Freetouch, HAND_RIGHT, None, 30));
        assert!(r.record_paired(&DONGLE, Freetouch, HAND_RIGHT, None, 31));
        assert_eq!(controllers(&r, &DONGLE, HAND_RIGHT).len(), 1);
        r.record_observed(&DONGLE, Freetouch, HAND_RIGHT, "cc", 40);
        assert_eq!(
            controllers(&r, &DONGLE, HAND_RIGHT)[0]
                .controller
                .as_deref(),
            Some("cc")
        );
        // the same radio ID paired to another headset leaves the first
        r.record_paired(&[9; 5], Headset, HAND_LEFT, Some("1234abcd"), 50);
        assert!(!r.is_hand_paired(&HMD, HAND_LEFT));
    }

    #[test]
    fn paired_kinds_report_each_kind_with_a_controller() {
        let mut r = RadioRegistry::default();
        assert_eq!(r.paired_kinds(), (false, false));
        r.record_paired(&DONGLE, Freetouch, HAND_LEFT, None, 1);
        assert_eq!(r.paired_kinds(), (false, true));
        r.record_paired(&HMD, Headset, HAND_RIGHT, Some("01"), 1);
        assert_eq!(r.paired_kinds(), (true, true));
    }

    #[test]
    fn preferred_kind_follows_most_recent_pairing_or_session() {
        let mut r = RadioRegistry::default();
        assert_eq!(r.preferred_kind(), None);
        // controllers previously used on the headset
        r.record_observed(&HMD, Headset, HAND_LEFT, "aa", 10);
        r.record_observed(&HMD, Headset, HAND_RIGHT, "bb", 10);
        assert_eq!(r.preferred_kind(), Some(Headset));
        // pairing a controller to the dongle without an identity still prefers the dongle
        r.record_paired(&DONGLE, Freetouch, HAND_LEFT, None, 20);
        assert_eq!(r.paired_kinds(), (true, true));
        assert_eq!(r.preferred_kind(), Some(Freetouch));
        // a passive check on the headset does not override the dongle preference
        r.record_checked(&HMD, Headset, HAND_LEFT, Some("1234abcd"), 25);
        assert_eq!(r.preferred_kind(), Some(Freetouch));
        // observing a live controller on the headset switches preference back even within REFRESH_S
        assert!(r.record_observed(&HMD, Headset, HAND_LEFT, "aa", 30));
        assert_eq!(r.preferred_kind(), Some(Headset));
        // a second observation on the same radio within REFRESH_S does not rewrite
        assert!(!r.record_observed(&HMD, Headset, HAND_LEFT, "aa", 35));
        // pairing both controllers to the dongle with their identities clears the headset entry
        r.record_observed(&DONGLE, Freetouch, HAND_LEFT, "aa", 40);
        r.record_observed(&DONGLE, Freetouch, HAND_RIGHT, "bb", 40);
        assert_eq!(r.paired_kinds(), (false, true));
        assert_eq!(r.preferred_kind(), Some(Freetouch));
        // legacy registries without last_kind break ties by newest timestamp
        let mut legacy = RadioRegistry::default();
        legacy.record_observed(&HMD, Headset, HAND_LEFT, "aa", 10);
        legacy.record_paired(&DONGLE, Freetouch, HAND_RIGHT, None, 20);
        legacy.last_kind = None;
        assert_eq!(legacy.preferred_kind(), Some(Freetouch));
        legacy.record_observed(&HMD, Headset, HAND_LEFT, "aa", 5000);
        legacy.last_kind = None;
        assert_eq!(legacy.preferred_kind(), Some(Headset));
    }

    #[test]
    fn the_registry_saves_atomically_and_a_bad_file_is_empty() {
        let tmp = tempfile::tempdir().unwrap();
        let path = tmp.path().join("state/radios.json");
        assert_eq!(load(&path), RadioRegistry::default());
        let mut r = RadioRegistry::default();
        r.record_observed(&HMD, Headset, HAND_LEFT, "aa", 10);
        save(&path, &r).unwrap();
        assert_eq!(load(&path), r);
        let text = std::fs::read_to_string(&path).unwrap();
        assert!(text.contains("\"cv1touch-radios\"") && text.contains("\"headset\""));
        // an update applies to what is on disk, not to a stale copy
        let merged = update_file(&path, |r| {
            r.record_paired(&DONGLE, Freetouch, HAND_RIGHT, None, 20)
        })
        .unwrap();
        assert_eq!(load(&path), merged);
        assert_eq!(merged.paired_kinds(), (true, true));
        // no temporary file is left behind
        let names: Vec<_> = std::fs::read_dir(path.parent().unwrap())
            .unwrap()
            .map(|e| e.unwrap().file_name().into_string().unwrap())
            .filter(|n| n.ends_with(".tmp"))
            .collect();
        assert!(names.is_empty(), "{names:?}");
        std::fs::write(&path, "{ not json").unwrap();
        assert_eq!(load(&path), RadioRegistry::default());
    }

    #[test]
    fn dongle_slots_are_tracked_and_legacy_entries_imply_hand_defaults() {
        let mut r = RadioRegistry::default();
        // Legacy entries without explicit slots imply slot 1 for left and slot 2 for right.
        r.record_observed(&DONGLE, Freetouch, HAND_LEFT, "l1", 10);
        r.record_observed(&DONGLE, Freetouch, HAND_RIGHT, "r1", 20);
        let ages = r.dongle_slot_ages(&DONGLE);
        assert_eq!(ages.get(&1), Some(&10));
        assert_eq!(ages.get(&2), Some(&20));
        assert_eq!(ages.len(), 2);
        // Recording explicit slots for a second pair tracks slots 3 and 4 independently.
        assert!(r.record_observed_slot(&DONGLE, Freetouch, HAND_LEFT, "l2", Some(3), 30));
        assert!(r.record_paired_slot(&DONGLE, Freetouch, HAND_RIGHT, None, Some(4), 40));
        let ages = r.dongle_slot_ages(&DONGLE);
        assert_eq!(ages.get(&3), Some(&30));
        assert_eq!(ages.get(&4), Some(&40));
        // Re-pairing an existing controller moves its recorded slot without duplicating it.
        assert!(r.record_observed_slot(&DONGLE, Freetouch, HAND_LEFT, "l1", Some(3), 50));
        let ages = r.dongle_slot_ages(&DONGLE);
        assert!(!ages.contains_key(&1));
        assert_eq!(ages.get(&3), Some(&50));
        // Headset entries never contribute dongle slots.
        r.record_observed(&HMD, Headset, HAND_LEFT, "h1", 60);
        assert!(r.dongle_slot_ages(&HMD).is_empty());
        // Controllers known by ID: l1, r1 and l2, not the right paired without one.
        assert_eq!(r.dongle_controllers(&DONGLE), 3);
        assert_eq!(r.dongle_controllers(&HMD), 0);
    }

    #[test]
    fn automatic_uses_the_history_of_the_connected_radios() {
        let mut r = RadioRegistry::default();
        r.record_observed(&HMD, Headset, HAND_LEFT, "left", 10);
        assert_eq!(r.preference_with_headset(|| panic!()), Some(Headset));
        r.reserve_dongle_slot(&DONGLE, 1, 20);
        assert_eq!(r.preference_with_headset(|| panic!()), Some(Freetouch));
        assert!(r.known_radio(&DONGLE, Freetouch));
        assert!(!r.known_radio(&[99; 5], Freetouch));
        assert!(!r.known_radio(&HMD, Freetouch));
        r.record_observed(&HMD, Headset, HAND_LEFT, "left", 30);
        assert_eq!(r.preference_with_headset(|| Some(HMD)), Some(Headset));
        assert_eq!(r.preference_with_headset(|| None), Some(Headset));
        assert_eq!(r.preference_with_headset(|| Some([99; 5])), Some(Freetouch));
    }

    #[test]
    fn a_repaired_controller_takes_its_new_slot_without_leaving_a_placeholder() {
        let mut r = RadioRegistry::default();
        r.record_observed_slot(&DONGLE, Freetouch, HAND_RIGHT, "known", Some(4), 10);
        r.reserve_dongle_slot(&DONGLE, 1, 20);
        assert!(r.reconcile_dongle_slot(&DONGLE, 1, HAND_RIGHT));
        assert!(r.record_observed_slot(&DONGLE, Freetouch, HAND_RIGHT, "known", Some(1), 30));
        assert_eq!(controllers(&r, &DONGLE, HAND_RIGHT).len(), 1);
        assert_eq!(r.dongle_slot_ages(&DONGLE), BTreeMap::from([(1, 30)]));
        r.record_observed_slot(&DONGLE, Freetouch, HAND_RIGHT, "known", Some(2), 40);
        assert_eq!(r.dongle_slot_ages(&DONGLE), BTreeMap::from([(2, 40)]));
    }

    #[test]
    fn an_existing_duplicate_is_removed_on_disk_without_waiting_for_refresh() {
        let tmp = tempfile::tempdir().unwrap();
        let path = tmp.path().join("radios.json");
        let mut r = RadioRegistry::default();
        r.record_observed_slot(&DONGLE, Freetouch, HAND_RIGHT, "known", Some(1), 30);
        r.record_observed_slot(&DONGLE, Freetouch, HAND_RIGHT, "spare", Some(1), 31);
        r.record_paired_slot(&DONGLE, Freetouch, HAND_LEFT, None, Some(1), 32);
        r.record_paired_slot(&DONGLE, Freetouch, HAND_RIGHT, None, Some(3), 33);
        r.reserve_dongle_slot(&DONGLE, 1, 34);
        let expected = r.clone();
        // Older registries can have both the identified controller and its earlier placeholder.
        r.radios
            .get_mut(&address_key(&DONGLE))
            .unwrap()
            .right
            .push(PairedController {
                controller: None,
                radio_id: None,
                slot: Some(1),
                updated_unix_s: 20,
            });
        save(&path, &r).unwrap();
        let observe = |r: &mut RadioRegistry| {
            r.record_observed_slot(&DONGLE, Freetouch, HAND_RIGHT, "known", Some(1), 35)
        };
        update_file(&path, observe).unwrap();
        let mut saved = load(&path);
        assert_eq!(saved, expected);
        assert!(!observe(&mut saved));
    }

    #[test]
    fn an_unknown_slot_cannot_claim_a_specific_dongle_pairing() {
        let mut r = RadioRegistry::default();
        r.record_paired_slot(&DONGLE, Freetouch, HAND_LEFT, None, Some(3), 10);
        r.record_observed(&DONGLE, Freetouch, HAND_LEFT, "other", 20);
        assert_eq!(
            r.dongle_slot_ages(&DONGLE),
            BTreeMap::from([(1, 20), (3, 10)])
        );
    }

    #[test]
    fn a_confirmed_repair_preserves_other_slots_and_releases_its_reservation() {
        let mut r = RadioRegistry::default();
        r.reserve_dongle_slot(&DONGLE, 1, 10);
        r.reconcile_dongle_slot(&DONGLE, 1, HAND_LEFT);
        r.record_observed(&HMD, Headset, HAND_LEFT, "moved", 11);
        r.reserve_dongle_slot(&DONGLE, 2, 12);
        assert!(r.confirm_dongle_slot(&DONGLE, 2, HAND_LEFT, "moved", 13));
        assert_eq!(r.paired_kinds(), (false, true));
        assert_eq!(
            r.dongle_slot_ages(&DONGLE),
            BTreeMap::from([(1, 10), (2, 13)])
        );
        r.reserve_dongle_slot(&DONGLE, 2, 14);
        assert!(r.confirm_dongle_slot(&DONGLE, 2, HAND_LEFT, "moved", 14));
        assert!(r.radios[&address_key(&DONGLE)].reserved_slots.is_empty());
        r.record_observed_slot(&DONGLE, Freetouch, HAND_LEFT, "moved", Some(3), 15);
        assert_eq!(
            r.dongle_slot_ages(&DONGLE),
            BTreeMap::from([(1, 10), (3, 15)])
        );
    }

    #[test]
    fn unknown_hand_reservation_survives_reload_and_reconciles() {
        let tmp = tempfile::tempdir().unwrap();
        let path = tmp.path().join("radios.json");
        let mut r = RadioRegistry::default();
        r.record_observed_slot(&DONGLE, Freetouch, HAND_LEFT, "old", Some(3), 1);
        assert!(r.reserve_dongle_slot(&DONGLE, 3, 20));
        assert!(r.is_hand_paired(&DONGLE, HAND_LEFT));
        assert!(!r.is_hand_paired(&DONGLE, HAND_RIGHT));
        assert_eq!(r.dongle_slot_ages(&DONGLE).get(&3), Some(&20));
        save(&path, &r).unwrap();
        let mut r = load(&path);
        assert_eq!(r.dongle_slot_ages(&DONGLE).get(&3), Some(&20));
        assert!(!r.reconcile_dongle_slot(&DONGLE, 3, 2));
        assert!(r.reconcile_dongle_slot(&DONGLE, 3, HAND_RIGHT));
        assert!(!r.reconcile_dongle_slot(&DONGLE, 3, HAND_LEFT));
        assert!(r.is_hand_paired(&DONGLE, HAND_RIGHT));
        assert_eq!(r.dongle_controllers(&DONGLE), 1);
        assert!(r.record_observed_slot(&DONGLE, Freetouch, HAND_RIGHT, "new", Some(3), 30));
        assert_eq!(r.dongle_controllers(&DONGLE), 2);
    }

    #[test]
    fn observed_before_reconciliation_preserves_ambiguous_reservation() {
        let mut r = RadioRegistry::default();
        r.reserve_dongle_slot(&DONGLE, 3, 10);
        r.record_observed_slot(&DONGLE, Freetouch, HAND_LEFT, "known", Some(3), 11);
        assert!(!r.reconcile_dongle_slot(&DONGLE, 3, HAND_LEFT));
        let entry = &r.radios[&address_key(&DONGLE)];
        assert_eq!(entry.reserved_slots.get(&3), Some(&10));
        assert_eq!(entry.left.len(), 1);
        assert_eq!(entry.left[0].controller.as_deref(), Some("known"));
    }

    #[test]
    fn observation_does_not_reconcile_an_ambiguous_reservation() {
        let mut r = RadioRegistry::default();
        assert!(!r.reserve_dongle_slot(&DONGLE, 0, 1));
        r.reserve_dongle_slot(&DONGLE, 3, 10);
        r.record_observed_slot(&DONGLE, Freetouch, HAND_LEFT, "other", Some(4), 11);
        assert_eq!(r.dongle_slot_ages(&DONGLE).get(&3), Some(&10));
        r.record_observed_slot(&DONGLE, Freetouch, HAND_RIGHT, "new", Some(3), 12);
        assert!(r.reconcile_dongle_slot(&DONGLE, 3, HAND_LEFT));
        assert_eq!(
            controllers(&r, &DONGLE, HAND_RIGHT)[0]
                .controller
                .as_deref(),
            Some("new")
        );
        assert!(!r.reconcile_dongle_slot(&DONGLE, 3, HAND_LEFT));
    }
}
