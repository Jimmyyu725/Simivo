//! Fog-safe belief memory without hidden ID leakage, plus an epoch-scoped blackboard.

use std::cmp::Reverse;
use std::collections::BTreeMap;
use std::collections::btree_map::Entry;
use std::fmt;

use crate::perception::{PerceptionSnapshot, SenseChannel, Stimulus};
use crate::{AiError, Epoch, Hasher64, SimTick, SubjectId};

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
struct RedactedId(SubjectId);

#[cfg(feature = "serde")]
mod vec_map {
    use serde::{Deserialize, Deserializer, Serialize, Serializer};
    use std::collections::BTreeMap;

    pub fn serialize<S, K, V>(map: &BTreeMap<K, V>, serializer: S) -> Result<S::Ok, S::Error>
    where
        S: Serializer,
        K: Serialize,
        V: Serialize,
    {
        let pairs: Vec<(&K, &V)> = map.iter().collect();
        pairs.serialize(serializer)
    }

    pub fn deserialize<'de, D, K, V>(deserializer: D) -> Result<BTreeMap<K, V>, D::Error>
    where
        D: Deserializer<'de>,
        K: Deserialize<'de> + Ord,
        V: Deserialize<'de>,
    {
        let pairs = Vec::<(K, V)>::deserialize(deserializer)?;
        Ok(pairs.into_iter().collect())
    }
}

impl fmt::Debug for RedactedId {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("<hidden>")
    }
}

/// A remembered belief about an external subject.
/// Intentionally omits `SubjectId` so callers cannot target hidden handles after loss of sight.
#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct MemoryFact<P, T> {
    pub position: P,
    pub payload: T,
    pub channel: SenseChannel,
    pub last_seen: SimTick,
    pub intensity: u32,
}

impl<P, T> MemoryFact<P, T> {
    /// Simulation ticks elapsed since this belief was last observed.
    pub const fn age(&self, now: SimTick) -> u64 {
        now.saturating_sub(self.last_seen)
    }
}

/// Summary of one [`MemoryStore::ingest`] or [`MemoryStore::observe`] update.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct MemoryReport {
    pub reset: bool,
    pub expired: usize,
    pub disproved: usize,
    pub evicted: usize,
    pub refreshed: usize,
    pub active: usize,
}

/// Bounded, fog-safe, disprovable belief store correlated internally by hidden `SubjectId`.
#[derive(Clone, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "serde",
    serde(bound(
        serialize = "P: serde::Serialize, T: serde::Serialize",
        deserialize = "P: serde::Deserialize<'de>, T: serde::Deserialize<'de>"
    ))
)]
pub struct MemoryStore<P, T> {
    epoch: Option<Epoch>,
    last_tick: SimTick,
    capacity: usize,
    #[cfg_attr(feature = "serde", serde(with = "vec_map"))]
    entries: BTreeMap<RedactedId, MemoryFact<P, T>>,
}

impl<P: Copy + Ord, T: Clone + Ord> MemoryStore<P, T> {
    pub fn new(capacity: usize) -> Result<Self, AiError> {
        if capacity == 0 {
            return Err(AiError::InvalidCapacity);
        }
        Ok(Self { epoch: None, last_tick: 0, capacity, entries: BTreeMap::new() })
    }

    pub const fn capacity(&self) -> usize {
        self.capacity
    }

    pub const fn epoch(&self) -> Option<Epoch> {
        self.epoch
    }

    pub const fn last_tick(&self) -> SimTick {
        self.last_tick
    }

    pub fn len(&self) -> usize {
        self.entries.len()
    }

    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    pub fn clear(&mut self) {
        self.entries.clear();
    }

    /// Ingest a visibility-filtered snapshot for `(snapshot.epoch(), snapshot.tick())`:
    /// 1. Rejects stale epochs (`epoch < active`) with `AiError::StaleEpoch`.
    /// 2. Resets if `epoch > active` or `tick < last_tick`.
    /// 3. Purges existing beliefs that expired (`tick.saturating_sub(last_seen) >= ttl(fact)`)
    ///    or are disproved (`disproved(fact)`), BEFORE inserting live sightings.
    /// 4. Consolidates live stimuli per subject (highest `channel.precedence()`, then highest
    ///    `intensity`, then canonical `(position, payload)`) and inserts/refreshes them.
    /// 5. Enforces `capacity` by deterministically evicting oldest (`last_seen`, lowest `intensity`,
    ///    canonical fact key).
    pub fn ingest(
        &mut self,
        snapshot: &PerceptionSnapshot<P, T>,
        ttl: impl Fn(&MemoryFact<P, T>) -> u64,
        disproved: impl Fn(&MemoryFact<P, T>) -> bool,
    ) -> Result<MemoryReport, AiError> {
        self.observe(snapshot.epoch(), snapshot.tick(), snapshot.stimuli(), ttl, disproved)
    }

    /// Convenience wrapper that ingests a slice of already visibility-filtered stimuli directly.
    pub fn observe(
        &mut self,
        epoch: Epoch,
        tick: SimTick,
        visible: &[Stimulus<P, T>],
        ttl: impl Fn(&MemoryFact<P, T>) -> u64,
        disproved: impl Fn(&MemoryFact<P, T>) -> bool,
    ) -> Result<MemoryReport, AiError> {
        if let Some(active) = self.epoch
            && epoch < active
        {
            return Err(AiError::StaleEpoch { expected: active, got: epoch });
        }

        let reset = self.epoch.is_some_and(|e| epoch > e || tick < self.last_tick);
        if reset {
            self.entries.clear();
        }
        self.epoch = Some(epoch);
        self.last_tick = tick;

        let mut expired = 0usize;
        let mut disproved_count = 0usize;
        self.entries.retain(|_, fact| {
            if fact.age(tick) >= ttl(fact) {
                expired += 1;
                false
            } else if disproved(fact) {
                disproved_count += 1;
                false
            } else {
                true
            }
        });

        let mut consolidated: BTreeMap<RedactedId, &Stimulus<P, T>> = BTreeMap::new();
        for s in visible {
            match consolidated.entry(RedactedId(s.subject)) {
                Entry::Vacant(slot) => {
                    slot.insert(s);
                }
                Entry::Occupied(mut slot) => {
                    let current = *slot.get();
                    if (Reverse(s.channel.precedence()), Reverse(s.intensity), s.position, &s.payload, s.channel)
                        < (
                            Reverse(current.channel.precedence()),
                            Reverse(current.intensity),
                            current.position,
                            &current.payload,
                            current.channel,
                        )
                    {
                        slot.insert(s);
                    }
                }
            }
        }

        let refreshed = consolidated.len();
        for (id, s) in consolidated {
            self.entries.insert(
                id,
                MemoryFact {
                    position: s.position,
                    payload: s.payload.clone(),
                    channel: s.channel,
                    last_seen: tick,
                    intensity: s.intensity,
                },
            );
        }

        let mut evicted = 0usize;
        while self.entries.len() > self.capacity {
            let Some(victim) = self
                .entries
                .iter()
                .min_by_key(|&(&k, f)| (f.last_seen, f.intensity, f.position, f.channel, &f.payload, k))
                .map(|(&k, _)| k)
            else {
                break;
            };
            self.entries.remove(&victim);
            evicted += 1;
        }

        Ok(MemoryReport { reset, expired, disproved: disproved_count, evicted, refreshed, active: self.entries.len() })
    }

    /// Return all active beliefs in canonical order independent of internal hidden IDs:
    /// sorted by `(position, channel, payload, last_seen, intensity)`.
    pub fn facts(&self) -> Vec<&MemoryFact<P, T>> {
        let mut out: Vec<&MemoryFact<P, T>> = self.entries.values().collect();
        out.sort_by_key(|&f| (f.position, f.channel, &f.payload, f.last_seen, f.intensity));
        out
    }

    /// Deterministic digest over active beliefs (ordered canonically, excluding hidden IDs).
    pub fn digest_with(
        &self,
        mut mix_pos: impl FnMut(&mut Hasher64, P),
        mut mix_payload: impl FnMut(&mut Hasher64, &T),
    ) -> u64 {
        let facts = self.facts();
        let mut h = Hasher64::new();
        h.mix_u64(self.epoch.unwrap_or(0));
        h.mix_u64(self.last_tick);
        h.mix_u64(facts.len() as u64);
        for fact in facts {
            mix_pos(&mut h, fact.position);
            mix_payload(&mut h, &fact.payload);
            h.mix_u32(fact.channel.tag());
            h.mix_u64(fact.last_seen);
            h.mix_u32(fact.intensity);
        }
        h.finish()
    }
}

/// Entry stored inside a [`Blackboard`].
#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct BlackboardEntry<V> {
    pub value: V,
    pub updated_at: SimTick,
    pub ttl: Option<u64>,
}

fn is_expired<V>(entry: &BlackboardEntry<V>, now: SimTick) -> bool {
    entry.ttl.is_some_and(|t| now.saturating_sub(entry.updated_at) >= t)
}

/// Deterministic, epoch-scoped, TTL-capable key-value store shared across AI subsystems.
#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "serde",
    serde(bound(
        serialize = "K: serde::Serialize, V: serde::Serialize",
        deserialize = "K: serde::Deserialize<'de> + Ord, V: serde::Deserialize<'de>"
    ))
)]
pub struct Blackboard<K, V> {
    epoch: Option<Epoch>,
    last_tick: Option<SimTick>,
    #[cfg_attr(feature = "serde", serde(with = "vec_map"))]
    entries: BTreeMap<K, BlackboardEntry<V>>,
}

impl<K, V> Default for Blackboard<K, V> {
    fn default() -> Self {
        Self::new()
    }
}

impl<K, V> Blackboard<K, V> {
    pub const fn new() -> Self {
        Self { epoch: None, last_tick: None, entries: BTreeMap::new() }
    }

    pub const fn epoch(&self) -> Option<Epoch> {
        self.epoch
    }

    pub const fn last_tick(&self) -> Option<SimTick> {
        self.last_tick
    }

    pub fn clear(&mut self) {
        self.entries.clear();
    }

    pub fn len(&self) -> usize {
        self.entries.len()
    }

    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }
}

impl<K: Ord, V> Blackboard<K, V> {
    /// Synchronize with `(epoch, tick)`:
    /// - Rejects stale epochs (`epoch < active`) with `AiError::StaleEpoch`.
    /// - Clears all entries and returns `Ok(true)` when `epoch` advances or `tick` rewinds.
    /// - Otherwise records `tick` and returns `Ok(false)`.
    pub fn sync(&mut self, epoch: Epoch, tick: SimTick) -> Result<bool, AiError> {
        if let Some(active) = self.epoch
            && epoch < active
        {
            return Err(AiError::StaleEpoch { expected: active, got: epoch });
        }
        let reset = self.epoch.is_some_and(|e| epoch > e) || self.last_tick.is_some_and(|t| tick < t);
        if reset {
            self.entries.clear();
        }
        self.epoch = Some(epoch);
        self.last_tick = Some(tick);
        Ok(reset)
    }

    pub fn set(&mut self, key: K, value: V, tick: SimTick, ttl: Option<u64>) {
        self.entries.insert(key, BlackboardEntry { value, updated_at: tick, ttl });
    }

    pub fn get(&self, key: &K, now: SimTick) -> Option<&V> {
        self.entry(key, now).map(|entry| &entry.value)
    }

    pub fn entry(&self, key: &K, now: SimTick) -> Option<&BlackboardEntry<V>> {
        self.entries.get(key).filter(|entry| !is_expired(entry, now))
    }

    pub fn remove(&mut self, key: &K) -> Option<V> {
        self.entries.remove(key).map(|e| e.value)
    }

    pub fn purge_expired(&mut self, now: SimTick) -> usize {
        let before = self.entries.len();
        self.entries.retain(|_, entry| !is_expired(entry, now));
        before - self.entries.len()
    }

    pub fn iter(&self, now: SimTick) -> Vec<(&K, &V)> {
        self.entries.iter().filter(|(_, entry)| !is_expired(entry, now)).map(|(k, entry)| (k, &entry.value)).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Coord2;

    fn mix_coord(h: &mut Hasher64, pos: Coord2) {
        h.mix_i32(pos.x);
        h.mix_i32(pos.y);
    }

    fn mix_u32_ref(h: &mut Hasher64, payload: &u32) {
        h.mix_u32(*payload);
    }

    fn stim(
        subject: u64,
        channel: SenseChannel,
        x: i32,
        y: i32,
        payload: u32,
        intensity: u32,
    ) -> Stimulus<Coord2, u32> {
        Stimulus { subject: SubjectId(subject), channel, position: Coord2::new(x, y), payload, intensity }
    }

    #[test]
    fn memory_store_rejects_zero_capacity() {
        assert_eq!(MemoryStore::<Coord2, u32>::new(0).unwrap_err(), AiError::InvalidCapacity);
    }

    #[test]
    fn memory_redaction_hides_subject_ids_from_debug_facts_and_digest() {
        let mut store_a = MemoryStore::<Coord2, u32>::new(8).expect("valid capacity");
        let mut store_b = MemoryStore::<Coord2, u32>::new(8).expect("valid capacity");

        store_a
            .observe(
                1,
                20,
                &[
                    stim(987_654_321, SenseChannel::Sight, 4, 5, 10, 80),
                    stim(123_456_789, SenseChannel::Sound, 1, 2, 20, 40),
                ],
                |_| 100,
                |_| false,
            )
            .expect("observe a");

        // Same observable facts under completely different hidden SubjectIds.
        store_b
            .observe(
                1,
                20,
                &[stim(1, SenseChannel::Sound, 1, 2, 20, 40), stim(2, SenseChannel::Sight, 4, 5, 10, 80)],
                |_| 100,
                |_| false,
            )
            .expect("observe b");

        let debug_text = format!("{store_a:?}");
        assert!(!debug_text.contains("987654321"));
        assert!(!debug_text.contains("123456789"));
        assert!(debug_text.contains("<hidden>"));

        assert_eq!(store_a.facts(), store_b.facts());
        assert_eq!(store_a.digest_with(mix_coord, mix_u32_ref), store_b.digest_with(mix_coord, mix_u32_ref));
    }

    #[test]
    fn memory_observe_order_invariance_and_channel_consolidation() {
        let s1_sight = stim(1, SenseChannel::Sight, 5, 5, 10, 10);
        let s1_damage = stim(1, SenseChannel::Damage, 6, 6, 20, 999);
        let s1_sound = stim(1, SenseChannel::Sound, 7, 7, 30, 999);
        let s2_custom_hi = stim(2, SenseChannel::Custom(2), 1, 1, 5, 50);
        let s2_custom_lo = stim(2, SenseChannel::Custom(1), 1, 1, 5, 50);
        let s3_tie_pos_a = stim(3, SenseChannel::Signal, 2, 0, 9, 30);
        let s3_tie_pos_b = stim(3, SenseChannel::Signal, 2, 1, 1, 30);

        let inputs = [
            [s1_damage, s1_sound, s1_sight, s2_custom_hi, s2_custom_lo, s3_tie_pos_b, s3_tie_pos_a],
            [s3_tie_pos_a, s2_custom_lo, s1_sight, s3_tie_pos_b, s1_sound, s2_custom_hi, s1_damage],
            [s2_custom_hi, s3_tie_pos_b, s1_sound, s2_custom_lo, s3_tie_pos_a, s1_damage, s1_sight],
        ];

        let mut stores = Vec::new();
        for batch in &inputs {
            let mut store = MemoryStore::<Coord2, u32>::new(8).expect("valid capacity");
            let report = store.observe(1, 50, batch, |_| 100, |_| false).expect("observe");
            assert_eq!(
                report,
                MemoryReport { reset: false, expired: 0, disproved: 0, evicted: 0, refreshed: 3, active: 3 }
            );
            stores.push(store);
        }

        for other in &stores[1..] {
            assert_eq!(stores[0].facts(), other.facts());
            assert_eq!(stores[0].digest_with(mix_coord, mix_u32_ref), other.digest_with(mix_coord, mix_u32_ref));
        }

        // Verify Sight beat higher-intensity Damage/Sound, Custom(1) broke Custom(2) tie, and lower pos won.
        let facts = stores[0].facts();
        assert_eq!(facts.len(), 3);
        assert_eq!(facts[0].channel, SenseChannel::Custom(1));
        assert_eq!(facts[1].position, Coord2::new(2, 0));
        assert_eq!(facts[2].channel, SenseChannel::Sight);

        // Verify ingest(&snapshot, ...) matches observe(...) for filtered snapshots.
        let allow_all = |_: &Stimulus<Coord2, u32>| true;
        let snap = PerceptionSnapshot::collect(1, 50, inputs[0], &allow_all);
        let mut from_snap = MemoryStore::<Coord2, u32>::new(8).expect("valid capacity");
        from_snap.ingest(&snap, |_| 100, |_| false).expect("ingest");
        assert_eq!(from_snap.facts(), stores[0].facts());
        assert_eq!(from_snap.digest_with(mix_coord, mix_u32_ref), stores[0].digest_with(mix_coord, mix_u32_ref));
    }

    #[test]
    fn memory_disproof_runs_before_refresh_and_does_not_double_count_expired() {
        let mut store = MemoryStore::<Coord2, u32>::new(8).expect("valid capacity");
        store
            .observe(
                1,
                10,
                &[stim(1, SenseChannel::Sight, 1, 1, 100, 50), stim(2, SenseChannel::Sight, 2, 2, 200, 50)],
                |_| 10,
                |_| false,
            )
            .expect("initial observe");

        // Tick 15: old belief at (1, 1) is disproved while SubjectId(1) is freshly sighted at (5, 5).
        let report = store
            .observe(
                1,
                15,
                &[stim(1, SenseChannel::Sight, 5, 5, 100, 60)],
                |_| 10,
                |fact| fact.position == Coord2::new(1, 1),
            )
            .expect("disproof before refresh");
        assert_eq!(
            report,
            MemoryReport { reset: false, expired: 0, disproved: 1, evicted: 0, refreshed: 1, active: 2 }
        );
        let facts = store.facts();
        assert_eq!(facts.len(), 2);
        assert_eq!(facts[0].position, Coord2::new(2, 2));
        assert_eq!(facts[1].position, Coord2::new(5, 5));
        assert_eq!(facts[1].last_seen, 15);

        // Tick 20: SubjectId(2) has age 10 >= ttl(10) AND disproved returns true for everything.
        // SubjectId(2) must count only in `expired`; SubjectId(1) (age 5 < 10) counts in `disproved`.
        let report2 = store.observe(1, 20, &[], |_| 10, |_| true).expect("expiry takes precedence");
        assert_eq!(
            report2,
            MemoryReport { reset: false, expired: 1, disproved: 1, evicted: 0, refreshed: 0, active: 0 }
        );
        assert!(store.is_empty());
    }

    #[test]
    fn memory_ttl_u64_max_is_overflow_safe() {
        let mut store = MemoryStore::<Coord2, u32>::new(4).expect("valid capacity");
        store.observe(1, 0, &[stim(1, SenseChannel::Sight, 0, 0, 1, 10)], |_| u64::MAX, |_| false).expect("tick 0");
        store.observe(1, 100, &[stim(2, SenseChannel::Sight, 1, 1, 2, 10)], |_| u64::MAX, |_| false).expect("tick 100");
        assert_eq!(store.len(), 2);

        // At u64::MAX, tick-0 belief has age == u64::MAX (expires), tick-100 belief has age == u64::MAX - 100 (kept).
        let report = store.observe(1, u64::MAX, &[], |_| u64::MAX, |_| false).expect("tick u64::MAX");
        assert_eq!(report.expired, 1);
        assert_eq!(report.active, 1);
        assert_eq!(store.facts()[0].position, Coord2::new(1, 1));
    }

    #[test]
    fn memory_capacity_eviction_is_deterministic() {
        let mut store = MemoryStore::<Coord2, u32>::new(2).expect("valid capacity");
        store
            .observe(
                1,
                1,
                &[stim(1, SenseChannel::Sight, 1, 1, 10, 50), stim(2, SenseChannel::Sight, 2, 2, 20, 10)],
                |_| 100,
                |_| false,
            )
            .expect("tick 1");

        // Tick 2 adds SubjectId(3); oldest (tick 1) with lowest intensity (10) -> SubjectId(2) evicted.
        let report =
            store.observe(1, 2, &[stim(3, SenseChannel::Sight, 3, 3, 30, 5)], |_| 100, |_| false).expect("tick 2");
        assert_eq!(report.evicted, 1);
        assert_eq!(report.active, 2);
        let positions: Vec<Coord2> = store.facts().iter().map(|f| f.position).collect();
        assert_eq!(positions, [Coord2::new(1, 1), Coord2::new(3, 3)]);

        // Exact tie on last_seen and intensity breaks deterministically by canonical fact fields.
        let mut tie_a = MemoryStore::<Coord2, u32>::new(2).expect("valid capacity");
        let mut tie_b = MemoryStore::<Coord2, u32>::new(2).expect("valid capacity");
        let s_a = stim(10, SenseChannel::Sight, 1, 0, 1, 50);
        let s_b = stim(20, SenseChannel::Sight, 0, 0, 2, 50);
        let s_c = stim(30, SenseChannel::Sight, 0, 0, 1, 50);

        let r_a = tie_a.observe(1, 5, &[s_a, s_b, s_c], |_| 100, |_| false).expect("tie a");
        let r_b = tie_b.observe(1, 5, &[s_c, s_a, s_b], |_| 100, |_| false).expect("tie b");
        assert_eq!(r_a.evicted, 1);
        assert_eq!(r_a, r_b);
        assert_eq!(tie_a.facts(), tie_b.facts());
        assert_eq!(tie_a.facts()[0].payload, 2);
        assert_eq!(tie_a.facts()[1].position, Coord2::new(1, 0));
    }

    #[test]
    fn memory_stale_epoch_rejection_and_resets() {
        let mut store = MemoryStore::<Coord2, u32>::new(4).expect("valid capacity");
        store
            .observe(2, 10, &[stim(1, SenseChannel::Sight, 1, 1, 7, 10)], |_| 100, |_| false)
            .expect("epoch 2 tick 10");

        // Stale epoch must be rejected without mutating state.
        let err = store.observe(1, 999, &[], |_| 100, |_| false).unwrap_err();
        assert_eq!(err, AiError::StaleEpoch { expected: 2, got: 1 });
        assert_eq!(store.epoch(), Some(2));
        assert_eq!(store.last_tick(), 10);
        assert_eq!(store.len(), 1);

        // Tick rewind resets entries.
        let rewind = store.observe(2, 5, &[], |_| 100, |_| false).expect("tick rewind");
        assert!(rewind.reset);
        assert_eq!(rewind.active, 0);
        assert_eq!(store.last_tick(), 5);

        // Re-populate then advance epoch.
        store.observe(2, 6, &[stim(2, SenseChannel::Sound, 2, 2, 8, 12)], |_| 100, |_| false).expect("repopulate");
        assert_eq!(store.len(), 1);

        let advance = store.observe(3, 0, &[], |_| 100, |_| false).expect("epoch advance");
        assert!(advance.reset);
        assert_eq!(advance.active, 0);
        assert_eq!(store.epoch(), Some(3));
        assert_eq!(store.last_tick(), 0);
    }

    #[test]
    fn blackboard_sync_ttl_expiry_and_purge() {
        let mut bb = Blackboard::<&str, i32>::new();
        assert_eq!(bb.sync(1, 10), Ok(false));
        assert_eq!(bb.epoch(), Some(1));
        assert_eq!(bb.last_tick(), Some(10));

        bb.set("k_inf", 1, 10, None);
        bb.set("k_ttl", 2, 10, Some(5));
        bb.set("k_zero", 3, 10, Some(0));
        bb.set("k_max", 4, 10, Some(u64::MAX));
        assert_eq!(bb.len(), 4);

        // ttl == Some(0) expires immediately at now >= updated_at.
        assert_eq!(bb.get(&"k_zero", 10), None);
        assert_eq!(bb.entry(&"k_zero", 10), None);
        assert_eq!(bb.get(&"k_ttl", 14), Some(&2));
        assert_eq!(bb.get(&"k_ttl", 15), None);
        assert_eq!(bb.get(&"k_inf", u64::MAX), Some(&1));
        assert_eq!(bb.get(&"k_max", u64::MAX), Some(&4));

        assert_eq!(bb.iter(10), [(&"k_inf", &1), (&"k_max", &4), (&"k_ttl", &2)]);
        assert_eq!(bb.purge_expired(15), 2);
        assert_eq!(bb.len(), 2);
        assert_eq!(bb.iter(15), [(&"k_inf", &1), (&"k_max", &4)]);

        assert_eq!(bb.remove(&"k_inf"), Some(1));
        assert_eq!(bb.len(), 1);

        // Stale epoch rejected without clearing.
        assert_eq!(bb.sync(0, 999), Err(AiError::StaleEpoch { expected: 1, got: 0 }));
        assert_eq!(bb.len(), 1);
        assert_eq!(bb.epoch(), Some(1));
        assert_eq!(bb.last_tick(), Some(10));

        // Tick rewind clears entries.
        assert_eq!(bb.sync(1, 9), Ok(true));
        assert!(bb.is_empty());
        assert_eq!(bb.last_tick(), Some(9));

        // Epoch advance clears entries.
        bb.set("after_rewind", 7, 9, None);
        assert_eq!(bb.sync(2, 0), Ok(true));
        assert!(bb.is_empty());
        assert_eq!(bb.epoch(), Some(2));
        assert_eq!(bb.last_tick(), Some(0));
    }
}
