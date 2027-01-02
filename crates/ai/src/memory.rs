//! Fog-safe belief memory without hidden ID leakage, plus an epoch-scoped blackboard.

use std::collections::BTreeMap;
use std::fmt;

use crate::perception::{PerceptionSnapshot, SenseChannel, Stimulus};
use crate::{AiError, Epoch, Hasher64, SimTick, SubjectId};

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
struct RedactedId(SubjectId);

impl fmt::Debug for RedactedId {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("<hidden>")
    }
}

/// A remembered belief about an external subject.
/// Intentionally omits `SubjectId` so callers cannot target hidden handles after loss of sight.
#[derive(Clone, Debug, PartialEq, Eq)]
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
pub struct MemoryStore<P, T> {
    epoch: Option<Epoch>,
    last_tick: SimTick,
    capacity: usize,
    entries: BTreeMap<RedactedId, MemoryFact<P, T>>,
}

impl<P: Copy + Ord, T: Clone + Ord> MemoryStore<P, T> {
    pub fn new(capacity: usize) -> Result<Self, AiError> {
        let _ = capacity;
        todo!("implemented in I01")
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
        let _ = (snapshot, ttl, disproved);
        todo!("implemented in I01")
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
        let _ = (epoch, tick, visible, ttl, disproved);
        todo!("implemented in I01")
    }

    /// Return all active beliefs in canonical order independent of internal hidden IDs:
    /// sorted by `(position, channel, payload, last_seen, intensity)`.
    pub fn facts(&self) -> Vec<&MemoryFact<P, T>> {
        todo!("implemented in I01")
    }

    /// Deterministic digest over active beliefs (ordered canonically, excluding hidden IDs).
    pub fn digest_with(
        &self,
        mut mix_pos: impl FnMut(&mut Hasher64, P),
        mut mix_payload: impl FnMut(&mut Hasher64, &T),
    ) -> u64 {
        let _ = (&mut mix_pos, &mut mix_payload);
        todo!("implemented in I01")
    }
}

/// Entry stored inside a [`Blackboard`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BlackboardEntry<V> {
    pub value: V,
    pub updated_at: SimTick,
    pub ttl: Option<u64>,
}

/// Deterministic, epoch-scoped, TTL-capable key-value store shared across AI subsystems.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Blackboard<K, V> {
    epoch: Option<Epoch>,
    last_tick: Option<SimTick>,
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
        let _ = (epoch, tick);
        todo!("implemented in I01")
    }

    pub fn set(&mut self, key: K, value: V, tick: SimTick, ttl: Option<u64>) {
        let _ = (key, value, tick, ttl);
        todo!("implemented in I01")
    }

    pub fn get(&self, key: &K, now: SimTick) -> Option<&V> {
        let _ = (key, now);
        todo!("implemented in I01")
    }

    pub fn entry(&self, key: &K, now: SimTick) -> Option<&BlackboardEntry<V>> {
        let _ = (key, now);
        todo!("implemented in I01")
    }

    pub fn remove(&mut self, key: &K) -> Option<V> {
        self.entries.remove(key).map(|e| e.value)
    }

    pub fn purge_expired(&mut self, now: SimTick) -> usize {
        let _ = now;
        todo!("implemented in I01")
    }

    pub fn iter(&self, now: SimTick) -> Vec<(&K, &V)> {
        let _ = now;
        todo!("implemented in I01")
    }
}
