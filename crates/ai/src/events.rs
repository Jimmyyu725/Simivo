//! Bounded deterministic event bus with per-reader cursors.

use std::cmp::Reverse;

use crate::{AgentId, AiError, Epoch, Hasher64, SimTick};

/// A single AI-level notification with monotonic sequence and priority.
#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct AiEvent<E> {
    pub seq: u64,
    pub tick: SimTick,
    pub priority: u8,
    pub source: Option<AgentId>,
    pub payload: E,
}

/// Independent reader position on an [`EventBus`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct EventCursor {
    next_seq: u64,
    epoch: Option<Epoch>,
    reset_gen: u64,
}

impl EventCursor {
    pub const fn new() -> Self {
        Self { next_seq: 0, epoch: None, reset_gen: 0 }
    }

    pub const fn next_seq(self) -> u64 {
        self.next_seq
    }

    pub fn reset(&mut self) {
        self.next_seq = 0;
        self.epoch = None;
        self.reset_gen = 0;
    }
}

/// Bounded, epoch-aware event mailbox supporting chronological and priority reads.
#[derive(Clone, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct EventBus<E> {
    epoch: Option<Epoch>,
    last_tick: Option<SimTick>,
    reset_gen: u64,
    capacity: usize,
    next_seq: u64,
    dropped: u64,
    events: Vec<AiEvent<E>>,
}

impl<E> EventBus<E> {
    pub fn new(capacity: usize) -> Result<Self, AiError> {
        if capacity == 0 {
            return Err(AiError::InvalidCapacity);
        }
        Ok(Self { epoch: None, last_tick: None, reset_gen: 0, capacity, next_seq: 0, dropped: 0, events: Vec::new() })
    }

    pub const fn capacity(&self) -> usize {
        self.capacity
    }

    pub const fn epoch(&self) -> Option<Epoch> {
        self.epoch
    }

    pub const fn last_tick(&self) -> Option<SimTick> {
        self.last_tick
    }

    pub fn len(&self) -> usize {
        self.events.len()
    }

    pub fn is_empty(&self) -> bool {
        self.events.is_empty()
    }

    pub const fn dropped_count(&self) -> u64 {
        self.dropped
    }

    /// Switch to `epoch`, clearing queued events and resetting sequence counters.
    pub fn reset(&mut self, epoch: Epoch) {
        self.epoch = Some(epoch);
        self.last_tick = None;
        self.reset_gen = self.reset_gen.wrapping_add(1);
        self.next_seq = 0;
        self.dropped = 0;
        self.events.clear();
    }

    /// Publish an event under `(epoch, tick)`.
    /// - Rejects stale epochs (`epoch < active`) with `Err(AiError::StaleEpoch)`.
    /// - Automatically resets on epoch advance (`epoch > active`) or tick rewind (`tick < last_tick`).
    /// - When full, evicts the lowest-priority oldest event if its priority <= incoming priority;
    ///   otherwise drops the incoming event and returns `Ok(None)`.
    pub fn publish(
        &mut self,
        epoch: Epoch,
        tick: SimTick,
        priority: u8,
        source: Option<AgentId>,
        payload: E,
    ) -> Result<Option<u64>, AiError> {
        if let Some(active) = self.epoch
            && epoch < active
        {
            return Err(AiError::StaleEpoch { expected: active, got: epoch });
        }
        if self.epoch.is_some_and(|e| epoch > e) || self.last_tick.is_some_and(|t| tick < t) {
            self.reset(epoch);
        }
        self.epoch = Some(epoch);
        self.last_tick = Some(tick);

        if self.events.len() >= self.capacity {
            let victim = self
                .events
                .iter()
                .enumerate()
                .min_by_key(|(_, ev)| (ev.priority, ev.tick, ev.seq))
                .map(|(idx, ev)| (idx, ev.priority));
            if let Some((victim_idx, victim_priority)) = victim
                && victim_priority <= priority
            {
                self.events.remove(victim_idx);
                self.dropped = self.dropped.saturating_add(1);
            } else {
                self.dropped = self.dropped.saturating_add(1);
                return Ok(None);
            }
        }

        let seq = self.next_seq;
        self.next_seq = self.next_seq.saturating_add(1);
        self.events.push(AiEvent { seq, tick, priority, source, payload });
        Ok(Some(seq))
    }

    /// Drop events whose age (`now.saturating_sub(ev.tick)`) is at least `max_age`.
    pub fn expire(&mut self, now: SimTick, max_age: u64) -> usize {
        let before = self.events.len();
        self.events.retain(|ev| now.saturating_sub(ev.tick) < max_age);
        before - self.events.len()
    }

    /// Read unread events for `cursor` in chronological `(tick, seq)` order and advance `cursor`.
    pub fn read(&self, cursor: &mut EventCursor) -> Vec<&AiEvent<E>> {
        if cursor.epoch != self.epoch || cursor.reset_gen != self.reset_gen || cursor.next_seq > self.next_seq {
            cursor.epoch = self.epoch;
            cursor.reset_gen = self.reset_gen;
            cursor.next_seq = 0;
        }
        let out: Vec<&AiEvent<E>> = self.events.iter().filter(|ev| ev.seq >= cursor.next_seq).collect();
        if let Some(last) = out.last() {
            cursor.next_seq = last.seq.saturating_add(1);
        }
        out
    }

    /// Read unread events for `cursor` in descending priority `(Reverse(priority), tick, seq)` order.
    pub fn read_by_priority(&self, cursor: &mut EventCursor) -> Vec<&AiEvent<E>> {
        let mut out = self.read(cursor);
        out.sort_by_key(|ev| (Reverse(ev.priority), ev.tick, ev.seq));
        out
    }

    pub fn events(&self) -> &[AiEvent<E>] {
        &self.events
    }

    pub fn drain(&mut self) -> Vec<AiEvent<E>> {
        std::mem::take(&mut self.events)
    }

    pub fn digest_with(&self, mut mix_payload: impl FnMut(&mut Hasher64, &E)) -> u64 {
        let mut h = Hasher64::new();
        h.mix_bool(self.epoch.is_some());
        h.mix_u64(self.epoch.unwrap_or(0));
        h.mix_bool(self.last_tick.is_some());
        h.mix_u64(self.last_tick.unwrap_or(0));
        h.mix_u64(self.next_seq);
        h.mix_u64(self.dropped);
        h.mix_u64(self.events.len() as u64);
        for ev in &self.events {
            h.mix_u64(ev.seq);
            h.mix_u64(ev.tick);
            h.mix_u8(ev.priority);
            h.mix_u64(ev.source.map_or(0, |a| a.0));
            h.mix_bool(ev.source.is_some());
            mix_payload(&mut h, &ev.payload);
        }
        h.finish()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn mix_u32_ref(h: &mut Hasher64, payload: &u32) {
        h.mix_u32(*payload);
    }

    #[test]
    fn event_bus_rejects_zero_capacity() {
        assert_eq!(EventBus::<u32>::new(0).unwrap_err(), AiError::InvalidCapacity);
    }

    #[test]
    fn event_bus_priority_eviction_and_dropped_count() {
        let mut bus = EventBus::<u32>::new(3).expect("valid capacity");
        assert_eq!(bus.publish(1, 1, 2, Some(AgentId(1)), 10), Ok(Some(0)));
        assert_eq!(bus.publish(1, 1, 5, Some(AgentId(2)), 20), Ok(Some(1)));
        assert_eq!(bus.publish(1, 1, 2, None, 30), Ok(Some(2)));

        // Lower priority than every queued event is dropped without advancing seq.
        assert_eq!(bus.publish(1, 2, 1, None, 40), Ok(None));
        assert_eq!(bus.dropped_count(), 1);
        assert_eq!(bus.len(), 3);

        // Equal priority evicts oldest lowest-priority event (seq 0).
        assert_eq!(bus.publish(1, 2, 2, None, 50), Ok(Some(3)));
        assert_eq!(bus.dropped_count(), 2);
        let seqs: Vec<u64> = bus.events().iter().map(|ev| ev.seq).collect();
        assert_eq!(seqs, [1, 2, 3]);

        // Higher priority evicts remaining oldest priority-2 event (seq 2).
        assert_eq!(bus.publish(1, 3, 9, Some(AgentId(9)), 60), Ok(Some(4)));
        assert_eq!(bus.dropped_count(), 3);
        let seqs: Vec<u64> = bus.events().iter().map(|ev| ev.seq).collect();
        assert_eq!(seqs, [1, 3, 4]);
    }

    #[test]
    fn event_bus_multi_cursor_chronological_and_priority_reads() {
        let mut bus = EventBus::<u32>::new(8).expect("valid capacity");
        bus.publish(1, 10, 2, None, 100).expect("seq 0");
        bus.publish(1, 10, 9, Some(AgentId(3)), 200).expect("seq 1");
        bus.publish(1, 11, 5, None, 300).expect("seq 2");
        bus.publish(1, 12, 9, None, 400).expect("seq 3");

        let mut c_chrono = EventCursor::new();
        let mut c_prio = EventCursor::new();

        let chrono_seqs: Vec<u64> = bus.read(&mut c_chrono).iter().map(|ev| ev.seq).collect();
        assert_eq!(chrono_seqs, [0, 1, 2, 3]);
        assert_eq!(c_chrono.next_seq(), 4);
        assert!(bus.read(&mut c_chrono).is_empty());

        let prio_seqs: Vec<u64> = bus.read_by_priority(&mut c_prio).iter().map(|ev| ev.seq).collect();
        assert_eq!(prio_seqs, [1, 3, 2, 0]);
        assert_eq!(c_prio.next_seq(), 4);
        assert!(bus.read_by_priority(&mut c_prio).is_empty());

        // Subsequent event is observed independently by both cursors.
        assert_eq!(bus.publish(1, 15, 4, None, 500), Ok(Some(4)));
        assert_eq!(bus.read(&mut c_chrono).iter().map(|ev| ev.seq).collect::<Vec<_>>(), [4]);
        assert_eq!(bus.read_by_priority(&mut c_prio).iter().map(|ev| ev.seq).collect::<Vec<_>>(), [4]);

        // Drain empties storage while keeping sequence numbers monotonic.
        assert_eq!(bus.drain().len(), 5);
        assert!(bus.is_empty());
        assert_eq!(bus.publish(1, 16, 1, None, 600), Ok(Some(5)));
        assert_eq!(bus.read(&mut c_chrono).iter().map(|ev| ev.seq).collect::<Vec<_>>(), [5]);
    }

    #[test]
    fn event_bus_expire_boundary_and_u64_max() {
        let mut bus = EventBus::<u32>::new(4).expect("valid capacity");
        bus.publish(1, 0, 1, None, 10).expect("tick 0");
        bus.publish(1, 5, 1, None, 20).expect("tick 5");
        bus.publish(1, 10, 1, None, 30).expect("tick 10");

        assert_eq!(bus.expire(10, 5), 2);
        assert_eq!(bus.len(), 1);
        assert_eq!(bus.events()[0].tick, 10);

        let mut max_bus = EventBus::<u32>::new(4).expect("valid capacity");
        max_bus.publish(1, 0, 1, None, 1).expect("tick 0");
        max_bus.publish(1, 1, 1, None, 2).expect("tick 1");
        assert_eq!(max_bus.expire(100, u64::MAX), 0);
        assert_eq!(max_bus.expire(u64::MAX, u64::MAX), 1);
        assert_eq!(max_bus.len(), 1);
        assert_eq!(max_bus.events()[0].tick, 1);

        assert_eq!(max_bus.expire(u64::MAX, 0), 1);
        assert!(max_bus.is_empty());
    }

    #[test]
    fn event_bus_stale_epoch_epoch_advance_and_tick_rewind() {
        let mut bus = EventBus::<u32>::new(4).expect("valid capacity");
        let mut cursor = EventCursor::new();

        assert_eq!(bus.publish(2, 10, 3, None, 100), Ok(Some(0)));
        assert_eq!(bus.publish(2, 12, 4, None, 200), Ok(Some(1)));
        assert_eq!(bus.read(&mut cursor).len(), 2);
        assert_eq!(cursor.next_seq(), 2);

        // Stale epoch is rejected without mutating state.
        assert_eq!(bus.publish(1, 100, 9, None, 999), Err(AiError::StaleEpoch { expected: 2, got: 1 }));
        assert_eq!(bus.epoch(), Some(2));
        assert_eq!(bus.last_tick(), Some(12));
        assert_eq!(bus.len(), 2);

        // Tick rewind resets bus and cursor recovers cleanly.
        assert_eq!(bus.publish(2, 8, 5, None, 300), Ok(Some(0)));
        assert_eq!(bus.dropped_count(), 0);
        assert_eq!(bus.len(), 1);
        let after_rewind = bus.read(&mut cursor);
        assert_eq!(after_rewind.len(), 1);
        assert_eq!(after_rewind[0].seq, 0);
        assert_eq!(after_rewind[0].payload, 300);

        // Epoch advance resets bus and cursor auto-syncs to the new epoch.
        assert_eq!(bus.publish(3, 0, 7, None, 400), Ok(Some(0)));
        assert_eq!(bus.epoch(), Some(3));
        assert_eq!(bus.last_tick(), Some(0));
        let after_advance = bus.read(&mut cursor);
        assert_eq!(after_advance.len(), 1);
        assert_eq!(after_advance[0].payload, 400);

        // Explicit reset clears queue and counters.
        bus.reset(4);
        assert_eq!(bus.epoch(), Some(4));
        assert_eq!(bus.last_tick(), None);
        assert!(bus.is_empty());
        assert_eq!(bus.dropped_count(), 0);
    }

    #[test]
    fn event_bus_digest_reflects_state_and_source_presence() {
        let mut bus_none = EventBus::<u32>::new(2).expect("valid capacity");
        let mut bus_zero = EventBus::<u32>::new(2).expect("valid capacity");
        let mut bus_same = EventBus::<u32>::new(2).expect("valid capacity");

        bus_none.publish(1, 5, 3, None, 42).expect("publish none");
        bus_zero.publish(1, 5, 3, Some(AgentId(0)), 42).expect("publish zero");
        bus_same.publish(1, 5, 3, None, 42).expect("publish same");

        assert_eq!(bus_none.digest_with(mix_u32_ref), bus_same.digest_with(mix_u32_ref));
        assert_ne!(bus_none.digest_with(mix_u32_ref), bus_zero.digest_with(mix_u32_ref));

        // Dropping an event changes the digest via dropped count.
        let mut bus_dropped = EventBus::<u32>::new(1).expect("valid capacity");
        bus_dropped.publish(1, 5, 3, None, 42).expect("fill");
        let before_drop = bus_dropped.digest_with(mix_u32_ref);
        assert_eq!(bus_dropped.publish(1, 6, 1, None, 99), Ok(None));
        assert_ne!(bus_dropped.digest_with(mix_u32_ref), before_drop);
    }
}
