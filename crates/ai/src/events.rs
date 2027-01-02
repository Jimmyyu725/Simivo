//! Bounded deterministic event bus with per-reader cursors.

use crate::{AgentId, AiError, Epoch, Hasher64, SimTick};

/// A single AI-level notification with monotonic sequence and priority.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct AiEvent<E> {
    pub seq: u64,
    pub tick: SimTick,
    pub priority: u8,
    pub source: Option<AgentId>,
    pub payload: E,
}

/// Independent reader position on an [`EventBus`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct EventCursor {
    next_seq: u64,
    epoch: Option<Epoch>,
}

impl EventCursor {
    pub const fn new() -> Self {
        Self { next_seq: 0, epoch: None }
    }

    pub const fn next_seq(self) -> u64 {
        self.next_seq
    }

    pub fn reset(&mut self) {
        self.next_seq = 0;
        self.epoch = None;
    }
}

/// Bounded, epoch-aware event mailbox supporting chronological and priority reads.
#[derive(Clone, Debug)]
pub struct EventBus<E> {
    epoch: Option<Epoch>,
    last_tick: Option<SimTick>,
    capacity: usize,
    next_seq: u64,
    dropped: u64,
    events: Vec<AiEvent<E>>,
}

impl<E> EventBus<E> {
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
        let _ = epoch;
        todo!("implemented in I01")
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
        let _ = (epoch, tick, priority, source, payload);
        todo!("implemented in I01")
    }

    /// Drop events whose age (`now.saturating_sub(ev.tick)`) is at least `max_age`.
    pub fn expire(&mut self, now: SimTick, max_age: u64) -> usize {
        let _ = (now, max_age);
        todo!("implemented in I01")
    }

    /// Read unread events for `cursor` in chronological `(tick, seq)` order and advance `cursor`.
    pub fn read(&self, cursor: &mut EventCursor) -> Vec<&AiEvent<E>> {
        let _ = cursor;
        todo!("implemented in I01")
    }

    /// Read unread events for `cursor` in descending priority `(Reverse(priority), tick, seq)` order.
    pub fn read_by_priority(&self, cursor: &mut EventCursor) -> Vec<&AiEvent<E>> {
        let _ = cursor;
        todo!("implemented in I01")
    }

    pub fn events(&self) -> &[AiEvent<E>] {
        &self.events
    }

    pub fn drain(&mut self) -> Vec<AiEvent<E>> {
        std::mem::take(&mut self.events)
    }

    pub fn digest_with(&self, mut mix_payload: impl FnMut(&mut Hasher64, &E)) -> u64 {
        let _ = &mut mix_payload;
        todo!("implemented in I01")
    }
}
