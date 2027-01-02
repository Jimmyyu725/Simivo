use crate::{EntityRemapTable, RemapEntities, SaveError};
use serde::{Deserialize, Serialize};
use std::cmp::Reverse;
use std::collections::BTreeSet;

const FNV1A_64_OFFSET: u64 = 0xcbf2_9ce4_8422_2325;
const FNV1A_64_PRIME: u64 = 0x0100_0000_01b3;

fn fnv1a_update(mut hash: u64, bytes: &[u8]) -> u64 {
    for &byte in bytes {
        hash ^= u64::from(byte);
        hash = hash.wrapping_mul(FNV1A_64_PRIME);
    }
    hash
}

fn fnv1a_u64s(values: &[u64]) -> u64 {
    let mut hash = FNV1A_64_OFFSET;
    for &value in values {
        hash = fnv1a_update(hash, &value.to_le_bytes());
    }
    hash
}

/// Serializable fixed-step simulation clock state (default 20 ms = `20_000_000` ns).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SimClockState {
    pub step_ns: u64,
    pub tick: u64,
    pub accumulator_ns: u64,
    pub world_generation: u64,
}

impl SimClockState {
    /// Construct a validated fixed-step clock at `tick = 0`, `accumulator_ns = 0`.
    pub fn new(step_ns: u64, world_generation: u64) -> Result<Self, SaveError> {
        if step_ns == 0 {
            return Err(SaveError::InvalidClockState("step_ns must be positive"));
        }
        if world_generation == 0 {
            return Err(SaveError::InvalidClockState("world_generation must be >= 1"));
        }
        Ok(Self { step_ns, tick: 0, accumulator_ns: 0, world_generation })
    }

    /// Validate invariants (`step_ns > 0`, `accumulator_ns < step_ns`, `world_generation >= 1`).
    pub fn validate(&self) -> Result<(), SaveError> {
        if self.step_ns == 0 {
            return Err(SaveError::InvalidClockState("step_ns must be positive"));
        }
        if self.world_generation == 0 {
            return Err(SaveError::InvalidClockState("world_generation must be >= 1"));
        }
        if self.accumulator_ns >= self.step_ns {
            return Err(SaveError::InvalidClockState("accumulator_ns must be less than step_ns"));
        }
        Ok(())
    }

    /// Advance the accumulator by `elapsed_ns`, returning how many fixed steps are due (capped at `max_steps`).
    pub fn advance(&mut self, elapsed_ns: u64, max_steps: u32) -> Result<u32, SaveError> {
        self.validate()?;
        let step_ns = u128::from(self.step_ns);
        let total = u128::from(self.accumulator_ns) + u128::from(elapsed_ns);
        let due = total / step_ns;
        let steps = due.min(u128::from(max_steps)) as u32;
        let rem = total - u128::from(steps) * step_ns;
        self.accumulator_ns = rem.min(u128::from(self.step_ns - 1)) as u64;
        Ok(steps)
    }

    /// Increment `tick` by 1 using checked arithmetic and return the new tick.
    pub fn step_once(&mut self) -> Result<u64, SaveError> {
        self.validate()?;
        self.tick = self.tick.checked_add(1).ok_or(SaveError::InvalidClockState("tick overflow"))?;
        Ok(self.tick)
    }

    /// Total elapsed simulated nanoseconds (`tick * step_ns + accumulator_ns`).
    pub fn sim_time_ns(&self) -> u128 {
        u128::from(self.tick) * u128::from(self.step_ns) + u128::from(self.accumulator_ns)
    }

    /// Stable FNV-1a 64-bit digest of the clock state.
    pub fn digest(&self) -> u64 {
        fnv1a_u64s(&[self.step_ns, self.tick, self.accumulator_ns, self.world_generation])
    }
}

/// Serializable SplitMix64 generator snapshot.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RngState {
    pub state: u64,
    pub draws: u64,
}

/// Portable, deterministic SplitMix64 RNG with exact snapshot/restore.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DeterministicRng {
    state: u64,
    draws: u64,
}

impl DeterministicRng {
    pub const fn from_seed(seed: u64) -> Self {
        Self { state: seed, draws: 0 }
    }

    pub const fn from_snapshot(snapshot: RngState) -> Self {
        Self { state: snapshot.state, draws: snapshot.draws }
    }

    pub const fn snapshot(&self) -> RngState {
        RngState { state: self.state, draws: self.draws }
    }

    pub fn next_u64(&mut self) -> u64 {
        self.state = self.state.wrapping_add(0x9e37_79b9_7f4a_7c15);
        self.draws = self.draws.wrapping_add(1);
        let mut z = self.state;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }

    pub fn next_u32(&mut self) -> u32 {
        (self.next_u64() >> 32) as u32
    }

    /// Uniform integer in `[0, bound)` using unbiased rejection sampling (returns `0` if `bound <= 1`).
    pub fn next_range_u64(&mut self, bound: u64) -> u64 {
        if bound <= 1 {
            return 0;
        }
        let threshold = bound.wrapping_neg() % bound;
        loop {
            let v = self.next_u64();
            if v >= threshold {
                return v % bound;
            }
        }
    }

    pub fn digest(&self) -> u64 {
        fnv1a_u64s(&[self.state, self.draws])
    }
}

/// One pending player or system command scheduled for execution at `execute_tick`.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct QueuedCommand<T> {
    pub seq: u64,
    pub execute_tick: u64,
    pub generation: u64,
    pub payload: T,
}

/// Bounded, generation-checked, serializable pending command queue ordered by `(execute_tick, seq)`.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CommandQueueState<T> {
    world_generation: u64,
    next_seq: u64,
    max_entries: usize,
    entries: Vec<QueuedCommand<T>>,
}

impl<T> CommandQueueState<T> {
    pub fn new(world_generation: u64, max_entries: usize) -> Result<Self, SaveError> {
        if world_generation == 0 {
            return Err(SaveError::InvalidQueueState("world_generation must be >= 1"));
        }
        if max_entries == 0 {
            return Err(SaveError::InvalidQueueState("max_entries must be >= 1"));
        }
        Ok(Self { world_generation, next_seq: 1, max_entries, entries: Vec::new() })
    }

    pub const fn world_generation(&self) -> u64 {
        self.world_generation
    }

    pub const fn next_seq(&self) -> u64 {
        self.next_seq
    }

    pub fn len(&self) -> usize {
        self.entries.len()
    }

    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    pub fn entries(&self) -> &[QueuedCommand<T>] {
        &self.entries
    }

    /// Enqueue a command for `execute_tick`. Rejects stale generations and full queues.
    pub fn enqueue(&mut self, execute_tick: u64, generation: u64, payload: T) -> Result<u64, SaveError> {
        if generation != self.world_generation {
            return Err(SaveError::StaleGeneration { expected: self.world_generation, found: generation });
        }
        if self.entries.len() >= self.max_entries {
            return Err(SaveError::QueueCapacityExceeded { max_entries: self.max_entries });
        }
        if self.next_seq == 0 {
            return Err(SaveError::InvalidQueueState("next_seq must be >= 1"));
        }
        let next_seq = self.next_seq.checked_add(1).ok_or(SaveError::InvalidQueueState("command seq overflow"))?;
        let seq = self.next_seq;
        self.next_seq = next_seq;
        let idx = self.entries.partition_point(|entry| (entry.execute_tick, entry.seq) < (execute_tick, seq));
        self.entries.insert(idx, QueuedCommand { seq, execute_tick, generation, payload });
        Ok(seq)
    }

    /// Drain all commands with `execute_tick <= current_tick` in strict `(execute_tick, seq)` order.
    pub fn drain_due(&mut self, current_tick: u64) -> Vec<QueuedCommand<T>> {
        let split = self.entries.partition_point(|entry| entry.execute_tick <= current_tick);
        self.entries.drain(..split).collect()
    }

    /// Discard all pending commands and bind the queue to a strictly newer `next_generation`.
    pub fn reset_for_generation(&mut self, next_generation: u64) -> Result<usize, SaveError> {
        if next_generation <= self.world_generation {
            return Err(SaveError::InvalidQueueState("next_generation must strictly increase"));
        }
        let dropped = self.entries.len();
        self.entries.clear();
        self.world_generation = next_generation;
        Ok(dropped)
    }

    /// Validate structural invariants after deserialization (bounds, generation match, sort order, `execute_tick >= min_tick`).
    pub fn validate(&self, min_tick: u64) -> Result<(), SaveError> {
        if self.world_generation == 0 {
            return Err(SaveError::InvalidQueueState("world_generation must be >= 1"));
        }
        if self.max_entries == 0 {
            return Err(SaveError::InvalidQueueState("max_entries must be >= 1"));
        }
        if self.entries.len() > self.max_entries {
            return Err(SaveError::InvalidQueueState("entries exceed max_entries"));
        }
        if self.next_seq == 0 {
            return Err(SaveError::InvalidQueueState("next_seq must be >= 1"));
        }

        let mut seen_seq = BTreeSet::new();
        let mut prev_key: Option<(u64, u64)> = None;
        for entry in &self.entries {
            if entry.generation != self.world_generation {
                return Err(SaveError::StaleGeneration { expected: self.world_generation, found: entry.generation });
            }
            if !(1..self.next_seq).contains(&entry.seq) {
                return Err(SaveError::InvalidQueueState("entry seq out of range"));
            }
            if entry.execute_tick < min_tick {
                return Err(SaveError::InvalidQueueState("entry execute_tick precedes min_tick"));
            }
            if !seen_seq.insert(entry.seq) {
                return Err(SaveError::InvalidQueueState("duplicate command seq"));
            }
            let key = (entry.execute_tick, entry.seq);
            if prev_key.is_some_and(|prev| key <= prev) {
                return Err(SaveError::InvalidQueueState("entries are not strictly ordered"));
            }
            prev_key = Some(key);
        }
        Ok(())
    }
}

impl<T: RemapEntities> RemapEntities for CommandQueueState<T> {
    fn remap_entities(&mut self, table: &EntityRemapTable) -> Result<(), SaveError> {
        for entry in &mut self.entries {
            entry.payload.remap_entities(table)?;
        }
        Ok(())
    }
}

/// One delayed event scheduled for delivery at `deliver_tick` (higher `priority` delivered first).
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DelayedEvent<T> {
    pub seq: u64,
    pub deliver_tick: u64,
    pub priority: u16,
    pub generation: u64,
    pub payload: T,
}

/// Bounded, generation-checked, serializable delayed-event queue ordered by `(deliver_tick, Reverse(priority), seq)`.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DelayedEventQueue<T> {
    world_generation: u64,
    next_seq: u64,
    max_entries: usize,
    entries: Vec<DelayedEvent<T>>,
}

impl<T> DelayedEventQueue<T> {
    pub fn new(world_generation: u64, max_entries: usize) -> Result<Self, SaveError> {
        if world_generation == 0 {
            return Err(SaveError::InvalidQueueState("world_generation must be >= 1"));
        }
        if max_entries == 0 {
            return Err(SaveError::InvalidQueueState("max_entries must be >= 1"));
        }
        Ok(Self { world_generation, next_seq: 1, max_entries, entries: Vec::new() })
    }

    pub const fn world_generation(&self) -> u64 {
        self.world_generation
    }

    pub const fn next_seq(&self) -> u64 {
        self.next_seq
    }

    pub fn len(&self) -> usize {
        self.entries.len()
    }

    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    pub fn entries(&self) -> &[DelayedEvent<T>] {
        &self.entries
    }

    /// Schedule a delayed event for `deliver_tick`. Rejects stale generations and full queues.
    pub fn schedule(
        &mut self,
        deliver_tick: u64,
        priority: u16,
        generation: u64,
        payload: T,
    ) -> Result<u64, SaveError> {
        if generation != self.world_generation {
            return Err(SaveError::StaleGeneration { expected: self.world_generation, found: generation });
        }
        if self.entries.len() >= self.max_entries {
            return Err(SaveError::QueueCapacityExceeded { max_entries: self.max_entries });
        }
        if self.next_seq == 0 {
            return Err(SaveError::InvalidQueueState("next_seq must be >= 1"));
        }
        let next_seq = self.next_seq.checked_add(1).ok_or(SaveError::InvalidQueueState("event seq overflow"))?;
        let seq = self.next_seq;
        self.next_seq = next_seq;
        let key = (deliver_tick, Reverse(priority), seq);
        let idx = self.entries.partition_point(|entry| (entry.deliver_tick, Reverse(entry.priority), entry.seq) < key);
        self.entries.insert(idx, DelayedEvent { seq, deliver_tick, priority, generation, payload });
        Ok(seq)
    }

    /// Drain all events with `deliver_tick <= current_tick` in strict `(deliver_tick, Reverse(priority), seq)` order.
    pub fn drain_due(&mut self, current_tick: u64) -> Vec<DelayedEvent<T>> {
        let split = self.entries.partition_point(|entry| entry.deliver_tick <= current_tick);
        self.entries.drain(..split).collect()
    }

    /// Discard all pending events and bind the queue to a strictly newer `next_generation`.
    pub fn reset_for_generation(&mut self, next_generation: u64) -> Result<usize, SaveError> {
        if next_generation <= self.world_generation {
            return Err(SaveError::InvalidQueueState("next_generation must strictly increase"));
        }
        let dropped = self.entries.len();
        self.entries.clear();
        self.world_generation = next_generation;
        Ok(dropped)
    }

    /// Validate structural invariants after deserialization.
    pub fn validate(&self, min_tick: u64) -> Result<(), SaveError> {
        if self.world_generation == 0 {
            return Err(SaveError::InvalidQueueState("world_generation must be >= 1"));
        }
        if self.max_entries == 0 {
            return Err(SaveError::InvalidQueueState("max_entries must be >= 1"));
        }
        if self.entries.len() > self.max_entries {
            return Err(SaveError::InvalidQueueState("entries exceed max_entries"));
        }
        if self.next_seq == 0 {
            return Err(SaveError::InvalidQueueState("next_seq must be >= 1"));
        }

        let mut seen_seq = BTreeSet::new();
        let mut prev_key: Option<(u64, Reverse<u16>, u64)> = None;
        for entry in &self.entries {
            if entry.generation != self.world_generation {
                return Err(SaveError::StaleGeneration { expected: self.world_generation, found: entry.generation });
            }
            if !(1..self.next_seq).contains(&entry.seq) {
                return Err(SaveError::InvalidQueueState("entry seq out of range"));
            }
            if entry.deliver_tick < min_tick {
                return Err(SaveError::InvalidQueueState("entry deliver_tick precedes min_tick"));
            }
            if !seen_seq.insert(entry.seq) {
                return Err(SaveError::InvalidQueueState("duplicate event seq"));
            }
            let key = (entry.deliver_tick, Reverse(entry.priority), entry.seq);
            if prev_key.is_some_and(|prev| key <= prev) {
                return Err(SaveError::InvalidQueueState("entries are not strictly ordered"));
            }
            prev_key = Some(key);
        }
        Ok(())
    }
}

impl<T: RemapEntities> RemapEntities for DelayedEventQueue<T> {
    fn remap_entities(&mut self, table: &EntityRemapTable) -> Result<(), SaveError> {
        for entry in &mut self.entries {
            entry.payload.remap_entities(table)?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::remap_checked;

    #[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
    #[serde(deny_unknown_fields)]
    struct EntityPayload {
        actor: u64,
        target: Option<u64>,
    }

    impl RemapEntities for EntityPayload {
        fn remap_entities(&mut self, table: &EntityRemapTable) -> Result<(), SaveError> {
            self.actor = table.resolve(self.actor)?;
            self.target = table.resolve_opt(self.target)?;
            Ok(())
        }
    }

    fn reference_fnv1a_u64s(values: &[u64]) -> u64 {
        let mut h = 0xcbf2_9ce4_8422_2325_u64;
        for &v in values {
            for b in v.to_le_bytes() {
                h ^= u64::from(b);
                h = h.wrapping_mul(0x0100_0000_01b3);
            }
        }
        h
    }

    fn reference_splitmix64(state: &mut u64) -> u64 {
        *state = state.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = *state;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }

    #[test]
    fn sim_clock_new_validate_and_invalid_states() {
        assert_eq!(SimClockState::new(0, 1), Err(SaveError::InvalidClockState("step_ns must be positive")));
        assert_eq!(
            SimClockState::new(20_000_000, 0),
            Err(SaveError::InvalidClockState("world_generation must be >= 1"))
        );

        let clock = SimClockState::new(20_000_000, 1).expect("valid clock");
        assert_eq!(clock.tick, 0);
        assert_eq!(clock.accumulator_ns, 0);
        assert_eq!(clock.sim_time_ns(), 0);
        assert!(clock.validate().is_ok());

        let mut zero_step = SimClockState { step_ns: 0, tick: 1, accumulator_ns: 0, world_generation: 1 };
        assert!(matches!(zero_step.validate(), Err(SaveError::InvalidClockState(_))));
        assert!(matches!(zero_step.advance(10, 1), Err(SaveError::InvalidClockState(_))));
        assert!(matches!(zero_step.step_once(), Err(SaveError::InvalidClockState(_))));

        let mut zero_gen = SimClockState { step_ns: 100, tick: 0, accumulator_ns: 0, world_generation: 0 };
        assert!(matches!(zero_gen.validate(), Err(SaveError::InvalidClockState(_))));
        assert!(matches!(zero_gen.step_once(), Err(SaveError::InvalidClockState(_))));

        let mut bad_accum = SimClockState { step_ns: 100, tick: 5, accumulator_ns: 100, world_generation: 1 };
        assert!(matches!(bad_accum.validate(), Err(SaveError::InvalidClockState(_))));
        assert!(matches!(bad_accum.advance(50, 2), Err(SaveError::InvalidClockState(_))));
        assert_eq!(bad_accum.accumulator_ns, 100);

        let unknown_field = r#"{"step_ns":20000000,"tick":0,"accumulator_ns":0,"world_generation":1,"extra":true}"#;
        assert!(serde_json::from_str::<SimClockState>(unknown_field).is_err());
    }

    #[test]
    fn sim_clock_advance_clamping_and_tick_overflow() {
        let mut clock = SimClockState::new(20_000_000, 1).expect("valid clock");

        assert_eq!(clock.advance(15_000_000, 4), Ok(0));
        assert_eq!(clock.accumulator_ns, 15_000_000);
        assert!(clock.validate().is_ok());

        assert_eq!(clock.advance(30_000_000, 4), Ok(2));
        assert_eq!(clock.accumulator_ns, 5_000_000);
        assert_eq!(clock.step_once(), Ok(1));
        assert_eq!(clock.step_once(), Ok(2));
        assert_eq!(clock.sim_time_ns(), 45_000_000);

        // Capped frame clamps remainder strictly below step_ns.
        assert_eq!(clock.advance(200_000_000, 3), Ok(3));
        assert_eq!(clock.accumulator_ns, 19_999_999);
        assert!(clock.validate().is_ok());

        // Large elapsed_ns stays overflow-free via u128 arithmetic.
        assert_eq!(clock.advance(u64::MAX, 5), Ok(5));
        assert_eq!(clock.accumulator_ns, 19_999_999);
        assert!(clock.validate().is_ok());

        // Zero max_steps still preserves invariant.
        let mut capped_zero = SimClockState::new(20_000_000, 1).expect("valid clock");
        assert_eq!(capped_zero.advance(50_000_000, 0), Ok(0));
        assert_eq!(capped_zero.accumulator_ns, 19_999_999);
        assert!(capped_zero.validate().is_ok());

        // Minimum valid step_ns = 1 clamps accumulator_ns to 0.
        let mut one_ns = SimClockState::new(1, 2).expect("valid 1ns clock");
        assert_eq!(one_ns.advance(10, 3), Ok(3));
        assert_eq!(one_ns.accumulator_ns, 0);
        assert!(one_ns.validate().is_ok());

        // Tick overflow fails cleanly without wrapping.
        let mut max_tick =
            SimClockState { step_ns: 20_000_000, tick: u64::MAX, accumulator_ns: 0, world_generation: 1 };
        assert_eq!(max_tick.step_once(), Err(SaveError::InvalidClockState("tick overflow")));
        assert_eq!(max_tick.tick, u64::MAX);
    }

    #[test]
    fn sim_clock_digest_and_serde_roundtrip() {
        let clock = SimClockState { step_ns: 20_000_000, tick: 42, accumulator_ns: 123_456, world_generation: 3 };
        assert_eq!(clock.digest(), reference_fnv1a_u64s(&[20_000_000, 42, 123_456, 3]));

        let json = serde_json::to_string(&clock).expect("serialize clock");
        let restored: SimClockState = serde_json::from_str(&json).expect("deserialize clock");
        assert_eq!(restored, clock);
        assert_eq!(restored.digest(), clock.digest());

        assert_ne!(SimClockState { step_ns: 10_000_000, ..clock }.digest(), clock.digest());
        assert_ne!(SimClockState { tick: 43, ..clock }.digest(), clock.digest());
        assert_ne!(SimClockState { accumulator_ns: 123_457, ..clock }.digest(), clock.digest());
        assert_ne!(SimClockState { world_generation: 4, ..clock }.digest(), clock.digest());
    }

    #[test]
    fn deterministic_rng_splitmix64_snapshot_restore_and_bounds() {
        for seed in [0_u64, 1_380_930_894_u64, u64::MAX] {
            let mut rng = DeterministicRng::from_seed(seed);
            let mut u32_clone = rng.clone();
            let mut ref_state = seed;
            for step in 1..=16_u64 {
                let expected = reference_splitmix64(&mut ref_state);
                assert_eq!(rng.next_u64(), expected);
                assert_eq!(u32_clone.next_u32(), (expected >> 32) as u32);
                assert_eq!(rng.snapshot(), RngState { state: ref_state, draws: step });
                assert_eq!(rng.digest(), reference_fnv1a_u64s(&[ref_state, step]));
            }
        }

        let mut rng_a = DeterministicRng::from_seed(1_380_930_894);
        assert_eq!(rng_a.next_range_u64(0), 0);
        assert_eq!(rng_a.next_range_u64(1), 0);
        assert_eq!(rng_a.snapshot().draws, 0);

        for i in 0..37_u64 {
            let _ = rng_a.next_u64();
            let bounded = rng_a.next_range_u64(13 + i);
            assert!(bounded < 13 + i);
        }

        let snapshot_json = serde_json::to_string(&rng_a.snapshot()).expect("serialize rng");
        let restored_state: RngState = serde_json::from_str(&snapshot_json).expect("deserialize rng");
        let mut rng_b = DeterministicRng::from_snapshot(restored_state);
        assert_eq!(rng_a.digest(), rng_b.digest());

        let bounds = [2_u64, 3, 7, 16, 100, 1_000_003, (1_u64 << 63) + 1, u64::MAX];
        for bound in bounds.into_iter().cycle().take(64) {
            assert_eq!(rng_a.next_u64(), rng_b.next_u64());
            let a = rng_a.next_range_u64(bound);
            let b = rng_b.next_range_u64(bound);
            assert_eq!(a, b);
            assert!(a < bound);
        }
        assert_eq!(rng_a.snapshot(), rng_b.snapshot());
        assert_eq!(rng_a.digest(), rng_b.digest());

        let unknown_field = r#"{"state":1,"draws":0,"extra":1}"#;
        assert!(serde_json::from_str::<RngState>(unknown_field).is_err());
    }

    #[test]
    fn command_queue_ordering_drain_capacity_and_generation_reset() {
        assert!(matches!(CommandQueueState::<u32>::new(0, 4), Err(SaveError::InvalidQueueState(_))));
        assert!(matches!(CommandQueueState::<u32>::new(1, 0), Err(SaveError::InvalidQueueState(_))));

        let mut queue = CommandQueueState::new(1, 4).expect("valid queue");
        assert!(queue.is_empty());
        assert_eq!(queue.world_generation(), 1);
        assert_eq!(queue.next_seq(), 1);

        assert_eq!(queue.enqueue(10, 1, "c1"), Ok(1));
        assert_eq!(queue.enqueue(5, 1, "c2"), Ok(2));
        assert_eq!(queue.enqueue(10, 1, "c3"), Ok(3));
        assert_eq!(queue.enqueue(5, 1, "c4"), Ok(4));
        assert_eq!(queue.len(), 4);
        assert_eq!(queue.next_seq(), 5);
        assert!(queue.validate(5).is_ok());
        assert!(matches!(queue.validate(6), Err(SaveError::InvalidQueueState(_))));

        let order: Vec<(u64, u64, &str)> = queue.entries().iter().map(|e| (e.execute_tick, e.seq, e.payload)).collect();
        assert_eq!(order, vec![(5, 2, "c2"), (5, 4, "c4"), (10, 1, "c1"), (10, 3, "c3")]);

        assert_eq!(queue.enqueue(12, 1, "overflow"), Err(SaveError::QueueCapacityExceeded { max_entries: 4 }));
        assert_eq!(queue.next_seq(), 5);

        assert_eq!(queue.enqueue(12, 2, "stale"), Err(SaveError::StaleGeneration { expected: 1, found: 2 }));
        assert_eq!(queue.enqueue(12, 0, "stale0"), Err(SaveError::StaleGeneration { expected: 1, found: 0 }));

        assert!(queue.drain_due(4).is_empty());
        let due_5: Vec<&str> = queue.drain_due(5).into_iter().map(|e| e.payload).collect();
        assert_eq!(due_5, vec!["c2", "c4"]);
        assert_eq!(queue.len(), 2);

        let due_10: Vec<&str> = queue.drain_due(10).into_iter().map(|e| e.payload).collect();
        assert_eq!(due_10, vec!["c1", "c3"]);
        assert!(queue.is_empty());
        assert_eq!(queue.next_seq(), 5);

        assert_eq!(queue.enqueue(20, 1, "old-gen-a"), Ok(5));
        assert_eq!(queue.enqueue(21, 1, "old-gen-b"), Ok(6));
        assert_eq!(
            queue.reset_for_generation(1),
            Err(SaveError::InvalidQueueState("next_generation must strictly increase"))
        );
        assert_eq!(
            queue.reset_for_generation(0),
            Err(SaveError::InvalidQueueState("next_generation must strictly increase"))
        );
        assert_eq!(queue.len(), 2);

        assert_eq!(queue.reset_for_generation(3), Ok(2));
        assert!(queue.is_empty());
        assert_eq!(queue.world_generation(), 3);
        assert_eq!(queue.enqueue(22, 1, "rejected"), Err(SaveError::StaleGeneration { expected: 3, found: 1 }));
        assert_eq!(queue.enqueue(22, 3, "accepted"), Ok(7));
    }

    #[test]
    fn command_queue_remap_and_deserialization_validation() {
        let mut queue = CommandQueueState::new(2, 4).expect("valid queue");
        queue.enqueue(10, 2, EntityPayload { actor: 1, target: Some(2) }).expect("enqueue 1");
        queue.enqueue(12, 2, EntityPayload { actor: 2, target: None }).expect("enqueue 2");

        let json = serde_json::to_string(&queue).expect("serialize queue");
        let restored: CommandQueueState<EntityPayload> = serde_json::from_str(&json).expect("deserialize queue");
        assert_eq!(restored, queue);
        assert!(restored.validate(10).is_ok());

        let good_table = EntityRemapTable::from_pairs([(1, 101), (2, 202)]).expect("good table");
        let remapped = remap_checked(&queue, &good_table).expect("remap queue");
        assert_eq!(remapped.entries()[0].payload, EntityPayload { actor: 101, target: Some(202) });
        assert_eq!(remapped.entries()[1].payload, EntityPayload { actor: 202, target: None });

        let partial_table = EntityRemapTable::from_pairs([(1, 101)]).expect("partial table");
        let snapshot_before = queue.clone();
        assert_eq!(remap_checked(&queue, &partial_table), Err(SaveError::DanglingEntityRef { old_id: 2 }));
        assert_eq!(queue, snapshot_before);

        // Unknown field rejected by serde.
        let unknown = r#"{"world_generation":1,"next_seq":1,"max_entries":2,"entries":[],"extra":0}"#;
        assert!(serde_json::from_str::<CommandQueueState<u32>>(unknown).is_err());

        // Header invariant violations.
        let bad_headers = [
            r#"{"world_generation":0,"next_seq":1,"max_entries":2,"entries":[]}"#,
            r#"{"world_generation":1,"next_seq":1,"max_entries":0,"entries":[]}"#,
            r#"{"world_generation":1,"next_seq":0,"max_entries":2,"entries":[]}"#,
            r#"{"world_generation":1,"next_seq":3,"max_entries":1,"entries":[{"seq":1,"execute_tick":5,"generation":1,"payload":0},{"seq":2,"execute_tick":6,"generation":1,"payload":1}]}"#,
        ];
        for raw in bad_headers {
            let parsed: CommandQueueState<u32> = serde_json::from_str(raw).expect("valid json shape");
            assert!(matches!(parsed.validate(0), Err(SaveError::InvalidQueueState(_))));
        }

        // Stale entry generation.
        let stale_gen = r#"{"world_generation":2,"next_seq":2,"max_entries":4,"entries":[{"seq":1,"execute_tick":5,"generation":1,"payload":0}]}"#;
        let parsed: CommandQueueState<u32> = serde_json::from_str(stale_gen).expect("parse stale");
        assert_eq!(parsed.validate(0), Err(SaveError::StaleGeneration { expected: 2, found: 1 }));

        // Seq out of range, execute_tick < min_tick, duplicate seq, and corrupted sort order.
        let bad_entries = [
            r#"{"world_generation":1,"next_seq":3,"max_entries":4,"entries":[{"seq":0,"execute_tick":5,"generation":1,"payload":0}]}"#,
            r#"{"world_generation":1,"next_seq":3,"max_entries":4,"entries":[{"seq":3,"execute_tick":5,"generation":1,"payload":0}]}"#,
            r#"{"world_generation":1,"next_seq":3,"max_entries":4,"entries":[{"seq":1,"execute_tick":4,"generation":1,"payload":0}]}"#,
            r#"{"world_generation":1,"next_seq":4,"max_entries":4,"entries":[{"seq":1,"execute_tick":5,"generation":1,"payload":0},{"seq":1,"execute_tick":6,"generation":1,"payload":1}]}"#,
            r#"{"world_generation":1,"next_seq":4,"max_entries":4,"entries":[{"seq":1,"execute_tick":10,"generation":1,"payload":0},{"seq":2,"execute_tick":5,"generation":1,"payload":1}]}"#,
            r#"{"world_generation":1,"next_seq":4,"max_entries":4,"entries":[{"seq":2,"execute_tick":5,"generation":1,"payload":0},{"seq":1,"execute_tick":5,"generation":1,"payload":1}]}"#,
        ];
        for raw in bad_entries {
            let parsed: CommandQueueState<u32> = serde_json::from_str(raw).expect("valid json shape");
            assert!(matches!(parsed.validate(5), Err(SaveError::InvalidQueueState(_))));
        }

        // Sequence overflow check.
        let max_seq = u64::MAX;
        let overflow_json = format!(r#"{{"world_generation":1,"next_seq":{max_seq},"max_entries":2,"entries":[]}}"#);
        let mut overflow_queue: CommandQueueState<u32> = serde_json::from_str(&overflow_json).expect("parse overflow");
        assert_eq!(overflow_queue.enqueue(1, 1, 99), Err(SaveError::InvalidQueueState("command seq overflow")));
        assert!(overflow_queue.is_empty());
        assert_eq!(overflow_queue.next_seq(), u64::MAX);
    }

    #[test]
    fn delayed_event_queue_priority_ordering_drain_and_generation_reset() {
        assert!(matches!(DelayedEventQueue::<u32>::new(0, 4), Err(SaveError::InvalidQueueState(_))));
        assert!(matches!(DelayedEventQueue::<u32>::new(1, 0), Err(SaveError::InvalidQueueState(_))));

        let mut queue = DelayedEventQueue::new(1, 5).expect("valid event queue");
        assert!(queue.is_empty());
        assert_eq!(queue.world_generation(), 1);
        assert_eq!(queue.next_seq(), 1);

        assert_eq!(queue.schedule(10, 5, 1, "e1"), Ok(1));
        assert_eq!(queue.schedule(10, 5, 1, "e2"), Ok(2));
        assert_eq!(queue.schedule(10, 20, 1, "e3"), Ok(3));
        assert_eq!(queue.schedule(8, 1, 1, "e4"), Ok(4));
        assert_eq!(queue.schedule(12, u16::MAX, 1, "e5"), Ok(5));
        assert!(queue.validate(8).is_ok());

        let order: Vec<(u64, u16, u64, &str)> =
            queue.entries().iter().map(|e| (e.deliver_tick, e.priority, e.seq, e.payload)).collect();
        assert_eq!(
            order,
            vec![(8, 1, 4, "e4"), (10, 20, 3, "e3"), (10, 5, 1, "e1"), (10, 5, 2, "e2"), (12, u16::MAX, 5, "e5")]
        );

        assert_eq!(queue.schedule(15, 0, 1, "full"), Err(SaveError::QueueCapacityExceeded { max_entries: 5 }));
        assert_eq!(queue.schedule(15, 0, 2, "stale"), Err(SaveError::StaleGeneration { expected: 1, found: 2 }));

        assert!(queue.drain_due(7).is_empty());
        let due_10: Vec<&str> = queue.drain_due(10).into_iter().map(|e| e.payload).collect();
        assert_eq!(due_10, vec!["e4", "e3", "e1", "e2"]);
        assert_eq!(queue.len(), 1);

        assert_eq!(
            queue.reset_for_generation(1),
            Err(SaveError::InvalidQueueState("next_generation must strictly increase"))
        );
        assert_eq!(queue.len(), 1);

        assert_eq!(queue.reset_for_generation(4), Ok(1));
        assert!(queue.is_empty());
        assert_eq!(queue.world_generation(), 4);
        assert_eq!(queue.schedule(20, 1, 1, "old"), Err(SaveError::StaleGeneration { expected: 4, found: 1 }));
        assert_eq!(queue.schedule(20, 1, 4, "new"), Ok(6));
    }

    #[test]
    fn delayed_event_queue_remap_and_deserialization_validation() {
        let mut queue = DelayedEventQueue::new(3, 4).expect("valid queue");
        queue.schedule(10, 2, 3, EntityPayload { actor: 10, target: Some(20) }).expect("schedule 1");
        queue.schedule(10, 9, 3, EntityPayload { actor: 20, target: None }).expect("schedule 2");

        let json = serde_json::to_string(&queue).expect("serialize events");
        let restored: DelayedEventQueue<EntityPayload> = serde_json::from_str(&json).expect("deserialize events");
        assert_eq!(restored, queue);
        assert!(restored.validate(10).is_ok());

        let good_table = EntityRemapTable::from_pairs([(10, 1000), (20, 2000)]).expect("good table");
        let remapped = remap_checked(&queue, &good_table).expect("remap events");
        // Priority 9 event comes before priority 2 event at tick 10.
        assert_eq!(remapped.entries()[0].payload, EntityPayload { actor: 2000, target: None });
        assert_eq!(remapped.entries()[1].payload, EntityPayload { actor: 1000, target: Some(2000) });

        let bad_table = EntityRemapTable::from_pairs([(20, 2000)]).expect("missing 10");
        let snapshot_before = queue.clone();
        assert_eq!(remap_checked(&queue, &bad_table), Err(SaveError::DanglingEntityRef { old_id: 10 }));
        assert_eq!(queue, snapshot_before);

        let unknown = r#"{"world_generation":1,"next_seq":1,"max_entries":2,"entries":[],"extra":true}"#;
        assert!(serde_json::from_str::<DelayedEventQueue<u32>>(unknown).is_err());

        let bad_headers = [
            r#"{"world_generation":0,"next_seq":1,"max_entries":2,"entries":[]}"#,
            r#"{"world_generation":1,"next_seq":1,"max_entries":0,"entries":[]}"#,
            r#"{"world_generation":1,"next_seq":0,"max_entries":2,"entries":[]}"#,
            r#"{"world_generation":1,"next_seq":3,"max_entries":1,"entries":[{"seq":1,"deliver_tick":5,"priority":1,"generation":1,"payload":0},{"seq":2,"deliver_tick":6,"priority":1,"generation":1,"payload":1}]}"#,
        ];
        for raw in bad_headers {
            let parsed: DelayedEventQueue<u32> = serde_json::from_str(raw).expect("valid json shape");
            assert!(matches!(parsed.validate(0), Err(SaveError::InvalidQueueState(_))));
        }

        let stale_gen = r#"{"world_generation":3,"next_seq":2,"max_entries":4,"entries":[{"seq":1,"deliver_tick":5,"priority":1,"generation":2,"payload":0}]}"#;
        let parsed: DelayedEventQueue<u32> = serde_json::from_str(stale_gen).expect("parse stale");
        assert_eq!(parsed.validate(0), Err(SaveError::StaleGeneration { expected: 3, found: 2 }));

        // Seq bounds, deliver_tick < min_tick, duplicate seq, wrong tick order, wrong priority order, wrong seq order.
        let bad_entries = [
            r#"{"world_generation":1,"next_seq":3,"max_entries":4,"entries":[{"seq":0,"deliver_tick":5,"priority":1,"generation":1,"payload":0}]}"#,
            r#"{"world_generation":1,"next_seq":3,"max_entries":4,"entries":[{"seq":3,"deliver_tick":5,"priority":1,"generation":1,"payload":0}]}"#,
            r#"{"world_generation":1,"next_seq":3,"max_entries":4,"entries":[{"seq":1,"deliver_tick":4,"priority":1,"generation":1,"payload":0}]}"#,
            r#"{"world_generation":1,"next_seq":4,"max_entries":4,"entries":[{"seq":1,"deliver_tick":5,"priority":1,"generation":1,"payload":0},{"seq":1,"deliver_tick":6,"priority":1,"generation":1,"payload":1}]}"#,
            r#"{"world_generation":1,"next_seq":4,"max_entries":4,"entries":[{"seq":1,"deliver_tick":10,"priority":1,"generation":1,"payload":0},{"seq":2,"deliver_tick":5,"priority":1,"generation":1,"payload":1}]}"#,
            r#"{"world_generation":1,"next_seq":4,"max_entries":4,"entries":[{"seq":1,"deliver_tick":5,"priority":5,"generation":1,"payload":0},{"seq":2,"deliver_tick":5,"priority":20,"generation":1,"payload":1}]}"#,
            r#"{"world_generation":1,"next_seq":4,"max_entries":4,"entries":[{"seq":2,"deliver_tick":5,"priority":5,"generation":1,"payload":0},{"seq":1,"deliver_tick":5,"priority":5,"generation":1,"payload":1}]}"#,
        ];
        for raw in bad_entries {
            let parsed: DelayedEventQueue<u32> = serde_json::from_str(raw).expect("valid json shape");
            assert!(matches!(parsed.validate(5), Err(SaveError::InvalidQueueState(_))));
        }

        let max_seq = u64::MAX;
        let overflow_json = format!(r#"{{"world_generation":1,"next_seq":{max_seq},"max_entries":2,"entries":[]}}"#);
        let mut overflow_queue: DelayedEventQueue<u32> = serde_json::from_str(&overflow_json).expect("parse overflow");
        assert_eq!(overflow_queue.schedule(1, 0, 1, 99), Err(SaveError::InvalidQueueState("event seq overflow")));
        assert!(overflow_queue.is_empty());
        assert_eq!(overflow_queue.next_seq(), u64::MAX);
    }
}
