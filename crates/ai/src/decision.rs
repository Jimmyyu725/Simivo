//! Deterministic decision cadence, SplitMix64 RNG, utility scoring, and weighted choice.

use std::cmp::Reverse;
use std::collections::BTreeMap;

use crate::{AiError, Epoch, Hasher64, SimTick};

/// Outcome of [`DecisionClock::poll`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ClockAction {
    /// First decision in a new epoch or after tick rewind; reset transient state and run.
    ResetAndRun,
    /// Configured interval elapsed in the active epoch; run decision.
    Run,
    /// Interval not yet elapsed; skip decision on this tick.
    Skip,
    /// Incoming epoch is older than active epoch; ignore.
    StaleEpoch,
}

/// Deterministic decision cadence throttler with epoch and rewind handling.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct DecisionClock {
    interval: u64,
    epoch: Option<Epoch>,
    last_run: Option<SimTick>,
}

impl DecisionClock {
    pub fn new(interval: u64) -> Result<Self, AiError> {
        if interval == 0 {
            return Err(AiError::InvalidInterval);
        }
        Ok(Self { interval, epoch: None, last_run: None })
    }

    pub const fn interval(&self) -> u64 {
        self.interval
    }

    pub const fn epoch(&self) -> Option<Epoch> {
        self.epoch
    }

    pub const fn last_run(&self) -> Option<SimTick> {
        self.last_run
    }

    pub fn reset(&mut self) {
        self.epoch = None;
        self.last_run = None;
    }

    pub fn poll(&mut self, epoch: Epoch, tick: SimTick) -> ClockAction {
        if self.epoch.is_some_and(|active| epoch < active) {
            return ClockAction::StaleEpoch;
        }
        if self.epoch != Some(epoch) {
            self.epoch = Some(epoch);
            self.last_run = Some(tick);
            return ClockAction::ResetAndRun;
        }
        if self.last_run.is_some_and(|last| tick < last) {
            self.last_run = Some(tick);
            return ClockAction::ResetAndRun;
        }
        if self.last_run.is_some_and(|last| tick.saturating_sub(last) < self.interval) {
            return ClockAction::Skip;
        }
        self.last_run = Some(tick);
        ClockAction::Run
    }

    pub fn digest(&self) -> u64 {
        let mut h = Hasher64::new();
        h.mix_u64(self.interval);
        h.mix_bool(self.epoch.is_some());
        h.mix_u64(self.epoch.unwrap_or(0));
        h.mix_bool(self.last_run.is_some());
        h.mix_u64(self.last_run.unwrap_or(0));
        h.finish()
    }
}

/// Deterministic SplitMix64 PRNG for reproducible AI choices and tie-breaking.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct DecisionRng {
    state: u64,
}

impl DecisionRng {
    pub const fn new(seed: u64, stream: u64) -> Self {
        let mixed = seed.wrapping_add(stream.wrapping_mul(0x9e37_79b9_7f4a_7c15));
        Self { state: mixed }
    }

    pub const fn from_state(state: u64) -> Self {
        Self { state }
    }

    pub const fn state(&self) -> u64 {
        self.state
    }

    pub fn next_u64(&mut self) -> u64 {
        self.state = self.state.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.state;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }

    /// Unbiased uniform integer in `0..bound`; returns `None` when `bound == 0`.
    pub fn next_bound(&mut self, bound: u64) -> Option<u64> {
        if bound == 0 {
            return None;
        }
        if bound == 1 {
            return Some(0);
        }
        let threshold = bound.wrapping_neg() % bound;
        loop {
            let value = self.next_u64();
            if value >= threshold {
                return Some(value % bound);
            }
        }
    }

    /// Derive an independent child RNG stream without mutating `self`.
    pub const fn fork(&self, salt: u64) -> Self {
        Self::new(self.state, salt.wrapping_add(1))
    }

    pub fn digest(&self) -> u64 {
        let mut h = Hasher64::new();
        h.mix_u64(self.state);
        h.finish()
    }
}

/// Candidate option with integer priority band and score.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ScoredOption<K> {
    pub key: K,
    pub band: i32,
    pub score: i64,
    pub eligible: bool,
}

impl<K> ScoredOption<K> {
    pub const fn new(key: K, score: i64) -> Self {
        Self { key, band: 0, score, eligible: true }
    }

    pub const fn with_band(key: K, band: i32, score: i64) -> Self {
        Self { key, band, score, eligible: true }
    }

    pub const fn ineligible(key: K) -> Self {
        Self { key, band: i32::MIN, score: i64::MIN, eligible: false }
    }
}

/// Rank eligible options by `(Reverse(band), Reverse(score), key)`.
/// Duplicate keys keep their highest `(band, score)`. Invariant to input order.
pub fn rank_options<K: Copy + Ord>(options: &[ScoredOption<K>]) -> Vec<K> {
    let mut best_by_key: BTreeMap<K, (i32, i64)> = BTreeMap::new();
    for opt in options {
        if !opt.eligible {
            continue;
        }
        let candidate = (opt.band, opt.score);
        best_by_key
            .entry(opt.key)
            .and_modify(|existing| {
                *existing = (*existing).max(candidate);
            })
            .or_insert(candidate);
    }
    let mut ranked: Vec<(K, i32, i64)> =
        best_by_key.into_iter().map(|(key, (band, score))| (key, band, score)).collect();
    ranked.sort_unstable_by_key(|&(key, band, score)| (Reverse(band), Reverse(score), key));
    ranked.into_iter().map(|(key, _, _)| key).collect()
}

/// Select the highest-ranked eligible option; ties break toward lowest `key`.
pub fn select_best<K: Copy + Ord>(options: &[ScoredOption<K>]) -> Option<K> {
    select_with_hysteresis(None, 0, options)
}

/// Select the best eligible option while granting `current` an additive `margin`
/// score bonus (within its band, saturating) to avoid rapid oscillation.
pub fn select_with_hysteresis<K: Copy + Ord>(
    current: Option<K>,
    margin: i64,
    options: &[ScoredOption<K>],
) -> Option<K> {
    let mut best: Option<(i32, i64, K)> = None;
    for opt in options {
        if !opt.eligible {
            continue;
        }
        let score = if current == Some(opt.key) { opt.score.saturating_add(margin) } else { opt.score };
        let is_better = best.is_none_or(|(best_band, best_score, best_key)| {
            (opt.band, score, Reverse(opt.key)) > (best_band, best_score, Reverse(best_key))
        });
        if is_better {
            best = Some((opt.band, score, opt.key));
        }
    }
    best.map(|(_, _, key)| key)
}

/// Candidate option with non-negative integer weight for reproducible stochastic choice.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct WeightedOption<K> {
    pub key: K,
    pub weight: u64,
}

impl<K> WeightedOption<K> {
    pub const fn new(key: K, weight: u64) -> Self {
        Self { key, weight }
    }
}

fn next_bound_u128(rng: &mut DecisionRng, bound: u128) -> Option<u128> {
    if bound == 0 {
        return None;
    }
    if bound == 1 {
        return Some(0);
    }
    if let Ok(bound64) = u64::try_from(bound) {
        return rng.next_bound(bound64).map(u128::from);
    }
    let threshold = bound.wrapping_neg() % bound;
    loop {
        let hi = u128::from(rng.next_u64());
        let lo = u128::from(rng.next_u64());
        let value = (hi << 64) | lo;
        if value >= threshold {
            return Some(value % bound);
        }
    }
}

/// Canonicalize positive-weight options by `key` (summing duplicate keys in `u128`),
/// then draw one deterministically using `rng`. Invariant to input slice order.
pub fn select_weighted<K: Copy + Ord>(options: &[WeightedOption<K>], rng: &mut DecisionRng) -> Option<K> {
    let mut weights: BTreeMap<K, u128> = BTreeMap::new();
    let mut total = 0u128;
    for opt in options {
        if opt.weight == 0 {
            continue;
        }
        let w = u128::from(opt.weight);
        let entry = weights.entry(opt.key).or_insert(0);
        *entry = entry.saturating_add(w);
        total = total.saturating_add(w);
    }
    let mut pick = next_bound_u128(rng, total)?;
    for (key, weight) in weights {
        if pick < weight {
            return Some(key);
        }
        pick -= weight;
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn decision_clock_rejects_zero_interval_and_handles_tick_zero() {
        assert_eq!(DecisionClock::new(0), Err(AiError::InvalidInterval));

        let mut clock = DecisionClock::new(5).unwrap();
        assert_eq!(clock.interval(), 5);
        assert_eq!(clock.epoch(), None);
        assert_eq!(clock.last_run(), None);

        assert_eq!(clock.poll(0, 0), ClockAction::ResetAndRun);
        assert_eq!(clock.epoch(), Some(0));
        assert_eq!(clock.last_run(), Some(0));

        assert_eq!(clock.poll(0, 0), ClockAction::Skip);
        assert_eq!(clock.poll(0, 4), ClockAction::Skip);
        assert_eq!(clock.poll(0, 5), ClockAction::Run);
        assert_eq!(clock.last_run(), Some(5));

        assert_eq!(clock.poll(0, 12), ClockAction::Run);
        assert_eq!(clock.last_run(), Some(12));
        assert_eq!(clock.poll(0, 16), ClockAction::Skip);
        assert_eq!(clock.poll(0, 17), ClockAction::Run);
    }

    #[test]
    fn decision_clock_epoch_reset_rewind_stale_and_digest() {
        let mut clock = DecisionClock::new(10).unwrap();
        let d_initial = clock.digest();

        assert_eq!(clock.poll(0, 0), ClockAction::ResetAndRun);
        assert_ne!(d_initial, clock.digest());

        assert_eq!(clock.poll(2, 20), ClockAction::ResetAndRun);
        assert_eq!(clock.epoch(), Some(2));
        assert_eq!(clock.last_run(), Some(20));

        // Stale epoch is ignored without mutating state.
        let d_before_stale = clock.digest();
        assert_eq!(clock.poll(1, 99), ClockAction::StaleEpoch);
        assert_eq!(clock.epoch(), Some(2));
        assert_eq!(clock.last_run(), Some(20));
        assert_eq!(clock.digest(), d_before_stale);

        // Tick rewind resets cadence in active epoch.
        assert_eq!(clock.poll(2, 10), ClockAction::ResetAndRun);
        assert_eq!(clock.last_run(), Some(10));
        assert_eq!(clock.poll(2, 19), ClockAction::Skip);
        assert_eq!(clock.poll(2, 20), ClockAction::Run);

        // New epoch resets cadence even at tick 0.
        assert_eq!(clock.poll(3, 0), ClockAction::ResetAndRun);
        assert_eq!(clock.epoch(), Some(3));
        assert_eq!(clock.last_run(), Some(0));

        clock.reset();
        assert_eq!(clock.epoch(), None);
        assert_eq!(clock.last_run(), None);
        assert_eq!(clock.digest(), d_initial);

        // Extreme interval u64::MAX does not overflow.
        let mut max_clock = DecisionClock::new(u64::MAX).unwrap();
        assert_eq!(max_clock.poll(1, 0), ClockAction::ResetAndRun);
        assert_eq!(max_clock.poll(1, u64::MAX - 1), ClockAction::Skip);
        assert_eq!(max_clock.poll(1, u64::MAX), ClockAction::Run);
    }

    #[test]
    fn decision_rng_reproducibility_fork_and_bounds() {
        let mut a = DecisionRng::new(42, 7);
        let mut b = DecisionRng::new(42, 7);
        assert_eq!(a.digest(), b.digest());

        let seq_a: Vec<u64> = (0..16).map(|_| a.next_u64()).collect();
        let seq_b: Vec<u64> = (0..16).map(|_| b.next_u64()).collect();
        assert_eq!(seq_a, seq_b);
        assert_eq!(a.state(), b.state());

        let mut resumed = DecisionRng::from_state(a.state());
        assert_eq!(a.next_u64(), resumed.next_u64());

        // Fork does not mutate parent and diverges across salts.
        let state_before = a.state();
        let mut child_0 = a.fork(0);
        let mut child_1 = a.fork(1);
        assert_eq!(a.state(), state_before);
        let child_0_seq: Vec<u64> = (0..8).map(|_| child_0.next_u64()).collect();
        let child_1_seq: Vec<u64> = (0..8).map(|_| child_1.next_u64()).collect();
        assert_ne!(child_0_seq, child_1_seq);

        // Bound edge cases.
        let before_zero = a.state();
        assert_eq!(a.next_bound(0), None);
        assert_eq!(a.state(), before_zero);
        assert_eq!(a.next_bound(1), Some(0));

        let mut counts = [0u32; 7];
        for _ in 0..14_000 {
            let v = a.next_bound(7).unwrap();
            assert!(v < 7);
            counts[v as usize] += 1;
        }
        for count in counts {
            assert!((1_600..=2_400).contains(&count));
        }

        let wide = a.next_bound(u64::MAX).unwrap();
        assert!(wide < u64::MAX);

        // u128 bound helper edge cases.
        assert_eq!(next_bound_u128(&mut a, 0), None);
        assert_eq!(next_bound_u128(&mut a, 1), Some(0));
        let above_u64 = u128::from(u64::MAX) + 7;
        let drawn = next_bound_u128(&mut a, above_u64).unwrap();
        assert!(drawn < above_u64);
        let max_drawn = next_bound_u128(&mut a, u128::MAX).unwrap();
        assert!(max_drawn < u128::MAX);
    }

    #[test]
    fn rank_options_and_select_best_are_order_invariant_and_deduplicate() {
        let empty: [ScoredOption<u32>; 0] = [];
        assert!(rank_options(&empty).is_empty());
        assert_eq!(select_best(&empty), None);

        let all_ineligible = [ScoredOption::ineligible("a"), ScoredOption::ineligible("b")];
        assert!(rank_options(&all_ineligible).is_empty());
        assert_eq!(select_best(&all_ineligible), None);

        let base = [
            ScoredOption::with_band("gamma", 0, 100),
            ScoredOption::with_band("beta", 1, -50),
            ScoredOption::with_band("alpha", 1, -50),
            ScoredOption::with_band("delta", 0, 50),
            ScoredOption::with_band("delta", 2, i64::MIN),
            ScoredOption::ineligible("delta"),
            ScoredOption::with_band("gamma", 0, 200),
            ScoredOption::ineligible("omega"),
        ];
        let expected = ["delta", "alpha", "beta", "gamma"];
        assert_eq!(rank_options(&base), expected);
        assert_eq!(select_best(&base), Some("delta"));

        // Reversed and rotated permutations yield identical ranking and winner.
        let mut reversed = base;
        reversed.reverse();
        assert_eq!(rank_options(&reversed), expected);
        assert_eq!(select_best(&reversed), Some("delta"));

        let mut rotated = base;
        rotated.rotate_left(3);
        assert_eq!(rank_options(&rotated), expected);
        assert_eq!(select_best(&rotated), Some("delta"));

        // All 6 permutations of 3 distinct options produce identical order and best pick.
        let a = ScoredOption::with_band(1u8, 0, 50);
        let b = ScoredOption::with_band(2u8, 0, 50);
        let c = ScoredOption::with_band(3u8, 1, 10);
        for perm in [[a, b, c], [a, c, b], [b, a, c], [b, c, a], [c, a, b], [c, b, a]] {
            let ranked = rank_options(&perm);
            assert_eq!(ranked, [3, 1, 2]);
            assert_eq!(select_best(&perm), ranked.first().copied());
        }

        // Extreme band and score boundaries.
        let extremes = [
            ScoredOption::with_band(3u8, i32::MIN, i64::MAX),
            ScoredOption::with_band(2u8, i32::MAX, i64::MIN),
            ScoredOption::with_band(1u8, i32::MAX, i64::MAX),
        ];
        assert_eq!(rank_options(&extremes), [1, 2, 3]);
        assert_eq!(select_best(&extremes), Some(1));
    }

    #[test]
    fn select_with_hysteresis_handles_stability_bands_and_saturation() {
        let options =
            [ScoredOption::new("alpha", 110), ScoredOption::new("beta", 100), ScoredOption::new("gamma", 105)];

        assert_eq!(select_with_hysteresis(None, 20, &options), Some("alpha"));
        assert_eq!(select_with_hysteresis(Some("beta"), 0, &options), Some("alpha"));
        assert_eq!(select_with_hysteresis(Some("beta"), 20, &options), Some("beta"));

        // Exact tie after margin breaks toward lower key.
        assert_eq!(select_with_hysteresis(Some("beta"), 10, &options), Some("alpha"));
        assert_eq!(select_with_hysteresis(Some("alpha"), 5, &options), Some("alpha"));

        // Higher priority band always overrides lower-band hysteresis.
        let banded = [ScoredOption::with_band("stay", 0, 1_000), ScoredOption::with_band("urgent", 1, -1_000)];
        assert_eq!(select_with_hysteresis(Some("stay"), 10_000, &banded), Some("urgent"));

        // Ineligible or absent current option is never retained.
        let ineligible_current = [ScoredOption::ineligible("stay"), ScoredOption::new("fallback", -500)];
        assert_eq!(select_with_hysteresis(Some("stay"), 10_000, &ineligible_current), Some("fallback"));
        assert_eq!(select_with_hysteresis(Some("missing"), 10_000, &options), Some("alpha"));

        // Saturation at i64::MAX and i64::MIN never overflows.
        let sat_max = [ScoredOption::new("b_curr", i64::MAX - 5), ScoredOption::new("c_other", i64::MAX - 1)];
        assert_eq!(select_with_hysteresis(Some("b_curr"), 100, &sat_max), Some("b_curr"));

        let sat_min = [ScoredOption::new("a_curr", i64::MIN), ScoredOption::new("b_other", i64::MIN + 1)];
        assert_eq!(select_with_hysteresis(Some("a_curr"), -100, &sat_min), Some("b_other"));

        // Order invariance with duplicates.
        let dup_a = [ScoredOption::new("b", 50), ScoredOption::new("a", 85), ScoredOption::new("b", 80)];
        let dup_b = [ScoredOption::new("b", 80), ScoredOption::new("b", 50), ScoredOption::new("a", 85)];
        assert_eq!(select_with_hysteresis(Some("b"), 10, &dup_a), Some("b"));
        assert_eq!(select_with_hysteresis(Some("b"), 10, &dup_b), Some("b"));
    }

    #[test]
    fn select_weighted_is_order_invariant_and_overflow_safe() {
        let mut rng = DecisionRng::new(123, 0);
        let state_before = rng.state();
        let empty: [WeightedOption<u32>; 0] = [];
        assert_eq!(select_weighted(&empty, &mut rng), None);
        assert_eq!(rng.state(), state_before);

        let zeros = [WeightedOption::new("a", 0), WeightedOption::new("b", 0)];
        assert_eq!(select_weighted(&zeros, &mut rng), None);
        assert_eq!(rng.state(), state_before);

        // Single weight-1 option selects cleanly.
        let single = [WeightedOption::new("only", 1)];
        assert_eq!(select_weighted(&single, &mut rng), Some("only"));

        // Permutations, split duplicate weights, and zero-weight noise yield identical picks and RNG state.
        let form_a = [WeightedOption::new("c", 6), WeightedOption::new("a", 1), WeightedOption::new("b", 3)];
        let form_b = [
            WeightedOption::new("z", 0),
            WeightedOption::new("b", 1),
            WeightedOption::new("c", 4),
            WeightedOption::new("a", 1),
            WeightedOption::new("b", 2),
            WeightedOption::new("c", 2),
        ];
        for seed in 0..200u64 {
            let mut r1 = DecisionRng::new(seed, 11);
            let mut r2 = DecisionRng::new(seed, 11);
            assert_eq!(select_weighted(&form_a, &mut r1), select_weighted(&form_b, &mut r2));
            assert_eq!(r1.state(), r2.state());
        }

        // Empirical distribution check for 1:3:6 weights.
        let mut dist_rng = DecisionRng::new(9_999, 1);
        let mut ca = 0u32;
        let mut cb = 0u32;
        let mut cc = 0u32;
        for _ in 0..10_000 {
            match select_weighted(&form_a, &mut dist_rng) {
                Some("a") => ca += 1,
                Some("b") => cb += 1,
                Some("c") => cc += 1,
                other => panic!("unexpected weighted option: {other:?}"),
            }
        }
        assert!((800..=1_200).contains(&ca));
        assert!((2_700..=3_300).contains(&cb));
        assert!((5_600..=6_400).contains(&cc));

        // Total weight exceeding u64::MAX works cleanly in u128 without overflow.
        let huge_a = [
            WeightedOption::new("a", u64::MAX),
            WeightedOption::new("b", u64::MAX),
            WeightedOption::new("a", u64::MAX),
        ];
        let huge_b = [
            WeightedOption::new("b", u64::MAX),
            WeightedOption::new("a", u64::MAX),
            WeightedOption::new("a", u64::MAX),
        ];
        let mut huge_rng_1 = DecisionRng::new(777, 3);
        let mut huge_rng_2 = DecisionRng::new(777, 3);
        let mut huge_a_hits = 0u32;
        let mut huge_b_hits = 0u32;
        for _ in 0..3_000 {
            let p1 = select_weighted(&huge_a, &mut huge_rng_1);
            let p2 = select_weighted(&huge_b, &mut huge_rng_2);
            assert_eq!(p1, p2);
            assert_eq!(huge_rng_1.state(), huge_rng_2.state());
            match p1 {
                Some("a") => huge_a_hits += 1,
                Some("b") => huge_b_hits += 1,
                other => panic!("unexpected huge weighted option: {other:?}"),
            }
        }
        assert!((1_800..=2_200).contains(&huge_a_hits));
        assert!((800..=1_200).contains(&huge_b_hits));
    }
}
