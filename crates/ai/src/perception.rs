//! Visibility-scoped, order-invariant stimulus collection.

use std::cmp::Reverse;
use std::collections::BTreeMap;
use std::collections::btree_map::Entry;

use crate::{Coord2, Epoch, Footprint2, Hasher64, SimTick, SubjectId};

/// Sensory modality for an incoming stimulus.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum SenseChannel {
    Sight,
    Sound,
    Damage,
    Signal,
    Custom(u16),
}

impl SenseChannel {
    /// Stable integer tag for deterministic hashing.
    pub const fn tag(self) -> u32 {
        match self {
            Self::Sight => 1,
            Self::Sound => 2,
            Self::Damage => 3,
            Self::Signal => 4,
            Self::Custom(code) => 0x1_0000 | (code as u32),
        }
    }

    /// Relative precedence when multiple channels observe the same subject in one tick.
    /// Higher rank wins when consolidating to a single subject belief.
    pub const fn precedence(self) -> u8 {
        match self {
            Self::Sight => 5,
            Self::Damage => 4,
            Self::Sound => 3,
            Self::Signal => 2,
            Self::Custom(_) => 1,
        }
    }
}

/// A live sensor stimulus. `subject` is present only while actively sensed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Stimulus<P, T> {
    pub subject: SubjectId,
    pub channel: SenseChannel,
    pub position: P,
    pub payload: T,
    pub intensity: u32,
}

/// Predicate controlling which raw stimuli are legally perceptible to an agent.
pub trait SensorFilter<P, T> {
    fn accepts(&self, stimulus: &Stimulus<P, T>) -> bool;
}

impl<P, T, F: Fn(&Stimulus<P, T>) -> bool> SensorFilter<P, T> for F {
    fn accepts(&self, stimulus: &Stimulus<P, T>) -> bool {
        self(stimulus)
    }
}

/// Bounds-checked row-major visibility mask for 2D grid worlds.
#[derive(Clone, Copy, Debug)]
pub struct GridVisibility<'a> {
    width: i32,
    height: i32,
    visible: &'a [bool],
}

impl<'a> GridVisibility<'a> {
    /// Validate dimensions and slice length (`width > 0`, `height > 0`, `visible.len() == width * height`).
    pub fn new(width: i32, height: i32, visible: &'a [bool]) -> Option<Self> {
        if width <= 0 || height <= 0 {
            return None;
        }
        let w = usize::try_from(width).ok()?;
        let h = usize::try_from(height).ok()?;
        let expected = w.checked_mul(h)?;
        if visible.len() != expected {
            return None;
        }
        Some(Self { width, height, visible })
    }

    pub const fn width(&self) -> i32 {
        self.width
    }

    pub const fn height(&self) -> i32 {
        self.height
    }

    pub fn is_visible(&self, cell: Coord2) -> bool {
        if !(0..self.width).contains(&cell.x) || !(0..self.height).contains(&cell.y) {
            return false;
        }
        let (Ok(x), Ok(y), Ok(w)) = (usize::try_from(cell.x), usize::try_from(cell.y), usize::try_from(self.width))
        else {
            return false;
        };
        y.checked_mul(w)
            .and_then(|row| row.checked_add(x))
            .and_then(|idx| self.visible.get(idx).copied())
            .unwrap_or(false)
    }

    /// True if at least one in-bounds cell of `footprint` is visible.
    pub fn footprint_visible(&self, footprint: Footprint2) -> bool {
        if !footprint.is_valid() {
            return false;
        }
        let ox = i64::from(footprint.origin.x);
        let oy = i64::from(footprint.origin.y);
        let start_x = ox.max(0);
        let end_x = (ox + i64::from(footprint.width)).min(i64::from(self.width));
        let start_y = oy.max(0);
        let end_y = (oy + i64::from(footprint.height)).min(i64::from(self.height));
        if start_x >= end_x || start_y >= end_y {
            return false;
        }
        let (Ok(w), Ok(sx), Ok(ex), Ok(sy), Ok(ey)) = (
            usize::try_from(self.width),
            usize::try_from(start_x),
            usize::try_from(end_x),
            usize::try_from(start_y),
            usize::try_from(end_y),
        ) else {
            return false;
        };
        for y in sy..ey {
            let Some(row_base) = y.checked_mul(w) else {
                return false;
            };
            let (Some(row_start), Some(row_end)) = (row_base.checked_add(sx), row_base.checked_add(ex)) else {
                return false;
            };
            if self.visible.get(row_start..row_end).is_some_and(|row| row.contains(&true)) {
                return true;
            }
        }
        false
    }

    /// True only if every cell of `footprint` is in-bounds and visible.
    pub fn footprint_fully_visible(&self, footprint: Footprint2) -> bool {
        if !footprint.is_valid() {
            return false;
        }
        let ox = i64::from(footprint.origin.x);
        let oy = i64::from(footprint.origin.y);
        let end_x = ox + i64::from(footprint.width);
        let end_y = oy + i64::from(footprint.height);
        if ox < 0 || oy < 0 || end_x > i64::from(self.width) || end_y > i64::from(self.height) {
            return false;
        }
        let (Ok(w), Ok(sx), Ok(ex), Ok(sy), Ok(ey)) = (
            usize::try_from(self.width),
            usize::try_from(ox),
            usize::try_from(end_x),
            usize::try_from(oy),
            usize::try_from(end_y),
        ) else {
            return false;
        };
        for y in sy..ey {
            let Some(row_base) = y.checked_mul(w) else {
                return false;
            };
            let (Some(row_start), Some(row_end)) = (row_base.checked_add(sx), row_base.checked_add(ex)) else {
                return false;
            };
            if self.visible.get(row_start..row_end).is_none_or(|row| row.contains(&false)) {
                return false;
            }
        }
        true
    }
}

/// Canonical, order-invariant, visibility-filtered perception snapshot for one tick.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PerceptionSnapshot<P, T> {
    epoch: Epoch,
    tick: SimTick,
    stimuli: Vec<Stimulus<P, T>>,
}

impl<P: Copy + Ord, T: Clone + Ord> PerceptionSnapshot<P, T> {
    /// Collect stimuli passing `filter` in canonical order `(subject, channel)`.
    /// Duplicate `(subject, channel)` entries collapse deterministically by highest
    /// `intensity`, then lowest `(position, payload)`, invariant to input order.
    pub fn collect<I, F>(epoch: Epoch, tick: SimTick, raw: I, filter: &F) -> Self
    where
        I: IntoIterator<Item = Stimulus<P, T>>,
        F: SensorFilter<P, T> + ?Sized,
    {
        let mut by_key: BTreeMap<(SubjectId, SenseChannel), Stimulus<P, T>> = BTreeMap::new();
        for stimulus in raw {
            if !filter.accepts(&stimulus) {
                continue;
            }
            match by_key.entry((stimulus.subject, stimulus.channel)) {
                Entry::Vacant(slot) => {
                    slot.insert(stimulus);
                }
                Entry::Occupied(mut slot) => {
                    let replace = {
                        let current = slot.get();
                        (Reverse(stimulus.intensity), stimulus.position, &stimulus.payload)
                            < (Reverse(current.intensity), current.position, &current.payload)
                    };
                    if replace {
                        slot.insert(stimulus);
                    }
                }
            }
        }
        Self { epoch, tick, stimuli: by_key.into_values().collect() }
    }

    pub const fn epoch(&self) -> Epoch {
        self.epoch
    }

    pub const fn tick(&self) -> SimTick {
        self.tick
    }

    pub fn stimuli(&self) -> &[Stimulus<P, T>] {
        &self.stimuli
    }

    pub fn by_channel(&self, channel: SenseChannel) -> impl Iterator<Item = &Stimulus<P, T>> {
        self.stimuli.iter().filter(move |s| s.channel == channel)
    }

    pub fn len(&self) -> usize {
        self.stimuli.len()
    }

    pub fn is_empty(&self) -> bool {
        self.stimuli.is_empty()
    }

    pub fn digest_with(
        &self,
        mut mix_pos: impl FnMut(&mut Hasher64, P),
        mut mix_payload: impl FnMut(&mut Hasher64, &T),
    ) -> u64 {
        let mut h = Hasher64::new();
        h.mix_u64(self.epoch);
        h.mix_u64(self.tick);
        h.mix_u64(self.stimuli.len() as u64);
        for s in &self.stimuli {
            h.mix_u64(s.subject.0);
            h.mix_u32(s.channel.tag());
            mix_pos(&mut h, s.position);
            mix_payload(&mut h, &s.payload);
            h.mix_u32(s.intensity);
        }
        h.finish()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn mix_coord(h: &mut Hasher64, pos: Coord2) {
        h.mix_i32(pos.x);
        h.mix_i32(pos.y);
    }

    fn mix_u32_ref(h: &mut Hasher64, payload: &u32) {
        h.mix_u32(*payload);
    }

    struct GridFilter<'a>(GridVisibility<'a>);

    impl SensorFilter<Coord2, u32> for GridFilter<'_> {
        fn accepts(&self, stimulus: &Stimulus<Coord2, u32>) -> bool {
            self.0.is_visible(stimulus.position)
        }
    }

    #[test]
    fn grid_visibility_validation_and_bounds() {
        let empty: [bool; 0] = [];
        assert!(GridVisibility::new(0, 2, &empty).is_none());
        assert!(GridVisibility::new(2, 0, &empty).is_none());
        assert!(GridVisibility::new(-2, 2, &empty).is_none());
        assert!(GridVisibility::new(2, -2, &empty).is_none());
        assert!(GridVisibility::new(i32::MAX, i32::MAX, &empty).is_none());

        let cells = [true, false, true, false, true, true];
        assert!(GridVisibility::new(3, 2, &cells[..5]).is_none());
        assert!(GridVisibility::new(2, 2, &cells).is_none());

        let vis = GridVisibility::new(3, 2, &cells).expect("valid 3x2 grid");
        assert_eq!(vis.width(), 3);
        assert_eq!(vis.height(), 2);

        assert!(vis.is_visible(Coord2::new(0, 0)));
        assert!(!vis.is_visible(Coord2::new(1, 0)));
        assert!(vis.is_visible(Coord2::new(2, 0)));
        assert!(!vis.is_visible(Coord2::new(0, 1)));
        assert!(vis.is_visible(Coord2::new(1, 1)));
        assert!(vis.is_visible(Coord2::new(2, 1)));

        for oob in [
            Coord2::new(-1, 0),
            Coord2::new(0, -1),
            Coord2::new(3, 0),
            Coord2::new(0, 2),
            Coord2::new(i32::MIN, i32::MIN),
            Coord2::new(i32::MAX, i32::MAX),
        ] {
            assert!(!vis.is_visible(oob));
        }
    }

    #[test]
    fn grid_visibility_footprints_and_extreme_bounds() {
        // 3x2 row-major:
        // y=0: [false, true, true]
        // y=1: [false, true, true]
        let cells = [false, true, true, false, true, true];
        let vis = GridVisibility::new(3, 2, &cells).expect("valid 3x2 grid");

        // Invalid footprints.
        for bad in [
            Footprint2::rect(Coord2::new(1, 0), 0, 1),
            Footprint2::rect(Coord2::new(1, 0), 1, 0),
            Footprint2::rect(Coord2::new(1, 0), -2, 2),
            Footprint2::rect(Coord2::new(1, 0), 2, -2),
        ] {
            assert!(!vis.footprint_visible(bad));
            assert!(!vis.footprint_fully_visible(bad));
        }

        // Fully visible 2x2 on the right side.
        let full = Footprint2::rect(Coord2::new(1, 0), 2, 2);
        assert!(vis.footprint_visible(full));
        assert!(vis.footprint_fully_visible(full));

        // Partially visible (includes x=0 which is false).
        let partial = Footprint2::rect(Coord2::new(0, 0), 2, 2);
        assert!(vis.footprint_visible(partial));
        assert!(!vis.footprint_fully_visible(partial));

        // In-bounds but completely hidden column x=0.
        let hidden = Footprint2::rect(Coord2::new(0, 0), 1, 2);
        assert!(!vis.footprint_visible(hidden));
        assert!(!vis.footprint_fully_visible(hidden));

        // Straddles grid boundary with visible overlap.
        let straddle = Footprint2::rect(Coord2::new(2, 1), 3, 3);
        assert!(vis.footprint_visible(straddle));
        assert!(!vis.footprint_fully_visible(straddle));

        // Extreme i32 footprints must clamp without overflow or long loops.
        let far_neg = Footprint2::rect(Coord2::new(i32::MIN, i32::MIN), i32::MAX, i32::MAX);
        assert!(!vis.footprint_visible(far_neg));
        assert!(!vis.footprint_fully_visible(far_neg));

        let far_pos = Footprint2::rect(Coord2::new(i32::MAX, i32::MAX), i32::MAX, i32::MAX);
        assert!(!vis.footprint_visible(far_pos));
        assert!(!vis.footprint_fully_visible(far_pos));

        let huge_cover = Footprint2::rect(Coord2::new(-1_000_000_000, -1_000_000_000), i32::MAX, i32::MAX);
        assert!(vis.footprint_visible(huge_cover));
        assert!(!vis.footprint_fully_visible(huge_cover));

        let huge_from_hidden_col = Footprint2::rect(Coord2::new(0, 0), 1, i32::MAX);
        assert!(!vis.footprint_visible(huge_from_hidden_col));
        assert!(!vis.footprint_fully_visible(huge_from_hidden_col));

        let huge_from_visible = Footprint2::rect(Coord2::new(2, 0), i32::MAX, i32::MAX);
        assert!(vis.footprint_visible(huge_from_visible));
        assert!(!vis.footprint_fully_visible(huge_from_visible));
    }

    #[test]
    fn snapshot_collect_filters_dedups_and_is_order_invariant() {
        // 3x2 grid where (0, 0) is hidden and all other cells are visible.
        let cells = [false, true, true, true, true, true];
        let vis = GridVisibility::new(3, 2, &cells).expect("valid grid");
        let filter: &dyn SensorFilter<Coord2, u32> = &GridFilter(vis);

        let hidden_stim = Stimulus {
            subject: SubjectId(1),
            channel: SenseChannel::Sight,
            position: Coord2::new(0, 0),
            payload: 99,
            intensity: 100,
        };
        let s1_sight_low = Stimulus {
            subject: SubjectId(1),
            channel: SenseChannel::Sight,
            position: Coord2::new(1, 0),
            payload: 1,
            intensity: 10,
        };
        let s1_sight_win_payload = Stimulus {
            subject: SubjectId(1),
            channel: SenseChannel::Sight,
            position: Coord2::new(1, 1),
            payload: 5,
            intensity: 20,
        };
        let s1_sight_lose_payload = Stimulus {
            subject: SubjectId(1),
            channel: SenseChannel::Sight,
            position: Coord2::new(1, 1),
            payload: 9,
            intensity: 20,
        };
        let s1_sight_lose_pos = Stimulus {
            subject: SubjectId(1),
            channel: SenseChannel::Sight,
            position: Coord2::new(2, 1),
            payload: 1,
            intensity: 20,
        };
        let s1_sound = Stimulus {
            subject: SubjectId(1),
            channel: SenseChannel::Sound,
            position: Coord2::new(2, 0),
            payload: 3,
            intensity: 7,
        };
        let s2_custom = Stimulus {
            subject: SubjectId(2),
            channel: SenseChannel::Custom(4),
            position: Coord2::new(1, 0),
            payload: 42,
            intensity: 15,
        };

        let order_a = [
            hidden_stim,
            s1_sight_low,
            s1_sight_lose_pos,
            s1_sight_lose_payload,
            s1_sight_win_payload,
            s1_sound,
            s2_custom,
        ];
        let order_b = [
            s2_custom,
            s1_sound,
            s1_sight_win_payload,
            s1_sight_lose_payload,
            s1_sight_lose_pos,
            s1_sight_low,
            hidden_stim,
        ];
        let order_c = [
            s1_sight_lose_payload,
            s2_custom,
            hidden_stim,
            s1_sight_win_payload,
            s1_sight_low,
            s1_sound,
            s1_sight_lose_pos,
        ];

        let snap_a = PerceptionSnapshot::collect(3, 40, order_a, filter);
        let snap_b = PerceptionSnapshot::collect(3, 40, order_b, filter);
        let snap_c = PerceptionSnapshot::collect(3, 40, order_c, filter);

        assert_eq!(snap_a, snap_b);
        assert_eq!(snap_a, snap_c);
        assert_eq!(snap_a.epoch(), 3);
        assert_eq!(snap_a.tick(), 40);
        assert_eq!(snap_a.len(), 3);
        assert!(!snap_a.is_empty());
        assert_eq!(snap_a.stimuli(), [s1_sight_win_payload, s1_sound, s2_custom]);

        let sight_only: Vec<&Stimulus<Coord2, u32>> = snap_a.by_channel(SenseChannel::Sight).collect();
        assert_eq!(sight_only, [&s1_sight_win_payload]);

        let digest_a = snap_a.digest_with(mix_coord, mix_u32_ref);
        let digest_b = snap_b.digest_with(mix_coord, mix_u32_ref);
        let digest_c = snap_c.digest_with(mix_coord, mix_u32_ref);
        assert_eq!(digest_a, digest_b);
        assert_eq!(digest_a, digest_c);
    }

    #[test]
    fn snapshot_digest_distinguishes_all_fields() {
        let allow_all = |_: &Stimulus<Coord2, u32>| true;
        let base_stim = Stimulus {
            subject: SubjectId(7),
            channel: SenseChannel::Custom(1),
            position: Coord2::new(2, 3),
            payload: 11,
            intensity: 50,
        };
        let base = PerceptionSnapshot::collect(1, 10, [base_stim], &allow_all);
        let base_digest = base.digest_with(mix_coord, mix_u32_ref);

        let variants = [
            PerceptionSnapshot::collect(2, 10, [base_stim], &allow_all),
            PerceptionSnapshot::collect(1, 11, [base_stim], &allow_all),
            PerceptionSnapshot::collect(1, 10, [Stimulus { subject: SubjectId(8), ..base_stim }], &allow_all),
            PerceptionSnapshot::collect(
                1,
                10,
                [Stimulus { channel: SenseChannel::Custom(2), ..base_stim }],
                &allow_all,
            ),
            PerceptionSnapshot::collect(1, 10, [Stimulus { position: Coord2::new(2, 4), ..base_stim }], &allow_all),
            PerceptionSnapshot::collect(1, 10, [Stimulus { payload: 12, ..base_stim }], &allow_all),
            PerceptionSnapshot::collect(1, 10, [Stimulus { intensity: 51, ..base_stim }], &allow_all),
            PerceptionSnapshot::collect(1, 10, [], &allow_all),
        ];

        for variant in &variants {
            assert_ne!(variant.digest_with(mix_coord, mix_u32_ref), base_digest);
        }
    }
}
