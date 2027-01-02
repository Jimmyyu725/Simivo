//! Visibility-scoped, order-invariant stimulus collection.

use crate::{Coord2, Epoch, Footprint2, Hasher64, SimTick, SubjectId};

/// Sensory modality for an incoming stimulus.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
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
        let _ = (width, height, visible);
        todo!("implemented in I01")
    }

    pub const fn width(&self) -> i32 {
        self.width
    }

    pub const fn height(&self) -> i32 {
        self.height
    }

    pub fn is_visible(&self, cell: Coord2) -> bool {
        let _ = cell;
        todo!("implemented in I01")
    }

    /// True if at least one in-bounds cell of `footprint` is visible.
    pub fn footprint_visible(&self, footprint: Footprint2) -> bool {
        let _ = footprint;
        todo!("implemented in I01")
    }

    /// True only if every cell of `footprint` is in-bounds and visible.
    pub fn footprint_fully_visible(&self, footprint: Footprint2) -> bool {
        let _ = footprint;
        todo!("implemented in I01")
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
        let _ = (epoch, tick, raw, filter);
        todo!("implemented in I01")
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
        let _ = (&mut mix_pos, &mut mix_payload);
        todo!("implemented in I01")
    }
}
