use serde::{Deserialize, Serialize};
use std::fmt;

/// Public API contract version for `simivo-scene`.
pub const SCENE_API_VERSION: u32 = 1;

/// Maximum allowed length for a [`SceneId`] slug.
pub const MAX_SCENE_ID_LEN: usize = 128;

/// Validated ASCII scene identifier (`[a-z0-9_.-/]`, non-empty, no leading/trailing slash, no `..`).
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct SceneId(String);

impl SceneId {
    /// Validate and construct a canonical scene identifier.
    pub fn new(raw: impl Into<String>) -> Result<Self, SceneError> {
        let s = raw.into();
        if s.is_empty()
            || s.len() > MAX_SCENE_ID_LEN
            || s.starts_with('/')
            || s.ends_with('/')
            || s.contains("..")
            || !s
                .bytes()
                .all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || matches!(b, b'_' | b'-' | b'.' | b'/'))
        {
            return Err(SceneError::InvalidSceneId { value: s });
        }
        Ok(Self(s))
    }

    pub fn as_str(&self) -> &str {
        &self.0
    }
}

impl fmt::Display for SceneId {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

/// Monotonic generation stamped onto every loaded or restored scene instance.
/// Generation `0` is reserved as invalid/unloaded.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct SceneGeneration(pub u64);

impl SceneGeneration {
    pub const INVALID: Self = Self(0);

    pub const fn new(value: u64) -> Self {
        Self(value)
    }

    pub const fn raw(self) -> u64 {
        self.0
    }

    pub const fn is_valid(self) -> bool {
        self.0 > 0
    }

    pub fn next(self) -> Result<Self, SceneError> {
        self.0.checked_add(1).map(Self).ok_or(SceneError::GenerationOverflow)
    }
}

/// Durable handle identifying one concrete scene activation `(id, generation)`.
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct SceneHandle {
    pub id: SceneId,
    pub generation: SceneGeneration,
}

/// Dense slot index inside a [`crate::HandleTable`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct EntitySlot(pub u32);

/// Per-slot generation counter inside a [`crate::HandleTable`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct EntityGen(pub u32);

/// Scene-scoped generational entity handle `(scene_gen, slot, entity_gen)`.
/// Becomes permanently invalid when its owning scene unloads, reloads, or switches.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct ScopedHandle {
    pub scene_gen: SceneGeneration,
    pub slot: EntitySlot,
    pub entity_gen: EntityGen,
}

impl ScopedHandle {
    pub const fn new(scene_gen: SceneGeneration, slot: EntitySlot, entity_gen: EntityGen) -> Self {
        Self { scene_gen, slot, entity_gen }
    }
}

/// Static metadata registered for a scene kind.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct SceneDescriptor {
    pub id: SceneId,
    pub title: String,
    pub schema_id: String,
    pub schema_version: u32,
    pub supports_save: bool,
}

/// Explicit lifecycle state of the active scene slot.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum SceneLifecycleState {
    #[default]
    Unloaded,
    Loading,
    Active,
    Paused,
    Unloading,
}

/// Kind of lifecycle transition executed by [`crate::SceneManager`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum SceneTransitionKind {
    Load,
    Switch,
    Reload,
    Unload,
    RestoreFromSave,
}

/// Kind of lifecycle event recorded by [`crate::SceneManager`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum SceneEventKind {
    Registered,
    Loading,
    Loaded,
    TransitionStarted,
    Paused,
    Resumed,
    Unloaded,
    Reloaded,
    RestoredFromSave,
}

/// Deterministic scene lifecycle event emitted in strict sequence order.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct SceneEvent {
    pub seq: u64,
    pub tick: u64,
    pub kind: SceneEventKind,
    pub scene_id: SceneId,
    pub generation: SceneGeneration,
}

/// Structured error returned by scene registration, lifecycle transitions, and handle checks.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum SceneError {
    InvalidSceneId { value: String },
    DuplicateSceneId { id: SceneId },
    UnknownScene { id: SceneId },
    AlreadyActive { active: SceneHandle },
    NoActiveScene,
    InvalidState { expected: SceneLifecycleState, actual: SceneLifecycleState },
    ReentrantTransition,
    GenerationOverflow,
    InvalidGeneration { generation: SceneGeneration },
    StaleSceneHandle { expected: SceneGeneration, found: SceneGeneration },
    SceneIdMismatch { expected: SceneId, found: SceneId },
    StaleEntityHandle { slot: EntitySlot, expected_gen: EntityGen, found_gen: EntityGen },
    EntitySlotOutOfBounds { slot: EntitySlot, len: usize },
    EntityCapacityExceeded,
    FactoryFailed { id: SceneId, reason: String },
    HookFailed { id: SceneId, stage: &'static str, reason: String },
    SaveUnsupported { id: SceneId },
    QueueCapacityExceeded { max_entries: usize },
}

impl fmt::Display for SceneError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidSceneId { value } => write!(f, "invalid scene id: {value:?}"),
            Self::DuplicateSceneId { id } => write!(f, "scene id already registered: {id}"),
            Self::UnknownScene { id } => write!(f, "unknown scene id: {id}"),
            Self::AlreadyActive { active } => {
                write!(f, "scene {} (gen {}) is already active", active.id, active.generation.0)
            }
            Self::NoActiveScene => f.write_str("no active scene"),
            Self::InvalidState { expected, actual } => {
                write!(f, "invalid scene lifecycle state: expected {expected:?}, got {actual:?}")
            }
            Self::ReentrantTransition => f.write_str("re-entrant scene transition is forbidden"),
            Self::GenerationOverflow => f.write_str("scene generation counter overflowed u64::MAX"),
            Self::InvalidGeneration { generation } => write!(f, "invalid scene generation {}", generation.0),
            Self::StaleSceneHandle { expected, found } => {
                write!(f, "stale scene handle generation {}: active is {}", found.0, expected.0)
            }
            Self::SceneIdMismatch { expected, found } => {
                write!(f, "scene id mismatch: handle refers to {found}, active is {expected}")
            }
            Self::StaleEntityHandle { slot, expected_gen, found_gen } => write!(
                f,
                "stale entity handle at slot {}: expected gen {}, found {}",
                slot.0, expected_gen.0, found_gen.0
            ),
            Self::EntitySlotOutOfBounds { slot, len } => {
                write!(f, "entity slot {} out of bounds (len {len})", slot.0)
            }
            Self::EntityCapacityExceeded => f.write_str("entity handle table capacity exceeded"),
            Self::FactoryFailed { id, reason } => write!(f, "scene {id} factory failed: {reason}"),
            Self::HookFailed { id, stage, reason } => write!(f, "scene {id} {stage} hook failed: {reason}"),
            Self::SaveUnsupported { id } => write!(f, "scene {id} does not support save snapshots"),
            Self::QueueCapacityExceeded { max_entries } => {
                write!(f, "scene queue capacity exceeded (max {max_entries} entries)")
            }
        }
    }
}

impl std::error::Error for SceneError {}
