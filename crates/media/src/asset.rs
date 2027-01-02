//! Generational asset handles, bounded async loading, error tracking, and clean unloading.

use crate::{Hasher64, MediaError};
use serde::{Deserialize, Serialize};
use std::cmp::Reverse;
use std::collections::{BTreeMap, BinaryHeap};
use std::fmt;
use std::marker::PhantomData;
use std::sync::mpsc;

/// Generational 64-bit asset identifier packing `(generation << 32) | slot`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct AssetId(pub u64);

impl AssetId {
    pub const fn from_parts(generation: u32, slot: u32) -> Self {
        Self(((generation as u64) << 32) | (slot as u64))
    }

    pub const fn generation(self) -> u32 {
        (self.0 >> 32) as u32
    }

    pub const fn slot(self) -> u32 {
        self.0 as u32
    }

    pub const fn raw(self) -> u64 {
        self.0
    }
}

/// Typed, copyable generational handle referencing an entry in an [`AssetStore<T>`].
pub struct AssetHandle<T> {
    id: AssetId,
    marker: PhantomData<fn() -> T>,
}

impl<T> Clone for AssetHandle<T> {
    fn clone(&self) -> Self {
        *self
    }
}

impl<T> Copy for AssetHandle<T> {}

impl<T> PartialEq for AssetHandle<T> {
    fn eq(&self, other: &Self) -> bool {
        self.id == other.id
    }
}

impl<T> Eq for AssetHandle<T> {}

impl<T> PartialOrd for AssetHandle<T> {
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(other))
    }
}

impl<T> Ord for AssetHandle<T> {
    fn cmp(&self, other: &Self) -> std::cmp::Ordering {
        self.id.cmp(&other.id)
    }
}

impl<T> std::hash::Hash for AssetHandle<T> {
    fn hash<H: std::hash::Hasher>(&self, state: &mut H) {
        self.id.hash(state);
    }
}

impl<T> fmt::Debug for AssetHandle<T> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_tuple("AssetHandle").field(&self.id).finish()
    }
}

impl<T> AssetHandle<T> {
    pub const fn from_id(id: AssetId) -> Self {
        Self { id, marker: PhantomData }
    }

    pub const fn id(self) -> AssetId {
        self.id
    }

    pub const fn generation(self) -> u32 {
        self.id.generation()
    }

    pub const fn slot(self) -> u32 {
        self.id.slot()
    }
}

/// Broad engine asset category for runtime type checking and diagnostics.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum AssetKind {
    AudioClip,
    AnimationClip,
    SpriteSheet,
    RawBytes,
    Custom(u16),
}

impl AssetKind {
    pub const fn tag(self) -> u32 {
        match self {
            Self::AudioClip => 1,
            Self::AnimationClip => 2,
            Self::SpriteSheet => 3,
            Self::RawBytes => 4,
            Self::Custom(c) => 0x1_0000 | (c as u32),
        }
    }
}

/// Deterministic error describing why an asset failed to load.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum AssetError {
    NotFound,
    PathTraversal,
    Oversized { bytes: usize, max_bytes: usize },
    InvalidFormat,
    IoError,
    TypeMismatch { expected: AssetKind, got: AssetKind },
    Cancelled,
    DecodeError,
}

impl fmt::Display for AssetError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Self::NotFound => f.write_str("asset source not found"),
            Self::PathTraversal => f.write_str("asset key violates relative path sandbox (traversal or control char)"),
            Self::Oversized { bytes, max_bytes } => {
                write!(f, "asset payload {bytes} bytes exceeds limit {max_bytes}")
            }
            Self::InvalidFormat => f.write_str("invalid or corrupted asset format"),
            Self::IoError => f.write_str("asset I/O failure"),
            Self::TypeMismatch { expected, got } => {
                write!(f, "asset kind mismatch: expected {expected:?}, got {got:?}")
            }
            Self::Cancelled => f.write_str("asset load was cancelled before completion"),
            Self::DecodeError => f.write_str("failed to decode asset payload"),
        }
    }
}

impl std::error::Error for AssetError {}

/// Validate an asset key against empty names, path traversal (`..`), absolute paths,
/// backslashes, control characters, and excessive length.
pub fn validate_asset_key(key: &str) -> Result<(), MediaError> {
    if key.is_empty() {
        return Err(MediaError::InvalidKey);
    }
    if key.len() > crate::MAX_ASSET_KEY_LEN
        || key.contains('\\')
        || key.chars().any(char::is_control)
        || key.split('/').any(|seg| seg.is_empty() || seg == "." || seg == "..")
    {
        return Err(MediaError::AssetFailed(AssetError::PathTraversal));
    }
    Ok(())
}

const fn next_generation(generation: u32) -> u32 {
    let next = generation.wrapping_add(1);
    if next == 0 { 1 } else { next }
}

fn mix_asset_error(hasher: &mut Hasher64, err: AssetError) {
    match err {
        AssetError::NotFound => hasher.mix_u8(1),
        AssetError::PathTraversal => hasher.mix_u8(2),
        AssetError::Oversized { bytes, max_bytes } => {
            hasher.mix_u8(3);
            hasher.mix_u64(bytes as u64);
            hasher.mix_u64(max_bytes as u64);
        }
        AssetError::InvalidFormat => hasher.mix_u8(4),
        AssetError::IoError => hasher.mix_u8(5),
        AssetError::TypeMismatch { expected, got } => {
            hasher.mix_u8(6);
            hasher.mix_u32(expected.tag());
            hasher.mix_u32(got.tag());
        }
        AssetError::Cancelled => hasher.mix_u8(7),
        AssetError::DecodeError => hasher.mix_u8(8),
    }
}

/// Lifecycle state of an asset handle.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum LoadState {
    Pending,
    Loading,
    Loaded,
    Failed(AssetError),
    Unloaded,
}

/// Observable asset lifecycle event emitted by [`AssetStore`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum AssetEvent {
    LoadStarted { id: AssetId, kind: AssetKind },
    Loaded { id: AssetId, kind: AssetKind, version: u64 },
    Reloaded { id: AssetId, kind: AssetKind, version: u64 },
    Failed { id: AssetId, kind: AssetKind, error: AssetError },
    Unloaded { id: AssetId, kind: AssetKind },
    LateCompletionDiscarded { id: AssetId },
}

/// Summary counters for asset diagnostics and counterexample assertions.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct AssetStats {
    pub loaded: usize,
    pub loading: usize,
    pub failed: usize,
    pub reloaded_total: u64,
    pub unloaded_total: u64,
    pub stale_rejections: u64,
    pub late_discards: u64,
    pub generation_epoch: u64,
}

struct AsyncCompletion<T> {
    id: AssetId,
    is_reload: bool,
    result: Result<T, AssetError>,
}

struct SlotEntry<T> {
    generation: u32,
    version: u64,
    key: Option<String>,
    kind: AssetKind,
    state: LoadState,
    ref_count: u32,
    payload: Option<T>,
}

/// Generational, bounded, deterministic-commit asset store supporting both
/// synchronous host injection and asynchronous background loading.
pub struct AssetStore<T> {
    capacity: usize,
    generation_epoch: u64,
    slots: Vec<SlotEntry<T>>,
    free_slots: BinaryHeap<Reverse<u32>>,
    key_index: BTreeMap<String, AssetId>,
    tx: mpsc::Sender<AsyncCompletion<T>>,
    rx: mpsc::Receiver<AsyncCompletion<T>>,
    reloaded_total: u64,
    unloaded_total: u64,
    stale_rejections: u64,
    late_discards: u64,
    events: Vec<AssetEvent>,
}

impl<T: Send + 'static> AssetStore<T> {
    pub fn new(capacity: usize) -> Result<Self, MediaError> {
        if capacity == 0 || u32::try_from(capacity).is_err() {
            return Err(MediaError::InvalidCapacity);
        }
        let (tx, rx) = mpsc::channel();
        Ok(Self {
            capacity,
            generation_epoch: 1,
            slots: Vec::new(),
            free_slots: BinaryHeap::new(),
            key_index: BTreeMap::new(),
            tx,
            rx,
            reloaded_total: 0,
            unloaded_total: 0,
            stale_rejections: 0,
            late_discards: 0,
            events: Vec::new(),
        })
    }

    pub const fn capacity(&self) -> usize {
        self.capacity
    }

    fn alloc_slot(
        &mut self,
        key: &str,
        kind: AssetKind,
        state: LoadState,
        payload: Option<T>,
        version: u64,
    ) -> Result<AssetId, MediaError> {
        if let Some(Reverse(slot_idx)) = self.free_slots.pop() {
            let slot = &mut self.slots[slot_idx as usize];
            debug_assert!(slot.generation != 0);
            debug_assert_eq!(slot.state, LoadState::Unloaded);
            let id = AssetId::from_parts(slot.generation, slot_idx);
            slot.version = version;
            slot.key = Some(key.to_owned());
            slot.kind = kind;
            slot.state = state;
            slot.ref_count = 1;
            slot.payload = payload;
            self.key_index.insert(key.to_owned(), id);
            return Ok(id);
        }

        if self.slots.len() >= self.capacity {
            return Err(MediaError::CapacityExceeded);
        }

        let slot_idx = u32::try_from(self.slots.len()).map_err(|_| MediaError::CapacityExceeded)?;
        let generation = 1;
        let id = AssetId::from_parts(generation, slot_idx);
        self.slots.push(SlotEntry {
            generation,
            version,
            key: Some(key.to_owned()),
            kind,
            state,
            ref_count: 1,
            payload,
        });
        self.key_index.insert(key.to_owned(), id);
        Ok(id)
    }

    fn validate_active_slot(&mut self, id: AssetId) -> Result<usize, MediaError> {
        let slot_idx = id.slot() as usize;
        let Some(slot) = self.slots.get(slot_idx) else {
            self.stale_rejections = self.stale_rejections.saturating_add(1);
            return Err(MediaError::StaleHandle);
        };
        if id.generation() != 0 && slot.generation == id.generation() {
            if slot.state == LoadState::Unloaded {
                return Err(MediaError::AlreadyUnloaded);
            }
            return Ok(slot_idx);
        }
        if id.generation() != 0
            && slot.state == LoadState::Unloaded
            && slot.generation == next_generation(id.generation())
        {
            return Err(MediaError::AlreadyUnloaded);
        }
        self.stale_rejections = self.stale_rejections.saturating_add(1);
        Err(MediaError::StaleHandle)
    }

    fn unload_slot(&mut self, slot_idx: usize) {
        let slot = &mut self.slots[slot_idx];
        debug_assert_ne!(slot.state, LoadState::Unloaded);
        let slot_u32 = slot_idx as u32;
        let old_id = AssetId::from_parts(slot.generation, slot_u32);
        let kind = slot.kind;
        if let Some(key) = slot.key.take() {
            self.key_index.remove(&key);
        }
        slot.payload = None;
        slot.state = LoadState::Unloaded;
        slot.ref_count = 0;
        slot.version = 0;
        slot.generation = next_generation(slot.generation);
        self.free_slots.push(Reverse(slot_u32));
        self.unloaded_total = self.unloaded_total.saturating_add(1);
        self.events.push(AssetEvent::Unloaded { id: old_id, kind });
    }

    fn apply_completion(&mut self, completion: AsyncCompletion<T>) -> (AssetEvent, bool) {
        let AsyncCompletion { id, is_reload, result } = completion;
        let slot_idx = id.slot() as usize;
        let is_live = id.generation() != 0
            && self
                .slots
                .get(slot_idx)
                .is_some_and(|slot| slot.generation == id.generation() && slot.state != LoadState::Unloaded);
        if !is_live {
            self.late_discards = self.late_discards.saturating_add(1);
            return (AssetEvent::LateCompletionDiscarded { id }, false);
        }

        let slot = &mut self.slots[slot_idx];
        let kind = slot.kind;
        let event = if is_reload {
            match result {
                Ok(value) => {
                    slot.version = slot.version.saturating_add(1);
                    slot.payload = Some(value);
                    slot.state = LoadState::Loaded;
                    self.reloaded_total = self.reloaded_total.saturating_add(1);
                    AssetEvent::Reloaded { id, kind, version: slot.version }
                }
                Err(error) => {
                    if slot.payload.is_none() {
                        slot.state = LoadState::Failed(error);
                    }
                    AssetEvent::Failed { id, kind, error }
                }
            }
        } else {
            match result {
                Ok(value) => {
                    slot.version = slot.version.max(1);
                    slot.payload = Some(value);
                    slot.state = LoadState::Loaded;
                    AssetEvent::Loaded { id, kind, version: slot.version }
                }
                Err(error) => {
                    slot.payload = None;
                    slot.state = LoadState::Failed(error);
                    AssetEvent::Failed { id, kind, error }
                }
            }
        };
        (event, true)
    }

    /// Synchronously insert an already-decoded asset under `key`.
    /// Rejects empty keys (`InvalidKey`), duplicate active keys (`DuplicateKey`),
    /// or exhausted slots (`CapacityExceeded`).
    pub fn insert_loaded(&mut self, key: &str, kind: AssetKind, value: T) -> Result<AssetHandle<T>, MediaError> {
        validate_asset_key(key)?;
        if self.key_index.contains_key(key) {
            return Err(MediaError::DuplicateKey);
        }
        let id = self.alloc_slot(key, kind, LoadState::Loaded, Some(value), 1)?;
        self.events.push(AssetEvent::Loaded { id, kind, version: 1 });
        Ok(AssetHandle::from_id(id))
    }

    /// Reserve or deduplicate an asset handle in `LoadState::Loading`.
    /// If `key` is already active (loading or loaded) with the same `kind`, increments
    /// its reference count and returns the existing handle; if `kind` differs, returns
    /// `Err(MediaError::AssetFailed(AssetError::TypeMismatch { .. }))`.
    pub fn request_load(&mut self, key: &str, kind: AssetKind) -> Result<AssetHandle<T>, MediaError> {
        validate_asset_key(key)?;
        if let Some(&existing_id) = self.key_index.get(key) {
            let slot_idx = existing_id.slot() as usize;
            let slot = &mut self.slots[slot_idx];
            if slot.kind != kind {
                return Err(MediaError::AssetFailed(AssetError::TypeMismatch { expected: slot.kind, got: kind }));
            }
            match slot.state {
                LoadState::Pending | LoadState::Loading | LoadState::Loaded => {
                    slot.ref_count = slot.ref_count.saturating_add(1);
                    return Ok(AssetHandle::from_id(existing_id));
                }
                LoadState::Failed(_) => {
                    slot.state = LoadState::Loading;
                    slot.ref_count = slot.ref_count.saturating_add(1);
                    self.events.push(AssetEvent::LoadStarted { id: existing_id, kind });
                    return Ok(AssetHandle::from_id(existing_id));
                }
                LoadState::Unloaded => {
                    self.key_index.remove(key);
                }
            }
        }
        let id = self.alloc_slot(key, kind, LoadState::Loading, None, 0)?;
        self.events.push(AssetEvent::LoadStarted { id, kind });
        Ok(AssetHandle::from_id(id))
    }

    /// Start an asynchronous background load on a worker thread.
    /// If `key` is already active with the same `kind`, increments its refcount and
    /// returns the existing handle without spawning a duplicate worker.
    /// Completed payloads are committed ONLY when the host calls [`Self::poll_completions`].
    pub fn load_async<F>(&mut self, key: &str, kind: AssetKind, loader: F) -> Result<AssetHandle<T>, MediaError>
    where
        F: FnOnce() -> Result<T, AssetError> + Send + 'static,
    {
        validate_asset_key(key)?;
        let id = if let Some(&existing_id) = self.key_index.get(key) {
            let slot_idx = existing_id.slot() as usize;
            let slot = &mut self.slots[slot_idx];
            if slot.kind != kind {
                return Err(MediaError::AssetFailed(AssetError::TypeMismatch { expected: slot.kind, got: kind }));
            }
            match slot.state {
                LoadState::Pending | LoadState::Loading | LoadState::Loaded => {
                    slot.ref_count = slot.ref_count.saturating_add(1);
                    return Ok(AssetHandle::from_id(existing_id));
                }
                LoadState::Failed(_) => {
                    slot.state = LoadState::Loading;
                    slot.ref_count = slot.ref_count.saturating_add(1);
                    self.events.push(AssetEvent::LoadStarted { id: existing_id, kind });
                    existing_id
                }
                LoadState::Unloaded => {
                    self.key_index.remove(key);
                    let id = self.alloc_slot(key, kind, LoadState::Loading, None, 0)?;
                    self.events.push(AssetEvent::LoadStarted { id, kind });
                    id
                }
            }
        } else {
            let id = self.alloc_slot(key, kind, LoadState::Loading, None, 0)?;
            self.events.push(AssetEvent::LoadStarted { id, kind });
            id
        };

        let tx = self.tx.clone();
        std::thread::spawn(move || {
            let _ = tx.send(AsyncCompletion { id, is_reload: false, result: loader() });
        });
        Ok(AssetHandle::from_id(id))
    }

    /// Deterministically commit a load result from the host (replay or Bevy bridge).
    /// Late completions for an already-unloaded/recycled handle are safely discarded
    /// (incrementing `late_discards` and emitting `AssetEvent::LateCompletionDiscarded`).
    pub fn complete_load(&mut self, handle: AssetHandle<T>, result: Result<T, AssetError>) -> Result<(), MediaError> {
        let (event, applied) = self.apply_completion(AsyncCompletion { id: handle.id(), is_reload: false, result });
        self.events.push(event);
        if applied { Ok(()) } else { Err(MediaError::StaleHandle) }
    }

    /// Drain up to `max_completions` ready async results, commit them in canonical
    /// ascending `(AssetId, is_reload)` order, and return the resulting events directly
    /// without duplicating them in [`Self::drain_events`].
    pub fn poll_completions(&mut self, max_completions: usize) -> Vec<AssetEvent> {
        if max_completions == 0 {
            return Vec::new();
        }
        let mut batch = Vec::new();
        for _ in 0..max_completions {
            match self.rx.try_recv() {
                Ok(item) => batch.push(item),
                Err(_) => break,
            }
        }
        batch.sort_by_key(|item| (item.id, item.is_reload));
        let mut polled = Vec::with_capacity(batch.len());
        for item in batch {
            let (event, _applied) = self.apply_completion(item);
            polled.push(event);
        }
        polled
    }

    /// Explicitly reload an existing active handle synchronously with a new payload,
    /// incrementing its version and emitting [`AssetEvent::Reloaded`].
    pub fn reload(&mut self, handle: AssetHandle<T>, value: T) -> Result<u64, MediaError> {
        let slot_idx = self.validate_active_slot(handle.id())?;
        let slot = &mut self.slots[slot_idx];
        slot.version = slot.version.saturating_add(1);
        slot.payload = Some(value);
        slot.state = LoadState::Loaded;
        let version = slot.version;
        let kind = slot.kind;
        self.reloaded_total = self.reloaded_total.saturating_add(1);
        self.events.push(AssetEvent::Reloaded { id: handle.id(), kind, version });
        Ok(version)
    }

    /// Start an asynchronous reload for an existing active handle; preserves the previously
    /// loaded payload if the reload fails, or increments version and emits [`AssetEvent::Reloaded`]
    /// on success when polled via [`Self::poll_completions`].
    pub fn reload_async<F>(&mut self, handle: AssetHandle<T>, loader: F) -> Result<(), MediaError>
    where
        F: FnOnce() -> Result<T, AssetError> + Send + 'static,
    {
        let _slot_idx = self.validate_active_slot(handle.id())?;
        let id = handle.id();
        let tx = self.tx.clone();
        std::thread::spawn(move || {
            let _ = tx.send(AsyncCompletion { id, is_reload: true, result: loader() });
        });
        Ok(())
    }

    /// Current monotonically increasing content version of `handle` (`None` if stale/unloaded).
    pub fn version(&self, handle: AssetHandle<T>) -> Option<u64> {
        let id = handle.id();
        if id.generation() == 0 {
            return None;
        }
        let slot = self.slots.get(id.slot() as usize)?;
        if slot.generation == id.generation() && slot.state != LoadState::Unloaded && slot.version > 0 {
            Some(slot.version)
        } else {
            None
        }
    }

    /// Increment reference count for an active handle.
    pub fn acquire(&mut self, handle: AssetHandle<T>) -> Result<u32, MediaError> {
        let slot_idx = self.validate_active_slot(handle.id())?;
        let slot = &mut self.slots[slot_idx];
        slot.ref_count = slot.ref_count.saturating_add(1);
        Ok(slot.ref_count)
    }

    /// Decrement reference count; automatically unloads when it reaches zero.
    /// Returns `Ok(true)` if this call unloaded the asset, `Ok(false)` if still referenced.
    pub fn release(&mut self, handle: AssetHandle<T>) -> Result<bool, MediaError> {
        let slot_idx = self.validate_active_slot(handle.id())?;
        let slot = &mut self.slots[slot_idx];
        slot.ref_count = slot.ref_count.saturating_sub(1);
        if slot.ref_count == 0 {
            self.unload_slot(slot_idx);
            Ok(true)
        } else {
            Ok(false)
        }
    }

    /// Immediately unload `handle`, releasing its payload, removing its key binding,
    /// and recycling its slot with an incremented generation.
    /// Double-unloading returns `Err(MediaError::AlreadyUnloaded)` or `Err(MediaError::StaleHandle)`.
    pub fn unload(&mut self, handle: AssetHandle<T>) -> Result<(), MediaError> {
        let slot_idx = self.validate_active_slot(handle.id())?;
        self.unload_slot(slot_idx);
        Ok(())
    }

    /// Borrow a loaded payload; fails on stale, unloaded, still-loading, or failed handles.
    pub fn get(&self, handle: AssetHandle<T>) -> Result<&T, MediaError> {
        let id = handle.id();
        let Some(slot) = self.slots.get(id.slot() as usize) else {
            return Err(MediaError::StaleHandle);
        };
        if id.generation() == 0 || slot.generation != id.generation() {
            return Err(MediaError::StaleHandle);
        }
        match slot.state {
            LoadState::Loaded => slot.payload.as_ref().ok_or(MediaError::AssetNotLoaded),
            LoadState::Failed(err) => Err(MediaError::AssetFailed(err)),
            LoadState::Pending | LoadState::Loading => Err(MediaError::AssetNotLoaded),
            LoadState::Unloaded => Err(MediaError::AlreadyUnloaded),
        }
    }

    /// Look up the active handle bound to `key`, if any.
    pub fn handle_by_key(&self, key: &str) -> Option<AssetHandle<T>> {
        self.key_index.get(key).copied().map(AssetHandle::from_id)
    }

    /// Current lifecycle state of `handle` (`LoadState::Unloaded` if stale/recycled).
    pub fn state(&self, handle: AssetHandle<T>) -> LoadState {
        let id = handle.id();
        if id.generation() == 0 {
            return LoadState::Unloaded;
        }
        match self.slots.get(id.slot() as usize) {
            Some(slot) if slot.generation == id.generation() => slot.state,
            _ => LoadState::Unloaded,
        }
    }

    /// Active reference count for `handle`, or `0` if stale/unloaded.
    pub fn ref_count(&self, handle: AssetHandle<T>) -> u32 {
        let id = handle.id();
        if id.generation() == 0 {
            return 0;
        }
        match self.slots.get(id.slot() as usize) {
            Some(slot) if slot.generation == id.generation() && slot.state != LoadState::Unloaded => slot.ref_count,
            _ => 0,
        }
    }

    /// Unload every active asset and bump `generation_epoch`, invalidating all old handles.
    pub fn reset_generation(&mut self) {
        for slot_idx in 0..self.slots.len() {
            if self.slots[slot_idx].state != LoadState::Unloaded {
                self.unload_slot(slot_idx);
            }
            self.slots[slot_idx].generation = next_generation(self.slots[slot_idx].generation);
        }
        self.key_index.clear();
        self.generation_epoch = self.generation_epoch.saturating_add(1);
    }

    pub fn stats(&self) -> AssetStats {
        let mut loaded = 0usize;
        let mut loading = 0usize;
        let mut failed = 0usize;
        for slot in &self.slots {
            match slot.state {
                LoadState::Loaded => loaded += 1,
                LoadState::Pending | LoadState::Loading => loading += 1,
                LoadState::Failed(_) => failed += 1,
                LoadState::Unloaded => {}
            }
        }
        AssetStats {
            loaded,
            loading,
            failed,
            reloaded_total: self.reloaded_total,
            unloaded_total: self.unloaded_total,
            stale_rejections: self.stale_rejections,
            late_discards: self.late_discards,
            generation_epoch: self.generation_epoch,
        }
    }

    pub fn drain_events(&mut self) -> Vec<AssetEvent> {
        std::mem::take(&mut self.events)
    }

    pub fn digest_with(&self, mut mix_payload: impl FnMut(&mut Hasher64, &T)) -> u64 {
        let mut hasher = Hasher64::new();
        hasher.mix_u64(self.capacity as u64);
        hasher.mix_u64(self.generation_epoch);
        hasher.mix_u64(self.reloaded_total);
        hasher.mix_u64(self.unloaded_total);
        hasher.mix_u64(self.late_discards);
        for (idx, slot) in self.slots.iter().enumerate() {
            if slot.state == LoadState::Unloaded {
                continue;
            }
            let id = AssetId::from_parts(slot.generation, idx as u32);
            hasher.mix_u64(id.raw());
            hasher.mix_u64(slot.version);
            hasher.mix_u32(slot.kind.tag());
            match slot.state {
                LoadState::Pending => hasher.mix_u8(1),
                LoadState::Loading => hasher.mix_u8(2),
                LoadState::Loaded => hasher.mix_u8(3),
                LoadState::Failed(err) => {
                    hasher.mix_u8(4);
                    mix_asset_error(&mut hasher, err);
                }
                LoadState::Unloaded => {}
            }
            hasher.mix_u32(slot.ref_count);
            if let Some(key) = &slot.key {
                hasher.mix_bytes(key.as_bytes());
            } else {
                hasher.mix_bytes(&[]);
            }
            if slot.state == LoadState::Loaded
                && let Some(payload) = &slot.payload
            {
                mix_payload(&mut hasher, payload);
            }
        }
        hasher.finish()
    }

    pub fn digest(&self) -> u64 {
        self.digest_with(|_, _| {})
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Arc;
    use std::sync::atomic::{AtomicUsize, Ordering};
    use std::time::Duration;

    fn poll_until<T: Send + 'static>(store: &mut AssetStore<T>, expected: usize) -> Vec<AssetEvent> {
        let mut collected = Vec::new();
        for _ in 0..5_000 {
            if collected.len() >= expected {
                break;
            }
            let remaining = expected - collected.len();
            let mut batch = store.poll_completions(remaining);
            if batch.is_empty() {
                std::thread::sleep(Duration::from_millis(1));
            } else {
                collected.append(&mut batch);
            }
        }
        assert_eq!(collected.len(), expected, "timed out waiting for async completions");
        collected
    }

    #[test]
    fn path_validation_counterexamples_preserve_live_store_and_digest() {
        let mut store = AssetStore::<Vec<u8>>::new(8).expect("valid capacity");
        let live =
            store.insert_loaded("audio/sfx/ping.wav", AssetKind::AudioClip, vec![1, 2, 3]).expect("valid relative key");
        assert_eq!(store.drain_events().len(), 1);

        let max_valid_key = "a".repeat(crate::MAX_ASSET_KEY_LEN);
        assert_eq!(validate_asset_key(&max_valid_key), Ok(()));

        let digest_before = store.digest_with(|h, v| h.mix_bytes(v));
        let stats_before = store.stats();

        assert_eq!(validate_asset_key(""), Err(MediaError::InvalidKey));
        assert_eq!(store.insert_loaded("", AssetKind::RawBytes, vec![9]), Err(MediaError::InvalidKey));
        assert_eq!(store.request_load("", AssetKind::RawBytes), Err(MediaError::InvalidKey));
        assert_eq!(store.load_async("", AssetKind::RawBytes, || Ok(vec![9])), Err(MediaError::InvalidKey));

        let oversized_key = "x".repeat(crate::MAX_ASSET_KEY_LEN + 1);
        let bad_keys = [
            "../secret",
            "a/../b",
            ".",
            "./local",
            "/abs/path",
            "trailing/",
            "a//b",
            "a\\b",
            "\\win\\abs",
            "nul\0byte",
            "line\nbreak",
            "tab\tchar",
            oversized_key.as_str(),
        ];
        for bad_key in bad_keys {
            let err = MediaError::AssetFailed(AssetError::PathTraversal);
            assert_eq!(validate_asset_key(bad_key), Err(err.clone()), "key={bad_key:?}");
            assert_eq!(store.insert_loaded(bad_key, AssetKind::RawBytes, vec![1]), Err(err.clone()));
            assert_eq!(store.request_load(bad_key, AssetKind::RawBytes), Err(err.clone()));
            assert_eq!(store.load_async(bad_key, AssetKind::RawBytes, || Ok(vec![1])), Err(err));
        }

        assert_eq!(store.get(live), Ok(&vec![1, 2, 3]));
        assert_eq!(store.stats(), stats_before);
        assert_eq!(store.digest_with(|h, v| h.mix_bytes(v)), digest_before);
        assert!(store.drain_events().is_empty());
    }

    #[test]
    fn invalid_capacity_and_capacity_limit_preserve_store_and_digest() {
        assert!(matches!(AssetStore::<u32>::new(0), Err(MediaError::InvalidCapacity)));
        if let Some(too_large) = (u32::MAX as usize).checked_add(1) {
            assert!(matches!(AssetStore::<u32>::new(too_large), Err(MediaError::InvalidCapacity)));
        }

        let mut store = AssetStore::<u32>::new(2).expect("valid capacity");
        let h0 = store.insert_loaded("k0", AssetKind::RawBytes, 10).expect("slot 0");
        let h1 = store.insert_loaded("k1", AssetKind::RawBytes, 20).expect("slot 1");
        let _ = store.drain_events();

        let digest_before = store.digest_with(|h, v| h.mix_u32(*v));
        let stats_before = store.stats();
        let spawned = Arc::new(AtomicUsize::new(0));
        let spawned_clone = Arc::clone(&spawned);

        assert_eq!(store.insert_loaded("k2", AssetKind::RawBytes, 30), Err(MediaError::CapacityExceeded));
        assert_eq!(store.request_load("k2", AssetKind::RawBytes), Err(MediaError::CapacityExceeded));
        assert_eq!(
            store.load_async("k2", AssetKind::RawBytes, move || {
                spawned_clone.fetch_add(1, Ordering::SeqCst);
                Ok(30)
            }),
            Err(MediaError::CapacityExceeded)
        );
        assert_eq!(spawned.load(Ordering::SeqCst), 0);
        assert_eq!(store.digest_with(|h, v| h.mix_u32(*v)), digest_before);
        assert_eq!(store.stats(), stats_before);
        assert!(store.drain_events().is_empty());

        // Deduplicating an already-registered key still succeeds even when full.
        assert_eq!(store.request_load("k0", AssetKind::RawBytes), Ok(h0));
        assert_eq!(store.ref_count(h0), 2);
        assert_eq!(store.get(h1), Ok(&20));
    }

    #[test]
    fn dedup_type_mismatch_refcount_and_slot_recycling_generation_guards() {
        let mut store = AssetStore::<Vec<u8>>::new(4).expect("valid capacity");
        let h0 = store.insert_loaded("clips/a", AssetKind::AnimationClip, vec![1]).expect("h0");
        let h1 = store.insert_loaded("clips/b", AssetKind::AnimationClip, vec![2]).expect("h1");
        let h2 = store.insert_loaded("clips/c", AssetKind::AnimationClip, vec![3]).expect("h2");
        assert_eq!(h0.slot(), 0);
        assert_eq!(h1.slot(), 1);
        assert_eq!(h2.slot(), 2);
        assert_eq!(h0.generation(), 1);

        // Duplicate insert is rejected without mutating state.
        assert_eq!(store.insert_loaded("clips/a", AssetKind::AnimationClip, vec![9]), Err(MediaError::DuplicateKey));
        assert_eq!(store.get(h0), Ok(&vec![1]));

        // Keyed dedup increments refcount and skips duplicate async workers.
        let calls = Arc::new(AtomicUsize::new(0));
        let calls_clone = Arc::clone(&calls);
        assert_eq!(store.request_load("clips/a", AssetKind::AnimationClip), Ok(h0));
        assert_eq!(
            store.load_async("clips/a", AssetKind::AnimationClip, move || {
                calls_clone.fetch_add(1, Ordering::SeqCst);
                Ok(vec![99])
            }),
            Ok(h0)
        );
        assert_eq!(calls.load(Ordering::SeqCst), 0);
        assert_eq!(store.ref_count(h0), 3);

        // Kind mismatch rejects without mutating refcount or digest.
        let digest_before = store.digest_with(|h, v| h.mix_bytes(v));
        let mismatch = Err(MediaError::AssetFailed(AssetError::TypeMismatch {
            expected: AssetKind::AnimationClip,
            got: AssetKind::AudioClip,
        }));
        assert_eq!(store.request_load("clips/a", AssetKind::AudioClip), mismatch);
        assert_eq!(store.load_async("clips/a", AssetKind::AudioClip, || Ok(vec![0])), mismatch);
        assert_eq!(store.ref_count(h0), 3);
        assert_eq!(store.digest_with(|h, v| h.mix_bytes(v)), digest_before);

        // Acquire / release refcounting auto-unloads at zero.
        assert_eq!(store.acquire(h0), Ok(4));
        assert_eq!(store.release(h0), Ok(false));
        assert_eq!(store.release(h0), Ok(false));
        assert_eq!(store.release(h0), Ok(false));
        assert_eq!(store.release(h0), Ok(true));
        assert_eq!(store.state(h0), LoadState::Unloaded);
        assert_eq!(store.version(h0), None);
        assert_eq!(store.ref_count(h0), 0);
        assert_eq!(store.handle_by_key("clips/a"), None);

        // Double-unload on an unrecycled slot reports AlreadyUnloaded.
        assert_eq!(store.unload(h0), Err(MediaError::AlreadyUnloaded));
        assert_eq!(store.release(h0), Err(MediaError::AlreadyUnloaded));

        // Unload slot 2 too, then verify lowest free slot (0) is recycled first with bumped generation.
        assert_eq!(store.unload(h2), Ok(()));
        let h0_recycled = store.insert_loaded("clips/a_v2", AssetKind::RawBytes, vec![42]).expect("reuse 0");
        assert_eq!(h0_recycled.slot(), 0);
        assert_eq!(h0_recycled.generation(), 2);
        let h2_recycled = store.insert_loaded("clips/c_v2", AssetKind::RawBytes, vec![43]).expect("reuse 2");
        assert_eq!(h2_recycled.slot(), 2);
        assert_eq!(h2_recycled.generation(), 2);

        // Stale handles are rejected with StaleHandle and bump stale_rejections.
        assert_eq!(store.get(h0), Err(MediaError::StaleHandle));
        assert_eq!(store.acquire(h0), Err(MediaError::StaleHandle));
        assert_eq!(store.release(h0), Err(MediaError::StaleHandle));
        assert_eq!(store.unload(h0), Err(MediaError::StaleHandle));
        assert_eq!(store.reload(h0, vec![7]), Err(MediaError::StaleHandle));
        assert_eq!(store.reload_async(h0, || Ok(vec![7])), Err(MediaError::StaleHandle));
        assert_eq!(store.stats().stale_rejections, 5);
        assert_eq!(store.get(h0_recycled), Ok(&vec![42]));

        // Zero-generation synthetic handles are always stale.
        let zero = AssetHandle::<Vec<u8>>::from_id(AssetId::default());
        assert_eq!(store.get(zero), Err(MediaError::StaleHandle));
        assert_eq!(store.state(zero), LoadState::Unloaded);
        assert_eq!(store.version(zero), None);
        assert_eq!(store.ref_count(zero), 0);
    }

    #[test]
    fn async_load_success_failure_retry_and_deterministic_commit_order() {
        let mut store = AssetStore::<Vec<u8>>::new(8).expect("valid capacity");
        let h_ok = store.load_async("assets/hero.bin", AssetKind::RawBytes, || Ok(vec![10, 20])).expect("spawn ok");
        let h_missing = store
            .load_async("assets/missing.bin", AssetKind::RawBytes, || Err(AssetError::NotFound))
            .expect("spawn not found");
        let h_corrupt = store
            .load_async("assets/corrupt.wav", AssetKind::AudioClip, || Err(AssetError::InvalidFormat))
            .expect("spawn invalid format");

        assert_eq!(store.state(h_ok), LoadState::Loading);
        assert_eq!(store.get(h_ok), Err(MediaError::AssetNotLoaded));
        assert_eq!(store.version(h_ok), None);
        assert_eq!(store.stats().loading, 3);
        assert!(store.poll_completions(0).is_empty());

        let events = poll_until(&mut store, 3);
        assert!(events.contains(&AssetEvent::Loaded { id: h_ok.id(), kind: AssetKind::RawBytes, version: 1 }));
        assert!(events.contains(&AssetEvent::Failed {
            id: h_missing.id(),
            kind: AssetKind::RawBytes,
            error: AssetError::NotFound,
        }));
        assert!(events.contains(&AssetEvent::Failed {
            id: h_corrupt.id(),
            kind: AssetKind::AudioClip,
            error: AssetError::InvalidFormat,
        }));
        assert_eq!(store.get(h_ok), Ok(&vec![10, 20]));
        assert_eq!(store.version(h_ok), Some(1));
        assert_eq!(store.get(h_missing), Err(MediaError::AssetFailed(AssetError::NotFound)));
        assert_eq!(store.get(h_corrupt), Err(MediaError::AssetFailed(AssetError::InvalidFormat)));
        assert_eq!(store.stats().loaded, 1);
        assert_eq!(store.stats().failed, 2);

        // Retrying a failed key transitions back to Loading and can succeed.
        let h_retry =
            store.load_async("assets/missing.bin", AssetKind::RawBytes, || Ok(vec![77])).expect("retry failed key");
        assert_eq!(h_retry, h_missing);
        assert_eq!(store.ref_count(h_retry), 2);
        let retry_events = poll_until(&mut store, 1);
        assert_eq!(retry_events, vec![AssetEvent::Loaded { id: h_retry.id(), kind: AssetKind::RawBytes, version: 1 }]);
        assert_eq!(store.get(h_retry), Ok(&vec![77]));

        // Canonical deterministic commit order regardless of background arrival order.
        let mut store_a = AssetStore::<Vec<u8>>::new(8).expect("a");
        let mut store_b = AssetStore::<Vec<u8>>::new(8).expect("b");
        let a0 = store_a.request_load("k0", AssetKind::RawBytes).expect("a0");
        let a1 = store_a.request_load("k1", AssetKind::RawBytes).expect("a1");
        let a2 = store_a.request_load("k2", AssetKind::RawBytes).expect("a2");
        let b0 = store_b.request_load("k0", AssetKind::RawBytes).expect("b0");
        let b1 = store_b.request_load("k1", AssetKind::RawBytes).expect("b1");
        let b2 = store_b.request_load("k2", AssetKind::RawBytes).expect("b2");

        // Enqueue in opposite orders into channel, then poll once in each store.
        let _ = store_a.tx.send(AsyncCompletion { id: a2.id(), is_reload: false, result: Ok(vec![2]) });
        let _ = store_a.tx.send(AsyncCompletion { id: a0.id(), is_reload: false, result: Ok(vec![0]) });
        let _ = store_a.tx.send(AsyncCompletion { id: a1.id(), is_reload: false, result: Ok(vec![1]) });

        let _ = store_b.tx.send(AsyncCompletion { id: b1.id(), is_reload: false, result: Ok(vec![1]) });
        let _ = store_b.tx.send(AsyncCompletion { id: b2.id(), is_reload: false, result: Ok(vec![2]) });
        let _ = store_b.tx.send(AsyncCompletion { id: b0.id(), is_reload: false, result: Ok(vec![0]) });

        let ev_a = store_a.poll_completions(10);
        let ev_b = store_b.poll_completions(10);
        assert_eq!(ev_a, ev_b);
        assert_eq!(
            ev_a,
            vec![
                AssetEvent::Loaded { id: a0.id(), kind: AssetKind::RawBytes, version: 1 },
                AssetEvent::Loaded { id: a1.id(), kind: AssetKind::RawBytes, version: 1 },
                AssetEvent::Loaded { id: a2.id(), kind: AssetKind::RawBytes, version: 1 },
            ]
        );
        assert_eq!(store_a.digest_with(|h, v| h.mix_bytes(v)), store_b.digest_with(|h, v| h.mix_bytes(v)));

        // Respects max_completions batch cap and sorts initial load before reload for the same id.
        let mut capped = AssetStore::<Vec<u8>>::new(4).expect("capped");
        let c0 = capped.request_load("c0", AssetKind::RawBytes).expect("c0");
        let c1 = capped.request_load("c1", AssetKind::RawBytes).expect("c1");
        let _ = capped.tx.send(AsyncCompletion { id: c0.id(), is_reload: true, result: Ok(vec![2]) });
        let _ = capped.tx.send(AsyncCompletion { id: c0.id(), is_reload: false, result: Ok(vec![1]) });
        let _ = capped.tx.send(AsyncCompletion { id: c1.id(), is_reload: false, result: Ok(vec![3]) });
        let first = capped.poll_completions(2);
        assert_eq!(
            first,
            vec![
                AssetEvent::Loaded { id: c0.id(), kind: AssetKind::RawBytes, version: 1 },
                AssetEvent::Reloaded { id: c0.id(), kind: AssetKind::RawBytes, version: 2 },
            ]
        );
        assert_eq!(capped.get(c0), Ok(&vec![2]));
        let second = capped.poll_completions(2);
        assert_eq!(second, vec![AssetEvent::Loaded { id: c1.id(), kind: AssetKind::RawBytes, version: 1 }]);
        assert_eq!(capped.get(c1), Ok(&vec![3]));
    }

    #[test]
    fn unload_in_flight_async_load_discards_late_completion_cleanly() {
        let mut store = AssetStore::<Vec<u8>>::new(4).expect("valid capacity");
        let (started_tx, started_rx) = mpsc::channel();
        let (release_tx, release_rx) = mpsc::channel();

        let inflight = store
            .load_async("assets/slow.bin", AssetKind::RawBytes, move || {
                let _ = started_tx.send(());
                let _ = release_rx.recv();
                Ok(vec![0xDE, 0xAD])
            })
            .expect("spawn slow load");

        started_rx.recv().expect("worker started");
        assert_eq!(store.unload(inflight), Ok(()));
        assert_eq!(store.state(inflight), LoadState::Unloaded);

        // Recycle the same slot before the old worker completes.
        let replacement =
            store.insert_loaded("assets/fresh.bin", AssetKind::RawBytes, vec![0x11, 0x22]).expect("recycle slot");
        assert_eq!(replacement.slot(), inflight.slot());
        assert_eq!(replacement.generation(), inflight.generation() + 1);

        release_tx.send(()).expect("release worker");
        let events = poll_until(&mut store, 1);
        assert_eq!(events, vec![AssetEvent::LateCompletionDiscarded { id: inflight.id() }]);
        assert_eq!(store.stats().late_discards, 1);
        assert_eq!(store.get(inflight), Err(MediaError::StaleHandle));
        assert_eq!(store.get(replacement), Ok(&vec![0x11, 0x22]));

        // Explicit complete_load on a stale handle also discards cleanly.
        let _ = store.drain_events();
        assert_eq!(store.complete_load(inflight, Ok(vec![0xFF])), Err(MediaError::StaleHandle));
        assert_eq!(store.stats().late_discards, 2);
        assert_eq!(store.drain_events(), vec![AssetEvent::LateCompletionDiscarded { id: inflight.id() }]);
        assert_eq!(store.get(replacement), Ok(&vec![0x11, 0x22]));
    }

    #[test]
    fn sync_and_async_reload_versioning_and_failed_reload_preservation() {
        let mut store = AssetStore::<Vec<u8>>::new(4).expect("valid capacity");
        let h = store.insert_loaded("config/theme", AssetKind::RawBytes, vec![1, 2]).expect("insert");
        let _ = store.drain_events();
        assert_eq!(store.version(h), Some(1));

        // Synchronous reload bumps version and emits Reloaded.
        assert_eq!(store.reload(h, vec![3, 4]), Ok(2));
        assert_eq!(store.version(h), Some(2));
        assert_eq!(store.get(h), Ok(&vec![3, 4]));
        assert_eq!(store.stats().reloaded_total, 1);
        assert_eq!(
            store.drain_events(),
            vec![AssetEvent::Reloaded { id: h.id(), kind: AssetKind::RawBytes, version: 2 }]
        );

        // Failed async reload MUST preserve existing loaded payload, Loaded state, and version.
        assert_eq!(store.reload_async(h, || Err(AssetError::DecodeError)), Ok(()));
        let fail_events = poll_until(&mut store, 1);
        assert_eq!(
            fail_events,
            vec![AssetEvent::Failed { id: h.id(), kind: AssetKind::RawBytes, error: AssetError::DecodeError }]
        );
        assert_eq!(store.state(h), LoadState::Loaded);
        assert_eq!(store.version(h), Some(2));
        assert_eq!(store.get(h), Ok(&vec![3, 4]));
        assert_eq!(store.stats().reloaded_total, 1);
        assert_eq!(store.stats().failed, 0);

        // Successful async reload updates payload, bumps version, and emits Reloaded.
        assert_eq!(store.reload_async(h, || Ok(vec![5, 6, 7])), Ok(()));
        let ok_events = poll_until(&mut store, 1);
        assert_eq!(ok_events, vec![AssetEvent::Reloaded { id: h.id(), kind: AssetKind::RawBytes, version: 3 }]);
        assert_eq!(store.version(h), Some(3));
        assert_eq!(store.get(h), Ok(&vec![5, 6, 7]));
        assert_eq!(store.stats().reloaded_total, 2);

        // Unloading while async reload is in-flight discards the late reload cleanly.
        let (started_tx, started_rx) = mpsc::channel();
        let (release_tx, release_rx) = mpsc::channel();
        assert_eq!(
            store.reload_async(h, move || {
                let _ = started_tx.send(());
                let _ = release_rx.recv();
                Ok(vec![9, 9])
            }),
            Ok(())
        );
        started_rx.recv().expect("reload worker started");
        assert_eq!(store.unload(h), Ok(()));
        assert_eq!(store.reload(h, vec![8]), Err(MediaError::AlreadyUnloaded));
        assert_eq!(store.reload_async(h, || Ok(vec![8])), Err(MediaError::AlreadyUnloaded));
        release_tx.send(()).expect("release reload worker");
        let late = poll_until(&mut store, 1);
        assert_eq!(late, vec![AssetEvent::LateCompletionDiscarded { id: h.id() }]);
        assert_eq!(store.stats().late_discards, 1);
    }

    #[test]
    fn reset_generation_invalidates_all_prior_handles_and_bumps_epoch() {
        let mut store = AssetStore::<Vec<u8>>::new(4).expect("valid capacity");
        let h_loaded = store.insert_loaded("a", AssetKind::RawBytes, vec![1]).expect("loaded");
        let h_failed = store.request_load("b", AssetKind::AudioClip).expect("failed");
        assert_eq!(store.complete_load(h_failed, Err(AssetError::IoError)), Ok(()));
        let (started_tx, started_rx) = mpsc::channel();
        let (release_tx, release_rx) = mpsc::channel();
        let h_loading = store
            .load_async("c", AssetKind::AnimationClip, move || {
                let _ = started_tx.send(());
                let _ = release_rx.recv();
                Ok(vec![3])
            })
            .expect("loading");
        started_rx.recv().expect("worker started");
        let _ = store.drain_events();

        assert_eq!(store.stats().generation_epoch, 1);
        store.reset_generation();

        let stats = store.stats();
        assert_eq!(stats.generation_epoch, 2);
        assert_eq!(stats.loaded, 0);
        assert_eq!(stats.loading, 0);
        assert_eq!(stats.failed, 0);
        assert_eq!(stats.unloaded_total, 3);
        assert_eq!(
            store.drain_events(),
            vec![
                AssetEvent::Unloaded { id: h_loaded.id(), kind: AssetKind::RawBytes },
                AssetEvent::Unloaded { id: h_failed.id(), kind: AssetKind::AudioClip },
                AssetEvent::Unloaded { id: h_loading.id(), kind: AssetKind::AnimationClip },
            ]
        );

        for old in [h_loaded, h_failed, h_loading] {
            assert_eq!(store.get(old), Err(MediaError::StaleHandle));
            assert_eq!(store.state(old), LoadState::Unloaded);
            assert_eq!(store.version(old), None);
            assert_eq!(store.ref_count(old), 0);
            assert_eq!(store.acquire(old), Err(MediaError::StaleHandle));
            assert_eq!(store.unload(old), Err(MediaError::StaleHandle));
            assert_eq!(store.reload(old, vec![0]), Err(MediaError::StaleHandle));
        }
        assert_eq!(store.handle_by_key("a"), None);
        assert_eq!(store.handle_by_key("b"), None);
        assert_eq!(store.handle_by_key("c"), None);

        // Pre-reset in-flight completion is discarded after reset.
        release_tx.send(()).expect("release worker");
        let late = poll_until(&mut store, 1);
        assert_eq!(late, vec![AssetEvent::LateCompletionDiscarded { id: h_loading.id() }]);
        assert_eq!(store.stats().late_discards, 1);

        // A second reset bumps epoch cleanly without duplicating free slots.
        store.reset_generation();
        assert_eq!(store.stats().generation_epoch, 3);
        assert_eq!(store.stats().unloaded_total, 3);
        assert!(store.drain_events().is_empty());

        // Full capacity remains usable after resets, with strictly newer generations.
        let n0 = store.insert_loaded("a", AssetKind::RawBytes, vec![10]).expect("n0");
        let n1 = store.insert_loaded("b", AssetKind::RawBytes, vec![11]).expect("n1");
        let n2 = store.insert_loaded("c", AssetKind::RawBytes, vec![12]).expect("n2");
        let n3 = store.insert_loaded("d", AssetKind::RawBytes, vec![13]).expect("n3");
        assert!(n0.generation() > h_loaded.generation());
        assert_eq!(store.get(n0), Ok(&vec![10]));
        assert_eq!(store.get(n3), Ok(&vec![13]));
        assert_eq!(store.insert_loaded("e", AssetKind::RawBytes, vec![14]), Err(MediaError::CapacityExceeded));
        assert_eq!(store.stats().loaded, 4);
        assert_ne!(n1, h_failed);
        assert_ne!(n2, h_loading);
    }
}
