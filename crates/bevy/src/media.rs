//! Embedded Bevy 0.20 asset and ECS adapter for `simivo-media`.
//!
//! Bridges `vendor/bevy`'s `bevy_asset` loaders, typed asset events, and `Transform` updates
//! onto `simivo_media::runtime::MediaRuntime` without wall-clock dependencies, windowing,
//! GPU state, or OS audio device requirements.
//!
//! Reuses embedded upstream Bevy crates (`vendor/bevy/crates/bevy_asset`,
//! `vendor/bevy/crates/bevy_reflect`, `vendor/bevy/crates/bevy_ecs`, `vendor/bevy/crates/bevy_app`,
//! `vendor/bevy/crates/bevy_transform`) under their original upstream MIT OR Apache-2.0 license
//! (see `BEVY.md` and `vendor/bevy/LICENSE-MIT` / `vendor/bevy/LICENSE-APACHE`).

use bevy_app::{App, Plugin, Update};
use bevy_asset::{
    Asset, AssetApp, AssetEvent, AssetId, AssetLoadError, AssetLoadFailedEvent, AssetLoader, AssetPlugin, Assets,
    Handle, LoadContext,
    io::{AssetReaderError, Reader},
};
use bevy_ecs::prelude::*;
use bevy_math::Vec3;
use bevy_reflect::TypePath;
use bevy_transform::components::Transform;
use simivo_media::MediaError;
use simivo_media::animation::{AnimationClip, PropertyTarget};
use simivo_media::asset::{AssetError, AssetHandle, AssetKind, AssetStore, LoadState};
use simivo_media::audio::{AudioClip, NullAudioBackend};
use simivo_media::runtime::{MediaRuntime, MediaStepOutput};
use std::collections::BTreeMap;
use std::error::Error;
use std::fmt;
use std::sync::{Mutex, MutexGuard, PoisonError};

/// Maximum permitted raw JSON payload size accepted by [`SimivoAnimLoader`] (4 MiB).
pub const MAX_ANIM_JSON_BYTES: usize = 4 * 1024 * 1024;

const MAX_FAILED_LOADS: usize = 256;
const MAX_ASSET_COMPLETIONS_PER_STEP: usize = 32;
const MIN_UNIFORM_SCALE: f32 = 0.001;

type HandleMap<A, T> = BTreeMap<AssetId<A>, (String, AssetHandle<T>)>;

/// Error returned by [`SimivoWavLoader`] and [`SimivoAnimLoader`].
#[derive(Debug)]
pub enum SimivoMediaError {
    Io(std::io::Error),
    Asset(AssetError),
    Media(MediaError),
    Json(serde_json::Error),
    Oversized { bytes: usize, max_bytes: usize },
}

impl fmt::Display for SimivoMediaError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(err) => write!(f, "I/O error while reading media asset: {err}"),
            Self::Asset(err) => write!(f, "invalid media asset payload: {err}"),
            Self::Media(err) => write!(f, "media validation failed: {err}"),
            Self::Json(err) => write!(f, "failed to parse animation JSON: {err}"),
            Self::Oversized { bytes, max_bytes } => {
                write!(f, "media asset payload {bytes} bytes exceeds limit {max_bytes}")
            }
        }
    }
}

impl Error for SimivoMediaError {
    fn source(&self) -> Option<&(dyn Error + 'static)> {
        match self {
            Self::Io(err) => Some(err),
            Self::Asset(err) => Some(err),
            Self::Media(err) => Some(err),
            Self::Json(err) => Some(err),
            Self::Oversized { .. } => None,
        }
    }
}

impl From<std::io::Error> for SimivoMediaError {
    fn from(value: std::io::Error) -> Self {
        Self::Io(value)
    }
}

impl From<AssetError> for SimivoMediaError {
    fn from(value: AssetError) -> Self {
        Self::Asset(value)
    }
}

impl From<MediaError> for SimivoMediaError {
    fn from(value: MediaError) -> Self {
        Self::Media(value)
    }
}

impl From<serde_json::Error> for SimivoMediaError {
    fn from(value: serde_json::Error) -> Self {
        Self::Json(value)
    }
}

/// Bevy [`Asset`] carrying a decoded Simivo [`AudioClip`].
#[derive(Asset, TypePath, Clone, Debug)]
pub struct SimivoAudioAsset {
    pub clip: AudioClip,
}

/// Bevy [`Asset`] carrying a validated Simivo [`AnimationClip`].
#[derive(Asset, TypePath, Clone, Debug)]
pub struct SimivoAnimationAsset {
    pub clip: AnimationClip,
}

/// Bevy [`AssetLoader`] decoding uncompressed 16-bit PCM WAV files into [`SimivoAudioAsset`].
#[derive(Default, TypePath)]
pub struct SimivoWavLoader;

impl AssetLoader for SimivoWavLoader {
    type Asset = SimivoAudioAsset;
    type Settings = ();
    type Error = SimivoMediaError;

    async fn load(
        &self,
        reader: &mut dyn Reader,
        _settings: &Self::Settings,
        load_context: &mut LoadContext<'_>,
    ) -> Result<Self::Asset, Self::Error> {
        let mut bytes = Vec::new();
        reader.read_to_end(&mut bytes).await?;
        if bytes.len() > simivo_media::MAX_WAV_BYTES {
            return Err(SimivoMediaError::Oversized { bytes: bytes.len(), max_bytes: simivo_media::MAX_WAV_BYTES });
        }
        let name = clip_name_from_path(load_context.path().path());
        let clip = AudioClip::from_wav_bytes(name, &bytes)?;
        Ok(SimivoAudioAsset { clip })
    }

    fn extensions(&self) -> &[&str] {
        &["wav"]
    }
}

/// Bevy [`AssetLoader`] decoding JSON-serialized [`AnimationClip`] files into [`SimivoAnimationAsset`].
#[derive(Default, TypePath)]
pub struct SimivoAnimLoader;

impl AssetLoader for SimivoAnimLoader {
    type Asset = SimivoAnimationAsset;
    type Settings = ();
    type Error = SimivoMediaError;

    async fn load(
        &self,
        reader: &mut dyn Reader,
        _settings: &Self::Settings,
        load_context: &mut LoadContext<'_>,
    ) -> Result<Self::Asset, Self::Error> {
        let mut bytes = Vec::new();
        reader.read_to_end(&mut bytes).await?;
        if bytes.len() > MAX_ANIM_JSON_BYTES {
            return Err(SimivoMediaError::Oversized { bytes: bytes.len(), max_bytes: MAX_ANIM_JSON_BYTES });
        }
        let mut clip: AnimationClip = serde_json::from_slice(&bytes)?;
        if clip.name.is_empty() {
            clip.name = clip_name_from_path(load_context.path().path());
        }
        clip.validate()?;
        Ok(SimivoAnimationAsset { clip })
    }

    fn extensions(&self) -> &[&str] {
        &["simivo_anim.json", "anim.json"]
    }
}

/// ECS [`Resource`] owning a deterministic [`MediaRuntime`], headless [`NullAudioBackend`],
/// and Bevy-to-Simivo asset handle bridges.
///
/// `MediaRuntime` contains `AssetStore` mpsc channels (`Send` but `!Sync`), so it is stored
/// inside a `Mutex` to satisfy Bevy's `Resource: Send + Sync` bound without `unsafe`.
/// Mutable access via [`Self::runtime_mut`] and [`Self::runtime_and_backend_mut`] uses
/// `Mutex::get_mut` with zero locking overhead.
#[derive(Resource)]
pub struct SimivoMediaResource {
    runtime: Mutex<MediaRuntime>,
    backend: NullAudioBackend,
    audio_handles: HandleMap<SimivoAudioAsset, AudioClip>,
    anim_handles: HandleMap<SimivoAnimationAsset, AnimationClip>,
    last_output: MediaStepOutput,
    sim_tick: u64,
    pending_dt_ms: u32,
    failed_loads: Vec<(String, String)>,
}

impl SimivoMediaResource {
    pub fn new(asset_capacity: usize, max_animations: usize, max_voices: usize) -> Result<Self, MediaError> {
        let runtime = MediaRuntime::new(asset_capacity, max_animations, max_voices)?;
        Ok(Self {
            runtime: Mutex::new(runtime),
            backend: NullAudioBackend::default(),
            audio_handles: BTreeMap::new(),
            anim_handles: BTreeMap::new(),
            last_output: MediaStepOutput::default(),
            sim_tick: 0,
            pending_dt_ms: 0,
            failed_loads: Vec::new(),
        })
    }

    /// Reserve a Simivo audio asset slot and bind `bevy_handle` so Bevy asset events synchronize into it.
    pub fn register_audio_handle(
        &mut self,
        key: &str,
        bevy_handle: &Handle<SimivoAudioAsset>,
    ) -> Result<AssetHandle<AudioClip>, MediaError> {
        let runtime = self.runtime.get_mut().unwrap_or_else(PoisonError::into_inner);
        let simivo_handle = runtime.audio_assets.request_load(key, AssetKind::AudioClip)?;
        self.audio_handles.insert(bevy_handle.id(), (key.to_owned(), simivo_handle));
        Ok(simivo_handle)
    }

    /// Reserve a Simivo animation asset slot and bind `bevy_handle` so Bevy asset events synchronize into it.
    pub fn register_anim_handle(
        &mut self,
        key: &str,
        bevy_handle: &Handle<SimivoAnimationAsset>,
    ) -> Result<AssetHandle<AnimationClip>, MediaError> {
        let runtime = self.runtime.get_mut().unwrap_or_else(PoisonError::into_inner);
        let simivo_handle = runtime.anim_assets.request_load(key, AssetKind::AnimationClip)?;
        self.anim_handles.insert(bevy_handle.id(), (key.to_owned(), simivo_handle));
        Ok(simivo_handle)
    }

    /// Look up the Simivo audio handle bound to `bevy_id`, if registered and not unloaded.
    pub fn simivo_audio_handle(&self, bevy_id: AssetId<SimivoAudioAsset>) -> Option<AssetHandle<AudioClip>> {
        self.audio_handles.get(&bevy_id).map(|(_, handle)| *handle)
    }

    /// Look up the Simivo animation handle bound to `bevy_id`, if registered and not unloaded.
    pub fn simivo_anim_handle(&self, bevy_id: AssetId<SimivoAnimationAsset>) -> Option<AssetHandle<AnimationClip>> {
        self.anim_handles.get(&bevy_id).map(|(_, handle)| *handle)
    }

    /// Borrow the underlying [`MediaRuntime`] from shared access (`Deref<Target = MediaRuntime>`).
    pub fn runtime(&self) -> MutexGuard<'_, MediaRuntime> {
        self.runtime.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// Mutably borrow the underlying [`MediaRuntime`] without locking.
    pub fn runtime_mut(&mut self) -> &mut MediaRuntime {
        self.runtime.get_mut().unwrap_or_else(PoisonError::into_inner)
    }

    /// Borrow the headless [`NullAudioBackend`].
    pub fn backend(&self) -> &NullAudioBackend {
        &self.backend
    }

    /// Mutably borrow the headless [`NullAudioBackend`].
    pub fn backend_mut(&mut self) -> &mut NullAudioBackend {
        &mut self.backend
    }

    /// Mutably borrow both the [`MediaRuntime`] and [`NullAudioBackend`] simultaneously without locking.
    pub fn runtime_and_backend_mut(&mut self) -> (&mut MediaRuntime, &mut NullAudioBackend) {
        (self.runtime.get_mut().unwrap_or_else(PoisonError::into_inner), &mut self.backend)
    }

    /// Output captured from the most recent [`SimivoMediaStep`] update.
    pub fn last_output(&self) -> &MediaStepOutput {
        &self.last_output
    }

    /// Deterministic bounded diagnostic log of `(asset_key_or_path, error_message)` failures.
    pub fn failed_loads(&self) -> &[(String, String)] {
        &self.failed_loads
    }

    /// Reset active playback and optionally unload all tracked Simivo assets on a generation switch.
    pub fn reset_generation(&mut self, unload_assets: bool) {
        let sim_tick = self.sim_tick;
        let runtime = self.runtime.get_mut().unwrap_or_else(PoisonError::into_inner);
        runtime.reset_generation(sim_tick, unload_assets, &mut self.backend);
        if unload_assets {
            self.audio_handles.clear();
            self.anim_handles.clear();
        }
        self.last_output = MediaStepOutput::default();
        self.pending_dt_ms = 0;
    }

    /// Queue a deterministic fixed-step media update (`dt_ms` at `sim_tick`) for the next `Update` schedule run.
    pub fn queue_step(&mut self, dt_ms: u32, sim_tick: u64) {
        self.pending_dt_ms = dt_ms;
        self.sim_tick = sim_tick;
    }
}

/// Maps optional Simivo [`PropertyTarget`] animation channels onto a Bevy [`Transform`].
#[derive(Component, Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SimivoAnimated {
    pub translate_x: Option<PropertyTarget>,
    pub translate_y: Option<PropertyTarget>,
    pub translate_z: Option<PropertyTarget>,
    pub uniform_scale: Option<PropertyTarget>,
}

/// System set running asset sync, fixed-step media runtime stepping, and [`Transform`] application.
#[derive(SystemSet, Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct SimivoMediaStep;

/// Bevy [`Plugin`] registering [`SimivoWavLoader`], [`SimivoAnimLoader`], [`SimivoMediaResource`],
/// and deterministic media systems in `Update` under [`SimivoMediaStep`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SimivoMediaPlugin {
    pub asset_capacity: usize,
    pub max_animations: usize,
    pub max_voices: usize,
}

impl Default for SimivoMediaPlugin {
    fn default() -> Self {
        Self { asset_capacity: 128, max_animations: 128, max_voices: 32 }
    }
}

impl Plugin for SimivoMediaPlugin {
    fn build(&self, app: &mut App) {
        assert!(app.is_plugin_added::<AssetPlugin>(), "add AssetPlugin before SimivoMediaPlugin");
        let resource = SimivoMediaResource::new(self.asset_capacity, self.max_animations, self.max_voices)
            .expect("SimivoMediaPlugin capacities must be positive");
        app.init_asset::<SimivoAudioAsset>()
            .init_asset::<SimivoAnimationAsset>()
            .register_asset_loader(SimivoWavLoader)
            .register_asset_loader(SimivoAnimLoader)
            .insert_resource(resource)
            .add_systems(
                Update,
                (sync_bevy_audio_assets, sync_bevy_anim_assets, step_media_runtime, apply_animated_transforms)
                    .chain()
                    .in_set(SimivoMediaStep),
            );
    }
}

fn clip_name_from_path(path: &std::path::Path) -> String {
    let raw = path.to_string_lossy();
    let sanitized: String = raw
        .trim()
        .trim_start_matches(['/', '\\'])
        .chars()
        .filter(|ch| !ch.is_control())
        .map(|ch| if ch == '\\' { '/' } else { ch })
        .collect();
    if sanitized.is_empty() { "unnamed".to_owned() } else { sanitized }
}

fn map_load_error(error: &AssetLoadError) -> AssetError {
    match error {
        AssetLoadError::AssetReaderError(AssetReaderError::NotFound(_)) => AssetError::NotFound,
        AssetLoadError::AssetReaderError(_) => AssetError::IoError,
        AssetLoadError::AssetLoaderError(loader_err) => match loader_err.error().downcast_ref::<SimivoMediaError>() {
            Some(SimivoMediaError::Io(_)) => AssetError::IoError,
            Some(SimivoMediaError::Asset(asset_err)) => *asset_err,
            Some(SimivoMediaError::Oversized { bytes, max_bytes }) => {
                AssetError::Oversized { bytes: *bytes, max_bytes: *max_bytes }
            }
            Some(SimivoMediaError::Json(_) | SimivoMediaError::Media(_)) | None => AssetError::InvalidFormat,
        },
        _ => AssetError::InvalidFormat,
    }
}

fn push_failed_load(failed_loads: &mut Vec<(String, String)>, key: String, reason: String) {
    if failed_loads.len() >= MAX_FAILED_LOADS {
        failed_loads.remove(0);
    }
    failed_loads.push((key, reason));
}

fn sync_asset_events<A, T>(
    handles: &mut HandleMap<A, T>,
    store: &mut AssetStore<T>,
    assets: &Assets<A>,
    events: &mut MessageReader<'_, '_, AssetEvent<A>>,
    extract: impl Fn(&A) -> T,
) where
    A: Asset,
    T: Send + 'static,
{
    for event in events.read() {
        match *event {
            AssetEvent::Added { id } | AssetEvent::LoadedWithDependencies { id } => {
                if let Some(simivo_handle) = handles.get(&id).map(|(_, handle)| *handle)
                    && let Some(asset) = assets.get(id)
                    && matches!(
                        store.state(simivo_handle),
                        LoadState::Pending | LoadState::Loading | LoadState::Failed(_)
                    )
                {
                    let _ = store.complete_load(simivo_handle, Ok(extract(asset)));
                }
            }
            AssetEvent::Modified { id } => {
                if let Some(simivo_handle) = handles.get(&id).map(|(_, handle)| *handle)
                    && let Some(asset) = assets.get(id)
                {
                    match store.state(simivo_handle) {
                        LoadState::Loaded => {
                            let _ = store.reload(simivo_handle, extract(asset));
                        }
                        LoadState::Pending | LoadState::Loading | LoadState::Failed(_) => {
                            let _ = store.complete_load(simivo_handle, Ok(extract(asset)));
                        }
                        LoadState::Unloaded => {}
                    }
                }
            }
            AssetEvent::Removed { id } | AssetEvent::Unused { id } => {
                if let Some((_, simivo_handle)) = handles.remove(&id) {
                    let _ = store.unload(simivo_handle);
                }
            }
        }
    }
}

fn sync_asset_failures<A, T>(
    handles: &HandleMap<A, T>,
    store: &mut AssetStore<T>,
    failed_loads: &mut Vec<(String, String)>,
    failures: &mut MessageReader<'_, '_, AssetLoadFailedEvent<A>>,
) where
    A: Asset,
    T: Send + 'static,
{
    for failure in failures.read() {
        let asset_error = map_load_error(&failure.error);
        let key = if let Some((registered_key, simivo_handle)) = handles.get(&failure.id) {
            if store.state(*simivo_handle) != LoadState::Loaded {
                let _ = store.complete_load(*simivo_handle, Err(asset_error));
            }
            registered_key.clone()
        } else {
            failure.path.to_string()
        };
        push_failed_load(failed_loads, key, failure.error.to_string());
    }
}

fn sync_bevy_audio_assets(
    mut media: ResMut<SimivoMediaResource>,
    assets: Res<Assets<SimivoAudioAsset>>,
    mut events: MessageReader<AssetEvent<SimivoAudioAsset>>,
    mut failures: MessageReader<AssetLoadFailedEvent<SimivoAudioAsset>>,
) {
    let media_ref = &mut *media;
    let runtime = media_ref.runtime.get_mut().unwrap_or_else(PoisonError::into_inner);
    sync_asset_events(&mut media_ref.audio_handles, &mut runtime.audio_assets, &assets, &mut events, |asset| {
        asset.clip.clone()
    });
    sync_asset_failures(
        &media_ref.audio_handles,
        &mut runtime.audio_assets,
        &mut media_ref.failed_loads,
        &mut failures,
    );
}

fn sync_bevy_anim_assets(
    mut media: ResMut<SimivoMediaResource>,
    assets: Res<Assets<SimivoAnimationAsset>>,
    mut events: MessageReader<AssetEvent<SimivoAnimationAsset>>,
    mut failures: MessageReader<AssetLoadFailedEvent<SimivoAnimationAsset>>,
) {
    let media_ref = &mut *media;
    let runtime = media_ref.runtime.get_mut().unwrap_or_else(PoisonError::into_inner);
    sync_asset_events(&mut media_ref.anim_handles, &mut runtime.anim_assets, &assets, &mut events, |asset| {
        asset.clip.clone()
    });
    sync_asset_failures(&media_ref.anim_handles, &mut runtime.anim_assets, &mut media_ref.failed_loads, &mut failures);
}

fn step_media_runtime(mut media: ResMut<SimivoMediaResource>) {
    let dt_ms = media.pending_dt_ms;
    let sim_tick = media.sim_tick;
    media.pending_dt_ms = 0;

    let media_ref = &mut *media;
    let runtime = media_ref.runtime.get_mut().unwrap_or_else(PoisonError::into_inner);
    if let Ok(output) = runtime.step(dt_ms, sim_tick, MAX_ASSET_COMPLETIONS_PER_STEP, &mut media_ref.backend) {
        media_ref.last_output = output;
    }
}

fn apply_animated_transforms(media: Res<SimivoMediaResource>, mut query: Query<(&SimivoAnimated, &mut Transform)>) {
    let sampled = &media.last_output.sampled_properties;
    if sampled.is_empty() {
        return;
    }
    for (animated, mut transform) in &mut query {
        if let Some(target) = animated.translate_x
            && let Some(&value) = sampled.get(&target)
            && value.is_finite()
        {
            transform.translation.x = value;
        }
        if let Some(target) = animated.translate_y
            && let Some(&value) = sampled.get(&target)
            && value.is_finite()
        {
            transform.translation.y = value;
        }
        if let Some(target) = animated.translate_z
            && let Some(&value) = sampled.get(&target)
            && value.is_finite()
        {
            transform.translation.z = value;
        }
        if let Some(target) = animated.uniform_scale
            && let Some(&value) = sampled.get(&target)
            && value.is_finite()
        {
            transform.scale = Vec3::splat(value.max(MIN_UNIFORM_SCALE));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::Path;

    #[test]
    fn clip_name_sanitizes_slashes_whitespace_and_controls() {
        assert_eq!(clip_name_from_path(Path::new("audio/ping.wav")), "audio/ping.wav");
        assert_eq!(clip_name_from_path(Path::new("  /audio\\sfx/ping.wav\n")), "audio/sfx/ping.wav");
        assert_eq!(clip_name_from_path(Path::new("///")), "unnamed");
    }

    #[test]
    fn media_resource_rejects_zero_capacities() {
        assert!(SimivoMediaResource::new(0, 8, 8).is_err());
        assert!(SimivoMediaResource::new(8, 0, 8).is_err());
        assert!(SimivoMediaResource::new(8, 8, 0).is_err());
    }
}
