//! Unified `MediaRuntime` facade and generic procedural clip builders.

use crate::animation::{
    AnimationClip, AnimationCurve, AnimationEventFired, AnimationMarker, AnimationMixer, Interpolation, Keyframe,
    PropertyTarget,
};
use crate::asset::{AssetEvent, AssetStore};
use crate::audio::{AudioBackend, AudioClip, AudioEvent, AudioMixer};
use crate::{Hasher64, MediaError};
use std::collections::BTreeMap;

/// Outcome of one fixed-step [`MediaRuntime::step`] update.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MediaStepOutput {
    pub asset_events: Vec<AssetEvent>,
    pub animation_events: Vec<AnimationEventFired>,
    pub audio_events: Vec<AudioEvent>,
    pub sampled_properties: BTreeMap<PropertyTarget, f32>,
}

/// Convenience facade bundling asset stores, animation mixer, and audio mixer.
pub struct MediaRuntime {
    pub anim_assets: AssetStore<AnimationClip>,
    pub audio_assets: AssetStore<AudioClip>,
    pub animations: AnimationMixer,
    pub audio: AudioMixer,
}

impl MediaRuntime {
    pub fn new(asset_capacity: usize, max_animations: usize, max_voices: usize) -> Result<Self, MediaError> {
        let _ = (asset_capacity, max_animations, max_voices);
        todo!("implemented in I04")
    }

    /// Poll completed async asset loads (up to `max_per_store` per store), advance
    /// animations and audio by `dt_ms`, sample blended properties, and drain audio events.
    pub fn step(
        &mut self,
        dt_ms: u32,
        sim_tick: u64,
        max_asset_completions: usize,
        backend: &mut dyn AudioBackend,
    ) -> Result<MediaStepOutput, MediaError> {
        let _ = (dt_ms, sim_tick, max_asset_completions, backend);
        todo!("implemented in I04")
    }

    /// Reset animation and audio state cleanly on generation switch without unloading
    /// persistent assets unless `unload_assets` is true.
    pub fn reset_generation(&mut self, sim_tick: u64, unload_assets: bool, backend: &mut dyn AudioBackend) {
        let _ = (sim_tick, unload_assets, backend);
        todo!("implemented in I04")
    }

    pub fn digest(&self) -> u64 {
        let _ = Hasher64::new();
        todo!("implemented in I04")
    }
}

/// Specification for generating a deterministic self-contained procedural WAV tone.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ProceduralToneSpec {
    pub freq_hz: u32,
    pub duration_ms: u32,
    pub sample_rate: u32,
    pub amplitude: f32,
}

/// Generate a valid 16-bit PCM WAV byte buffer from `spec` without external files or paid tools.
pub fn build_procedural_wav(name: &str, spec: ProceduralToneSpec) -> Result<Vec<u8>, MediaError> {
    let _ = (name, spec);
    todo!("implemented in I04")
}

/// Build a validated 3-keyframe pulse [`AnimationClip`] (`0.0 -> peak -> 0.0`) with one marker at peak.
pub fn build_pulse_clip(
    name: impl Into<String>,
    target: PropertyTarget,
    duration_ms: u32,
    peak_time_ms: u32,
    peak_value: f32,
    peak_event_id: u32,
) -> Result<AnimationClip, MediaError> {
    let _ = (name, target, duration_ms, peak_time_ms, peak_value, peak_event_id);
    let _ = (
        AnimationCurve { target, interpolation: Interpolation::SmoothStep, keyframes: Vec::new() },
        Keyframe { time_ms: 0, value: 0.0 },
        AnimationMarker { time_ms: 0, event_id: 0, tag: String::new() },
    );
    todo!("implemented in I04")
}
