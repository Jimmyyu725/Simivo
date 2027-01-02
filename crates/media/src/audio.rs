//! Headless-safe grouped audio mixer, WAV/PCM codec, dedup suppression, and backend trait.

use crate::asset::{AssetError, AssetHandle, AssetId, AssetStore};
use crate::{Hasher64, MediaError};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// Logical audio bus/group identifier. `AudioBusId::MASTER` (`0`) scales all buses.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct AudioBusId(pub u16);

impl AudioBusId {
    pub const MASTER: Self = Self(0);
}

/// Monotonic identifier for a live audio voice.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct VoiceId(pub u64);

/// Group mixing parameters for an [`AudioBusId`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct BusConfig {
    pub gain: f32,
    pub muted: bool,
    pub max_voices: usize,
}

impl Default for BusConfig {
    fn default() -> Self {
        Self { gain: 1.0, muted: false, max_voices: 16 }
    }
}

/// Decoded 16-bit PCM audio clip asset with built-in WAV encode/decode and tone synthesis.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct AudioClip {
    pub name: String,
    pub sample_rate: u32,
    pub channels: u16,
    pub samples: Vec<i16>,
    pub duration_ms: u32,
}

impl AudioClip {
    pub fn new(
        name: impl Into<String>,
        sample_rate: u32,
        channels: u16,
        samples: Vec<i16>,
    ) -> Result<Self, MediaError> {
        let _ = (name, sample_rate, channels, samples);
        todo!("implemented in I03")
    }

    /// Deterministically synthesize a mono 16-bit PCM sine tone with linear attack/release envelope.
    pub fn synthesize_tone(
        name: impl Into<String>,
        freq_hz: u32,
        duration_ms: u32,
        sample_rate: u32,
        amplitude: f32,
    ) -> Result<Self, MediaError> {
        let _ = (name, freq_hz, duration_ms, sample_rate, amplitude);
        todo!("implemented in I03")
    }

    /// Decode a standard uncompressed 16-bit PCM RIFF/WAVE payload.
    pub fn from_wav_bytes(name: impl Into<String>, bytes: &[u8]) -> Result<Self, AssetError> {
        let _ = (name, bytes);
        todo!("implemented in I03")
    }

    /// Encode this clip as a valid uncompressed 16-bit PCM RIFF/WAVE file.
    pub fn to_wav_bytes(&self) -> Vec<u8> {
        todo!("implemented in I03")
    }

    pub fn digest(&self) -> u64 {
        let _ = Hasher64::new();
        todo!("implemented in I03")
    }
}

/// Playback parameters for one audio trigger.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct AudioPlayParams {
    pub bus: AudioBusId,
    pub gain: f32,
    pub pitch: f32,
    pub looping: bool,
    pub priority: u8,
    pub fade_in_ms: u32,
    pub dedup_key: Option<u64>,
    pub cooldown_ticks: u64,
}

impl AudioPlayParams {
    pub const fn oneshot(bus: AudioBusId) -> Self {
        Self {
            bus,
            gain: 1.0,
            pitch: 1.0,
            looping: false,
            priority: 100,
            fade_in_ms: 0,
            dedup_key: None,
            cooldown_ticks: 0,
        }
    }

    pub const fn looping(bus: AudioBusId) -> Self {
        Self {
            bus,
            gain: 1.0,
            pitch: 1.0,
            looping: true,
            priority: 100,
            fade_in_ms: 0,
            dedup_key: None,
            cooldown_ticks: 0,
        }
    }

    pub const fn with_gain(mut self, gain: f32) -> Self {
        self.gain = gain;
        self
    }

    pub const fn with_pitch(mut self, pitch: f32) -> Self {
        self.pitch = pitch;
        self
    }

    pub const fn with_priority(mut self, priority: u8) -> Self {
        self.priority = priority;
        self
    }

    pub const fn with_fade_in(mut self, fade_in_ms: u32) -> Self {
        self.fade_in_ms = fade_in_ms;
        self
    }

    pub const fn with_dedup(mut self, key: u64, cooldown_ticks: u64) -> Self {
        self.dedup_key = Some(key);
        self.cooldown_ticks = cooldown_ticks;
        self
    }
}

/// Outcome of calling [`AudioMixer::play`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum AudioDecision {
    Played(VoiceId),
    SuppressedDuplicate { dedup_key: u64 },
    RejectedVoiceCap,
    RejectedAsset(MediaError),
}

/// Cause of a voice stopping before natural completion.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum StopReason {
    ExplicitVoice,
    BusStopped,
    StopAll,
    AssetUnloaded,
    VoiceStolen,
    GenerationReset,
}

/// Observable audio mixer event for telemetry, replay, and black-box verification.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum AudioEvent {
    Started {
        voice: VoiceId,
        bus: AudioBusId,
        clip: AssetId,
        effective_gain: f32,
        pitch: f32,
        tick: u64,
        /// True ONLY when emitted to an active hardware/device output backend.
        device_output: bool,
        degraded_no_device: bool,
    },
    SuppressedDuplicate {
        bus: AudioBusId,
        clip: AssetId,
        dedup_key: u64,
        tick: u64,
    },
    Stopped {
        voice: VoiceId,
        bus: AudioBusId,
        reason: StopReason,
        tick: u64,
    },
    Finished {
        voice: VoiceId,
        bus: AudioBusId,
        tick: u64,
    },
    BusChanged {
        bus: AudioBusId,
        gain: f32,
        muted: bool,
        tick: u64,
    },
}

/// Diagnostic snapshot of audio mixer health, separating logical triggers,
/// engine voice scheduling, offline rendered PCM frames, and real device output.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct AudioStatus {
    pub device_available: bool,
    pub degraded: bool,
    pub active_voices: usize,
    /// Layer 1: logical `play()` requests received (including suppressed/rejected).
    pub event_triggered: u64,
    /// Layer 2: voices accepted and scheduled inside the engine mixer.
    pub scheduled_voice: u64,
    /// Layer 3: mono PCM sample frames actually rendered via offline soft-mix.
    pub rendered_pcm_frames: u64,
    /// Layer 4: voices actually delivered to an available real audio output device.
    /// Guaranteed `0` whenever `device_available == false`.
    pub device_output_voices: u64,
    pub suppressed_total: u64,
    pub stopped_total: u64,
    pub finished_total: u64,
    pub stolen_total: u64,
}

/// Pluggable audio output backend. Headless hosts use [`NullAudioBackend`].
pub trait AudioBackend {
    fn backend_name(&self) -> &'static str;
    fn device_available(&self) -> bool;
    fn on_start(&mut self, voice: VoiceId, clip: &AudioClip, effective_gain: f32, pitch: f32, looping: bool);
    fn on_update_gain(&mut self, voice: VoiceId, effective_gain: f32);
    fn on_stop(&mut self, voice: VoiceId);
}

/// Headless no-device backend implementing graceful degradation with zero errors.
#[derive(Clone, Copy, Debug, Default)]
pub struct NullAudioBackend {
    pub starts_seen: u64,
    pub stops_seen: u64,
}

impl AudioBackend for NullAudioBackend {
    fn backend_name(&self) -> &'static str {
        "null-headless"
    }

    fn device_available(&self) -> bool {
        false
    }

    fn on_start(&mut self, _voice: VoiceId, _clip: &AudioClip, _effective_gain: f32, _pitch: f32, _looping: bool) {
        self.starts_seen = self.starts_seen.saturating_add(1);
    }

    fn on_update_gain(&mut self, _voice: VoiceId, _effective_gain: f32) {}

    fn on_stop(&mut self, _voice: VoiceId) {
        self.stops_seen = self.stops_seen.saturating_add(1);
    }
}

/// Operation captured by [`RecordingAudioBackend`].
#[derive(Clone, Debug, PartialEq)]
pub enum RecordedBackendOp {
    Start { voice: VoiceId, clip_name: String, effective_gain: f32, pitch: f32, looping: bool },
    UpdateGain { voice: VoiceId, effective_gain: f32 },
    Stop { voice: VoiceId },
}

/// Deterministic recording backend for tests and headless verification.
#[derive(Clone, Debug)]
pub struct RecordingAudioBackend {
    device_available: bool,
    pub ops: Vec<RecordedBackendOp>,
}

impl RecordingAudioBackend {
    pub const fn new(device_available: bool) -> Self {
        Self { device_available, ops: Vec::new() }
    }
}

impl AudioBackend for RecordingAudioBackend {
    fn backend_name(&self) -> &'static str {
        if self.device_available { "recording-virtual-device" } else { "recording-no-device" }
    }

    fn device_available(&self) -> bool {
        self.device_available
    }

    fn on_start(&mut self, voice: VoiceId, clip: &AudioClip, effective_gain: f32, pitch: f32, looping: bool) {
        self.ops.push(RecordedBackendOp::Start { voice, clip_name: clip.name.clone(), effective_gain, pitch, looping });
    }

    fn on_update_gain(&mut self, voice: VoiceId, effective_gain: f32) {
        self.ops.push(RecordedBackendOp::UpdateGain { voice, effective_gain });
    }

    fn on_stop(&mut self, voice: VoiceId) {
        self.ops.push(RecordedBackendOp::Stop { voice });
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
struct GainFade {
    start_gain: f32,
    target_gain: f32,
    elapsed_us: u64,
    duration_us: u64,
    stop_on_complete: bool,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
struct LiveVoice {
    clip: AssetId,
    bus: AudioBusId,
    gain: f32,
    envelope: f32,
    fade: Option<GainFade>,
    pitch: f32,
    looping: bool,
    priority: u8,
    started_tick: u64,
    cursor_us: u64,
    duration_us: u64,
}

/// Deterministic grouped audio mixer with voice caps, duplicate cooldown suppression,
/// fade-in/fade-out, offline PCM soft-mixing, save/load serialization,
/// asset-unload safety, and graceful headless degradation.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct AudioMixer {
    max_voices: usize,
    next_voice_id: u64,
    master_gain: f32,
    master_muted: bool,
    buses: BTreeMap<AudioBusId, BusConfig>,
    bus_fades: BTreeMap<AudioBusId, GainFade>,
    voices: BTreeMap<VoiceId, LiveVoice>,
    dedup_last_tick: BTreeMap<u64, u64>,
    event_triggered: u64,
    scheduled_voice: u64,
    rendered_pcm_frames: u64,
    device_output_voices: u64,
    suppressed_total: u64,
    stopped_total: u64,
    finished_total: u64,
    stolen_total: u64,
    events: Vec<AudioEvent>,
}

impl AudioMixer {
    pub fn new(max_voices: usize) -> Result<Self, MediaError> {
        let _ = max_voices;
        todo!("implemented in I03")
    }

    pub const fn max_voices(&self) -> usize {
        self.max_voices
    }

    pub fn define_bus(&mut self, bus: AudioBusId, config: BusConfig) -> Result<(), MediaError> {
        let _ = (bus, config);
        todo!("implemented in I03")
    }

    pub fn set_master_gain(
        &mut self,
        gain: f32,
        sim_tick: u64,
        backend: &mut dyn AudioBackend,
    ) -> Result<(), MediaError> {
        let _ = (gain, sim_tick, backend);
        todo!("implemented in I03")
    }

    pub fn set_master_muted(&mut self, muted: bool, sim_tick: u64, backend: &mut dyn AudioBackend) {
        let _ = (muted, sim_tick, backend);
        todo!("implemented in I03")
    }

    pub fn set_bus_gain(
        &mut self,
        bus: AudioBusId,
        gain: f32,
        sim_tick: u64,
        backend: &mut dyn AudioBackend,
    ) -> Result<(), MediaError> {
        let _ = (bus, gain, sim_tick, backend);
        todo!("implemented in I03")
    }

    pub fn set_bus_muted(
        &mut self,
        bus: AudioBusId,
        muted: bool,
        sim_tick: u64,
        backend: &mut dyn AudioBackend,
    ) -> Result<(), MediaError> {
        let _ = (bus, muted, sim_tick, backend);
        todo!("implemented in I03")
    }

    /// Smoothly ramp `bus` gain to `target_gain` over `fade_ms`.
    pub fn fade_bus(
        &mut self,
        bus: AudioBusId,
        target_gain: f32,
        fade_ms: u32,
        sim_tick: u64,
        backend: &mut dyn AudioBackend,
    ) -> Result<(), MediaError> {
        let _ = (bus, target_gain, fade_ms, sim_tick, backend);
        todo!("implemented in I03")
    }

    pub fn play(
        &mut self,
        clip_handle: AssetHandle<AudioClip>,
        params: AudioPlayParams,
        sim_tick: u64,
        clips: &AssetStore<AudioClip>,
        backend: &mut dyn AudioBackend,
    ) -> AudioDecision {
        let _ = (clip_handle, params, sim_tick, clips, backend);
        todo!("implemented in I03")
    }

    pub fn stop_voice(
        &mut self,
        voice: VoiceId,
        sim_tick: u64,
        backend: &mut dyn AudioBackend,
    ) -> Result<(), MediaError> {
        let _ = (voice, sim_tick, backend);
        todo!("implemented in I03")
    }

    /// Fade out a live voice over `fade_out_ms`, stopping it automatically at `0.0`.
    pub fn stop_voice_faded(
        &mut self,
        voice: VoiceId,
        fade_out_ms: u32,
        sim_tick: u64,
        backend: &mut dyn AudioBackend,
    ) -> Result<(), MediaError> {
        let _ = (voice, fade_out_ms, sim_tick, backend);
        todo!("implemented in I03")
    }

    /// Deterministically mix all currently active voices into a mono 16-bit PCM frame buffer
    /// spanning `dt_ms` at `sample_rate` Hz (offline software mix; never claims hardware output).
    pub fn render_pcm_step(
        &mut self,
        dt_ms: u32,
        sample_rate: u32,
        clips: &AssetStore<AudioClip>,
    ) -> Result<Vec<i16>, MediaError> {
        let _ = (dt_ms, sample_rate, clips);
        todo!("implemented in I03")
    }

    pub fn stop_bus(&mut self, bus: AudioBusId, sim_tick: u64, backend: &mut dyn AudioBackend) -> usize {
        let _ = (bus, sim_tick, backend);
        todo!("implemented in I03")
    }

    pub fn stop_all(&mut self, sim_tick: u64, backend: &mut dyn AudioBackend) -> usize {
        let _ = (sim_tick, backend);
        todo!("implemented in I03")
    }

    pub fn advance(
        &mut self,
        dt_ms: u32,
        sim_tick: u64,
        clips: &AssetStore<AudioClip>,
        backend: &mut dyn AudioBackend,
    ) {
        let _ = (dt_ms, sim_tick, clips, backend);
        todo!("implemented in I03")
    }

    pub fn reset_generation(&mut self, sim_tick: u64, backend: &mut dyn AudioBackend) {
        let _ = (sim_tick, backend);
        todo!("implemented in I03")
    }

    pub fn active_voices(&self) -> usize {
        self.voices.len()
    }

    pub fn bus_active_voices(&self, bus: AudioBusId) -> usize {
        self.voices.values().filter(|v| v.bus == bus).count()
    }

    pub fn status(&self, backend: &dyn AudioBackend) -> AudioStatus {
        AudioStatus {
            device_available: backend.device_available(),
            degraded: !backend.device_available(),
            active_voices: self.voices.len(),
            event_triggered: self.event_triggered,
            scheduled_voice: self.scheduled_voice,
            rendered_pcm_frames: self.rendered_pcm_frames,
            device_output_voices: self.device_output_voices,
            suppressed_total: self.suppressed_total,
            stopped_total: self.stopped_total,
            finished_total: self.finished_total,
            stolen_total: self.stolen_total,
        }
    }

    pub fn drain_events(&mut self) -> Vec<AudioEvent> {
        std::mem::take(&mut self.events)
    }

    pub fn digest(&self) -> u64 {
        let _ = Hasher64::new();
        todo!("implemented in I03")
    }
}
