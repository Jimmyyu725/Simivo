//! Headless-safe grouped audio mixer, WAV/PCM codec, dedup suppression, and backend trait.

use crate::asset::{AssetError, AssetHandle, AssetId, AssetStore};
use crate::{Hasher64, MediaError};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

const MIN_SAMPLE_RATE: u32 = 8_000;
const MAX_SAMPLE_RATE: u32 = 192_000;

fn is_valid_gain(gain: f32) -> bool {
    gain.is_finite() && gain >= 0.0
}

fn is_valid_pitch(pitch: f32) -> bool {
    pitch.is_finite() && pitch > 0.0
}

fn read_u16_le(slice: &[u8], offset: usize) -> Option<u16> {
    let bytes: [u8; 2] = slice.get(offset..offset + 2)?.try_into().ok()?;
    Some(u16::from_le_bytes(bytes))
}

fn read_u32_le(slice: &[u8], offset: usize) -> Option<u32> {
    let bytes: [u8; 4] = slice.get(offset..offset + 4)?.try_into().ok()?;
    Some(u32::from_le_bytes(bytes))
}

fn clip_mono_sample(clip: &AudioClip, frame_idx: usize) -> f32 {
    let scale = 1.0 / f32::from(i16::MAX);
    match clip.channels {
        1 => f32::from(clip.samples[frame_idx]) * scale,
        2 => {
            let base = frame_idx * 2;
            let left = f32::from(clip.samples[base]);
            let right = f32::from(clip.samples[base + 1]);
            ((left + right) * 0.5) * scale
        }
        _ => 0.0,
    }
}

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
        if !(MIN_SAMPLE_RATE..=MAX_SAMPLE_RATE).contains(&sample_rate) {
            return Err(MediaError::InvalidSampleRate);
        }
        if !matches!(channels, 1 | 2) {
            return Err(MediaError::InvalidChannels);
        }
        if samples.is_empty() || !samples.len().is_multiple_of(usize::from(channels)) {
            return Err(MediaError::InvalidDuration);
        }

        let frames = samples.len() / usize::from(channels);
        let duration_ms_u64 = (frames as u64).saturating_mul(1_000) / u64::from(sample_rate);
        let duration_ms = duration_ms_u64.clamp(1, u64::from(u32::MAX)) as u32;

        Ok(Self { name: name.into(), sample_rate, channels, samples, duration_ms })
    }

    /// Deterministically synthesize a mono 16-bit PCM sine tone with linear attack/release envelope.
    pub fn synthesize_tone(
        name: impl Into<String>,
        freq_hz: u32,
        duration_ms: u32,
        sample_rate: u32,
        amplitude: f32,
    ) -> Result<Self, MediaError> {
        if !(MIN_SAMPLE_RATE..=MAX_SAMPLE_RATE).contains(&sample_rate) {
            return Err(MediaError::InvalidSampleRate);
        }
        if duration_ms == 0 {
            return Err(MediaError::InvalidDuration);
        }
        if freq_hz == 0 {
            return Err(MediaError::InvalidPitch);
        }
        if !amplitude.is_finite() || !(0.0..=1.0).contains(&amplitude) {
            return Err(MediaError::InvalidGain);
        }

        let frames_u64 = (u64::from(duration_ms).saturating_mul(u64::from(sample_rate)) / 1_000).max(1);
        let frames = usize::try_from(frames_u64).map_err(|_| MediaError::InvalidDuration)?;
        let fade_5ms = ((u64::from(sample_rate) * 5) / 1_000) as usize;
        let fade_frames = fade_5ms.min(frames / 4);

        let mut samples = Vec::with_capacity(frames);
        let freq_f64 = f64::from(freq_hz);
        let rate_f64 = f64::from(sample_rate);
        let amp_f64 = f64::from(amplitude);
        let max_i16 = f64::from(i16::MAX);

        for i in 0..frames {
            let env = if fade_frames > 0 && i < fade_frames {
                (i as f64) / (fade_frames as f64)
            } else if fade_frames > 0 && frames - 1 - i < fade_frames {
                ((frames - 1 - i) as f64) / (fade_frames as f64)
            } else {
                1.0
            };
            let phase = std::f64::consts::TAU * freq_f64 * ((i as f64) / rate_f64);
            let value = (phase.sin() * amp_f64 * env).clamp(-1.0, 1.0);
            samples.push((value * max_i16).round() as i16);
        }

        Self::new(name, sample_rate, 1, samples)
    }

    /// Decode a standard uncompressed 16-bit PCM RIFF/WAVE payload.
    pub fn from_wav_bytes(name: impl Into<String>, bytes: &[u8]) -> Result<Self, AssetError> {
        if bytes.len() > crate::MAX_WAV_BYTES {
            return Err(AssetError::Oversized { bytes: bytes.len(), max_bytes: crate::MAX_WAV_BYTES });
        }
        if bytes.len() < 12 || &bytes[0..4] != b"RIFF" || &bytes[8..12] != b"WAVE" {
            return Err(AssetError::InvalidFormat);
        }
        let riff_size = read_u32_le(bytes, 4).and_then(|v| usize::try_from(v).ok()).ok_or(AssetError::InvalidFormat)?;
        let riff_end = 8usize.checked_add(riff_size).ok_or(AssetError::InvalidFormat)?;
        if riff_end < 12 || riff_end > bytes.len() {
            return Err(AssetError::InvalidFormat);
        }

        let mut fmt_info: Option<(u32, u16)> = None;
        let mut data_slice: Option<&[u8]> = None;
        let mut offset = 12usize;

        while offset < riff_end {
            let data_start = offset.checked_add(8).ok_or(AssetError::InvalidFormat)?;
            if data_start > riff_end {
                return Err(AssetError::InvalidFormat);
            }
            let chunk_id = &bytes[offset..offset + 4];
            let chunk_size = read_u32_le(bytes, offset + 4)
                .and_then(|v| usize::try_from(v).ok())
                .ok_or(AssetError::InvalidFormat)?;
            let data_end = data_start.checked_add(chunk_size).ok_or(AssetError::InvalidFormat)?;
            if data_end > riff_end {
                return Err(AssetError::InvalidFormat);
            }
            let payload = &bytes[data_start..data_end];

            match chunk_id {
                b"fmt " => {
                    if payload.len() < 16 {
                        return Err(AssetError::InvalidFormat);
                    }
                    let audio_format = read_u16_le(payload, 0).ok_or(AssetError::InvalidFormat)?;
                    let channels = read_u16_le(payload, 2).ok_or(AssetError::InvalidFormat)?;
                    let sample_rate = read_u32_le(payload, 4).ok_or(AssetError::InvalidFormat)?;
                    let bits_per_sample = read_u16_le(payload, 14).ok_or(AssetError::InvalidFormat)?;
                    if audio_format != 1
                        || !matches!(channels, 1 | 2)
                        || !(MIN_SAMPLE_RATE..=MAX_SAMPLE_RATE).contains(&sample_rate)
                        || bits_per_sample != 16
                    {
                        return Err(AssetError::InvalidFormat);
                    }
                    fmt_info = Some((sample_rate, channels));
                }
                b"data" => {
                    data_slice = Some(payload);
                }
                _ => {}
            }

            let pad = usize::from(!chunk_size.is_multiple_of(2));
            offset = data_end.saturating_add(pad);
        }

        let (sample_rate, channels) = fmt_info.ok_or(AssetError::InvalidFormat)?;
        let data = data_slice.ok_or(AssetError::InvalidFormat)?;
        let frame_bytes = usize::from(channels) * 2;
        if data.is_empty() || !data.len().is_multiple_of(frame_bytes) {
            return Err(AssetError::InvalidFormat);
        }

        let mut samples = Vec::with_capacity(data.len() / 2);
        for pair in data.chunks_exact(2) {
            samples.push(i16::from_le_bytes([pair[0], pair[1]]));
        }

        Self::new(name, sample_rate, channels, samples).map_err(|_| AssetError::InvalidFormat)
    }

    /// Encode this clip as a valid uncompressed 16-bit PCM RIFF/WAVE file.
    pub fn to_wav_bytes(&self) -> Vec<u8> {
        let data_bytes = self.samples.len().saturating_mul(2);
        let data_size = u32::try_from(data_bytes).unwrap_or(u32::MAX);
        let riff_size = 36u32.saturating_add(data_size);
        let block_align = self.channels.saturating_mul(2);
        let byte_rate = self.sample_rate.saturating_mul(u32::from(block_align));

        let mut out = Vec::with_capacity(44usize.saturating_add(data_bytes));
        out.extend_from_slice(b"RIFF");
        out.extend_from_slice(&riff_size.to_le_bytes());
        out.extend_from_slice(b"WAVE");
        out.extend_from_slice(b"fmt ");
        out.extend_from_slice(&16u32.to_le_bytes());
        out.extend_from_slice(&1u16.to_le_bytes());
        out.extend_from_slice(&self.channels.to_le_bytes());
        out.extend_from_slice(&self.sample_rate.to_le_bytes());
        out.extend_from_slice(&byte_rate.to_le_bytes());
        out.extend_from_slice(&block_align.to_le_bytes());
        out.extend_from_slice(&16u16.to_le_bytes());
        out.extend_from_slice(b"data");
        out.extend_from_slice(&data_size.to_le_bytes());
        for &sample in &self.samples {
            out.extend_from_slice(&sample.to_le_bytes());
        }
        out
    }

    pub fn digest(&self) -> u64 {
        let mut h = Hasher64::new();
        h.mix_bytes(self.name.as_bytes());
        h.mix_u32(self.sample_rate);
        h.mix_u16(self.channels);
        h.mix_u32(self.duration_ms);
        h.mix_u64(self.samples.len() as u64);
        for &sample in &self.samples {
            h.mix_u16(sample as u16);
        }
        h.finish()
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

impl GainFade {
    fn advance(&mut self, dt_us: u64) -> (f32, bool) {
        self.elapsed_us = self.elapsed_us.saturating_add(dt_us);
        if self.duration_us == 0 || self.elapsed_us >= self.duration_us {
            self.elapsed_us = self.duration_us;
            (self.target_gain, true)
        } else {
            let t = (self.elapsed_us as f64) / (self.duration_us as f64);
            let value = f64::from(self.start_gain) + (f64::from(self.target_gain) - f64::from(self.start_gain)) * t;
            (value as f32, false)
        }
    }

    fn mix_into(self, h: &mut Hasher64) {
        h.mix_f32(self.start_gain);
        h.mix_f32(self.target_gain);
        h.mix_u64(self.elapsed_us);
        h.mix_u64(self.duration_us);
        h.mix_bool(self.stop_on_complete);
    }
}

enum VoiceStepOutcome {
    StopFade,
    Finish,
    UpdateGain,
    Unchanged,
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
        if max_voices == 0 {
            return Err(MediaError::InvalidCapacity);
        }
        let mut buses = BTreeMap::new();
        buses.insert(AudioBusId::MASTER, BusConfig::default());
        Ok(Self {
            max_voices,
            next_voice_id: 1,
            master_gain: 1.0,
            master_muted: false,
            buses,
            bus_fades: BTreeMap::new(),
            voices: BTreeMap::new(),
            dedup_last_tick: BTreeMap::new(),
            event_triggered: 0,
            scheduled_voice: 0,
            rendered_pcm_frames: 0,
            device_output_voices: 0,
            suppressed_total: 0,
            stopped_total: 0,
            finished_total: 0,
            stolen_total: 0,
            events: Vec::new(),
        })
    }

    pub const fn max_voices(&self) -> usize {
        self.max_voices
    }

    fn effective_gain_for(&self, voice: &LiveVoice) -> f32 {
        if self.master_muted {
            return 0.0;
        }
        let Some(bus_cfg) = self.buses.get(&voice.bus) else {
            return 0.0;
        };
        if bus_cfg.muted {
            return 0.0;
        }
        self.master_gain * bus_cfg.gain * voice.gain * voice.envelope
    }

    fn propagate_gain(&self, target_bus: Option<AudioBusId>, backend: &mut dyn AudioBackend) {
        for (&voice_id, voice) in &self.voices {
            if target_bus.is_none() || target_bus == Some(voice.bus) {
                backend.on_update_gain(voice_id, self.effective_gain_for(voice));
            }
        }
    }

    fn find_bus_victim(&self, bus: AudioBusId) -> Option<(VoiceId, u8)> {
        self.voices
            .iter()
            .filter(|(_, v)| v.bus == bus)
            .min_by_key(|&(&id, v)| (v.priority, v.started_tick, id))
            .map(|(&id, v)| (id, v.priority))
    }

    fn find_global_victim(&self) -> Option<(VoiceId, u8)> {
        self.voices.iter().min_by_key(|&(&id, v)| (v.priority, v.started_tick, id)).map(|(&id, v)| (id, v.priority))
    }

    fn steal_voice(&mut self, victim_id: VoiceId, sim_tick: u64, backend: &mut dyn AudioBackend) {
        if let Some(removed) = self.voices.remove(&victim_id) {
            backend.on_stop(victim_id);
            self.stolen_total = self.stolen_total.saturating_add(1);
            self.stopped_total = self.stopped_total.saturating_add(1);
            self.events.push(AudioEvent::Stopped {
                voice: victim_id,
                bus: removed.bus,
                reason: StopReason::VoiceStolen,
                tick: sim_tick,
            });
        }
    }

    fn stop_all_with_reason(&mut self, reason: StopReason, sim_tick: u64, backend: &mut dyn AudioBackend) -> usize {
        let drained = std::mem::take(&mut self.voices);
        let count = drained.len();
        for (id, removed) in drained {
            backend.on_stop(id);
            self.stopped_total = self.stopped_total.saturating_add(1);
            self.events.push(AudioEvent::Stopped { voice: id, bus: removed.bus, reason, tick: sim_tick });
        }
        count
    }

    pub fn define_bus(&mut self, bus: AudioBusId, config: BusConfig) -> Result<(), MediaError> {
        if !is_valid_gain(config.gain) {
            return Err(MediaError::InvalidGain);
        }
        if config.max_voices == 0 {
            return Err(MediaError::InvalidCapacity);
        }
        self.bus_fades.remove(&bus);
        if bus == AudioBusId::MASTER {
            self.master_gain = config.gain;
            self.master_muted = config.muted;
            self.buses.insert(bus, BusConfig { gain: 1.0, muted: false, max_voices: config.max_voices });
        } else {
            self.buses.insert(bus, config);
        }
        Ok(())
    }

    pub fn set_master_gain(
        &mut self,
        gain: f32,
        sim_tick: u64,
        backend: &mut dyn AudioBackend,
    ) -> Result<(), MediaError> {
        if !is_valid_gain(gain) {
            return Err(MediaError::InvalidGain);
        }
        self.master_gain = gain;
        self.bus_fades.remove(&AudioBusId::MASTER);
        self.events.push(AudioEvent::BusChanged {
            bus: AudioBusId::MASTER,
            gain: self.master_gain,
            muted: self.master_muted,
            tick: sim_tick,
        });
        self.propagate_gain(None, backend);
        Ok(())
    }

    pub fn set_master_muted(&mut self, muted: bool, sim_tick: u64, backend: &mut dyn AudioBackend) {
        self.master_muted = muted;
        self.events.push(AudioEvent::BusChanged {
            bus: AudioBusId::MASTER,
            gain: self.master_gain,
            muted: self.master_muted,
            tick: sim_tick,
        });
        self.propagate_gain(None, backend);
    }

    pub fn set_bus_gain(
        &mut self,
        bus: AudioBusId,
        gain: f32,
        sim_tick: u64,
        backend: &mut dyn AudioBackend,
    ) -> Result<(), MediaError> {
        if bus == AudioBusId::MASTER {
            return self.set_master_gain(gain, sim_tick, backend);
        }
        let cfg = self.buses.get_mut(&bus).ok_or(MediaError::BusNotFound)?;
        if !is_valid_gain(gain) {
            return Err(MediaError::InvalidGain);
        }
        cfg.gain = gain;
        let muted = cfg.muted;
        self.bus_fades.remove(&bus);
        self.events.push(AudioEvent::BusChanged { bus, gain, muted, tick: sim_tick });
        self.propagate_gain(Some(bus), backend);
        Ok(())
    }

    pub fn set_bus_muted(
        &mut self,
        bus: AudioBusId,
        muted: bool,
        sim_tick: u64,
        backend: &mut dyn AudioBackend,
    ) -> Result<(), MediaError> {
        if bus == AudioBusId::MASTER {
            self.set_master_muted(muted, sim_tick, backend);
            return Ok(());
        }
        let cfg = self.buses.get_mut(&bus).ok_or(MediaError::BusNotFound)?;
        cfg.muted = muted;
        let gain = cfg.gain;
        self.events.push(AudioEvent::BusChanged { bus, gain, muted, tick: sim_tick });
        self.propagate_gain(Some(bus), backend);
        Ok(())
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
        let Some(&bus_cfg) = self.buses.get(&bus) else {
            return Err(MediaError::BusNotFound);
        };
        if !is_valid_gain(target_gain) {
            return Err(MediaError::InvalidGain);
        }
        if fade_ms == 0 {
            return Err(MediaError::InvalidDuration);
        }
        let _ = (sim_tick, backend);
        let cur_gain = if bus == AudioBusId::MASTER { self.master_gain } else { bus_cfg.gain };
        self.bus_fades.insert(
            bus,
            GainFade {
                start_gain: cur_gain,
                target_gain,
                elapsed_us: 0,
                duration_us: u64::from(fade_ms) * 1_000,
                stop_on_complete: false,
            },
        );
        Ok(())
    }

    pub fn play(
        &mut self,
        clip_handle: AssetHandle<AudioClip>,
        params: AudioPlayParams,
        sim_tick: u64,
        clips: &AssetStore<AudioClip>,
        backend: &mut dyn AudioBackend,
    ) -> AudioDecision {
        // Layer 1 accounting: record every logical trigger request.
        self.event_triggered = self.event_triggered.saturating_add(1);

        if !is_valid_gain(params.gain) {
            return AudioDecision::RejectedAsset(MediaError::InvalidGain);
        }
        if !is_valid_pitch(params.pitch) {
            return AudioDecision::RejectedAsset(MediaError::InvalidPitch);
        }
        let Some(&bus_cfg) = self.buses.get(&params.bus) else {
            return AudioDecision::RejectedAsset(MediaError::BusNotFound);
        };
        let clip = match clips.get(clip_handle) {
            Ok(clip) => clip,
            Err(err) => return AudioDecision::RejectedAsset(err),
        };

        if let Some(key) = params.dedup_key
            && params.cooldown_ticks > 0
            && let Some(&last_tick) = self.dedup_last_tick.get(&key)
            && sim_tick.saturating_sub(last_tick) < params.cooldown_ticks
        {
            self.suppressed_total = self.suppressed_total.saturating_add(1);
            self.events.push(AudioEvent::SuppressedDuplicate {
                bus: params.bus,
                clip: clip_handle.id(),
                dedup_key: key,
                tick: sim_tick,
            });
            return AudioDecision::SuppressedDuplicate { dedup_key: key };
        }

        if self.bus_active_voices(params.bus) >= bus_cfg.max_voices {
            if let Some((victim_id, victim_prio)) = self.find_bus_victim(params.bus)
                && params.priority > victim_prio
            {
                self.steal_voice(victim_id, sim_tick, backend);
            } else {
                return AudioDecision::RejectedVoiceCap;
            }
        }

        if self.voices.len() >= self.max_voices {
            if let Some((victim_id, victim_prio)) = self.find_global_victim()
                && params.priority > victim_prio
            {
                self.steal_voice(victim_id, sim_tick, backend);
            } else {
                return AudioDecision::RejectedVoiceCap;
            }
        }

        if let Some(key) = params.dedup_key {
            self.dedup_last_tick.insert(key, sim_tick);
        }

        let (envelope, fade) = if params.fade_in_ms > 0 {
            (
                0.0,
                Some(GainFade {
                    start_gain: 0.0,
                    target_gain: 1.0,
                    elapsed_us: 0,
                    duration_us: u64::from(params.fade_in_ms) * 1_000,
                    stop_on_complete: false,
                }),
            )
        } else {
            (1.0, None)
        };

        let voice_id = VoiceId(self.next_voice_id);
        self.next_voice_id = self.next_voice_id.saturating_add(1);
        let duration_us = u64::from(clip.duration_ms).saturating_mul(1_000).max(1);
        let live_voice = LiveVoice {
            clip: clip_handle.id(),
            bus: params.bus,
            gain: params.gain,
            envelope,
            fade,
            pitch: params.pitch,
            looping: params.looping,
            priority: params.priority,
            started_tick: sim_tick,
            cursor_us: 0,
            duration_us,
        };
        let eff = self.effective_gain_for(&live_voice);
        self.voices.insert(voice_id, live_voice);

        // Layer 2 & Layer 4 accounting: real device output is counted ONLY when a device exists.
        self.scheduled_voice = self.scheduled_voice.saturating_add(1);
        let has_device = backend.device_available();
        if has_device {
            self.device_output_voices = self.device_output_voices.saturating_add(1);
        }
        backend.on_start(voice_id, clip, eff, params.pitch, params.looping);
        self.events.push(AudioEvent::Started {
            voice: voice_id,
            bus: params.bus,
            clip: clip_handle.id(),
            effective_gain: eff,
            pitch: params.pitch,
            tick: sim_tick,
            device_output: has_device,
            degraded_no_device: !has_device,
        });
        AudioDecision::Played(voice_id)
    }

    pub fn stop_voice(
        &mut self,
        voice: VoiceId,
        sim_tick: u64,
        backend: &mut dyn AudioBackend,
    ) -> Result<(), MediaError> {
        let removed = self.voices.remove(&voice).ok_or(MediaError::VoiceNotFound)?;
        backend.on_stop(voice);
        self.stopped_total = self.stopped_total.saturating_add(1);
        self.events.push(AudioEvent::Stopped {
            voice,
            bus: removed.bus,
            reason: StopReason::ExplicitVoice,
            tick: sim_tick,
        });
        Ok(())
    }

    /// Fade out a live voice over `fade_out_ms`, stopping it automatically at `0.0`.
    pub fn stop_voice_faded(
        &mut self,
        voice: VoiceId,
        fade_out_ms: u32,
        sim_tick: u64,
        backend: &mut dyn AudioBackend,
    ) -> Result<(), MediaError> {
        let live = self.voices.get_mut(&voice).ok_or(MediaError::VoiceNotFound)?;
        if fade_out_ms == 0 {
            return Err(MediaError::InvalidDuration);
        }
        let _ = (sim_tick, backend);
        live.fade = Some(GainFade {
            start_gain: live.envelope,
            target_gain: 0.0,
            elapsed_us: 0,
            duration_us: u64::from(fade_out_ms) * 1_000,
            stop_on_complete: true,
        });
        Ok(())
    }

    /// Deterministically mix all currently active voices into a mono 16-bit PCM frame buffer
    /// spanning `dt_ms` at `sample_rate` Hz (offline software mix; never claims hardware output).
    pub fn render_pcm_step(
        &mut self,
        dt_ms: u32,
        sample_rate: u32,
        clips: &AssetStore<AudioClip>,
    ) -> Result<Vec<i16>, MediaError> {
        if !(MIN_SAMPLE_RATE..=MAX_SAMPLE_RATE).contains(&sample_rate) {
            return Err(MediaError::InvalidSampleRate);
        }
        if dt_ms == 0 {
            return Ok(Vec::new());
        }

        let frame_count_u64 = (u64::from(dt_ms).saturating_mul(u64::from(sample_rate)) / 1_000).max(1);
        let frame_count = usize::try_from(frame_count_u64).map_err(|_| MediaError::InvalidDuration)?;
        let mut mix = vec![0.0f32; frame_count];

        for voice in self.voices.values() {
            let Ok(clip) = clips.get(AssetHandle::from_id(voice.clip)) else {
                continue;
            };
            let eff = self.effective_gain_for(voice);
            if eff <= 0.0 {
                continue;
            }
            let channels = usize::from(clip.channels);
            if channels == 0 {
                continue;
            }
            let clip_frames = clip.samples.len() / channels;
            if clip_frames == 0 {
                continue;
            }

            let start_pos = (voice.cursor_us as f64) * f64::from(clip.sample_rate) / 1_000_000.0;
            let step = f64::from(voice.pitch) * (f64::from(clip.sample_rate) / f64::from(sample_rate));
            let clip_frames_f64 = clip_frames as f64;

            for (i, slot) in mix.iter_mut().enumerate() {
                let raw_pos = start_pos + (i as f64) * step;
                let (frame_idx, next_idx, frac) = if voice.looping {
                    let wrapped = raw_pos % clip_frames_f64;
                    let base = wrapped.floor();
                    let idx = (base as usize) % clip_frames;
                    let next = (idx + 1) % clip_frames;
                    (idx, next, (wrapped - base) as f32)
                } else {
                    if raw_pos >= clip_frames_f64 {
                        break;
                    }
                    let base = raw_pos.floor();
                    let idx = base as usize;
                    if idx >= clip_frames {
                        break;
                    }
                    let next = (idx + 1).min(clip_frames - 1);
                    (idx, next, (raw_pos - base) as f32)
                };

                let s0 = clip_mono_sample(clip, frame_idx);
                let s1 = clip_mono_sample(clip, next_idx);
                let sample = s0 + (s1 - s0) * frac;
                *slot += sample * eff;
            }
        }

        let max_i16 = f32::from(i16::MAX);
        let out: Vec<i16> = mix.into_iter().map(|s| (s.clamp(-1.0, 1.0) * max_i16).round() as i16).collect();
        // Layer 3 accounting: offline PCM frames rendered, never touching device_output_voices.
        self.rendered_pcm_frames = self.rendered_pcm_frames.saturating_add(frame_count as u64);
        Ok(out)
    }

    pub fn stop_bus(&mut self, bus: AudioBusId, sim_tick: u64, backend: &mut dyn AudioBackend) -> usize {
        let ids: Vec<VoiceId> = self.voices.iter().filter(|(_, v)| v.bus == bus).map(|(&id, _)| id).collect();
        let count = ids.len();
        for id in ids {
            if let Some(removed) = self.voices.remove(&id) {
                backend.on_stop(id);
                self.stopped_total = self.stopped_total.saturating_add(1);
                self.events.push(AudioEvent::Stopped {
                    voice: id,
                    bus: removed.bus,
                    reason: StopReason::BusStopped,
                    tick: sim_tick,
                });
            }
        }
        count
    }

    pub fn stop_all(&mut self, sim_tick: u64, backend: &mut dyn AudioBackend) -> usize {
        self.stop_all_with_reason(StopReason::StopAll, sim_tick, backend)
    }

    pub fn advance(
        &mut self,
        dt_ms: u32,
        sim_tick: u64,
        clips: &AssetStore<AudioClip>,
        backend: &mut dyn AudioBackend,
    ) {
        // Step 1: retire voices whose clip asset is no longer loaded.
        let unloaded_ids: Vec<VoiceId> = self
            .voices
            .iter()
            .filter(|(_, v)| clips.get(AssetHandle::from_id(v.clip)).is_err())
            .map(|(&id, _)| id)
            .collect();
        for id in unloaded_ids {
            if let Some(removed) = self.voices.remove(&id) {
                backend.on_stop(id);
                self.stopped_total = self.stopped_total.saturating_add(1);
                self.events.push(AudioEvent::Stopped {
                    voice: id,
                    bus: removed.bus,
                    reason: StopReason::AssetUnloaded,
                    tick: sim_tick,
                });
            }
        }

        // Step 2: zero simulation time elapsed.
        if dt_ms == 0 {
            return;
        }
        let dt_us = u64::from(dt_ms) * 1_000;

        // Step 3: advance active bus gain fades.
        let mut completed_buses = Vec::new();
        let mut updated_buses = Vec::new();
        let mut master_updated = false;

        for (&bus, fade) in &mut self.bus_fades {
            let (new_gain, done) = fade.advance(dt_us);
            if bus == AudioBusId::MASTER {
                self.master_gain = new_gain;
                master_updated = true;
                if done {
                    self.events.push(AudioEvent::BusChanged {
                        bus,
                        gain: self.master_gain,
                        muted: self.master_muted,
                        tick: sim_tick,
                    });
                }
            } else if let Some(cfg) = self.buses.get_mut(&bus) {
                cfg.gain = new_gain;
                updated_buses.push(bus);
                if done {
                    self.events.push(AudioEvent::BusChanged { bus, gain: cfg.gain, muted: cfg.muted, tick: sim_tick });
                }
            }
            if done {
                completed_buses.push(bus);
            }
        }
        for bus in completed_buses {
            self.bus_fades.remove(&bus);
        }

        // Step 4: advance voice envelopes, playback cursors, and lifecycle transitions.
        let voice_ids: Vec<VoiceId> = self.voices.keys().copied().collect();
        for id in voice_ids {
            let outcome = {
                let Some(voice) = self.voices.get_mut(&id) else {
                    continue;
                };
                let mut voice_fade_changed = false;
                let mut stop_fade_done = false;
                if let Some(mut fade) = voice.fade {
                    let (new_env, done) = fade.advance(dt_us);
                    voice.envelope = new_env;
                    voice_fade_changed = true;
                    if done {
                        voice.fade = None;
                        stop_fade_done = fade.stop_on_complete;
                    } else {
                        voice.fade = Some(fade);
                    }
                }

                if stop_fade_done {
                    VoiceStepOutcome::StopFade
                } else {
                    let delta_us = (f64::from(dt_ms) * 1_000.0 * f64::from(voice.pitch)).round() as u64;
                    voice.cursor_us = voice.cursor_us.saturating_add(delta_us);
                    let finished = if voice.looping {
                        voice.cursor_us %= voice.duration_us.max(1);
                        false
                    } else {
                        voice.cursor_us >= voice.duration_us
                    };
                    if finished {
                        VoiceStepOutcome::Finish
                    } else if master_updated || voice_fade_changed || updated_buses.contains(&voice.bus) {
                        VoiceStepOutcome::UpdateGain
                    } else {
                        VoiceStepOutcome::Unchanged
                    }
                }
            };

            match outcome {
                VoiceStepOutcome::StopFade => {
                    if let Some(removed) = self.voices.remove(&id) {
                        backend.on_stop(id);
                        self.stopped_total = self.stopped_total.saturating_add(1);
                        self.events.push(AudioEvent::Stopped {
                            voice: id,
                            bus: removed.bus,
                            reason: StopReason::ExplicitVoice,
                            tick: sim_tick,
                        });
                    }
                }
                VoiceStepOutcome::Finish => {
                    if let Some(removed) = self.voices.remove(&id) {
                        backend.on_stop(id);
                        self.finished_total = self.finished_total.saturating_add(1);
                        self.events.push(AudioEvent::Finished { voice: id, bus: removed.bus, tick: sim_tick });
                    }
                }
                VoiceStepOutcome::UpdateGain => {
                    if let Some(voice) = self.voices.get(&id) {
                        let eff = self.effective_gain_for(voice);
                        backend.on_update_gain(id, eff);
                    }
                }
                VoiceStepOutcome::Unchanged => {}
            }
        }
    }

    pub fn reset_generation(&mut self, sim_tick: u64, backend: &mut dyn AudioBackend) {
        let _ = self.stop_all_with_reason(StopReason::GenerationReset, sim_tick, backend);
        self.dedup_last_tick.clear();
        self.bus_fades.clear();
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
        let mut h = Hasher64::new();
        h.mix_u64(self.max_voices as u64);
        h.mix_u64(self.next_voice_id);
        h.mix_f32(self.master_gain);
        h.mix_bool(self.master_muted);

        h.mix_u64(self.buses.len() as u64);
        for (&bus, cfg) in &self.buses {
            h.mix_u16(bus.0);
            h.mix_f32(cfg.gain);
            h.mix_bool(cfg.muted);
            h.mix_u64(cfg.max_voices as u64);
        }

        h.mix_u64(self.bus_fades.len() as u64);
        for (&bus, &fade) in &self.bus_fades {
            h.mix_u16(bus.0);
            fade.mix_into(&mut h);
        }

        h.mix_u64(self.voices.len() as u64);
        for (&voice_id, voice) in &self.voices {
            h.mix_u64(voice_id.0);
            h.mix_u64(voice.clip.raw());
            h.mix_u16(voice.bus.0);
            h.mix_f32(voice.gain);
            h.mix_f32(voice.envelope);
            h.mix_bool(voice.fade.is_some());
            if let Some(fade) = voice.fade {
                fade.mix_into(&mut h);
            }
            h.mix_f32(voice.pitch);
            h.mix_bool(voice.looping);
            h.mix_u8(voice.priority);
            h.mix_u64(voice.started_tick);
            h.mix_u64(voice.cursor_us);
            h.mix_u64(voice.duration_us);
        }

        h.mix_u64(self.dedup_last_tick.len() as u64);
        for (&key, &tick) in &self.dedup_last_tick {
            h.mix_u64(key);
            h.mix_u64(tick);
        }

        h.mix_u64(self.event_triggered);
        h.mix_u64(self.scheduled_voice);
        h.mix_u64(self.rendered_pcm_frames);
        h.mix_u64(self.device_output_voices);
        h.mix_u64(self.suppressed_total);
        h.mix_u64(self.stopped_total);
        h.mix_u64(self.finished_total);
        h.mix_u64(self.stolen_total);
        h.finish()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::asset::AssetKind;

    const BUS_SFX: AudioBusId = AudioBusId(1);
    const BUS_BGM: AudioBusId = AudioBusId(2);

    fn assert_approx(actual: f32, expected: f32, eps: f32) {
        assert!((actual - expected).abs() <= eps, "expected {expected} (+/- {eps}), got {actual}");
    }

    fn make_store_with_tone(
        key: &str,
        freq_hz: u32,
        duration_ms: u32,
    ) -> (AssetStore<AudioClip>, AssetHandle<AudioClip>) {
        let mut store = AssetStore::new(16).expect("asset store");
        let clip = AudioClip::synthesize_tone(key, freq_hz, duration_ms, 16_000, 0.5).expect("tone");
        let handle = store.insert_loaded(key, AssetKind::AudioClip, clip).expect("insert clip");
        (store, handle)
    }

    #[test]
    fn wav_tone_roundtrip_stereo_metadata_and_malformed_rejection() {
        let tone = AudioClip::synthesize_tone("ping", 440, 80, 16_000, 0.6).expect("tone");
        assert_eq!(tone.channels, 1);
        assert_eq!(tone.sample_rate, 16_000);
        assert_eq!(tone.duration_ms, 80);
        assert_eq!(tone.samples.len(), 1_280);
        // Attack/release envelope prevents edge clicks.
        assert_eq!(tone.samples[0], 0);
        assert_eq!(*tone.samples.last().expect("non-empty"), 0);
        assert!(tone.samples.iter().any(|&s| s.abs() > 10_000));

        let wav = tone.to_wav_bytes();
        assert_eq!(&wav[0..4], b"RIFF");
        assert_eq!(&wav[8..12], b"WAVE");
        assert_eq!(wav.len(), 44 + tone.samples.len() * 2);

        let decoded = AudioClip::from_wav_bytes("ping", &wav).expect("decode mono wav");
        assert_eq!(decoded, tone);
        assert_eq!(decoded.digest(), tone.digest());

        // Stereo round-trip.
        let stereo = AudioClip::new("stereo", 22_050, 2, vec![1_000, -1_000, 16_000, 8_000, -4_000, 4_000])
            .expect("stereo clip");
        let stereo_wav = stereo.to_wav_bytes();
        let stereo_decoded = AudioClip::from_wav_bytes("stereo", &stereo_wav).expect("decode stereo");
        assert_eq!(stereo_decoded, stereo);

        // Extra metadata chunks (odd-sized JUNK with pad byte + LIST) before fmt/data.
        let mut with_meta = Vec::new();
        with_meta.extend_from_slice(b"RIFF");
        with_meta.extend_from_slice(&0u32.to_le_bytes()); // patched below
        with_meta.extend_from_slice(b"WAVE");
        with_meta.extend_from_slice(b"JUNK");
        with_meta.extend_from_slice(&3u32.to_le_bytes());
        with_meta.extend_from_slice(&[1, 2, 3, 0]); // 3 bytes + 1 RIFF pad byte
        with_meta.extend_from_slice(b"LIST");
        with_meta.extend_from_slice(&4u32.to_le_bytes());
        with_meta.extend_from_slice(b"INFO");
        with_meta.extend_from_slice(&wav[12..]);
        let riff_size = (with_meta.len() - 8) as u32;
        with_meta[4..8].copy_from_slice(&riff_size.to_le_bytes());
        let decoded_meta = AudioClip::from_wav_bytes("ping", &with_meta).expect("decode with metadata");
        assert_eq!(decoded_meta, tone);

        // Validation errors on AudioClip::new and synthesize_tone.
        assert_eq!(AudioClip::new("bad_rate", 4_000, 1, vec![0; 8]), Err(MediaError::InvalidSampleRate));
        assert_eq!(AudioClip::new("bad_ch", 16_000, 3, vec![0; 9]), Err(MediaError::InvalidChannels));
        assert_eq!(AudioClip::new("empty", 16_000, 1, Vec::new()), Err(MediaError::InvalidDuration));
        assert_eq!(AudioClip::new("odd_stereo", 16_000, 2, vec![0; 3]), Err(MediaError::InvalidDuration));
        assert_eq!(AudioClip::synthesize_tone("zero_dur", 440, 0, 16_000, 0.5), Err(MediaError::InvalidDuration));
        assert_eq!(AudioClip::synthesize_tone("zero_freq", 0, 50, 16_000, 0.5), Err(MediaError::InvalidPitch));
        assert_eq!(AudioClip::synthesize_tone("bad_amp", 440, 50, 16_000, 1.5), Err(MediaError::InvalidGain));
        assert_eq!(AudioClip::synthesize_tone("nan_amp", 440, 50, 16_000, f32::NAN), Err(MediaError::InvalidGain));

        // Malformed / truncated / oversized WAV rejections.
        assert_eq!(AudioClip::from_wav_bytes("short", b"RIFF"), Err(AssetError::InvalidFormat));
        assert_eq!(AudioClip::from_wav_bytes("magic", b"OggS12345678"), Err(AssetError::InvalidFormat));
        assert_eq!(AudioClip::from_wav_bytes("truncated", &wav[..wav.len() - 4]), Err(AssetError::InvalidFormat));

        let mut float_fmt = wav.clone();
        float_fmt[20..22].copy_from_slice(&3u16.to_le_bytes()); // IEEE float instead of PCM=1
        assert_eq!(AudioClip::from_wav_bytes("float", &float_fmt), Err(AssetError::InvalidFormat));

        let mut eight_bit = wav.clone();
        eight_bit[34..36].copy_from_slice(&8u16.to_le_bytes());
        assert_eq!(AudioClip::from_wav_bytes("8bit", &eight_bit), Err(AssetError::InvalidFormat));

        let oversized = vec![0u8; crate::MAX_WAV_BYTES + 1];
        assert_eq!(
            AudioClip::from_wav_bytes("huge", &oversized),
            Err(AssetError::Oversized { bytes: crate::MAX_WAV_BYTES + 1, max_bytes: crate::MAX_WAV_BYTES })
        );
    }

    #[test]
    fn multi_bus_gain_mute_propagation_and_stop_controls() {
        let (store, clip) = make_store_with_tone("sfx", 440, 500);
        let mut mixer = AudioMixer::new(8).expect("mixer");
        assert_eq!(AudioMixer::new(0), Err(MediaError::InvalidCapacity));
        assert_eq!(
            mixer.define_bus(BUS_SFX, BusConfig { gain: -0.1, muted: false, max_voices: 4 }),
            Err(MediaError::InvalidGain)
        );
        assert_eq!(
            mixer.define_bus(BUS_SFX, BusConfig { gain: 1.0, muted: false, max_voices: 0 }),
            Err(MediaError::InvalidCapacity)
        );

        mixer.define_bus(BUS_SFX, BusConfig { gain: 0.8, muted: false, max_voices: 4 }).expect("sfx");
        mixer.define_bus(BUS_BGM, BusConfig { gain: 0.5, muted: false, max_voices: 4 }).expect("bgm");

        let mut backend = RecordingAudioBackend::new(true);
        let v1 = match mixer.play(clip, AudioPlayParams::oneshot(BUS_SFX).with_gain(0.5), 1, &store, &mut backend) {
            AudioDecision::Played(id) => id,
            other => panic!("expected Played, got {other:?}"),
        };
        let v2 = match mixer.play(clip, AudioPlayParams::looping(BUS_BGM), 1, &store, &mut backend) {
            AudioDecision::Played(id) => id,
            other => panic!("expected Played, got {other:?}"),
        };
        let v3 = match mixer.play(clip, AudioPlayParams::oneshot(BUS_SFX), 1, &store, &mut backend) {
            AudioDecision::Played(id) => id,
            other => panic!("expected Played, got {other:?}"),
        };

        assert_eq!(mixer.active_voices(), 3);
        assert_eq!(mixer.bus_active_voices(BUS_SFX), 2);
        assert_eq!(mixer.bus_active_voices(BUS_BGM), 1);

        backend.ops.clear();
        mixer.set_master_gain(0.5, 2, &mut backend).expect("master gain");
        assert_eq!(backend.ops.len(), 3);
        match (&backend.ops[0], &backend.ops[1], &backend.ops[2]) {
            (
                RecordedBackendOp::UpdateGain { voice: id1, effective_gain: g1 },
                RecordedBackendOp::UpdateGain { voice: id2, effective_gain: g2 },
                RecordedBackendOp::UpdateGain { voice: id3, effective_gain: g3 },
            ) => {
                assert_eq!((*id1, *id2, *id3), (v1, v2, v3));
                assert_approx(*g1, 0.5 * 0.8 * 0.5, 1e-6);
                assert_approx(*g2, 0.5 * 0.5 * 1.0, 1e-6);
                assert_approx(*g3, 0.5 * 0.8 * 1.0, 1e-6);
            }
            other => panic!("unexpected ops: {other:?}"),
        }

        // Mute SFX bus -> only SFX voices drop to 0.0.
        backend.ops.clear();
        mixer.set_bus_muted(BUS_SFX, true, 3, &mut backend).expect("mute sfx");
        assert_eq!(backend.ops.len(), 2);
        for op in &backend.ops {
            match op {
                RecordedBackendOp::UpdateGain { voice, effective_gain } => {
                    assert!(*voice == v1 || *voice == v3);
                    assert_approx(*effective_gain, 0.0, 1e-6);
                }
                other => panic!("unexpected op: {other:?}"),
            }
        }

        // Master mute silences all voices; unmuting restores non-muted bus.
        backend.ops.clear();
        mixer.set_master_muted(true, 4, &mut backend);
        assert_eq!(backend.ops.len(), 3);
        mixer.set_master_muted(false, 5, &mut backend);
        mixer.set_bus_muted(BUS_SFX, false, 6, &mut backend).expect("unmute sfx");
        mixer.set_bus_gain(BUS_BGM, 1.0, 7, &mut backend).expect("bgm gain");
        assert_eq!(mixer.set_bus_gain(AudioBusId(99), 0.5, 7, &mut backend), Err(MediaError::BusNotFound));
        assert_eq!(mixer.set_bus_gain(BUS_BGM, -1.0, 7, &mut backend), Err(MediaError::InvalidGain));

        // Explicit stop_voice, stop_bus, stop_all.
        mixer.stop_voice(v1, 8, &mut backend).expect("stop v1");
        assert_eq!(mixer.stop_voice(v1, 8, &mut backend), Err(MediaError::VoiceNotFound));
        assert_eq!(mixer.stop_bus(BUS_SFX, 9, &mut backend), 1);
        assert_eq!(mixer.bus_active_voices(BUS_SFX), 0);
        assert_eq!(mixer.stop_all(10, &mut backend), 1);
        assert_eq!(mixer.active_voices(), 0);

        let events = mixer.drain_events();
        assert!(events.iter().any(|e| matches!(
            *e,
            AudioEvent::Stopped { voice, reason: StopReason::ExplicitVoice, .. } if voice == v1
        )));
        assert!(events.iter().any(|e| matches!(
            *e,
            AudioEvent::Stopped { voice, reason: StopReason::BusStopped, .. } if voice == v3
        )));
        assert!(events.iter().any(|e| matches!(
            *e,
            AudioEvent::Stopped { voice, reason: StopReason::StopAll, .. } if voice == v2
        )));
    }

    #[test]
    fn duplicate_trigger_cooldown_suppression() {
        let (store, clip) = make_store_with_tone("hit", 330, 100);
        let mut mixer = AudioMixer::new(8).expect("mixer");
        mixer.define_bus(BUS_SFX, BusConfig::default()).expect("sfx");
        let mut backend = RecordingAudioBackend::new(true);

        let params = AudioPlayParams::oneshot(BUS_SFX).with_dedup(42, 5);
        assert!(matches!(mixer.play(clip, params, 10, &store, &mut backend), AudioDecision::Played(_)));
        assert_eq!(
            mixer.play(clip, params, 12, &store, &mut backend),
            AudioDecision::SuppressedDuplicate { dedup_key: 42 }
        );
        assert_eq!(
            mixer.play(clip, params, 14, &store, &mut backend),
            AudioDecision::SuppressedDuplicate { dedup_key: 42 }
        );
        // Different dedup key is unaffected.
        let other_key = AudioPlayParams::oneshot(BUS_SFX).with_dedup(99, 5);
        assert!(matches!(mixer.play(clip, other_key, 14, &store, &mut backend), AudioDecision::Played(_)));
        // Exact cooldown elapsed (15 - 10 == 5) plays again.
        assert!(matches!(mixer.play(clip, params, 15, &store, &mut backend), AudioDecision::Played(_)));

        let status = mixer.status(&backend);
        assert_eq!(status.event_triggered, 5);
        assert_eq!(status.scheduled_voice, 3);
        assert_eq!(status.suppressed_total, 2);

        let events = mixer.drain_events();
        let suppressed_events =
            events.iter().filter(|e| matches!(**e, AudioEvent::SuppressedDuplicate { dedup_key: 42, .. })).count();
        assert_eq!(suppressed_events, 2);
    }

    #[test]
    fn voice_cap_priority_stealing_per_bus_and_global() {
        let (store, clip) = make_store_with_tone("shot", 520, 500);
        let mut mixer = AudioMixer::new(3).expect("mixer");
        mixer.define_bus(BUS_SFX, BusConfig { gain: 1.0, muted: false, max_voices: 2 }).expect("sfx");
        mixer.define_bus(BUS_BGM, BusConfig { gain: 1.0, muted: false, max_voices: 2 }).expect("bgm");
        let mut backend = RecordingAudioBackend::new(true);

        let v1 = match mixer.play(clip, AudioPlayParams::oneshot(BUS_SFX).with_priority(10), 1, &store, &mut backend) {
            AudioDecision::Played(id) => id,
            other => panic!("unexpected: {other:?}"),
        };
        let v2 = match mixer.play(clip, AudioPlayParams::oneshot(BUS_SFX).with_priority(10), 2, &store, &mut backend) {
            AudioDecision::Played(id) => id,
            other => panic!("unexpected: {other:?}"),
        };

        // Lower and equal priority rejected at per-bus cap.
        assert_eq!(
            mixer.play(clip, AudioPlayParams::oneshot(BUS_SFX).with_priority(5), 3, &store, &mut backend),
            AudioDecision::RejectedVoiceCap
        );
        assert_eq!(
            mixer.play(clip, AudioPlayParams::oneshot(BUS_SFX).with_priority(10), 3, &store, &mut backend),
            AudioDecision::RejectedVoiceCap
        );

        // Higher priority steals lowest-priority oldest voice (v1, started at tick 1).
        let v3 = match mixer.play(clip, AudioPlayParams::oneshot(BUS_SFX).with_priority(20), 4, &store, &mut backend) {
            AudioDecision::Played(id) => id,
            other => panic!("unexpected: {other:?}"),
        };
        assert_eq!(mixer.bus_active_voices(BUS_SFX), 2);
        assert!(mixer.stop_voice(v1, 4, &mut backend).is_err());

        // Fill global cap (3) via BGM bus.
        let _v4 = match mixer.play(clip, AudioPlayParams::looping(BUS_BGM).with_priority(30), 5, &store, &mut backend) {
            AudioDecision::Played(id) => id,
            other => panic!("unexpected: {other:?}"),
        };
        assert_eq!(mixer.active_voices(), 3);

        // Global cap rejection for equal priority to lowest remaining voice (v2, prio 10).
        assert_eq!(
            mixer.play(clip, AudioPlayParams::looping(BUS_BGM).with_priority(10), 6, &store, &mut backend),
            AudioDecision::RejectedVoiceCap
        );

        // Global cap steal: prio 15 steals v2 (prio 10), keeping v3 (prio 20) and v4 (prio 30).
        let _v5 = match mixer.play(clip, AudioPlayParams::looping(BUS_BGM).with_priority(15), 7, &store, &mut backend) {
            AudioDecision::Played(id) => id,
            other => panic!("unexpected: {other:?}"),
        };
        assert_eq!(mixer.active_voices(), 3);
        assert!(mixer.stop_voice(v2, 7, &mut backend).is_err());
        assert!(mixer.stop_voice(v3, 8, &mut backend).is_ok());

        let status = mixer.status(&backend);
        assert_eq!(status.stolen_total, 2);
        assert_eq!(status.stopped_total, 3); // 2 stolen + 1 explicit v3 stop
    }

    #[test]
    fn fade_in_fade_out_and_bus_fade_transitions() {
        let (store, clip) = make_store_with_tone("pad", 220, 1_000);
        let mut mixer = AudioMixer::new(4).expect("mixer");
        mixer.define_bus(BUS_BGM, BusConfig { gain: 1.0, muted: false, max_voices: 4 }).expect("bgm");
        let mut backend = RecordingAudioBackend::new(true);

        // Fade-in starts at 0.0 and ramps to 1.0 over 100 ms.
        let v1 = match mixer.play(clip, AudioPlayParams::looping(BUS_BGM).with_fade_in(100), 1, &store, &mut backend) {
            AudioDecision::Played(id) => id,
            other => panic!("unexpected: {other:?}"),
        };
        match backend.ops.last() {
            Some(RecordedBackendOp::Start { effective_gain, .. }) => assert_approx(*effective_gain, 0.0, 1e-6),
            other => panic!("expected Start at 0.0, got {other:?}"),
        }

        backend.ops.clear();
        mixer.advance(50, 2, &store, &mut backend);
        match backend.ops.last() {
            Some(RecordedBackendOp::UpdateGain { voice, effective_gain }) => {
                assert_eq!(*voice, v1);
                assert_approx(*effective_gain, 0.5, 1e-5);
            }
            other => panic!("expected UpdateGain at 0.5, got {other:?}"),
        }

        backend.ops.clear();
        mixer.advance(50, 3, &store, &mut backend);
        match backend.ops.last() {
            Some(RecordedBackendOp::UpdateGain { voice, effective_gain }) => {
                assert_eq!(*voice, v1);
                assert_approx(*effective_gain, 1.0, 1e-5);
            }
            other => panic!("expected UpdateGain at 1.0, got {other:?}"),
        }

        // Bus fade from 1.0 -> 0.2 over 100 ms.
        assert_eq!(mixer.fade_bus(BUS_BGM, 0.2, 0, 4, &mut backend), Err(MediaError::InvalidDuration));
        assert_eq!(mixer.fade_bus(AudioBusId(99), 0.2, 100, 4, &mut backend), Err(MediaError::BusNotFound));
        mixer.fade_bus(BUS_BGM, 0.2, 100, 4, &mut backend).expect("fade bus");

        backend.ops.clear();
        mixer.advance(50, 5, &store, &mut backend);
        match backend.ops.last() {
            Some(RecordedBackendOp::UpdateGain { effective_gain, .. }) => assert_approx(*effective_gain, 0.6, 1e-5),
            other => panic!("expected UpdateGain at 0.6, got {other:?}"),
        }
        backend.ops.clear();
        mixer.advance(50, 6, &store, &mut backend);
        match backend.ops.last() {
            Some(RecordedBackendOp::UpdateGain { effective_gain, .. }) => assert_approx(*effective_gain, 0.2, 1e-5),
            other => panic!("expected UpdateGain at 0.2, got {other:?}"),
        }

        // Explicit set_bus_gain cancels an in-flight bus fade.
        mixer.fade_bus(BUS_BGM, 1.0, 100, 6, &mut backend).expect("start second fade");
        mixer.set_bus_gain(BUS_BGM, 0.2, 6, &mut backend).expect("override bus gain");
        backend.ops.clear();
        mixer.advance(50, 6, &store, &mut backend);
        assert!(backend.ops.is_empty());

        // Fade-out voice over 100 ms auto-stops on completion.
        assert_eq!(mixer.stop_voice_faded(v1, 0, 7, &mut backend), Err(MediaError::InvalidDuration));
        mixer.stop_voice_faded(v1, 100, 7, &mut backend).expect("fade out");

        backend.ops.clear();
        mixer.advance(50, 8, &store, &mut backend);
        assert_eq!(mixer.active_voices(), 1);
        match backend.ops.last() {
            Some(RecordedBackendOp::UpdateGain { effective_gain, .. }) => assert_approx(*effective_gain, 0.1, 1e-5),
            other => panic!("expected UpdateGain at 0.1, got {other:?}"),
        }

        backend.ops.clear();
        mixer.advance(50, 9, &store, &mut backend);
        assert_eq!(mixer.active_voices(), 0);
        assert!(matches!(backend.ops.last(), Some(RecordedBackendOp::Stop { voice }) if *voice == v1));
        let events = mixer.drain_events();
        assert!(events.iter().any(|e| matches!(
            *e,
            AudioEvent::Stopped { voice, reason: StopReason::ExplicitVoice, .. } if voice == v1
        )));
    }

    #[test]
    fn unloading_clip_retires_live_voices_on_advance() {
        let mut store = AssetStore::new(16).expect("store");
        let clip_a = AudioClip::synthesize_tone("a", 440, 500, 16_000, 0.5).expect("a");
        let clip_b = AudioClip::synthesize_tone("b", 660, 500, 16_000, 0.5).expect("b");
        let handle_a = store.insert_loaded("a", AssetKind::AudioClip, clip_a).expect("insert a");
        let handle_b = store.insert_loaded("b", AssetKind::AudioClip, clip_b).expect("insert b");

        let mut mixer = AudioMixer::new(4).expect("mixer");
        mixer.define_bus(BUS_SFX, BusConfig::default()).expect("sfx");
        let mut backend = RecordingAudioBackend::new(true);

        let va = match mixer.play(handle_a, AudioPlayParams::looping(BUS_SFX), 1, &store, &mut backend) {
            AudioDecision::Played(id) => id,
            other => panic!("unexpected: {other:?}"),
        };
        let vb = match mixer.play(handle_b, AudioPlayParams::looping(BUS_SFX), 1, &store, &mut backend) {
            AudioDecision::Played(id) => id,
            other => panic!("unexpected: {other:?}"),
        };

        store.unload(handle_a).expect("unload a");
        // Even dt_ms == 0 must retire voices backed by unloaded assets.
        mixer.advance(0, 2, &store, &mut backend);
        assert_eq!(mixer.active_voices(), 1);
        assert!(mixer.stop_voice(va, 2, &mut backend).is_err());
        assert!(mixer.stop_voice(vb, 3, &mut backend).is_ok());

        let events = mixer.drain_events();
        assert!(events.iter().any(|e| matches!(
            *e,
            AudioEvent::Stopped { voice, reason: StopReason::AssetUnloaded, .. } if voice == va
        )));
    }

    #[test]
    fn headless_null_backend_four_layer_truthfulness_vs_virtual_device() {
        let (store, clip) = make_store_with_tone("alarm", 440, 200);

        // Headless NullAudioBackend: layers 1, 2, 3 active, layer 4 strictly 0!
        let mut headless_mixer = AudioMixer::new(8).expect("mixer");
        headless_mixer.define_bus(BUS_SFX, BusConfig::default()).expect("sfx");
        let mut null_backend = NullAudioBackend::default();

        let decision = headless_mixer.play(clip, AudioPlayParams::oneshot(BUS_SFX), 1, &store, &mut null_backend);
        assert!(matches!(decision, AudioDecision::Played(_)));

        let pcm = headless_mixer.render_pcm_step(20, 16_000, &store).expect("render pcm");
        assert_eq!(pcm.len(), 320);
        let energy: i64 = pcm.iter().map(|&s| i64::from(s).abs()).sum();
        assert!(energy > 0, "offline PCM soft-mix must carry audible signal energy");

        let headless_status = headless_mixer.status(&null_backend);
        assert!(!headless_status.device_available);
        assert!(headless_status.degraded);
        assert_eq!(headless_status.event_triggered, 1);
        assert_eq!(headless_status.scheduled_voice, 1);
        assert_eq!(headless_status.rendered_pcm_frames, 320);
        assert_eq!(headless_status.device_output_voices, 0);

        let headless_events = headless_mixer.drain_events();
        assert!(matches!(
            headless_events.first(),
            Some(AudioEvent::Started { device_output: false, degraded_no_device: true, .. })
        ));

        // Contrast with device-available RecordingAudioBackend::new(true).
        let mut device_mixer = AudioMixer::new(8).expect("mixer");
        device_mixer.define_bus(BUS_SFX, BusConfig::default()).expect("sfx");
        let mut device_backend = RecordingAudioBackend::new(true);

        let decision2 = device_mixer.play(clip, AudioPlayParams::oneshot(BUS_SFX), 1, &store, &mut device_backend);
        assert!(matches!(decision2, AudioDecision::Played(_)));
        let device_pcm = device_mixer.render_pcm_step(20, 16_000, &store).expect("render device pcm");
        assert_eq!(device_pcm, pcm);

        let device_status = device_mixer.status(&device_backend);
        assert!(device_status.device_available);
        assert!(!device_status.degraded);
        assert_eq!(device_status.event_triggered, 1);
        assert_eq!(device_status.scheduled_voice, 1);
        assert_eq!(device_status.rendered_pcm_frames, 320);
        assert_eq!(device_status.device_output_voices, 1);

        let device_events = device_mixer.drain_events();
        assert!(matches!(
            device_events.first(),
            Some(AudioEvent::Started { device_output: true, degraded_no_device: false, .. })
        ));

        // Muting silences offline soft-mix output without losing frame accounting.
        headless_mixer.set_master_muted(true, 2, &mut null_backend);
        let muted_pcm = headless_mixer.render_pcm_step(10, 16_000, &store).expect("muted pcm");
        assert_eq!(muted_pcm.len(), 160);
        assert!(muted_pcm.iter().all(|&s| s == 0));
        assert_eq!(headless_mixer.status(&null_backend).rendered_pcm_frames, 480);
        assert_eq!(headless_mixer.status(&null_backend).device_output_voices, 0);

        // Edge cases on render_pcm_step.
        assert_eq!(headless_mixer.render_pcm_step(0, 16_000, &store).expect("zero dt"), Vec::<i16>::new());
        assert_eq!(headless_mixer.render_pcm_step(10, 4_000, &store), Err(MediaError::InvalidSampleRate));
    }

    #[test]
    fn reset_generation_clears_voices_dedup_and_bus_fades() {
        let (store, clip) = make_store_with_tone("ui", 880, 500);
        let mut mixer = AudioMixer::new(8).expect("mixer");
        mixer.define_bus(BUS_SFX, BusConfig::default()).expect("sfx");
        let mut backend = RecordingAudioBackend::new(true);

        let params = AudioPlayParams::looping(BUS_SFX).with_dedup(7, 100);
        assert!(matches!(mixer.play(clip, params, 10, &store, &mut backend), AudioDecision::Played(_)));
        assert_eq!(
            mixer.play(clip, params, 20, &store, &mut backend),
            AudioDecision::SuppressedDuplicate { dedup_key: 7 }
        );
        mixer.fade_bus(BUS_SFX, 0.1, 100, 20, &mut backend).expect("fade bus");

        mixer.reset_generation(25, &mut backend);
        assert_eq!(mixer.active_voices(), 0);

        let events = mixer.drain_events();
        assert!(events.iter().any(|e| matches!(*e, AudioEvent::Stopped { reason: StopReason::GenerationReset, .. })));

        // Cooldown was cleared by reset_generation, so dedup_key 7 immediately plays again.
        let v_after = match mixer.play(clip, params, 26, &store, &mut backend) {
            AudioDecision::Played(id) => id,
            other => panic!("expected Played after reset_generation, got {other:?}"),
        };
        // Bus fade was cleared, so advancing does not mutate bus gain away from 1.0.
        backend.ops.clear();
        mixer.advance(100, 27, &store, &mut backend);
        assert!(backend.ops.is_empty());
        assert_eq!(mixer.active_voices(), 1);
        assert!(mixer.stop_voice(v_after, 28, &mut backend).is_ok());
    }

    #[test]
    fn oneshot_finishes_looping_wraps_and_digest_is_deterministic() {
        let (store, clip) = make_store_with_tone("short", 440, 100);
        let run_sequence = || {
            let mut mixer = AudioMixer::new(8).expect("mixer");
            mixer.define_bus(BUS_SFX, BusConfig::default()).expect("sfx");
            let mut backend = NullAudioBackend::default();
            let oneshot = match mixer.play(clip, AudioPlayParams::oneshot(BUS_SFX), 1, &store, &mut backend) {
                AudioDecision::Played(id) => id,
                other => panic!("unexpected: {other:?}"),
            };
            let looped = match mixer.play(clip, AudioPlayParams::looping(BUS_SFX), 1, &store, &mut backend) {
                AudioDecision::Played(id) => id,
                other => panic!("unexpected: {other:?}"),
            };
            let _ = mixer.render_pcm_step(25, 16_000, &store).expect("pcm");
            mixer.advance(100, 2, &store, &mut backend);
            let events = mixer.drain_events();
            assert!(events.iter().any(|e| matches!(*e, AudioEvent::Finished { voice, .. } if voice == oneshot)));
            assert_eq!(mixer.active_voices(), 1);
            assert!(mixer.stop_voice(looped, 3, &mut backend).is_ok());
            assert_eq!(mixer.status(&backend).finished_total, 1);
            mixer.digest()
        };

        let d1 = run_sequence();
        let d2 = run_sequence();
        assert_eq!(d1, d2);
    }
}
