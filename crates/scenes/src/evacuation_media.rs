//! Deterministic headless `simivo-media` feedback consumer for the non-combat
//! Evacuation & Rescue scenario.
//!
//! Pure simulation: zero wall-clock reads, zero audio hardware, fixed 20 ms step,
//! and strict 4-layer honest reporting via `NullAudioBackend`.

use crate::Metrics;
use serde::{Deserialize, Serialize};
use simivo_media::animation::{
    AnimInstanceId, AnimPlayConfig, AnimPlaybackState, AnimationClip, AnimationEventFired, PropertyTarget,
};
use simivo_media::asset::{AssetHandle, AssetKind};
use simivo_media::audio::{AudioBusId, AudioClip, AudioPlayParams, AudioStatus, BusConfig, NullAudioBackend};
use simivo_media::runtime::{MediaRuntime, ProceduralToneSpec, build_procedural_wav, build_pulse_clip};
use simivo_media::{Hasher64, MediaError};

/// Fixed simulation step duration in milliseconds (50 Hz).
pub const EVAC_MEDIA_STEP_MS: u32 = 20;
/// Offline software PCM mixing sample rate in Hz (`320` frames per 20 ms step).
pub const EVAC_MEDIA_SAMPLE_RATE: u32 = 16_000;

/// Audio bus for evacuation gameplay SFX (debris clearing, shelter alerts).
pub const BUS_SFX: AudioBusId = AudioBusId(1);
/// Audio bus for UI milestones (civilian rescue chimes).
pub const BUS_UI: AudioBusId = AudioBusId(2);
/// Audio bus for disaster ambience and aftershock rumbles.
pub const BUS_AMBIENCE: AudioBusId = AudioBusId(3);

/// Animation property target for emergency siren intensity pulses.
pub const PROP_SIREN_PULSE: PropertyTarget = PropertyTarget(1);
/// Animation property target for evacuation beacon sweep pulses.
pub const PROP_BEACON_SWEEP: PropertyTarget = PropertyTarget(2);

/// Animation marker event ID emitted at siren pulse peak.
pub const EVENT_SIREN_PEAK: u32 = 101;
/// Animation marker event ID emitted at beacon sweep peak.
pub const EVENT_BEACON_SWEEP_PEAK: u32 = 102;

/// Asset keys registered by [`EvacuationMediaFeedback`].
pub const KEY_SFX_ALARM: &str = "sfx/evac/alarm.wav";
pub const KEY_SFX_DEBRIS_CLEAR: &str = "sfx/evac/debris_clear.wav";
pub const KEY_SFX_AFTERSHOCK: &str = "sfx/evac/aftershock.wav";
pub const KEY_SFX_CHIME: &str = "sfx/evac/chime.wav";
pub const KEY_ANIM_SIREN_PULSE: &str = "anim/evac/siren_pulse";
pub const KEY_ANIM_BEACON_SWEEP: &str = "anim/evac/beacon_sweep";

const ASSET_CAPACITY: usize = 16;
const MAX_ANIMATIONS: usize = 16;
const MAX_VOICES: usize = 12;
const MAX_CONCURRENT_SIRENS: usize = 4;

const DEDUP_ALARM: u64 = 1_001;
const DEDUP_DEBRIS_CLEAR: u64 = 1_002;
const DEDUP_AFTERSHOCK: u64 = 1_003;
const DEDUP_CHIME: u64 = 1_004;

/// Active asset handles owned by [`EvacuationMediaFeedback`] for the current generation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EvacuationMediaHandles {
    pub alarm: AssetHandle<AudioClip>,
    pub debris_clear: AssetHandle<AudioClip>,
    pub aftershock: AssetHandle<AudioClip>,
    pub chime: AssetHandle<AudioClip>,
    pub siren_pulse: AssetHandle<AnimationClip>,
    pub beacon_sweep: AssetHandle<AnimationClip>,
}

/// Per-tick honest 4-layer media feedback summary returned by [`EvacuationMediaFeedback::step_from_metrics`].
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct EvacuationMediaStep {
    pub tick: u64,
    pub generation: u64,
    pub event_triggered: u64,
    pub scheduled_voice: u64,
    pub rendered_pcm_frames: u64,
    pub device_output_voices: u64,
    pub degraded: bool,
    pub anim_events: Vec<AnimationEventFired>,
    pub pcm_energy: u64,
    pub digest: u64,
}

/// End-of-run honest 4-layer `NullAudioBackend` report for black-box auditing (`--media-report`).
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct EvacuationMediaReport {
    pub scenario: String,
    pub step_ms: u32,
    pub sample_rate_hz: u32,
    pub backend: String,
    pub no_device: bool,
    pub degraded: bool,
    pub real_audio_playback: bool,
    pub event_triggered: u64,
    pub scheduled_voice: u64,
    pub rendered_pcm_frames: u64,
    pub device_output_voices: u64,
    pub suppressed_total: u64,
    pub stolen_total: u64,
    pub finished_total: u64,
    pub active_voices: usize,
    pub anim_events: u64,
    pub pcm_energy: u64,
    pub ticks: u64,
    pub generation: u64,
    pub digest: String,
}

/// Headless deterministic evacuation media feedback controller built directly on `simivo-media`.
pub struct EvacuationMediaFeedback {
    generation: u64,
    last_tick: u64,
    ticks_processed: u64,
    pcm_energy_total: u64,
    last_aftershock: bool,
    runtime: MediaRuntime,
    backend: NullAudioBackend,
    handles: EvacuationMediaHandles,
    beacon_instance: Option<AnimInstanceId>,
    siren_instances: Vec<AnimInstanceId>,
}

fn load_wav_asset(
    runtime: &mut MediaRuntime,
    key: &str,
    clip_name: &str,
    spec: ProceduralToneSpec,
) -> Result<AssetHandle<AudioClip>, MediaError> {
    let wav_bytes = build_procedural_wav(clip_name, spec)?;
    let clip = AudioClip::from_wav_bytes(clip_name, &wav_bytes).map_err(MediaError::AssetFailed)?;
    runtime.audio_assets.insert_loaded(key, AssetKind::AudioClip, clip)
}

fn register_evacuation_assets(runtime: &mut MediaRuntime) -> Result<EvacuationMediaHandles, MediaError> {
    let alarm = load_wav_asset(
        runtime,
        KEY_SFX_ALARM,
        "evac_alarm",
        ProceduralToneSpec { freq_hz: 880, duration_ms: 200, sample_rate: EVAC_MEDIA_SAMPLE_RATE, amplitude: 0.60 },
    )?;
    let debris_clear = load_wav_asset(
        runtime,
        KEY_SFX_DEBRIS_CLEAR,
        "evac_debris_clear",
        ProceduralToneSpec { freq_hz: 320, duration_ms: 180, sample_rate: EVAC_MEDIA_SAMPLE_RATE, amplitude: 0.55 },
    )?;
    let aftershock = load_wav_asset(
        runtime,
        KEY_SFX_AFTERSHOCK,
        "evac_aftershock",
        ProceduralToneSpec { freq_hz: 140, duration_ms: 260, sample_rate: EVAC_MEDIA_SAMPLE_RATE, amplitude: 0.70 },
    )?;
    let chime = load_wav_asset(
        runtime,
        KEY_SFX_CHIME,
        "evac_chime",
        ProceduralToneSpec { freq_hz: 660, duration_ms: 140, sample_rate: EVAC_MEDIA_SAMPLE_RATE, amplitude: 0.50 },
    )?;

    let siren_clip = build_pulse_clip("evac_siren_pulse", PROP_SIREN_PULSE, 160, 80, 1.0, EVENT_SIREN_PEAK)?;
    let siren_pulse = runtime.anim_assets.insert_loaded(KEY_ANIM_SIREN_PULSE, AssetKind::AnimationClip, siren_clip)?;

    let beacon_clip = build_pulse_clip("evac_beacon_sweep", PROP_BEACON_SWEEP, 200, 100, 0.8, EVENT_BEACON_SWEEP_PEAK)?;
    let beacon_sweep =
        runtime.anim_assets.insert_loaded(KEY_ANIM_BEACON_SWEEP, AssetKind::AnimationClip, beacon_clip)?;

    Ok(EvacuationMediaHandles { alarm, debris_clear, aftershock, chime, siren_pulse, beacon_sweep })
}

impl EvacuationMediaFeedback {
    /// Construct a deterministic headless evacuation media feedback controller for `generation`.
    pub fn new(generation: u64) -> Result<Self, MediaError> {
        let mut runtime = MediaRuntime::new(ASSET_CAPACITY, MAX_ANIMATIONS, MAX_VOICES)?;
        runtime.audio.define_bus(BUS_SFX, BusConfig { gain: 0.90, muted: false, max_voices: 8 })?;
        runtime.audio.define_bus(BUS_UI, BusConfig { gain: 0.85, muted: false, max_voices: 4 })?;
        runtime.audio.define_bus(BUS_AMBIENCE, BusConfig { gain: 0.65, muted: false, max_voices: 4 })?;

        let handles = register_evacuation_assets(&mut runtime)?;
        Ok(Self {
            generation,
            last_tick: 0,
            ticks_processed: 0,
            pcm_energy_total: 0,
            last_aftershock: false,
            runtime,
            backend: NullAudioBackend::default(),
            handles,
            beacon_instance: None,
            siren_instances: Vec::new(),
        })
    }

    fn reap_finished_sirens(&mut self) {
        self.siren_instances.retain(|&id| match self.runtime.animations.instance_state(id) {
            Some(AnimPlaybackState::Finished) => {
                let _ = self.runtime.animations.stop(id);
                false
            }
            Some(_) => true,
            None => false,
        });
    }

    fn trigger_siren_pulse(&mut self) {
        self.reap_finished_sirens();
        if self.siren_instances.len() < MAX_CONCURRENT_SIRENS
            && let Ok(id) = self.runtime.animations.play(
                self.handles.siren_pulse,
                AnimPlayConfig::default(),
                &self.runtime.anim_assets,
            )
        {
            self.siren_instances.push(id);
        }
    }

    /// Detect real evacuation gameplay transitions between `prev` and `curr`, trigger
    /// grouped audio & animation clips, advance `MediaRuntime` by one fixed 20 ms step,
    /// render offline software PCM frames, and return honest 4-layer metrics.
    pub fn step_from_metrics(&mut self, prev: &Metrics, curr: &Metrics) -> EvacuationMediaStep {
        let tick = curr.tick;

        if self.beacon_instance.is_none()
            && let Ok(id) = self.runtime.animations.play(
                self.handles.beacon_sweep,
                AnimPlayConfig::looping(),
                &self.runtime.anim_assets,
            )
        {
            self.beacon_instance = Some(id);
        }

        let aftershock_onset = curr.jam && (!prev.jam || !self.last_aftershock);
        let debris_cleared = curr.engaged[1] > prev.engaged[1];
        let newly_evacuated = curr.arrived > prev.arrived;
        let sheltering_spike = curr.queued > prev.queued;
        self.last_aftershock = curr.jam;

        if aftershock_onset {
            let _ = self.runtime.audio.play(
                self.handles.aftershock,
                AudioPlayParams::oneshot(BUS_AMBIENCE)
                    .with_gain(1.0)
                    .with_priority(220)
                    .with_dedup(DEDUP_AFTERSHOCK, 4),
                tick,
                &self.runtime.audio_assets,
                &mut self.backend,
            );
            let _ = self.runtime.audio.play(
                self.handles.alarm,
                AudioPlayParams::oneshot(BUS_SFX).with_gain(0.95).with_priority(200).with_dedup(DEDUP_ALARM, 4),
                tick,
                &self.runtime.audio_assets,
                &mut self.backend,
            );
            self.trigger_siren_pulse();
        }

        if debris_cleared {
            let _ = self.runtime.audio.play(
                self.handles.debris_clear,
                AudioPlayParams::oneshot(BUS_SFX).with_gain(0.85).with_priority(150).with_dedup(DEDUP_DEBRIS_CLEAR, 2),
                tick,
                &self.runtime.audio_assets,
                &mut self.backend,
            );
        }

        if newly_evacuated {
            let _ = self.runtime.audio.play(
                self.handles.chime,
                AudioPlayParams::oneshot(BUS_UI).with_gain(0.80).with_priority(120).with_dedup(DEDUP_CHIME, 2),
                tick,
                &self.runtime.audio_assets,
                &mut self.backend,
            );
        }

        if sheltering_spike {
            let _ = self.runtime.audio.play(
                self.handles.alarm,
                AudioPlayParams::oneshot(BUS_SFX).with_gain(0.75).with_priority(140).with_dedup(DEDUP_ALARM, 5),
                tick,
                &self.runtime.audio_assets,
                &mut self.backend,
            );
            self.trigger_siren_pulse();
        }

        let step_out = self
            .runtime
            .step(EVAC_MEDIA_STEP_MS, tick, 0, &mut self.backend)
            .expect("built-in evacuation media assets are valid");
        let pcm = self
            .runtime
            .audio
            .render_pcm_step(EVAC_MEDIA_STEP_MS, EVAC_MEDIA_SAMPLE_RATE, &self.runtime.audio_assets)
            .expect("valid evacuation PCM sample rate");
        self.reap_finished_sirens();

        let pcm_energy = pcm.iter().map(|&sample| i64::from(sample).unsigned_abs()).sum::<u64>();
        self.last_tick = tick;
        self.ticks_processed = self.ticks_processed.saturating_add(1);
        self.pcm_energy_total = self.pcm_energy_total.saturating_add(pcm_energy);

        let status = self.audio_metrics();
        let digest = self.digest();

        EvacuationMediaStep {
            tick,
            generation: self.generation,
            event_triggered: status.event_triggered,
            scheduled_voice: status.scheduled_voice,
            rendered_pcm_frames: status.rendered_pcm_frames,
            device_output_voices: status.device_output_voices,
            degraded: status.degraded,
            anim_events: step_out.animation_events,
            pcm_energy,
            digest,
        }
    }

    /// Stop all active voices and animations, unload and invalidate all prior-generation
    /// asset handles, advance to `generation`, and re-register fresh handles for the new world.
    pub fn reset_for_generation(&mut self, generation: u64) {
        let reset_tick = self.last_tick.saturating_add(1);
        self.runtime.reset_generation(reset_tick, true, &mut self.backend);
        let _ = self.runtime.audio.drain_events();
        let _ = self.runtime.anim_assets.drain_events();
        let _ = self.runtime.audio_assets.drain_events();
        self.beacon_instance = None;
        self.siren_instances.clear();
        self.last_aftershock = false;
        self.last_tick = 0;
        self.generation = generation;
        self.handles =
            register_evacuation_assets(&mut self.runtime).expect("built-in evacuation media assets are valid");
    }

    /// Borrow the underlying generic `simivo-media` runtime.
    pub fn runtime(&self) -> &MediaRuntime {
        &self.runtime
    }

    /// Current 4-layer honest audio status against `NullAudioBackend`.
    pub fn audio_metrics(&self) -> AudioStatus {
        self.runtime.audio.status(&self.backend)
    }

    /// Current world generation bound to this media controller.
    pub const fn generation(&self) -> u64 {
        self.generation
    }

    /// Current generation's registered audio and animation asset handles.
    pub const fn handles(&self) -> EvacuationMediaHandles {
        self.handles
    }

    /// Deterministic 64-bit digest covering generation and full `MediaRuntime` state.
    pub fn digest(&self) -> u64 {
        let mut h = Hasher64::new();
        h.mix_u64(self.generation);
        h.mix_bool(self.last_aftershock);
        h.mix_u64(self.runtime.digest());
        h.finish()
    }

    /// Build a JSON-serializable 4-layer honest `NullAudioBackend` summary report.
    pub fn report(&self) -> EvacuationMediaReport {
        let status = self.audio_metrics();
        EvacuationMediaReport {
            scenario: "evacuation".to_string(),
            step_ms: EVAC_MEDIA_STEP_MS,
            sample_rate_hz: EVAC_MEDIA_SAMPLE_RATE,
            backend: "NullAudioBackend".to_string(),
            no_device: !status.device_available,
            degraded: status.degraded,
            real_audio_playback: false,
            event_triggered: status.event_triggered,
            scheduled_voice: status.scheduled_voice,
            rendered_pcm_frames: status.rendered_pcm_frames,
            device_output_voices: status.device_output_voices,
            suppressed_total: status.suppressed_total,
            stolen_total: status.stolen_total,
            finished_total: status.finished_total,
            active_voices: status.active_voices,
            anim_events: self.runtime.animations.events_emitted_total(),
            pcm_energy: self.pcm_energy_total,
            ticks: self.ticks_processed,
            generation: self.generation,
            digest: format!("{:016x}", self.digest()),
        }
    }
}
