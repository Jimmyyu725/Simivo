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
        Ok(Self {
            anim_assets: AssetStore::new(asset_capacity)?,
            audio_assets: AssetStore::new(asset_capacity)?,
            animations: AnimationMixer::new(max_animations)?,
            audio: AudioMixer::new(max_voices)?,
        })
    }

    /// Drain queued synchronous asset events and poll completed async asset loads (up to
    /// `max_asset_completions` per store), advance animations and audio by `dt_ms`, sample
    /// blended properties, and drain audio events.
    pub fn step(
        &mut self,
        dt_ms: u32,
        sim_tick: u64,
        max_asset_completions: usize,
        backend: &mut dyn AudioBackend,
    ) -> Result<MediaStepOutput, MediaError> {
        let mut asset_events = self.anim_assets.drain_events();
        asset_events.extend(self.audio_assets.drain_events());
        asset_events.extend(self.anim_assets.poll_completions(max_asset_completions));
        asset_events.extend(self.audio_assets.poll_completions(max_asset_completions));

        let mut animation_events = Vec::new();
        self.animations.advance(dt_ms, sim_tick, &self.anim_assets, &mut animation_events)?;
        self.audio.advance(dt_ms, sim_tick, &self.audio_assets, backend);

        let sampled_properties = self.animations.sample(&self.anim_assets);
        let audio_events = self.audio.drain_events();

        Ok(MediaStepOutput { asset_events, animation_events, audio_events, sampled_properties })
    }

    /// Reset animation and audio state cleanly on generation switch without unloading
    /// persistent assets unless `unload_assets` is true.
    pub fn reset_generation(&mut self, sim_tick: u64, unload_assets: bool, backend: &mut dyn AudioBackend) {
        self.animations.reset_generation();
        self.audio.reset_generation(sim_tick, backend);
        if unload_assets {
            self.anim_assets.reset_generation();
            self.audio_assets.reset_generation();
        }
    }

    pub fn digest(&self) -> u64 {
        let mut hasher = Hasher64::new();
        hasher.mix_u64(self.anim_assets.digest_with(|h, clip| h.mix_u64(clip.digest())));
        hasher.mix_u64(self.audio_assets.digest_with(|h, clip| h.mix_u64(clip.digest())));
        hasher.mix_u64(self.animations.digest());
        hasher.mix_u64(self.audio.digest());
        hasher.finish()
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
    let clip = AudioClip::synthesize_tone(name, spec.freq_hz, spec.duration_ms, spec.sample_rate, spec.amplitude)?;
    Ok(clip.to_wav_bytes())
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
    if duration_ms < 2 {
        return Err(MediaError::InvalidDuration);
    }
    if !(1..duration_ms).contains(&peak_time_ms) {
        return Err(MediaError::InvalidMarkerTime);
    }
    if !peak_value.is_finite() {
        return Err(MediaError::NonFiniteValue);
    }

    let clip = AnimationClip {
        name: name.into(),
        duration_ms,
        curves: vec![AnimationCurve {
            target,
            interpolation: Interpolation::SmoothStep,
            keyframes: vec![
                Keyframe { time_ms: 0, value: 0.0 },
                Keyframe { time_ms: peak_time_ms, value: peak_value },
                Keyframe { time_ms: duration_ms, value: 0.0 },
            ],
        }],
        markers: vec![AnimationMarker { time_ms: peak_time_ms, event_id: peak_event_id, tag: "peak".into() }],
    };
    clip.validate()?;
    Ok(clip)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::animation::{AnimPlayConfig, AnimPlaybackState};
    use crate::asset::{AssetError, AssetKind, LoadState};
    use crate::audio::{AudioBusId, AudioDecision, AudioPlayParams, BusConfig, NullAudioBackend};
    use std::time::Duration;

    struct CoordinatedDigests {
        after_load: u64,
        before_reset: u64,
        after_first_reset: u64,
        after_second_reset: u64,
    }

    fn run_coordinated_media_scenario() -> CoordinatedDigests {
        let mut runtime = MediaRuntime::new(16, 16, 8).expect("create media runtime");
        let sfx_bus = AudioBusId(1);
        runtime.audio.define_bus(sfx_bus, BusConfig::default()).expect("define sfx bus");
        let mut backend = NullAudioBackend::default();

        let target = PropertyTarget(1);
        let peak_event_id = 7;
        let tone_spec = ProceduralToneSpec { freq_hz: 440, duration_ms: 100, sample_rate: 16_000, amplitude: 0.5 };
        let wav_bytes = build_procedural_wav("ping", tone_spec).expect("build procedural wav");

        let anim_handle = runtime
            .anim_assets
            .load_async("anim/pulse", AssetKind::AnimationClip, move || {
                build_pulse_clip("pulse", target, 100, 40, 1.0, peak_event_id).map_err(|_| AssetError::DecodeError)
            })
            .expect("queue async pulse clip");
        let audio_handle = runtime
            .audio_assets
            .load_async("audio/ping.wav", AssetKind::AudioClip, move || AudioClip::from_wav_bytes("ping", &wav_bytes))
            .expect("queue async wav clip");

        let mut seen_anim_loaded = false;
        let mut seen_audio_loaded = false;
        for _ in 0..500 {
            let out = runtime.step(0, 0, 8, &mut backend).expect("poll step");
            for ev in &out.asset_events {
                if matches!(ev, AssetEvent::Loaded { id, kind: AssetKind::AnimationClip, .. } if *id == anim_handle.id())
                {
                    seen_anim_loaded = true;
                }
                if matches!(ev, AssetEvent::Loaded { id, kind: AssetKind::AudioClip, .. } if *id == audio_handle.id()) {
                    seen_audio_loaded = true;
                }
            }
            if runtime.anim_assets.state(anim_handle) == LoadState::Loaded
                && runtime.audio_assets.state(audio_handle) == LoadState::Loaded
            {
                break;
            }
            std::thread::sleep(Duration::from_millis(2));
        }

        assert!(seen_anim_loaded, "expected async Loaded event for animation clip");
        assert!(seen_audio_loaded, "expected async Loaded event for audio clip");
        assert_eq!(runtime.anim_assets.state(anim_handle), LoadState::Loaded);
        assert_eq!(runtime.audio_assets.state(audio_handle), LoadState::Loaded);

        let after_load = runtime.digest();
        let anim_epoch_before = runtime.anim_assets.stats().generation_epoch;
        let audio_epoch_before = runtime.audio_assets.stats().generation_epoch;

        let anim_inst = runtime
            .animations
            .play(anim_handle, AnimPlayConfig::default(), &runtime.anim_assets)
            .expect("play pulse animation");

        let mut triggered_voice = None;
        let mut observed_audio_events = Vec::new();
        let mut peak_sample = None;

        for sim_tick in 1..=8u64 {
            let out = runtime.step(20, sim_tick, 8, &mut backend).expect("fixed 20ms step");
            observed_audio_events.extend(out.audio_events);

            if sim_tick == 1 {
                assert!(out.animation_events.is_empty());
                let mid = out.sampled_properties.get(&target).copied().expect("sampled value at 20ms");
                assert!((mid - 0.5).abs() < 1e-5, "expected smoothstep midpoint ~0.5, got {mid}");
            } else if sim_tick == 2 {
                assert_eq!(out.animation_events.len(), 1);
                let fired = out.animation_events[0];
                assert_eq!(fired.instance, anim_inst);
                assert_eq!(fired.clip, anim_handle.id());
                assert_eq!(fired.event_id, peak_event_id);
                assert_eq!(fired.clip_time_ms, 40);
                assert_eq!(fired.sim_tick, 2);

                peak_sample = out.sampled_properties.get(&target).copied();
                let decision = runtime.audio.play(
                    audio_handle,
                    AudioPlayParams::oneshot(sfx_bus),
                    sim_tick,
                    &runtime.audio_assets,
                    &mut backend,
                );
                let AudioDecision::Played(voice_id) = decision else {
                    panic!("expected AudioDecision::Played, got {decision:?}");
                };
                triggered_voice = Some(voice_id);

                // Verify 4-layer AudioStatus immediately after scheduling on NullAudioBackend.
                let status_before_pcm = runtime.audio.status(&backend);
                assert!(!status_before_pcm.device_available);
                assert!(status_before_pcm.degraded);
                assert_eq!(status_before_pcm.active_voices, 1);
                assert_eq!(status_before_pcm.event_triggered, 1);
                assert_eq!(status_before_pcm.scheduled_voice, 1);
                assert_eq!(status_before_pcm.rendered_pcm_frames, 0);
                assert_eq!(status_before_pcm.device_output_voices, 0);

                // Render one 20 ms offline PCM buffer (320 frames at 16 kHz) to verify Layer 3.
                let pcm = runtime
                    .audio
                    .render_pcm_step(20, tone_spec.sample_rate, &runtime.audio_assets)
                    .expect("render offline pcm step");
                assert_eq!(pcm.len(), 320);
                assert!(pcm.iter().any(|&sample| sample != 0));

                let status_after_pcm = runtime.audio.status(&backend);
                assert!(!status_after_pcm.device_available);
                assert!(status_after_pcm.degraded);
                assert_eq!(status_after_pcm.event_triggered, 1);
                assert_eq!(status_after_pcm.scheduled_voice, 1);
                assert_eq!(status_after_pcm.rendered_pcm_frames, 320);
                assert_eq!(status_after_pcm.device_output_voices, 0);
            } else {
                assert!(out.animation_events.is_empty());
            }
        }

        let peak = peak_sample.expect("peak sample captured at 40ms");
        assert!((peak - 1.0).abs() < 1e-5, "expected peak value 1.0, got {peak}");

        let voice_id = triggered_voice.expect("animation marker should trigger audio");
        assert!(observed_audio_events.iter().any(|ev| matches!(
            ev,
            AudioEvent::Started {
                voice,
                bus,
                clip,
                tick: 2,
                device_output: false,
                degraded_no_device: true,
                ..
            } if *voice == voice_id && *bus == sfx_bus && *clip == audio_handle.id()
        )));
        assert!(observed_audio_events.iter().any(|ev| matches!(
            ev,
            AudioEvent::Finished { voice, bus, .. } if *voice == voice_id && *bus == sfx_bus
        )));

        let status_after_finish = runtime.audio.status(&backend);
        assert_eq!(status_after_finish.active_voices, 0);
        assert_eq!(status_after_finish.finished_total, 1);
        assert_eq!(status_after_finish.device_output_voices, 0);

        // Start a looping animation and looping voice so reset_generation clears live playback too.
        let loop_anim = runtime
            .animations
            .play(anim_handle, AnimPlayConfig::looping(), &runtime.anim_assets)
            .expect("play looping animation");
        assert_eq!(runtime.animations.instance_state(loop_anim), Some(AnimPlaybackState::Playing));
        let loop_decision =
            runtime.audio.play(audio_handle, AudioPlayParams::looping(sfx_bus), 9, &runtime.audio_assets, &mut backend);
        assert!(matches!(loop_decision, AudioDecision::Played(_)));
        assert_eq!(runtime.audio.active_voices(), 1);

        let before_reset = runtime.digest();
        assert_ne!(before_reset, after_load);

        runtime.reset_generation(10, true, &mut backend);
        assert_eq!(runtime.animations.active_count(), 0);
        assert_eq!(runtime.audio.active_voices(), 0);
        assert_eq!(runtime.anim_assets.state(anim_handle), LoadState::Unloaded);
        assert_eq!(runtime.audio_assets.state(audio_handle), LoadState::Unloaded);
        assert_eq!(runtime.anim_assets.stats().loaded, 0);
        assert_eq!(runtime.audio_assets.stats().loaded, 0);
        assert!(runtime.anim_assets.get(anim_handle).is_err());
        assert!(runtime.audio_assets.get(audio_handle).is_err());
        assert_eq!(runtime.anim_assets.stats().generation_epoch, anim_epoch_before + 1);
        assert_eq!(runtime.audio_assets.stats().generation_epoch, audio_epoch_before + 1);

        let after_first_reset = runtime.digest();
        assert_ne!(after_first_reset, before_reset);

        runtime.reset_generation(11, true, &mut backend);
        assert_eq!(runtime.anim_assets.stats().generation_epoch, anim_epoch_before + 2);
        assert_eq!(runtime.audio_assets.stats().generation_epoch, audio_epoch_before + 2);

        let after_second_reset = runtime.digest();
        assert_ne!(after_second_reset, after_first_reset);

        CoordinatedDigests { after_load, before_reset, after_first_reset, after_second_reset }
    }

    #[test]
    fn procedural_wav_and_pulse_clip_roundtrip_and_validation() {
        let spec = ProceduralToneSpec { freq_hz: 440, duration_ms: 100, sample_rate: 16_000, amplitude: 0.5 };
        let wav_bytes = build_procedural_wav("tone", spec).expect("valid procedural wav");
        let wav_bytes_repeat = build_procedural_wav("tone", spec).expect("deterministic procedural wav");
        assert_eq!(wav_bytes, wav_bytes_repeat);
        assert!(wav_bytes.len() > 44);
        assert_eq!(&wav_bytes[0..4], b"RIFF");
        assert_eq!(&wav_bytes[8..12], b"WAVE");

        let direct =
            AudioClip::synthesize_tone("tone", spec.freq_hz, spec.duration_ms, spec.sample_rate, spec.amplitude)
                .expect("direct synthesized clip");
        let decoded = AudioClip::from_wav_bytes("tone", &wav_bytes).expect("lossless wav decode");
        assert_eq!(decoded.name, "tone");
        assert_eq!(decoded.sample_rate, spec.sample_rate);
        assert_eq!(decoded.channels, 1);
        assert_eq!(decoded.duration_ms, spec.duration_ms);
        assert_eq!(decoded.samples, direct.samples);
        assert_eq!(decoded, direct);
        assert_eq!(decoded.digest(), direct.digest());
        assert_eq!(decoded.to_wav_bytes(), wav_bytes);
        assert!(decoded.samples.iter().any(|&sample| sample != 0));

        assert_eq!(
            build_procedural_wav("zero_dur", ProceduralToneSpec { duration_ms: 0, ..spec }),
            Err(MediaError::InvalidDuration)
        );
        assert_eq!(
            build_procedural_wav("bad_rate", ProceduralToneSpec { sample_rate: 100, ..spec }),
            Err(MediaError::InvalidSampleRate)
        );
        assert!(build_procedural_wav("nan_amp", ProceduralToneSpec { amplitude: f32::NAN, ..spec }).is_err());

        let target = PropertyTarget(42);
        let clip = build_pulse_clip("recoil", target, 100, 40, 2.5, 99).expect("valid pulse clip");
        assert_eq!(clip.name, "recoil");
        assert_eq!(clip.duration_ms, 100);
        assert_eq!(clip.curves.len(), 1);
        assert_eq!(clip.curves[0].target, target);
        assert_eq!(clip.curves[0].interpolation, Interpolation::SmoothStep);
        assert_eq!(clip.curves[0].keyframes.len(), 3);
        assert_eq!(clip.curves[0].keyframes[0].time_ms, 0);
        assert!(clip.curves[0].keyframes[0].value.abs() < 1e-6);
        assert_eq!(clip.curves[0].keyframes[1].time_ms, 40);
        assert!((clip.curves[0].keyframes[1].value - 2.5).abs() < 1e-6);
        assert_eq!(clip.curves[0].keyframes[2].time_ms, 100);
        assert!(clip.curves[0].keyframes[2].value.abs() < 1e-6);
        assert_eq!(clip.markers, vec![AnimationMarker { time_ms: 40, event_id: 99, tag: "peak".into() }]);
        assert!(clip.curves[0].sample(0.0).abs() < 1e-6);
        assert!((clip.curves[0].sample(20.0) - 1.25).abs() < 1e-5);
        assert!((clip.curves[0].sample(40.0) - 2.5).abs() < 1e-6);
        assert!(clip.curves[0].sample(100.0).abs() < 1e-6);

        let min_clip = build_pulse_clip("min_pulse", target, 2, 1, -1.5, 1).expect("minimal valid pulse clip");
        assert_eq!(min_clip.duration_ms, 2);
        assert_eq!(min_clip.markers[0].time_ms, 1);

        assert_eq!(build_pulse_clip("d0", target, 0, 0, 1.0, 1), Err(MediaError::InvalidDuration));
        assert_eq!(build_pulse_clip("d1", target, 1, 0, 1.0, 1), Err(MediaError::InvalidDuration));
        assert_eq!(build_pulse_clip("p0", target, 100, 0, 1.0, 1), Err(MediaError::InvalidMarkerTime));
        assert_eq!(build_pulse_clip("peq", target, 100, 100, 1.0, 1), Err(MediaError::InvalidMarkerTime));
        assert_eq!(build_pulse_clip("pgt", target, 100, 120, 1.0, 1), Err(MediaError::InvalidMarkerTime));
        assert_eq!(build_pulse_clip("nan", target, 100, 50, f32::NAN, 1), Err(MediaError::NonFiniteValue));
        assert_eq!(build_pulse_clip("inf", target, 100, 50, f32::INFINITY, 1), Err(MediaError::NonFiniteValue));
        assert_eq!(build_pulse_clip("ninf", target, 100, 50, f32::NEG_INFINITY, 1), Err(MediaError::NonFiniteValue));
    }

    #[test]
    fn media_runtime_step_coordinates_assets_animations_and_headless_audio() {
        let first = run_coordinated_media_scenario();
        let second = run_coordinated_media_scenario();

        assert_eq!(first.after_load, second.after_load);
        assert_eq!(first.before_reset, second.before_reset);
        assert_eq!(first.after_first_reset, second.after_first_reset);
        assert_eq!(first.after_second_reset, second.after_second_reset);
    }

    #[test]
    fn media_runtime_capacity_validation_and_soft_reset_preserves_assets() {
        assert_eq!(MediaRuntime::new(0, 8, 8).err(), Some(MediaError::InvalidCapacity));
        assert_eq!(MediaRuntime::new(8, 0, 8).err(), Some(MediaError::InvalidCapacity));
        assert_eq!(MediaRuntime::new(8, 8, 0).err(), Some(MediaError::InvalidCapacity));

        let mut runtime = MediaRuntime::new(8, 8, 8).expect("create runtime");
        let bus = AudioBusId(1);
        runtime.audio.define_bus(bus, BusConfig::default()).expect("define bus");
        let mut backend = NullAudioBackend::default();

        let pulse = build_pulse_clip("pulse", PropertyTarget(3), 80, 40, 1.0, 11).expect("build pulse");
        let tone = AudioClip::synthesize_tone("tone", 440, 80, 16_000, 0.4).expect("build tone");

        let anim_handle =
            runtime.anim_assets.insert_loaded("anim/sync_pulse", AssetKind::AnimationClip, pulse).expect("insert anim");
        let audio_handle =
            runtime.audio_assets.insert_loaded("audio/sync_tone", AssetKind::AudioClip, tone).expect("insert audio");

        // Synchronous store events are drained by MediaRuntime::step.
        let step_sync = runtime.step(0, 0, 4, &mut backend).expect("drain sync events");
        assert!(step_sync.asset_events.iter().any(
            |ev| matches!(ev, AssetEvent::Loaded { id, kind: AssetKind::AnimationClip, .. } if *id == anim_handle.id())
        ));
        assert!(step_sync.asset_events.iter().any(
            |ev| matches!(ev, AssetEvent::Loaded { id, kind: AssetKind::AudioClip, .. } if *id == audio_handle.id())
        ));

        let step_empty = runtime.step(0, 0, 4, &mut backend).expect("subsequent step has no stale events");
        assert!(step_empty.asset_events.is_empty());

        runtime
            .animations
            .play(anim_handle, AnimPlayConfig::looping(), &runtime.anim_assets)
            .expect("play looping anim");
        let played =
            runtime.audio.play(audio_handle, AudioPlayParams::looping(bus), 1, &runtime.audio_assets, &mut backend);
        assert!(matches!(played, AudioDecision::Played(_)));
        assert_eq!(runtime.animations.active_count(), 1);
        assert_eq!(runtime.audio.active_voices(), 1);

        let anim_epoch_before = runtime.anim_assets.stats().generation_epoch;
        let audio_epoch_before = runtime.audio_assets.stats().generation_epoch;

        // Soft reset clears playback while keeping loaded assets and epochs intact.
        runtime.reset_generation(2, false, &mut backend);
        assert_eq!(runtime.animations.active_count(), 0);
        assert_eq!(runtime.audio.active_voices(), 0);
        assert_eq!(runtime.anim_assets.state(anim_handle), LoadState::Loaded);
        assert_eq!(runtime.audio_assets.state(audio_handle), LoadState::Loaded);
        assert_eq!(runtime.anim_assets.stats().generation_epoch, anim_epoch_before);
        assert_eq!(runtime.audio_assets.stats().generation_epoch, audio_epoch_before);

        // Persistent handles remain immediately usable after soft reset.
        let replay_anim = runtime
            .animations
            .play(anim_handle, AnimPlayConfig::default(), &runtime.anim_assets)
            .expect("replay preserved anim");
        assert_eq!(runtime.animations.instance_state(replay_anim), Some(AnimPlaybackState::Playing));
        let replay_audio =
            runtime.audio.play(audio_handle, AudioPlayParams::oneshot(bus), 3, &runtime.audio_assets, &mut backend);
        assert!(matches!(replay_audio, AudioDecision::Played(_)));
    }
}
