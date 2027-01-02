//! Deterministic combat gameplay example: Tactical Skirmish / Battle Feedback.
//!
//! Exercises the exact same `simivo-media` public API as `evacuation_feedback` on a
//! contrasting combat workload: rapid-fire cooldown dedup, tight per-bus/global voice
//! stealing, variable-speed recoil, additive hit-flash layering, global pause/resume,
//! offline 16 kHz PCM soft-mixing, and clean generation reset.

#![forbid(unsafe_code)]

use simivo_media::MediaError;
use simivo_media::animation::{AnimPlayConfig, AnimationEventFired, BlendMode, PropertyTarget};
use simivo_media::asset::{AssetError, AssetEvent, AssetHandle, AssetKind, AssetStore, LoadState};
use simivo_media::audio::{
    AudioBusId, AudioClip, AudioDecision, AudioEvent, AudioPlayParams, AudioStatus, BusConfig, NullAudioBackend,
};
use simivo_media::runtime::{MediaRuntime, ProceduralToneSpec, build_procedural_wav, build_pulse_clip};
use std::collections::BTreeSet;
use std::time::Duration;

const FIXED_DT_MS: u32 = 20;
const TOTAL_TICKS: u64 = 60;
const SAMPLE_RATE_HZ: u32 = 16_000;
const FRAMES_PER_TICK: u64 = 320;

const BUS_SFX: AudioBusId = AudioBusId(1);
const BUS_ALERT: AudioBusId = AudioBusId(2);

const PROP_BARREL_RECOIL: PropertyTarget = PropertyTarget(10);
const PROP_SHIELD_GLOW: PropertyTarget = PropertyTarget(11);

const EVENT_CHAMBER_CYCLE: u32 = 201;
const EVENT_HIT_FLASH_PEAK: u32 = 202;
const EVENT_SHIELD_PULSE: u32 = 203;

const DEDUP_MUZZLE_BURST: u64 = 2_001;
const MUZZLE_COOLDOWN_TICKS: u64 = 3;

struct BattleRun {
    digest_after_load: u64,
    digest_before_reset: u64,
    digest_after_reset: u64,
    pcm: Vec<i16>,
    pcm_energy: u64,
    animation_events: Vec<AnimationEventFired>,
    audio_events: Vec<AudioEvent>,
    status_before_reset: AudioStatus,
    status_after_reset: AudioStatus,
    additive_peak_bits: u32,
    paused_anim_events: usize,
    post_resume_anim_events: usize,
    retired_unloaded: u64,
}

fn poll_all_loaded<T: Send + 'static>(store: &mut AssetStore<T>, handles: &[AssetHandle<T>]) {
    let mut loaded_ids = BTreeSet::new();
    for _ in 0..5_000 {
        for event in store.poll_completions(handles.len().max(1)) {
            if let AssetEvent::Loaded { id, .. } = event {
                loaded_ids.insert(id);
            }
        }
        if handles.iter().all(|&handle| store.state(handle) == LoadState::Loaded) && loaded_ids.len() == handles.len() {
            return;
        }
        std::thread::sleep(Duration::from_millis(1));
    }
    panic!("timed out waiting for async battle assets to load");
}

fn run_battle_scenario() -> Result<BattleRun, MediaError> {
    // Low global and SFX voice cap (3) explicitly exercises voice stealing under heavy fire.
    let mut runtime = MediaRuntime::new(16, 16, 3)?;
    runtime.audio.define_bus(BUS_SFX, BusConfig { gain: 0.95, muted: false, max_voices: 3 })?;
    runtime.audio.define_bus(BUS_ALERT, BusConfig { gain: 1.0, muted: false, max_voices: 2 })?;
    let mut backend = NullAudioBackend::default();

    let muzzle_wav = build_procedural_wav(
        "muzzle",
        ProceduralToneSpec { freq_hz: 320, duration_ms: 160, sample_rate: SAMPLE_RATE_HZ, amplitude: 0.55 },
    )?;
    let impact_wav = build_procedural_wav(
        "impact",
        ProceduralToneSpec { freq_hz: 150, duration_ms: 260, sample_rate: SAMPLE_RATE_HZ, amplitude: 0.70 },
    )?;
    let alarm_wav = build_procedural_wav(
        "alarm",
        ProceduralToneSpec { freq_hz: 960, duration_ms: 240, sample_rate: SAMPLE_RATE_HZ, amplitude: 0.65 },
    )?;

    let muzzle_audio = runtime.audio_assets.load_async("battle/muzzle.wav", AssetKind::AudioClip, move || {
        AudioClip::from_wav_bytes("muzzle", &muzzle_wav)
    })?;
    let impact_audio = runtime.audio_assets.load_async("battle/impact.wav", AssetKind::AudioClip, move || {
        AudioClip::from_wav_bytes("impact", &impact_wav)
    })?;
    let alarm_audio = runtime
        .audio_assets
        .load_async("battle/alarm.wav", AssetKind::AudioClip, move || AudioClip::from_wav_bytes("alarm", &alarm_wav))?;

    let recoil_clip = runtime.anim_assets.load_async("battle/recoil", AssetKind::AnimationClip, || {
        build_pulse_clip("recoil", PROP_BARREL_RECOIL, 120, 40, 1.0, EVENT_CHAMBER_CYCLE)
            .map_err(|_| AssetError::DecodeError)
    })?;
    let hit_flash_clip = runtime.anim_assets.load_async("battle/hit_flash", AssetKind::AnimationClip, || {
        build_pulse_clip("hit_flash", PROP_BARREL_RECOIL, 120, 40, 0.5, EVENT_HIT_FLASH_PEAK)
            .map_err(|_| AssetError::DecodeError)
    })?;
    let shield_clip = runtime.anim_assets.load_async("battle/shield_pulse", AssetKind::AnimationClip, || {
        build_pulse_clip("shield_pulse", PROP_SHIELD_GLOW, 200, 100, 0.9, EVENT_SHIELD_PULSE)
            .map_err(|_| AssetError::DecodeError)
    })?;

    let audio_handles = [muzzle_audio, impact_audio, alarm_audio];
    let anim_handles = [recoil_clip, hit_flash_clip, shield_clip];
    poll_all_loaded(&mut runtime.audio_assets, &audio_handles);
    poll_all_loaded(&mut runtime.anim_assets, &anim_handles);

    assert_eq!(runtime.audio_assets.drain_events().len(), 3);
    assert_eq!(runtime.anim_assets.drain_events().len(), 3);
    let digest_after_load = runtime.digest();

    let recoil_inst = runtime.animations.play(recoil_clip, AnimPlayConfig::looping(), &runtime.anim_assets)?;
    let _shield_inst = runtime.animations.play(shield_clip, AnimPlayConfig::looping(), &runtime.anim_assets)?;

    let mut all_pcm = Vec::with_capacity((TOTAL_TICKS * FRAMES_PER_TICK) as usize);
    let mut pcm_energy = 0u64;
    let mut all_anim_events = Vec::new();
    let mut all_audio_events = Vec::new();
    let mut additive_peak_value = 0.0f32;
    let mut recoil_time_at_pause = None;
    let mut paused_anim_events = 0usize;
    let mut post_resume_anim_events = 0usize;

    for tick in 1..=TOTAL_TICKS {
        // Phase 1: Rapid muzzle fire burst hits dedup cooldown suppression.
        if (1..=6).contains(&tick) {
            let decision = runtime.audio.play(
                muzzle_audio,
                AudioPlayParams::oneshot(BUS_SFX)
                    .with_gain(0.75)
                    .with_priority(40)
                    .with_dedup(DEDUP_MUZZLE_BURST, MUZZLE_COOLDOWN_TICKS),
                tick,
                &runtime.audio_assets,
                &mut backend,
            );
            if tick == 1 || tick == 4 {
                assert!(matches!(decision, AudioDecision::Played(_)));
            } else {
                assert_eq!(decision, AudioDecision::SuppressedDuplicate { dedup_key: DEDUP_MUZZLE_BURST });
            }
        }

        // Phase 2: Layer Additive hit-flash curve over Override recoil curve at loop boundary.
        if tick == 7 {
            runtime.animations.play(
                hit_flash_clip,
                AnimPlayConfig::default().with_blend(BlendMode::Additive).with_weight(0.8),
                &runtime.anim_assets,
            )?;
        }

        // Phase 3: Ramp recoil animation from 1.0x to 2.0x rapid-fire speed.
        if tick == 13 {
            runtime.animations.set_speed(recoil_inst, 2.0)?;
        }

        // Phase 4: Heavy impacts saturate SFX cap (3); high-priority impact & alarm steal voices.
        if tick == 18 {
            assert!(matches!(
                runtime.audio.play(
                    muzzle_audio,
                    AudioPlayParams::oneshot(BUS_SFX).with_priority(40),
                    tick,
                    &runtime.audio_assets,
                    &mut backend,
                ),
                AudioDecision::Played(_)
            ));
            assert!(matches!(
                runtime.audio.play(
                    impact_audio,
                    AudioPlayParams::oneshot(BUS_SFX).with_priority(70),
                    tick,
                    &runtime.audio_assets,
                    &mut backend,
                ),
                AudioDecision::Played(_)
            ));
            assert!(matches!(
                runtime.audio.play(
                    impact_audio,
                    AudioPlayParams::oneshot(BUS_SFX).with_priority(80),
                    tick,
                    &runtime.audio_assets,
                    &mut backend,
                ),
                AudioDecision::Played(_)
            ));
            // Lower priority than all active SFX voices is rejected at the cap.
            assert_eq!(
                runtime.audio.play(
                    muzzle_audio,
                    AudioPlayParams::oneshot(BUS_SFX).with_priority(30),
                    tick,
                    &runtime.audio_assets,
                    &mut backend,
                ),
                AudioDecision::RejectedVoiceCap
            );
            // Higher-priority heavy impact steals lowest-priority SFX voice (prio 40).
            assert!(matches!(
                runtime.audio.play(
                    impact_audio,
                    AudioPlayParams::oneshot(BUS_SFX).with_priority(120),
                    tick,
                    &runtime.audio_assets,
                    &mut backend,
                ),
                AudioDecision::Played(_)
            ));
            // Critical ALERT siren steals lowest-priority active voice globally (prio 70).
            assert!(matches!(
                runtime.audio.play(
                    alarm_audio,
                    AudioPlayParams::oneshot(BUS_ALERT).with_priority(240),
                    tick,
                    &runtime.audio_assets,
                    &mut backend,
                ),
                AudioDecision::Played(_)
            ));
        }

        // Phase 5: Global tactical pause emits zero animation events and freezes cursors.
        if tick == 34 {
            recoil_time_at_pause = runtime.animations.instance_time_ms(recoil_inst);
            runtime.animations.pause_all();
        }
        if tick == 40 {
            runtime.animations.resume_all();
        }

        // Phase 6: Follow-up suppressed burst and explicit unload of completed hit-flash clip.
        if tick == 45 || tick == 46 || tick == 48 {
            let decision = runtime.audio.play(
                muzzle_audio,
                AudioPlayParams::oneshot(BUS_SFX)
                    .with_gain(0.75)
                    .with_priority(50)
                    .with_dedup(DEDUP_MUZZLE_BURST, MUZZLE_COOLDOWN_TICKS),
                tick,
                &runtime.audio_assets,
                &mut backend,
            );
            if tick == 46 {
                assert_eq!(decision, AudioDecision::SuppressedDuplicate { dedup_key: DEDUP_MUZZLE_BURST });
            } else {
                assert!(matches!(decision, AudioDecision::Played(_)));
            }
        }
        if tick == 54 {
            runtime.anim_assets.unload(hit_flash_clip)?;
        }

        let step = runtime.step(FIXED_DT_MS, tick, 8, &mut backend)?;

        if tick == 8 {
            additive_peak_value =
                step.sampled_properties.get(&PROP_BARREL_RECOIL).copied().expect("recoil sample at additive peak");
            assert!(
                (additive_peak_value - 1.4).abs() < 1e-4,
                "expected Override(1.0) + Additive(0.5 * 0.8) = 1.4, got {additive_peak_value}"
            );
        }

        if (34..=39).contains(&tick) {
            paused_anim_events += step.animation_events.len();
            assert!(step.animation_events.is_empty(), "paused ticks must emit zero animation events");
            assert_eq!(runtime.animations.instance_time_ms(recoil_inst), recoil_time_at_pause);
        } else if tick >= 40 {
            post_resume_anim_events += step.animation_events.len();
        }

        let pcm = runtime.audio.render_pcm_step(FIXED_DT_MS, SAMPLE_RATE_HZ, &runtime.audio_assets)?;
        assert_eq!(pcm.len(), FRAMES_PER_TICK as usize);
        pcm_energy = pcm_energy.saturating_add(pcm.iter().map(|&sample| i64::from(sample).unsigned_abs()).sum::<u64>());
        all_pcm.extend_from_slice(&pcm);

        all_anim_events.extend(step.animation_events);
        all_audio_events.extend(step.audio_events);
    }

    all_audio_events.extend(runtime.audio.drain_events());
    let digest_before_reset = runtime.digest();
    let status_before_reset = runtime.audio.status(&backend);
    let retired_unloaded = runtime.animations.retired_unloaded_total();

    assert!(!status_before_reset.device_available);
    assert!(status_before_reset.degraded);
    assert_eq!(status_before_reset.device_output_voices, 0);
    assert_eq!(status_before_reset.rendered_pcm_frames, TOTAL_TICKS * FRAMES_PER_TICK);
    assert_eq!(status_before_reset.suppressed_total, 5);
    assert_eq!(status_before_reset.stolen_total, 2);
    assert!(status_before_reset.event_triggered > status_before_reset.scheduled_voice);
    assert!(pcm_energy > 0);
    assert_eq!(paused_anim_events, 0);
    assert!(post_resume_anim_events > 0);
    assert_eq!(retired_unloaded, 1);
    assert!(all_anim_events.iter().any(|ev| ev.event_id == EVENT_CHAMBER_CYCLE));
    assert!(all_anim_events.iter().any(|ev| ev.event_id == EVENT_HIT_FLASH_PEAK));
    assert!(all_anim_events.iter().any(|ev| ev.event_id == EVENT_SHIELD_PULSE));

    // Cleanly reset generation, stopping all animations/voices and unloading remaining assets.
    runtime.reset_generation(TOTAL_TICKS + 1, true, &mut backend);
    assert_eq!(runtime.animations.active_count(), 0);
    assert_eq!(runtime.audio.active_voices(), 0);
    assert_eq!(runtime.anim_assets.stats().loaded, 0);
    assert_eq!(runtime.audio_assets.stats().loaded, 0);
    for handle in anim_handles {
        assert_eq!(runtime.anim_assets.get(handle), Err(MediaError::StaleHandle));
    }
    for handle in audio_handles {
        assert_eq!(runtime.audio_assets.get(handle), Err(MediaError::StaleHandle));
    }

    let digest_after_reset = runtime.digest();
    let status_after_reset = runtime.audio.status(&backend);

    Ok(BattleRun {
        digest_after_load,
        digest_before_reset,
        digest_after_reset,
        pcm: all_pcm,
        pcm_energy,
        animation_events: all_anim_events,
        audio_events: all_audio_events,
        status_before_reset,
        status_after_reset,
        additive_peak_bits: additive_peak_value.to_bits(),
        paused_anim_events,
        post_resume_anim_events,
        retired_unloaded,
    })
}

fn main() -> Result<(), MediaError> {
    let first = run_battle_scenario()?;
    let second = run_battle_scenario()?;

    assert_eq!(first.digest_after_load, second.digest_after_load);
    assert_eq!(first.digest_before_reset, second.digest_before_reset);
    assert_eq!(first.digest_after_reset, second.digest_after_reset);
    assert_eq!(first.pcm, second.pcm);
    assert_eq!(first.pcm_energy, second.pcm_energy);
    assert_eq!(first.animation_events, second.animation_events);
    assert_eq!(first.audio_events, second.audio_events);
    assert_eq!(first.status_before_reset, second.status_before_reset);
    assert_eq!(first.status_after_reset, second.status_after_reset);
    assert_eq!(first.additive_peak_bits, second.additive_peak_bits);
    assert_eq!(first.paused_anim_events, second.paused_anim_events);
    assert_eq!(first.post_resume_anim_events, second.post_resume_anim_events);
    assert_eq!(first.retired_unloaded, second.retired_unloaded);

    println!(
        "battle_feedback ok: ticks={TOTAL_TICKS} digest_live=0x{:016x} digest_reset=0x{:016x} \
         anim_events={} resumed_events={} retired={} triggered={} scheduled={} suppressed={} stolen={} \
         pcm_frames={} pcm_energy={} device_output={} degraded={}",
        first.digest_before_reset,
        first.digest_after_reset,
        first.animation_events.len(),
        first.post_resume_anim_events,
        first.retired_unloaded,
        first.status_before_reset.event_triggered,
        first.status_before_reset.scheduled_voice,
        first.status_before_reset.suppressed_total,
        first.status_before_reset.stolen_total,
        first.status_before_reset.rendered_pcm_frames,
        first.pcm_energy,
        first.status_before_reset.device_output_voices,
        first.status_before_reset.degraded,
    );
    Ok(())
}
