//! Deterministic non-combat gameplay example: Disaster Evacuation & Rescue Feedback.
//!
//! Demonstrates `simivo-media`'s generic asset, animation, and headless-safe audio APIs
//! driving a 60-tick (20 ms fixed step = 1.2 s) evacuation and rescue scenario with zero
//! window, GPU, or OS audio device requirements.

#![forbid(unsafe_code)]

use simivo_media::MediaError;
use simivo_media::animation::{
    AnimPlayConfig, AnimationClip, AnimationCurve, AnimationEventFired, AnimationMarker, Interpolation, Keyframe,
    PropertyTarget,
};
use simivo_media::asset::{AssetError, AssetEvent, AssetHandle, AssetKind, AssetStore, LoadState};
use simivo_media::audio::{
    AudioBusId, AudioClip, AudioDecision, AudioEvent, AudioPlayParams, AudioStatus, BusConfig, NullAudioBackend,
    StopReason,
};
use simivo_media::runtime::{MediaRuntime, ProceduralToneSpec, build_procedural_wav, build_pulse_clip};
use std::collections::BTreeSet;
use std::time::Duration;

const FIXED_DT_MS: u32 = 20;
const TOTAL_TICKS: u64 = 60;
const SAMPLE_RATE_HZ: u32 = 16_000;
const FRAMES_PER_TICK: u64 = 320;

const BUS_ALERT: AudioBusId = AudioBusId(1);
const BUS_SFX: AudioBusId = AudioBusId(2);
const BUS_AMBIENT: AudioBusId = AudioBusId(3);

const PROP_BEACON_INTENSITY: PropertyTarget = PropertyTarget(1);
const PROP_SHELTER_STABILITY: PropertyTarget = PropertyTarget(2);
const PROP_DEBRIS_CLEAR_PROGRESS: PropertyTarget = PropertyTarget(3);

const EVENT_BEACON_SWEEP: u32 = 101;
const EVENT_AFTERSHOCK_PEAK: u32 = 102;
const EVENT_ESCORT_MILESTONE: u32 = 103;

const DEDUP_RESCUE_CHIME: u64 = 1_001;
const CHIME_COOLDOWN_TICKS: u64 = 6;

struct EvacuationRun {
    digest_after_load: u64,
    digest_before_reset: u64,
    digest_after_reset: u64,
    pcm: Vec<i16>,
    pcm_energy: u64,
    animation_events: Vec<AnimationEventFired>,
    audio_events: Vec<AudioEvent>,
    status_before_reset: AudioStatus,
    status_after_reset: AudioStatus,
    chimes_played: u64,
    chimes_suppressed: u64,
}

fn build_alert_flash_clip() -> Result<AnimationClip, AssetError> {
    let clip = AnimationClip {
        name: "alert_flash".into(),
        duration_ms: 160,
        curves: vec![
            AnimationCurve {
                target: PROP_BEACON_INTENSITY,
                interpolation: Interpolation::SmoothStep,
                keyframes: vec![
                    Keyframe { time_ms: 0, value: 0.2 },
                    Keyframe { time_ms: 80, value: 1.0 },
                    Keyframe { time_ms: 160, value: 0.2 },
                ],
            },
            AnimationCurve {
                target: PROP_SHELTER_STABILITY,
                interpolation: Interpolation::Linear,
                keyframes: vec![
                    Keyframe { time_ms: 0, value: 1.0 },
                    Keyframe { time_ms: 80, value: 0.4 },
                    Keyframe { time_ms: 160, value: 1.0 },
                ],
            },
        ],
        markers: vec![AnimationMarker { time_ms: 80, event_id: EVENT_AFTERSHOCK_PEAK, tag: "aftershock_peak".into() }],
    };
    clip.validate().map_err(|_| AssetError::DecodeError)?;
    Ok(clip)
}

fn build_clear_debris_clip() -> Result<AnimationClip, AssetError> {
    let clip = AnimationClip {
        name: "clear_debris".into(),
        duration_ms: 240,
        curves: vec![AnimationCurve {
            target: PROP_DEBRIS_CLEAR_PROGRESS,
            interpolation: Interpolation::Linear,
            keyframes: vec![Keyframe { time_ms: 0, value: 0.0 }, Keyframe { time_ms: 240, value: 1.0 }],
        }],
        markers: vec![
            AnimationMarker { time_ms: 60, event_id: EVENT_ESCORT_MILESTONE, tag: "corridor_1".into() },
            AnimationMarker { time_ms: 100, event_id: EVENT_ESCORT_MILESTONE, tag: "corridor_2".into() },
            AnimationMarker { time_ms: 220, event_id: EVENT_ESCORT_MILESTONE, tag: "corridor_clear".into() },
        ],
    };
    clip.validate().map_err(|_| AssetError::DecodeError)?;
    Ok(clip)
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
    panic!("timed out waiting for async evacuation assets to load");
}

fn run_evacuation_scenario() -> Result<EvacuationRun, MediaError> {
    let mut runtime = MediaRuntime::new(16, 16, 12)?;
    runtime.audio.define_bus(BUS_ALERT, BusConfig { gain: 1.0, muted: false, max_voices: 4 })?;
    runtime.audio.define_bus(BUS_SFX, BusConfig { gain: 0.9, muted: false, max_voices: 6 })?;
    runtime.audio.define_bus(BUS_AMBIENT, BusConfig { gain: 0.6, muted: false, max_voices: 4 })?;
    let mut backend = NullAudioBackend::default();

    let alarm_wav = build_procedural_wav(
        "alarm",
        ProceduralToneSpec { freq_hz: 880, duration_ms: 240, sample_rate: SAMPLE_RATE_HZ, amplitude: 0.65 },
    )?;
    let chime_wav = build_procedural_wav(
        "rescue_chime",
        ProceduralToneSpec { freq_hz: 660, duration_ms: 140, sample_rate: SAMPLE_RATE_HZ, amplitude: 0.55 },
    )?;
    let beacon_wav = build_procedural_wav(
        "beacon",
        ProceduralToneSpec { freq_hz: 220, duration_ms: 200, sample_rate: SAMPLE_RATE_HZ, amplitude: 0.35 },
    )?;

    let alarm_audio = runtime
        .audio_assets
        .load_async("evac/alarm.wav", AssetKind::AudioClip, move || AudioClip::from_wav_bytes("alarm", &alarm_wav))?;
    let chime_audio = runtime.audio_assets.load_async("evac/rescue_chime.wav", AssetKind::AudioClip, move || {
        AudioClip::from_wav_bytes("rescue_chime", &chime_wav)
    })?;
    let beacon_audio = runtime.audio_assets.load_async("evac/beacon.wav", AssetKind::AudioClip, move || {
        AudioClip::from_wav_bytes("beacon", &beacon_wav)
    })?;

    let beacon_anim_clip = runtime.anim_assets.load_async("evac/beacon_pulse", AssetKind::AnimationClip, || {
        build_pulse_clip("beacon_pulse", PROP_BEACON_INTENSITY, 200, 100, 0.8, EVENT_BEACON_SWEEP)
            .map_err(|_| AssetError::DecodeError)
    })?;
    let alert_anim_clip =
        runtime.anim_assets.load_async("evac/alert_flash", AssetKind::AnimationClip, build_alert_flash_clip)?;
    let clear_debris_clip =
        runtime.anim_assets.load_async("evac/clear_debris", AssetKind::AnimationClip, build_clear_debris_clip)?;

    let audio_handles = [alarm_audio, chime_audio, beacon_audio];
    let anim_handles = [beacon_anim_clip, alert_anim_clip, clear_debris_clip];
    poll_all_loaded(&mut runtime.audio_assets, &audio_handles);
    poll_all_loaded(&mut runtime.anim_assets, &anim_handles);

    assert_eq!(runtime.audio_assets.drain_events().len(), 3);
    assert_eq!(runtime.anim_assets.drain_events().len(), 3);
    let digest_after_load = runtime.digest();

    // Start ambient rescue beacon hum with smooth fade-in and looping beacon pulse animation.
    let beacon_inst = runtime.animations.play(beacon_anim_clip, AnimPlayConfig::looping(), &runtime.anim_assets)?;
    let beacon_voice = match runtime.audio.play(
        beacon_audio,
        AudioPlayParams::looping(BUS_AMBIENT).with_gain(0.7).with_priority(20).with_fade_in(100),
        0,
        &runtime.audio_assets,
        &mut backend,
    ) {
        AudioDecision::Played(voice) => voice,
        other => panic!("expected looping beacon voice to start, got {other:?}"),
    };

    let mut alert_inst = None;
    let mut all_pcm = Vec::with_capacity((TOTAL_TICKS * FRAMES_PER_TICK) as usize);
    let mut pcm_energy = 0u64;
    let mut all_anim_events = Vec::new();
    let mut all_audio_events = Vec::new();
    let mut chimes_played = 0u64;
    let mut chimes_suppressed = 0u64;

    for tick in 1..=TOTAL_TICKS {
        match tick {
            // Aftershock alert: crossfade beacon -> alert animation, fire siren, duck ambient bus.
            16 => {
                let transitioned = runtime.animations.crossfade(
                    beacon_inst,
                    alert_anim_clip,
                    AnimPlayConfig::looping(),
                    120,
                    &runtime.anim_assets,
                )?;
                alert_inst = Some(transitioned);
                let siren = runtime.audio.play(
                    alarm_audio,
                    AudioPlayParams::oneshot(BUS_ALERT).with_gain(1.0).with_priority(220),
                    tick,
                    &runtime.audio_assets,
                    &mut backend,
                );
                assert!(matches!(siren, AudioDecision::Played(_)));
                runtime.audio.fade_bus(BUS_AMBIENT, 0.2, 160, tick, &mut backend)?;
            }
            // Rescue escort phase: crossfade back to beacon, restore ambient bus, begin debris clearing.
            30 => {
                let active_alert = alert_inst.expect("alert instance active before tick 30");
                let _restored = runtime.animations.crossfade(
                    active_alert,
                    beacon_anim_clip,
                    AnimPlayConfig::looping(),
                    100,
                    &runtime.anim_assets,
                )?;
                runtime.audio.fade_bus(BUS_AMBIENT, 0.6, 160, tick, &mut backend)?;
                runtime.animations.play(clear_debris_clip, AnimPlayConfig::default(), &runtime.anim_assets)?;
            }
            // Second escort convoy wave clearing the next corridor.
            44 => {
                runtime.animations.play(clear_debris_clip, AnimPlayConfig::default(), &runtime.anim_assets)?;
            }
            // Begin gentle ambient stand-down fade before generation switch.
            58 => {
                runtime.audio.stop_voice_faded(beacon_voice, 120, tick, &mut backend)?;
            }
            _ => {}
        }

        let step = runtime.step(FIXED_DT_MS, tick, 8, &mut backend)?;
        assert!(step.sampled_properties.contains_key(&PROP_BEACON_INTENSITY));

        for ev in &step.animation_events {
            if ev.event_id == EVENT_ESCORT_MILESTONE {
                let decision = runtime.audio.play(
                    chime_audio,
                    AudioPlayParams::oneshot(BUS_SFX)
                        .with_gain(0.85)
                        .with_priority(140)
                        .with_dedup(DEDUP_RESCUE_CHIME, CHIME_COOLDOWN_TICKS),
                    tick,
                    &runtime.audio_assets,
                    &mut backend,
                );
                match decision {
                    AudioDecision::Played(_) => chimes_played += 1,
                    AudioDecision::SuppressedDuplicate { dedup_key } => {
                        assert_eq!(dedup_key, DEDUP_RESCUE_CHIME);
                        chimes_suppressed += 1;
                    }
                    other => panic!("unexpected rescue chime decision: {other:?}"),
                }
            }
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

    assert!(!status_before_reset.device_available);
    assert!(status_before_reset.degraded);
    assert_eq!(status_before_reset.device_output_voices, 0);
    assert_eq!(status_before_reset.rendered_pcm_frames, TOTAL_TICKS * FRAMES_PER_TICK);
    assert!(status_before_reset.event_triggered > status_before_reset.scheduled_voice);
    assert_eq!(chimes_played, 4);
    assert_eq!(chimes_suppressed, 2);
    assert_eq!(status_before_reset.suppressed_total, 2);
    assert!(pcm_energy > 0);
    assert!(all_audio_events.iter().all(|ev| {
        !matches!(
            ev,
            AudioEvent::Started { device_output: true, .. } | AudioEvent::Started { degraded_no_device: false, .. }
        )
    }));
    assert!(all_anim_events.iter().any(|ev| ev.event_id == EVENT_AFTERSHOCK_PEAK));
    assert!(all_anim_events.iter().any(|ev| ev.event_id == EVENT_ESCORT_MILESTONE));

    // Cleanly transition generation, stopping live voices and unloading all assets.
    assert!(runtime.audio.active_voices() > 0);
    runtime.reset_generation(TOTAL_TICKS + 1, true, &mut backend);
    let reset_audio_events = runtime.audio.drain_events();
    assert!(
        reset_audio_events
            .iter()
            .any(|ev| matches!(*ev, AudioEvent::Stopped { reason: StopReason::GenerationReset, tick: 61, .. }))
    );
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

    Ok(EvacuationRun {
        digest_after_load,
        digest_before_reset,
        digest_after_reset,
        pcm: all_pcm,
        pcm_energy,
        animation_events: all_anim_events,
        audio_events: all_audio_events,
        status_before_reset,
        status_after_reset,
        chimes_played,
        chimes_suppressed,
    })
}

fn main() -> Result<(), MediaError> {
    let first = run_evacuation_scenario()?;
    let second = run_evacuation_scenario()?;

    assert_eq!(first.digest_after_load, second.digest_after_load);
    assert_eq!(first.digest_before_reset, second.digest_before_reset);
    assert_eq!(first.digest_after_reset, second.digest_after_reset);
    assert_eq!(first.pcm, second.pcm);
    assert_eq!(first.pcm_energy, second.pcm_energy);
    assert_eq!(first.animation_events, second.animation_events);
    assert_eq!(first.audio_events, second.audio_events);
    assert_eq!(first.status_before_reset, second.status_before_reset);
    assert_eq!(first.status_after_reset, second.status_after_reset);
    assert_eq!(first.chimes_played, second.chimes_played);
    assert_eq!(first.chimes_suppressed, second.chimes_suppressed);

    println!(
        "evacuation_feedback ok: ticks={TOTAL_TICKS} digest_live=0x{:016x} digest_reset=0x{:016x} \
         anim_events={} chimes={}/{} triggered={} scheduled={} suppressed={} pcm_frames={} pcm_energy={} \
         device_output={} degraded={}",
        first.digest_before_reset,
        first.digest_after_reset,
        first.animation_events.len(),
        first.chimes_played,
        first.chimes_played + first.chimes_suppressed,
        first.status_before_reset.event_triggered,
        first.status_before_reset.scheduled_voice,
        first.status_before_reset.suppressed_total,
        first.status_before_reset.rendered_pcm_frames,
        first.pcm_energy,
        first.status_before_reset.device_output_voices,
        first.status_before_reset.degraded,
    );
    Ok(())
}
