//! Black-box dual-gameplay and counterexample integration test suite for `simivo-media`.

#![forbid(unsafe_code)]

use simivo_media::animation::{
    AnimPlayConfig, AnimPlaybackState, AnimationClip, AnimationCurve, AnimationEventFired, AnimationMarker,
    AnimationMixer, BlendMode, Interpolation, Keyframe, PropertyTarget, RepeatMode,
};
use simivo_media::asset::{AssetError, AssetEvent, AssetHandle, AssetKind, AssetStore, LoadState, validate_asset_key};
use simivo_media::audio::{
    AudioBackend, AudioBusId, AudioClip, AudioDecision, AudioEvent, AudioMixer, AudioPlayParams, AudioStatus,
    BusConfig, NullAudioBackend, RecordedBackendOp, RecordingAudioBackend, StopReason,
};
use simivo_media::runtime::{MediaRuntime, ProceduralToneSpec, build_procedural_wav, build_pulse_clip};
use simivo_media::{MAX_ASSET_KEY_LEN, MAX_WAV_BYTES, MediaError};
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::mpsc;
use std::time::Duration;

const FIXED_DT_MS: u32 = 20;
const SAMPLE_RATE_HZ: u32 = 16_000;

fn assert_approx(actual: f32, expected: f32, eps: f32) {
    assert!((actual - expected).abs() <= eps, "expected {expected} (+/- {eps}), got {actual}");
}

fn pcm_energy(pcm: &[i16]) -> u64 {
    pcm.iter().map(|&sample| i64::from(sample).unsigned_abs()).sum()
}

fn poll_until_events<T: Send + 'static>(store: &mut AssetStore<T>, expected: usize) -> Vec<AssetEvent> {
    let mut collected = Vec::with_capacity(expected);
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
    panic!("timed out waiting for handles to reach LoadState::Loaded");
}

struct GameplaySnapshot {
    digest: u64,
    pcm: Vec<i16>,
    pcm_energy: u64,
    anim_events: Vec<AnimationEventFired>,
    audio_events: Vec<AudioEvent>,
    final_samples: BTreeMap<PropertyTarget, f32>,
    status: AudioStatus,
}

fn run_evacuation_gameplay() -> GameplaySnapshot {
    const BUS_ALERT: AudioBusId = AudioBusId(1);
    const BUS_SFX: AudioBusId = AudioBusId(2);
    const BUS_AMBIENT: AudioBusId = AudioBusId(3);
    const PROP_BEACON: PropertyTarget = PropertyTarget(1);
    const PROP_CORRIDOR: PropertyTarget = PropertyTarget(2);
    const EV_BEACON: u32 = 101;
    const EV_ESCORT: u32 = 102;
    const DEDUP_CHIME: u64 = 1_001;

    let mut runtime = MediaRuntime::new(16, 16, 12).expect("evacuation runtime");
    runtime.audio.define_bus(BUS_ALERT, BusConfig { gain: 1.0, muted: false, max_voices: 4 }).expect("alert bus");
    runtime.audio.define_bus(BUS_SFX, BusConfig { gain: 0.9, muted: false, max_voices: 6 }).expect("sfx bus");
    runtime.audio.define_bus(BUS_AMBIENT, BusConfig { gain: 0.6, muted: false, max_voices: 4 }).expect("ambient bus");
    let mut backend = NullAudioBackend::default();

    let alarm_bytes = build_procedural_wav(
        "alarm",
        ProceduralToneSpec { freq_hz: 880, duration_ms: 200, sample_rate: SAMPLE_RATE_HZ, amplitude: 0.65 },
    )
    .expect("alarm wav");
    let chime_bytes = build_procedural_wav(
        "chime",
        ProceduralToneSpec { freq_hz: 660, duration_ms: 140, sample_rate: SAMPLE_RATE_HZ, amplitude: 0.55 },
    )
    .expect("chime wav");
    let beacon_bytes = build_procedural_wav(
        "beacon",
        ProceduralToneSpec { freq_hz: 220, duration_ms: 200, sample_rate: SAMPLE_RATE_HZ, amplitude: 0.35 },
    )
    .expect("beacon wav");

    let h_alarm = runtime
        .audio_assets
        .load_async("evac/alarm.wav", AssetKind::AudioClip, move || AudioClip::from_wav_bytes("alarm", &alarm_bytes))
        .expect("load alarm");
    let h_chime = runtime
        .audio_assets
        .load_async("evac/chime.wav", AssetKind::AudioClip, move || AudioClip::from_wav_bytes("chime", &chime_bytes))
        .expect("load chime");
    let h_beacon_wav = runtime
        .audio_assets
        .load_async("evac/beacon.wav", AssetKind::AudioClip, move || AudioClip::from_wav_bytes("beacon", &beacon_bytes))
        .expect("load beacon");

    let h_beacon_anim = runtime
        .anim_assets
        .load_async("evac/beacon", AssetKind::AnimationClip, || {
            build_pulse_clip("beacon", PROP_BEACON, 200, 100, 0.8, EV_BEACON).map_err(|_| AssetError::DecodeError)
        })
        .expect("load beacon anim");
    let h_alert_anim = runtime
        .anim_assets
        .load_async("evac/alert", AssetKind::AnimationClip, || {
            build_pulse_clip("alert", PROP_BEACON, 160, 80, 1.0, EV_BEACON + 10).map_err(|_| AssetError::DecodeError)
        })
        .expect("load alert anim");
    let h_escort_anim = runtime
        .anim_assets
        .load_async("evac/escort", AssetKind::AnimationClip, || {
            let clip = AnimationClip {
                name: "escort".into(),
                duration_ms: 200,
                curves: vec![AnimationCurve {
                    target: PROP_CORRIDOR,
                    interpolation: Interpolation::Linear,
                    keyframes: vec![Keyframe { time_ms: 0, value: 0.0 }, Keyframe { time_ms: 200, value: 1.0 }],
                }],
                markers: vec![
                    AnimationMarker { time_ms: 60, event_id: EV_ESCORT, tag: "m1".into() },
                    AnimationMarker { time_ms: 100, event_id: EV_ESCORT, tag: "m2".into() },
                    AnimationMarker { time_ms: 180, event_id: EV_ESCORT, tag: "m3".into() },
                ],
            };
            clip.validate().map_err(|_| AssetError::DecodeError)?;
            Ok(clip)
        })
        .expect("load escort anim");

    poll_all_loaded(&mut runtime.audio_assets, &[h_alarm, h_chime, h_beacon_wav]);
    poll_all_loaded(&mut runtime.anim_assets, &[h_beacon_anim, h_alert_anim, h_escort_anim]);
    let _ = runtime.audio_assets.drain_events();
    let _ = runtime.anim_assets.drain_events();

    let beacon_inst =
        runtime.animations.play(h_beacon_anim, AnimPlayConfig::looping(), &runtime.anim_assets).expect("play beacon");
    let beacon_play = runtime.audio.play(
        h_beacon_wav,
        AudioPlayParams::looping(BUS_AMBIENT).with_priority(20).with_fade_in(100),
        0,
        &runtime.audio_assets,
        &mut backend,
    );
    assert!(matches!(beacon_play, AudioDecision::Played(_)));

    let mut all_pcm = Vec::new();
    let mut anim_events = Vec::new();
    let mut audio_events = Vec::new();
    let mut final_samples = BTreeMap::new();

    // Clone-based mid-run snapshot handles verified across ticks 21..=25 (no out-of-band triggers).
    let mut snap_anim: Option<AnimationMixer> = None;
    let mut snap_audio: Option<AudioMixer> = None;
    let mut snap_backend = NullAudioBackend::default();

    for tick in 1..=40u64 {
        if tick == 10 {
            let _ = runtime
                .animations
                .crossfade(beacon_inst, h_alert_anim, AnimPlayConfig::looping(), 100, &runtime.anim_assets)
                .expect("crossfade to alert");
            assert!(matches!(
                runtime.audio.play(
                    h_alarm,
                    AudioPlayParams::oneshot(BUS_ALERT).with_priority(220),
                    tick,
                    &runtime.audio_assets,
                    &mut backend,
                ),
                AudioDecision::Played(_)
            ));
            runtime.audio.fade_bus(BUS_AMBIENT, 0.25, 100, tick, &mut backend).expect("duck ambient");
        } else if tick == 26 {
            runtime.animations.play(h_escort_anim, AnimPlayConfig::default(), &runtime.anim_assets).expect("escort");
            runtime.audio.fade_bus(BUS_AMBIENT, 0.6, 100, tick, &mut backend).expect("restore ambient");
        }

        let step = runtime.step(FIXED_DT_MS, tick, 8, &mut backend).expect("evac step");

        if (21..=25).contains(&tick) {
            let anim_copy = snap_anim.as_mut().expect("cloned anim snapshot");
            let audio_copy = snap_audio.as_mut().expect("cloned audio snapshot");
            let mut copy_anim_events = Vec::new();
            anim_copy.advance(FIXED_DT_MS, tick, &runtime.anim_assets, &mut copy_anim_events).expect("snap anim");
            audio_copy.advance(FIXED_DT_MS, tick, &runtime.audio_assets, &mut snap_backend);
            let copy_audio_events = audio_copy.drain_events();
            assert_eq!(copy_anim_events, step.animation_events);
            assert_eq!(copy_audio_events, step.audio_events);
            assert_eq!(*anim_copy, runtime.animations);
            assert_eq!(anim_copy.digest(), runtime.animations.digest());
            assert_eq!(anim_copy.sample(&runtime.anim_assets), step.sampled_properties);
            assert_eq!(*audio_copy, runtime.audio);
            assert_eq!(audio_copy.digest(), runtime.audio.digest());
        }

        for ev in &step.animation_events {
            if ev.event_id == EV_ESCORT {
                let _ = runtime.audio.play(
                    h_chime,
                    AudioPlayParams::oneshot(BUS_SFX).with_priority(140).with_dedup(DEDUP_CHIME, 5),
                    tick,
                    &runtime.audio_assets,
                    &mut backend,
                );
            }
        }

        let pcm = runtime.audio.render_pcm_step(FIXED_DT_MS, SAMPLE_RATE_HZ, &runtime.audio_assets).expect("evac pcm");
        if tick == 20 {
            snap_anim = Some(runtime.animations.clone());
            snap_audio = Some(runtime.audio.clone());
        } else if (21..=25).contains(&tick) {
            let audio_copy = snap_audio.as_mut().expect("cloned audio snapshot");
            let copy_pcm =
                audio_copy.render_pcm_step(FIXED_DT_MS, SAMPLE_RATE_HZ, &runtime.audio_assets).expect("snap evac pcm");
            assert_eq!(copy_pcm, pcm);
            assert_eq!(audio_copy.digest(), runtime.audio.digest());
        }

        all_pcm.extend_from_slice(&pcm);
        anim_events.extend(step.animation_events);
        audio_events.extend(step.audio_events);
        final_samples = step.sampled_properties;
    }

    audio_events.extend(runtime.audio.drain_events());
    let energy = pcm_energy(&all_pcm);
    GameplaySnapshot {
        digest: runtime.digest(),
        pcm: all_pcm,
        pcm_energy: energy,
        anim_events,
        audio_events,
        final_samples,
        status: runtime.audio.status(&backend),
    }
}

fn run_battle_gameplay() -> GameplaySnapshot {
    const BUS_SFX: AudioBusId = AudioBusId(1);
    const BUS_ALERT: AudioBusId = AudioBusId(2);
    const PROP_RECOIL: PropertyTarget = PropertyTarget(10);
    const PROP_SHIELD: PropertyTarget = PropertyTarget(11);
    const EV_RECOIL: u32 = 201;
    const EV_FLASH: u32 = 202;
    const EV_SHIELD: u32 = 203;
    const DEDUP_SHOT: u64 = 2_001;

    let mut runtime = MediaRuntime::new(16, 16, 3).expect("battle runtime");
    runtime.audio.define_bus(BUS_SFX, BusConfig { gain: 0.95, muted: false, max_voices: 3 }).expect("sfx bus");
    runtime.audio.define_bus(BUS_ALERT, BusConfig { gain: 1.0, muted: false, max_voices: 2 }).expect("alert bus");
    let mut backend = NullAudioBackend::default();

    let muzzle_bytes = build_procedural_wav(
        "muzzle",
        ProceduralToneSpec { freq_hz: 320, duration_ms: 160, sample_rate: SAMPLE_RATE_HZ, amplitude: 0.55 },
    )
    .expect("muzzle wav");
    let impact_bytes = build_procedural_wav(
        "impact",
        ProceduralToneSpec { freq_hz: 150, duration_ms: 260, sample_rate: SAMPLE_RATE_HZ, amplitude: 0.70 },
    )
    .expect("impact wav");
    let alarm_bytes = build_procedural_wav(
        "alarm",
        ProceduralToneSpec { freq_hz: 960, duration_ms: 240, sample_rate: SAMPLE_RATE_HZ, amplitude: 0.65 },
    )
    .expect("alarm wav");

    let h_muzzle = runtime
        .audio_assets
        .load_async("battle/muzzle.wav", AssetKind::AudioClip, move || {
            AudioClip::from_wav_bytes("muzzle", &muzzle_bytes)
        })
        .expect("load muzzle");
    let h_impact = runtime
        .audio_assets
        .load_async("battle/impact.wav", AssetKind::AudioClip, move || {
            AudioClip::from_wav_bytes("impact", &impact_bytes)
        })
        .expect("load impact");
    let h_alarm = runtime
        .audio_assets
        .load_async("battle/alarm.wav", AssetKind::AudioClip, move || AudioClip::from_wav_bytes("alarm", &alarm_bytes))
        .expect("load alarm");

    let h_recoil = runtime
        .anim_assets
        .load_async("battle/recoil", AssetKind::AnimationClip, || {
            build_pulse_clip("recoil", PROP_RECOIL, 120, 40, 1.0, EV_RECOIL).map_err(|_| AssetError::DecodeError)
        })
        .expect("load recoil");
    let h_flash = runtime
        .anim_assets
        .load_async("battle/flash", AssetKind::AnimationClip, || {
            build_pulse_clip("flash", PROP_RECOIL, 120, 40, 0.5, EV_FLASH).map_err(|_| AssetError::DecodeError)
        })
        .expect("load flash");
    let h_shield = runtime
        .anim_assets
        .load_async("battle/shield", AssetKind::AnimationClip, || {
            build_pulse_clip("shield", PROP_SHIELD, 200, 100, 0.9, EV_SHIELD).map_err(|_| AssetError::DecodeError)
        })
        .expect("load shield");

    poll_all_loaded(&mut runtime.audio_assets, &[h_muzzle, h_impact, h_alarm]);
    poll_all_loaded(&mut runtime.anim_assets, &[h_recoil, h_flash, h_shield]);
    let _ = runtime.audio_assets.drain_events();
    let _ = runtime.anim_assets.drain_events();

    let recoil_inst =
        runtime.animations.play(h_recoil, AnimPlayConfig::looping(), &runtime.anim_assets).expect("play recoil");
    let _shield_inst =
        runtime.animations.play(h_shield, AnimPlayConfig::looping(), &runtime.anim_assets).expect("play shield");

    let mut all_pcm = Vec::new();
    let mut anim_events = Vec::new();
    let mut audio_events = Vec::new();
    let mut final_samples = BTreeMap::new();

    let mut snap_anim: Option<AnimationMixer> = None;
    let mut snap_audio: Option<AudioMixer> = None;
    let mut snap_backend = NullAudioBackend::default();

    for tick in 1..=40u64 {
        if (1..=5).contains(&tick) {
            let _ = runtime.audio.play(
                h_muzzle,
                AudioPlayParams::oneshot(BUS_SFX).with_priority(40).with_dedup(DEDUP_SHOT, 3),
                tick,
                &runtime.audio_assets,
                &mut backend,
            );
        }
        if tick == 7 {
            runtime
                .animations
                .play(
                    h_flash,
                    AnimPlayConfig::default().with_blend(BlendMode::Additive).with_weight(0.8),
                    &runtime.anim_assets,
                )
                .expect("play additive flash");
        }
        if tick == 13 {
            runtime.animations.set_speed(recoil_inst, 2.0).expect("2x rapid fire");
        }
        if tick == 18 {
            let _ = runtime.audio.play(
                h_muzzle,
                AudioPlayParams::oneshot(BUS_SFX).with_priority(40),
                tick,
                &runtime.audio_assets,
                &mut backend,
            );
            let _ = runtime.audio.play(
                h_impact,
                AudioPlayParams::oneshot(BUS_SFX).with_priority(70),
                tick,
                &runtime.audio_assets,
                &mut backend,
            );
            let _ = runtime.audio.play(
                h_impact,
                AudioPlayParams::oneshot(BUS_SFX).with_priority(80),
                tick,
                &runtime.audio_assets,
                &mut backend,
            );
            let _ = runtime.audio.play(
                h_impact,
                AudioPlayParams::oneshot(BUS_SFX).with_priority(120),
                tick,
                &runtime.audio_assets,
                &mut backend,
            );
            let _ = runtime.audio.play(
                h_alarm,
                AudioPlayParams::oneshot(BUS_ALERT).with_priority(240),
                tick,
                &runtime.audio_assets,
                &mut backend,
            );
        }
        if tick == 30 {
            runtime.animations.pause_all();
        } else if tick == 34 {
            runtime.animations.resume_all();
        }

        let step = runtime.step(FIXED_DT_MS, tick, 8, &mut backend).expect("battle step");

        if (21..=25).contains(&tick) {
            let anim_copy = snap_anim.as_mut().expect("cloned battle anim snapshot");
            let audio_copy = snap_audio.as_mut().expect("cloned battle audio snapshot");
            let mut copy_anim_events = Vec::new();
            anim_copy.advance(FIXED_DT_MS, tick, &runtime.anim_assets, &mut copy_anim_events).expect("snap anim");
            audio_copy.advance(FIXED_DT_MS, tick, &runtime.audio_assets, &mut snap_backend);
            let copy_audio_events = audio_copy.drain_events();
            assert_eq!(copy_anim_events, step.animation_events);
            assert_eq!(copy_audio_events, step.audio_events);
            assert_eq!(*anim_copy, runtime.animations);
            assert_eq!(anim_copy.digest(), runtime.animations.digest());
            assert_eq!(anim_copy.sample(&runtime.anim_assets), step.sampled_properties);
            assert_eq!(*audio_copy, runtime.audio);
            assert_eq!(audio_copy.digest(), runtime.audio.digest());
        }

        let pcm =
            runtime.audio.render_pcm_step(FIXED_DT_MS, SAMPLE_RATE_HZ, &runtime.audio_assets).expect("battle pcm");
        if tick == 20 {
            snap_anim = Some(runtime.animations.clone());
            snap_audio = Some(runtime.audio.clone());
        } else if (21..=25).contains(&tick) {
            let audio_copy = snap_audio.as_mut().expect("cloned battle audio snapshot");
            let copy_pcm = audio_copy
                .render_pcm_step(FIXED_DT_MS, SAMPLE_RATE_HZ, &runtime.audio_assets)
                .expect("snap battle pcm");
            assert_eq!(copy_pcm, pcm);
            assert_eq!(audio_copy.digest(), runtime.audio.digest());
        }

        all_pcm.extend_from_slice(&pcm);
        anim_events.extend(step.animation_events);
        audio_events.extend(step.audio_events);
        final_samples = step.sampled_properties;
    }

    audio_events.extend(runtime.audio.drain_events());
    let energy = pcm_energy(&all_pcm);
    GameplaySnapshot {
        digest: runtime.digest(),
        pcm: all_pcm,
        pcm_energy: energy,
        anim_events,
        audio_events,
        final_samples,
        status: runtime.audio.status(&backend),
    }
}

#[test]
fn same_public_api_drives_evacuation_and_battle_deterministically() {
    let evac_a = run_evacuation_gameplay();
    let evac_b = run_evacuation_gameplay();
    let battle_a = run_battle_gameplay();
    let battle_b = run_battle_gameplay();

    // Bit-identical determinism across two independent runs for both gameplay scenarios.
    assert_eq!(evac_a.digest, evac_b.digest);
    assert_eq!(evac_a.pcm, evac_b.pcm);
    assert_eq!(evac_a.anim_events, evac_b.anim_events);
    assert_eq!(evac_a.audio_events, evac_b.audio_events);
    assert_eq!(evac_a.final_samples, evac_b.final_samples);
    assert_eq!(evac_a.status, evac_b.status);

    assert_eq!(battle_a.digest, battle_b.digest);
    assert_eq!(battle_a.pcm, battle_b.pcm);
    assert_eq!(battle_a.anim_events, battle_b.anim_events);
    assert_eq!(battle_a.audio_events, battle_b.audio_events);
    assert_eq!(battle_a.final_samples, battle_b.final_samples);
    assert_eq!(battle_a.status, battle_b.status);

    // Non-trivial output in both genres under NullAudioBackend.
    assert!(!evac_a.final_samples.is_empty());
    assert!(evac_a.final_samples.values().any(|&v| v.abs() > 0.01));
    assert!(!evac_a.anim_events.is_empty());
    assert!(evac_a.status.scheduled_voice > 0);
    assert!(evac_a.status.suppressed_total > 0);
    assert!(evac_a.pcm_energy > 0);
    assert_eq!(evac_a.status.device_output_voices, 0);
    assert!(evac_a.status.degraded);

    assert!(!battle_a.final_samples.is_empty());
    assert!(battle_a.final_samples.values().any(|&v| v.abs() > 0.01));
    assert!(!battle_a.anim_events.is_empty());
    assert!(battle_a.status.scheduled_voice > 0);
    assert!(battle_a.status.suppressed_total > 0);
    assert!(battle_a.status.stolen_total > 0);
    assert!(battle_a.pcm_energy > 0);
    assert_eq!(battle_a.status.device_output_voices, 0);
    assert!(battle_a.status.degraded);

    // Two genuinely distinct workloads produce distinct media trajectories.
    assert_ne!(evac_a.digest, battle_a.digest);
    assert_ne!(evac_a.pcm, battle_a.pcm);
    assert!(evac_a.final_samples.keys().ne(battle_a.final_samples.keys()));
}

#[test]
fn asset_path_sandbox_corrupt_oversized_and_dedup_counterexamples() {
    let mut store = AssetStore::<AudioClip>::new(8).expect("create audio store");
    let valid_clip = AudioClip::synthesize_tone("live_tone", 440, 80, SAMPLE_RATE_HZ, 0.5).expect("tone");
    let expected_clip_digest = valid_clip.digest();
    let live = store.insert_loaded("valid/tone.wav", AssetKind::AudioClip, valid_clip.clone()).expect("insert live");
    let _ = store.drain_events();

    let digest_before = store.digest_with(|h, clip| h.mix_u64(clip.digest()));
    let stats_before = store.stats();

    // Boundary check: MAX_ASSET_KEY_LEN passes, MAX_ASSET_KEY_LEN + 1 fails.
    let exact_max_key = "k".repeat(MAX_ASSET_KEY_LEN);
    assert_eq!(validate_asset_key(&exact_max_key), Ok(()));
    let over_max_key = "k".repeat(MAX_ASSET_KEY_LEN + 1);

    // Empty key counterexample.
    assert_eq!(validate_asset_key(""), Err(MediaError::InvalidKey));
    assert_eq!(store.insert_loaded("", AssetKind::AudioClip, valid_clip.clone()), Err(MediaError::InvalidKey));
    assert_eq!(store.request_load("", AssetKind::AudioClip), Err(MediaError::InvalidKey));
    assert_eq!(store.load_async("", AssetKind::AudioClip, || Err(AssetError::NotFound)), Err(MediaError::InvalidKey));

    // Path traversal, absolute path, backslash, control character, and oversized key counterexamples.
    let spawned = Arc::new(AtomicUsize::new(0));
    let bad_keys = [
        "../secret.wav",
        "a/../b.wav",
        "/abs/path.wav",
        "a\\b.wav",
        "nul\0byte.wav",
        "line\nbreak.wav",
        "./local.wav",
        "a//b.wav",
        "trailing/",
        over_max_key.as_str(),
    ];
    for bad_key in bad_keys {
        let err = MediaError::AssetFailed(AssetError::PathTraversal);
        assert_eq!(validate_asset_key(bad_key), Err(err.clone()), "bad_key={bad_key:?}");
        assert_eq!(store.insert_loaded(bad_key, AssetKind::AudioClip, valid_clip.clone()), Err(err.clone()));
        assert_eq!(store.request_load(bad_key, AssetKind::AudioClip), Err(err.clone()));
        let spawned_clone = Arc::clone(&spawned);
        assert_eq!(
            store.load_async(bad_key, AssetKind::AudioClip, move || {
                spawned_clone.fetch_add(1, Ordering::SeqCst);
                Err(AssetError::NotFound)
            }),
            Err(err)
        );
    }
    assert_eq!(spawned.load(Ordering::SeqCst), 0);

    // Duplicate synchronous insert and kind-mismatch dedup counterexamples.
    assert_eq!(store.insert_loaded("valid/tone.wav", AssetKind::AudioClip, valid_clip), Err(MediaError::DuplicateKey));
    assert_eq!(
        store.request_load("valid/tone.wav", AssetKind::RawBytes),
        Err(MediaError::AssetFailed(AssetError::TypeMismatch {
            expected: AssetKind::AudioClip,
            got: AssetKind::RawBytes,
        }))
    );
    assert_eq!(
        store.load_async("valid/tone.wav", AssetKind::AnimationClip, || Err(AssetError::NotFound)),
        Err(MediaError::AssetFailed(AssetError::TypeMismatch {
            expected: AssetKind::AudioClip,
            got: AssetKind::AnimationClip,
        }))
    );

    // ZERO mutation of live entry, stats, events, or digest.
    assert_eq!(store.get(live).expect("live intact").digest(), expected_clip_digest);
    assert_eq!(store.ref_count(live), 1);
    assert_eq!(store.stats(), stats_before);
    assert_eq!(store.digest_with(|h, clip| h.mix_u64(clip.digest())), digest_before);
    assert!(store.drain_events().is_empty());

    // Corrupt and oversized WAV decode counterexamples.
    let valid_wav = build_procedural_wav(
        "base",
        ProceduralToneSpec { freq_hz: 440, duration_ms: 40, sample_rate: SAMPLE_RATE_HZ, amplitude: 0.5 },
    )
    .expect("valid wav");
    assert_eq!(AudioClip::from_wav_bytes("short", &valid_wav[..8]), Err(AssetError::InvalidFormat));
    assert_eq!(
        AudioClip::from_wav_bytes("truncated", &valid_wav[..valid_wav.len() - 4]),
        Err(AssetError::InvalidFormat)
    );
    assert_eq!(AudioClip::from_wav_bytes("bad_magic", b"OggS0123456789abcdef"), Err(AssetError::InvalidFormat));

    let mut non_pcm = valid_wav.clone();
    non_pcm[20..22].copy_from_slice(&3u16.to_le_bytes());
    assert_eq!(AudioClip::from_wav_bytes("non_pcm", &non_pcm), Err(AssetError::InvalidFormat));

    let mut eight_bit = valid_wav;
    eight_bit[34..36].copy_from_slice(&8u16.to_le_bytes());
    assert_eq!(AudioClip::from_wav_bytes("8bit", &eight_bit), Err(AssetError::InvalidFormat));

    let oversized = vec![0u8; MAX_WAV_BYTES + 1];
    assert_eq!(
        AudioClip::from_wav_bytes("oversized", &oversized),
        Err(AssetError::Oversized { bytes: MAX_WAV_BYTES + 1, max_bytes: MAX_WAV_BYTES })
    );

    // Live store digest and payload remain strictly untouched after decode rejections.
    assert_eq!(store.get(live).expect("live still intact").digest(), expected_clip_digest);
    assert_eq!(store.digest_with(|h, clip| h.mix_u64(clip.digest())), digest_before);

    // Async load of a corrupt WAV isolates the failure to the new handle without affecting live entries.
    let bad_handle = store
        .load_async("corrupt/bad.wav", AssetKind::AudioClip, || AudioClip::from_wav_bytes("bad", b"OggS12345678"))
        .expect("queue corrupt async load");
    let bad_events = poll_until_events(&mut store, 1);
    assert_eq!(
        bad_events,
        vec![AssetEvent::Failed { id: bad_handle.id(), kind: AssetKind::AudioClip, error: AssetError::InvalidFormat }]
    );
    assert_eq!(store.state(bad_handle), LoadState::Failed(AssetError::InvalidFormat));
    assert_eq!(store.get(bad_handle), Err(MediaError::AssetFailed(AssetError::InvalidFormat)));
    assert_eq!(store.get(live).expect("live unaffected by sibling failure").digest(), expected_clip_digest);
}

#[test]
fn asset_refcount_reload_unload_stale_handle_and_late_async_discard() {
    let mut store = AssetStore::<Vec<u8>>::new(4).expect("create store");
    let h0 = store.insert_loaded("sfx/click", AssetKind::RawBytes, vec![1, 2, 3]).expect("insert h0");
    assert_eq!(h0.slot(), 0);
    assert_eq!(h0.generation(), 1);
    assert_eq!(store.version(h0), Some(1));
    assert_eq!(store.ref_count(h0), 1);

    // Keyed dedup increments refcount and never spawns a duplicate worker.
    let dup_worker_calls = Arc::new(AtomicUsize::new(0));
    let dup_worker_clone = Arc::clone(&dup_worker_calls);
    assert_eq!(store.request_load("sfx/click", AssetKind::RawBytes), Ok(h0));
    assert_eq!(
        store.load_async("sfx/click", AssetKind::RawBytes, move || {
            dup_worker_clone.fetch_add(1, Ordering::SeqCst);
            Ok(vec![9, 9, 9])
        }),
        Ok(h0)
    );
    assert_eq!(dup_worker_calls.load(Ordering::SeqCst), 0);
    assert_eq!(store.ref_count(h0), 3);

    // Acquire / release refcounting auto-unloads at zero; double-unload is rejected.
    assert_eq!(store.acquire(h0), Ok(4));
    assert_eq!(store.release(h0), Ok(false));
    assert_eq!(store.release(h0), Ok(false));
    assert_eq!(store.release(h0), Ok(false));
    assert_eq!(store.release(h0), Ok(true));
    assert_eq!(store.state(h0), LoadState::Unloaded);
    assert_eq!(store.version(h0), None);
    assert_eq!(store.ref_count(h0), 0);
    assert_eq!(store.handle_by_key("sfx/click"), None);
    assert_eq!(store.unload(h0), Err(MediaError::AlreadyUnloaded));
    assert_eq!(store.release(h0), Err(MediaError::AlreadyUnloaded));

    // Slot recycling bumps generation and rejects stale handles.
    let h0_recycled = store.insert_loaded("sfx/click_v2", AssetKind::RawBytes, vec![10, 20]).expect("recycle slot 0");
    assert_eq!(h0_recycled.slot(), h0.slot());
    assert_eq!(h0_recycled.generation(), h0.generation() + 1);
    assert_eq!(store.get(h0), Err(MediaError::StaleHandle));
    assert_eq!(store.acquire(h0), Err(MediaError::StaleHandle));
    assert_eq!(store.release(h0), Err(MediaError::StaleHandle));
    assert_eq!(store.unload(h0), Err(MediaError::StaleHandle));
    assert_eq!(store.reload(h0, vec![0]), Err(MediaError::StaleHandle));
    assert_eq!(store.reload_async(h0, || Ok(vec![0])), Err(MediaError::StaleHandle));
    assert!(store.stats().stale_rejections >= 5);
    assert_eq!(store.get(h0_recycled), Ok(&vec![10, 20]));

    // Synchronous reload bumps version and emits Reloaded.
    let _ = store.drain_events();
    assert_eq!(store.reload(h0_recycled, vec![30, 40]), Ok(2));
    assert_eq!(store.version(h0_recycled), Some(2));
    assert_eq!(store.get(h0_recycled), Ok(&vec![30, 40]));
    assert_eq!(store.stats().reloaded_total, 1);
    assert_eq!(
        store.drain_events(),
        vec![AssetEvent::Reloaded { id: h0_recycled.id(), kind: AssetKind::RawBytes, version: 2 }]
    );

    // Failed reload_async MUST preserve existing loaded payload, Loaded state, and version.
    assert_eq!(store.reload_async(h0_recycled, || Err(AssetError::DecodeError)), Ok(()));
    let failed_reload = poll_until_events(&mut store, 1);
    assert_eq!(
        failed_reload,
        vec![AssetEvent::Failed { id: h0_recycled.id(), kind: AssetKind::RawBytes, error: AssetError::DecodeError }]
    );
    assert_eq!(store.state(h0_recycled), LoadState::Loaded);
    assert_eq!(store.version(h0_recycled), Some(2));
    assert_eq!(store.get(h0_recycled), Ok(&vec![30, 40]));
    assert_eq!(store.stats().reloaded_total, 1);
    assert_eq!(store.stats().failed, 0);

    // Successful reload_async commits updated payload and bumps version.
    assert_eq!(store.reload_async(h0_recycled, || Ok(vec![50, 60, 70])), Ok(()));
    let ok_reload = poll_until_events(&mut store, 1);
    assert_eq!(ok_reload, vec![AssetEvent::Reloaded { id: h0_recycled.id(), kind: AssetKind::RawBytes, version: 3 }]);
    assert_eq!(store.version(h0_recycled), Some(3));
    assert_eq!(store.get(h0_recycled), Ok(&vec![50, 60, 70]));
    assert_eq!(store.stats().reloaded_total, 2);

    // Unloading an in-flight async load discards its late completion without corrupting a recycled slot.
    let (started_tx, started_rx) = mpsc::channel();
    let (release_tx, release_rx) = mpsc::channel();
    let inflight = store
        .load_async("sfx/inflight", AssetKind::RawBytes, move || {
            let _ = started_tx.send(());
            let _ = release_rx.recv();
            Ok(vec![0xBE, 0xEF])
        })
        .expect("spawn inflight load");
    started_rx.recv().expect("worker started");
    assert_eq!(store.unload(inflight), Ok(()));
    let fresh = store.insert_loaded("sfx/fresh", AssetKind::RawBytes, vec![0xAA]).expect("recycle inflight slot");
    assert_eq!(fresh.slot(), inflight.slot());
    assert_eq!(fresh.generation(), inflight.generation() + 1);

    release_tx.send(()).expect("release worker");
    let discarded = poll_until_events(&mut store, 1);
    assert_eq!(discarded, vec![AssetEvent::LateCompletionDiscarded { id: inflight.id() }]);
    assert!(store.stats().late_discards >= 1);
    assert_eq!(store.get(fresh), Ok(&vec![0xAA]));
    assert_eq!(store.get(inflight), Err(MediaError::StaleHandle));
}

#[test]
fn animation_fixed_step_pause_speed_crossfade_markers_and_unload_retirement() {
    let mut store = AssetStore::<AnimationClip>::new(16).expect("anim store");
    let cycle_clip = AnimationClip {
        name: "cycle".into(),
        duration_ms: 100,
        curves: vec![AnimationCurve {
            target: PropertyTarget(1),
            interpolation: Interpolation::Linear,
            keyframes: vec![Keyframe { time_ms: 0, value: 0.0 }, Keyframe { time_ms: 100, value: 10.0 }],
        }],
        // Unsorted order verifies canonical (time_ms, event_id) dispatch.
        markers: vec![
            AnimationMarker { time_ms: 100, event_id: 30, tag: "end".into() },
            AnimationMarker { time_ms: 40, event_id: 21, tag: "mid_b".into() },
            AnimationMarker { time_ms: 40, event_id: 20, tag: "mid_a".into() },
            AnimationMarker { time_ms: 0, event_id: 10, tag: "start".into() },
        ],
    };
    let h_cycle = store.insert_loaded("anim/cycle", AssetKind::AnimationClip, cycle_clip).expect("insert cycle");

    // 1. 20 ms fixed stepping + pause/resume/pause_all zero-duplicate guarantee.
    let mut mixer = AnimationMixer::new(16).expect("anim mixer");
    let inst = mixer.play(h_cycle, AnimPlayConfig::default(), &store).expect("play cycle");
    let mut events = Vec::new();
    mixer.advance(FIXED_DT_MS, 1, &store, &mut events).expect("tick 1");
    mixer.advance(FIXED_DT_MS, 2, &store, &mut events).expect("tick 2");
    assert_eq!(events.iter().map(|e| e.event_id).collect::<Vec<_>>(), [10, 20, 21]);
    assert_eq!(mixer.instance_time_ms(inst), Some(40));

    mixer.pause(inst).expect("pause inst");
    assert_eq!(mixer.instance_state(inst), Some(AnimPlaybackState::Paused));
    events.clear();
    for tick in 3..=6u64 {
        mixer.advance(FIXED_DT_MS, tick, &store, &mut events).expect("paused tick");
    }
    assert!(events.is_empty());
    assert_eq!(mixer.instance_time_ms(inst), Some(40));

    mixer.resume(inst).expect("resume inst");
    mixer.advance(0, 7, &store, &mut events).expect("zero dt");
    mixer.advance(FIXED_DT_MS, 8, &store, &mut events).expect("post-resume tick");
    assert!(events.is_empty());
    assert_eq!(mixer.instance_time_ms(inst), Some(60));

    mixer.pause_all();
    for tick in 9..=11u64 {
        mixer.advance(FIXED_DT_MS, tick, &store, &mut events).expect("global paused tick");
    }
    assert!(events.is_empty());
    assert_eq!(mixer.instance_time_ms(inst), Some(60));

    mixer.resume_all();
    mixer.advance(FIXED_DT_MS, 12, &store, &mut events).expect("resume tick 12");
    mixer.advance(FIXED_DT_MS, 13, &store, &mut events).expect("resume tick 13");
    assert_eq!(events.iter().map(|e| e.event_id).collect::<Vec<_>>(), [30]);
    assert_eq!(mixer.instance_state(inst), Some(AnimPlaybackState::Finished));

    // 2. 0.5x / 2.0x / 4.0x speed marker exactness and multi-loop single-tick order.
    let expected_three_loops = [10, 20, 21, 30, 10, 20, 21, 30, 10, 20, 21, 30];
    for (speed, ticks) in [(0.5f32, 32u64), (2.0, 10), (4.0, 6)] {
        let mut speed_mixer = AnimationMixer::new(4).expect("speed mixer");
        let cfg = AnimPlayConfig { repeat: RepeatMode::Count(3), speed, ..AnimPlayConfig::default() };
        let id = speed_mixer.play(h_cycle, cfg, &store).expect("play speed");
        let mut speed_events = Vec::new();
        for tick in 1..=ticks {
            speed_mixer.advance(FIXED_DT_MS, tick, &store, &mut speed_events).expect("speed advance");
        }
        assert_eq!(
            speed_events.iter().map(|e| e.event_id).collect::<Vec<_>>(),
            expected_three_loops,
            "marker mismatch at speed {speed}"
        );
        assert_eq!(speed_mixer.instance_state(id), Some(AnimPlaybackState::Finished));
    }

    let rapid_clip = AnimationClip {
        name: "rapid".into(),
        duration_ms: 20,
        curves: Vec::new(),
        markers: vec![
            AnimationMarker { time_ms: 15, event_id: 2, tag: "b".into() },
            AnimationMarker { time_ms: 5, event_id: 1, tag: "a".into() },
        ],
    };
    let h_rapid = store.insert_loaded("anim/rapid", AssetKind::AnimationClip, rapid_clip).expect("insert rapid");
    let mut rapid_mixer = AnimationMixer::new(4).expect("rapid mixer");
    rapid_mixer.play(h_rapid, AnimPlayConfig::looping().with_speed(4.0), &store).expect("play rapid");
    let mut rapid_events = Vec::new();
    rapid_mixer.advance(FIXED_DT_MS, 1, &store, &mut rapid_events).expect("multi-loop tick");
    assert_eq!(rapid_events.iter().map(|e| e.event_id).collect::<Vec<_>>(), [1, 2, 1, 2, 1, 2, 1, 2]);
    assert!(rapid_events.iter().all(|e| e.sim_tick == 1));

    // 3. Crossfade + Override/Additive blending.
    let const_clip = |name: &str, value: f32| AnimationClip {
        name: name.into(),
        duration_ms: 200,
        curves: vec![AnimationCurve {
            target: PropertyTarget(1),
            interpolation: Interpolation::Linear,
            keyframes: vec![Keyframe { time_ms: 0, value }, Keyframe { time_ms: 200, value }],
        }],
        markers: Vec::new(),
    };
    let h_a = store.insert_loaded("anim/a", AssetKind::AnimationClip, const_clip("a", 10.0)).expect("a");
    let h_b = store.insert_loaded("anim/b", AssetKind::AnimationClip, const_clip("b", 30.0)).expect("b");
    let h_add = store.insert_loaded("anim/add", AssetKind::AnimationClip, const_clip("add", 6.0)).expect("add");

    let mut blend_mixer = AnimationMixer::new(8).expect("blend mixer");
    let id_a = blend_mixer.play(h_a, AnimPlayConfig::looping(), &store).expect("play a");
    let id_b = blend_mixer.crossfade(id_a, h_b, AnimPlayConfig::looping(), 100, &store).expect("crossfade a->b");
    let mut blend_events = Vec::new();
    blend_mixer.advance(50, 1, &store, &mut blend_events).expect("midpoint");
    assert_approx(blend_mixer.sample(&store)[&PropertyTarget(1)], 20.0, 1e-4);

    blend_mixer
        .play(h_add, AnimPlayConfig::looping().with_blend(BlendMode::Additive).with_weight(0.5), &store)
        .expect("layer additive");
    assert_approx(blend_mixer.sample(&store)[&PropertyTarget(1)], 23.0, 1e-4);

    blend_mixer.advance(50, 2, &store, &mut blend_events).expect("fade done");
    assert_eq!(blend_mixer.instance_state(id_a), None);
    assert_eq!(blend_mixer.instance_state(id_b), Some(AnimPlaybackState::Playing));
    assert_approx(blend_mixer.sample(&store)[&PropertyTarget(1)], 33.0, 1e-4);

    // 4. Unloading an active clip retires the instance with zero ghost events.
    let h_survivor = store
        .insert_loaded(
            "anim/survivor",
            AssetKind::AnimationClip,
            build_pulse_clip("survivor", PropertyTarget(2), 100, 40, 1.0, 99).expect("survivor clip"),
        )
        .expect("insert survivor");
    let mut retire_mixer = AnimationMixer::new(8).expect("retire mixer");
    let id_victim = retire_mixer.play(h_cycle, AnimPlayConfig::looping(), &store).expect("play victim");
    let id_survivor = retire_mixer.play(h_survivor, AnimPlayConfig::looping(), &store).expect("play survivor");

    store.unload(h_cycle).expect("unload active clip");
    let mut retire_events = Vec::new();
    for tick in 1..=3u64 {
        retire_mixer.advance(FIXED_DT_MS, tick, &store, &mut retire_events).expect("post-unload step");
    }
    assert_eq!(retire_mixer.instance_state(id_victim), None);
    assert_eq!(retire_mixer.instance_state(id_survivor), Some(AnimPlaybackState::Playing));
    assert_eq!(retire_mixer.retired_unloaded_total(), 1);
    assert!(!retire_events.is_empty());
    assert!(retire_events.iter().all(|ev| ev.instance == id_survivor && ev.clip == h_survivor.id()));
}

#[test]
fn audio_bus_mute_fade_dedup_voice_stealing_and_four_layer_truthfulness() {
    const BUS_SFX: AudioBusId = AudioBusId(1);
    const BUS_BGM: AudioBusId = AudioBusId(2);
    const BUS_ALERT: AudioBusId = AudioBusId(3);

    let mut store = AssetStore::<AudioClip>::new(16).expect("audio store");
    let h_sfx = store
        .insert_loaded(
            "audio/sfx.wav",
            AssetKind::AudioClip,
            AudioClip::synthesize_tone("sfx", 440, 400, SAMPLE_RATE_HZ, 0.5).expect("sfx"),
        )
        .expect("insert sfx");
    let h_bgm = store
        .insert_loaded(
            "audio/bgm.wav",
            AssetKind::AudioClip,
            AudioClip::synthesize_tone("bgm", 220, 400, SAMPLE_RATE_HZ, 0.5).expect("bgm"),
        )
        .expect("insert bgm");
    let h_alert = store
        .insert_loaded(
            "audio/alert.wav",
            AssetKind::AudioClip,
            AudioClip::synthesize_tone("alert", 880, 400, SAMPLE_RATE_HZ, 0.6).expect("alert"),
        )
        .expect("insert alert");

    // Part A: Bus gain/mute propagation, fade_bus, and stop_voice_faded.
    let mut ctrl_mixer = AudioMixer::new(8).expect("ctrl mixer");
    ctrl_mixer.define_bus(BUS_SFX, BusConfig { gain: 0.8, muted: false, max_voices: 4 }).expect("sfx bus");
    ctrl_mixer.define_bus(BUS_BGM, BusConfig { gain: 1.0, muted: false, max_voices: 4 }).expect("bgm bus");
    let mut ctrl_backend = RecordingAudioBackend::new(true);

    let v_sfx =
        match ctrl_mixer.play(h_sfx, AudioPlayParams::looping(BUS_SFX).with_gain(0.5), 1, &store, &mut ctrl_backend) {
            AudioDecision::Played(id) => id,
            other => panic!("expected Played, got {other:?}"),
        };
    let v_bgm = match ctrl_mixer.play(h_bgm, AudioPlayParams::looping(BUS_BGM), 1, &store, &mut ctrl_backend) {
        AudioDecision::Played(id) => id,
        other => panic!("expected Played, got {other:?}"),
    };

    ctrl_backend.ops.clear();
    ctrl_mixer.set_master_gain(0.5, 2, &mut ctrl_backend).expect("master gain");
    assert_eq!(ctrl_backend.ops.len(), 2);
    match (&ctrl_backend.ops[0], &ctrl_backend.ops[1]) {
        (
            RecordedBackendOp::UpdateGain { voice: id1, effective_gain: g1 },
            RecordedBackendOp::UpdateGain { voice: id2, effective_gain: g2 },
        ) => {
            assert_eq!((*id1, *id2), (v_sfx, v_bgm));
            assert_approx(*g1, 0.2, 1e-5);
            assert_approx(*g2, 0.5, 1e-5);
        }
        other => panic!("unexpected gain updates: {other:?}"),
    }

    ctrl_backend.ops.clear();
    ctrl_mixer.set_bus_muted(BUS_SFX, true, 3, &mut ctrl_backend).expect("mute sfx");
    assert_eq!(ctrl_backend.ops.len(), 1);
    match &ctrl_backend.ops[0] {
        RecordedBackendOp::UpdateGain { voice, effective_gain } => {
            assert_eq!(*voice, v_sfx);
            assert_approx(*effective_gain, 0.0, 1e-6);
        }
        other => panic!("expected SFX mute UpdateGain, got {other:?}"),
    }
    ctrl_mixer.set_bus_muted(BUS_SFX, false, 4, &mut ctrl_backend).expect("unmute sfx");
    ctrl_mixer.set_master_gain(1.0, 4, &mut ctrl_backend).expect("restore master");

    ctrl_mixer.fade_bus(BUS_BGM, 0.2, 100, 5, &mut ctrl_backend).expect("fade bgm");
    ctrl_backend.ops.clear();
    ctrl_mixer.advance(50, 6, &store, &mut ctrl_backend);
    match ctrl_backend.ops.last() {
        Some(RecordedBackendOp::UpdateGain { voice, effective_gain }) => {
            assert_eq!(*voice, v_bgm);
            assert_approx(*effective_gain, 0.6, 1e-5);
        }
        other => panic!("expected bgm midpoint fade 0.6, got {other:?}"),
    }
    ctrl_backend.ops.clear();
    ctrl_mixer.advance(50, 7, &store, &mut ctrl_backend);
    match ctrl_backend.ops.last() {
        Some(RecordedBackendOp::UpdateGain { voice, effective_gain }) => {
            assert_eq!(*voice, v_bgm);
            assert_approx(*effective_gain, 0.2, 1e-5);
        }
        other => panic!("expected bgm end fade 0.2, got {other:?}"),
    }

    ctrl_mixer.stop_voice_faded(v_bgm, 100, 8, &mut ctrl_backend).expect("fade out bgm");
    ctrl_backend.ops.clear();
    ctrl_mixer.advance(50, 9, &store, &mut ctrl_backend);
    assert_eq!(ctrl_mixer.active_voices(), 2);
    match ctrl_backend.ops.last() {
        Some(RecordedBackendOp::UpdateGain { voice, effective_gain }) => {
            assert_eq!(*voice, v_bgm);
            assert_approx(*effective_gain, 0.1, 1e-5);
        }
        other => panic!("expected faded stop midpoint 0.1, got {other:?}"),
    }
    ctrl_backend.ops.clear();
    ctrl_mixer.advance(50, 10, &store, &mut ctrl_backend);
    assert_eq!(ctrl_mixer.active_voices(), 1);
    assert!(matches!(ctrl_backend.ops.last(), Some(RecordedBackendOp::Stop { voice }) if *voice == v_bgm));

    // Part B & C: Identical dedup + per-bus & global voice stealing on NullAudioBackend vs RecordingAudioBackend(true).
    let run_stress = |backend: &mut dyn AudioBackend| -> (AudioMixer, Vec<i16>) {
        let mut mixer = AudioMixer::new(3).expect("capped mixer");
        mixer.define_bus(BUS_SFX, BusConfig { gain: 1.0, muted: false, max_voices: 2 }).expect("sfx bus");
        mixer.define_bus(BUS_ALERT, BusConfig { gain: 1.0, muted: false, max_voices: 2 }).expect("alert bus");

        let dedup_params = AudioPlayParams::oneshot(BUS_SFX).with_priority(10).with_dedup(55, 4);
        assert!(matches!(mixer.play(h_sfx, dedup_params, 10, &store, backend), AudioDecision::Played(_)));
        assert_eq!(
            mixer.play(h_sfx, dedup_params, 11, &store, backend),
            AudioDecision::SuppressedDuplicate { dedup_key: 55 }
        );
        assert_eq!(
            mixer.play(h_sfx, dedup_params, 12, &store, backend),
            AudioDecision::SuppressedDuplicate { dedup_key: 55 }
        );
        assert!(matches!(mixer.play(h_sfx, dedup_params, 14, &store, backend), AudioDecision::Played(_)));

        // Per-bus cap (2) rejects <= priority and steals lowest priority on higher priority.
        assert_eq!(
            mixer.play(h_sfx, AudioPlayParams::oneshot(BUS_SFX).with_priority(5), 15, &store, backend),
            AudioDecision::RejectedVoiceCap
        );
        assert_eq!(
            mixer.play(h_sfx, AudioPlayParams::oneshot(BUS_SFX).with_priority(10), 15, &store, backend),
            AudioDecision::RejectedVoiceCap
        );
        assert!(matches!(
            mixer.play(h_sfx, AudioPlayParams::oneshot(BUS_SFX).with_priority(30), 15, &store, backend),
            AudioDecision::Played(_)
        ));

        // Global cap (3) filled by BUS_ALERT, rejects equal priority, steals global victim on priority 200.
        assert!(matches!(
            mixer.play(h_alert, AudioPlayParams::oneshot(BUS_ALERT).with_priority(40), 16, &store, backend),
            AudioDecision::Played(_)
        ));
        assert_eq!(
            mixer.play(h_alert, AudioPlayParams::oneshot(BUS_ALERT).with_priority(10), 16, &store, backend),
            AudioDecision::RejectedVoiceCap
        );
        assert!(matches!(
            mixer.play(h_alert, AudioPlayParams::oneshot(BUS_ALERT).with_priority(200), 16, &store, backend),
            AudioDecision::Played(_)
        ));

        let pcm = mixer.render_pcm_step(FIXED_DT_MS, SAMPLE_RATE_HZ, &store).expect("render pcm");
        (mixer, pcm)
    };

    let mut null_backend = NullAudioBackend::default();
    let (mut headless_mixer, headless_pcm) = run_stress(&mut null_backend);

    let mut device_backend = RecordingAudioBackend::new(true);
    let (mut device_mixer, device_pcm) = run_stress(&mut device_backend);

    // Offline PCM is identical and carries non-zero audio energy when unmuted.
    assert_eq!(headless_pcm.len(), 320);
    assert_eq!(headless_pcm, device_pcm);
    assert!(pcm_energy(&headless_pcm) > 0);

    // Muting silences offline soft-mix output while still accounting rendered frames.
    headless_mixer.set_master_muted(true, 17, &mut null_backend);
    let muted_pcm = headless_mixer.render_pcm_step(FIXED_DT_MS, SAMPLE_RATE_HZ, &store).expect("muted pcm");
    assert_eq!(muted_pcm.len(), 320);
    assert!(muted_pcm.iter().all(|&sample| sample == 0));

    // Strict 4-layer separation on NullAudioBackend.
    let headless_status = headless_mixer.status(&null_backend);
    assert!(!headless_status.device_available);
    assert!(headless_status.degraded);
    assert!(headless_status.event_triggered > headless_status.scheduled_voice);
    assert_eq!(headless_status.event_triggered, 10);
    assert_eq!(headless_status.scheduled_voice, 5);
    assert_eq!(headless_status.rendered_pcm_frames, 640);
    assert_eq!(headless_status.device_output_voices, 0);
    assert_eq!(headless_status.suppressed_total, 2);
    assert_eq!(headless_status.stolen_total, 2);

    let headless_events = headless_mixer.drain_events();
    let headless_started: Vec<_> = headless_events.iter().filter(|e| matches!(e, AudioEvent::Started { .. })).collect();
    assert_eq!(headless_started.len(), 5);
    assert!(
        headless_started
            .iter()
            .all(|e| matches!(**e, AudioEvent::Started { device_output: false, degraded_no_device: true, .. }))
    );
    assert_eq!(
        headless_events.iter().filter(|e| matches!(**e, AudioEvent::SuppressedDuplicate { dedup_key: 55, .. })).count(),
        2
    );
    assert_eq!(
        headless_events
            .iter()
            .filter(|e| matches!(**e, AudioEvent::Stopped { reason: StopReason::VoiceStolen, .. }))
            .count(),
        2
    );

    // Strict 4-layer separation on RecordingAudioBackend::new(true).
    let device_status = device_mixer.status(&device_backend);
    assert!(device_status.device_available);
    assert!(!device_status.degraded);
    assert_eq!(device_status.event_triggered, 10);
    assert_eq!(device_status.scheduled_voice, 5);
    assert_eq!(device_status.rendered_pcm_frames, 320);
    assert_eq!(device_status.device_output_voices, device_status.scheduled_voice);
    assert_eq!(device_status.suppressed_total, 2);
    assert_eq!(device_status.stolen_total, 2);

    let device_events = device_mixer.drain_events();
    let device_started: Vec<_> = device_events.iter().filter(|e| matches!(e, AudioEvent::Started { .. })).collect();
    assert_eq!(device_started.len(), 5);
    assert!(
        device_started
            .iter()
            .all(|e| matches!(**e, AudioEvent::Started { device_output: true, degraded_no_device: false, .. }))
    );
}

#[test]
fn generation_reset_clears_all_subsystems_and_invalidates_old_handles() {
    const BUS_SFX: AudioBusId = AudioBusId(1);
    const PROP_PULSE: PropertyTarget = PropertyTarget(7);
    const DEDUP_KEY: u64 = 999;

    let mut runtime = MediaRuntime::new(8, 8, 8).expect("create runtime");
    runtime.audio.define_bus(BUS_SFX, BusConfig::default()).expect("define bus");
    let mut backend = NullAudioBackend::default();

    let pulse = build_pulse_clip("pulse", PROP_PULSE, 100, 40, 1.0, 77).expect("pulse clip");
    let tone = AudioClip::synthesize_tone("tone", 440, 200, SAMPLE_RATE_HZ, 0.5).expect("tone clip");
    let old_anim = runtime.anim_assets.insert_loaded("scene/pulse", AssetKind::AnimationClip, pulse).expect("anim");
    let old_audio = runtime.audio_assets.insert_loaded("scene/tone", AssetKind::AudioClip, tone).expect("audio");

    let (started_tx, started_rx) = mpsc::channel();
    let (release_tx, release_rx) = mpsc::channel();
    let old_inflight = runtime
        .audio_assets
        .load_async("scene/inflight", AssetKind::AudioClip, move || {
            let _ = started_tx.send(());
            let _ = release_rx.recv();
            AudioClip::synthesize_tone("late", 520, 100, SAMPLE_RATE_HZ, 0.4).map_err(|_| AssetError::DecodeError)
        })
        .expect("spawn inflight");
    started_rx.recv().expect("inflight started");

    let old_anim_inst =
        runtime.animations.play(old_anim, AnimPlayConfig::looping(), &runtime.anim_assets).expect("play anim");
    runtime.animations.pause_all();

    let dedup_params = AudioPlayParams::looping(BUS_SFX).with_dedup(DEDUP_KEY, 100);
    let old_voice = match runtime.audio.play(old_audio, dedup_params, 2, &runtime.audio_assets, &mut backend) {
        AudioDecision::Played(id) => id,
        other => panic!("expected Played, got {other:?}"),
    };
    assert_eq!(
        runtime.audio.play(old_audio, dedup_params, 3, &runtime.audio_assets, &mut backend),
        AudioDecision::SuppressedDuplicate { dedup_key: DEDUP_KEY }
    );
    runtime.audio.fade_bus(BUS_SFX, 0.1, 200, 3, &mut backend).expect("start bus fade");
    let _ = runtime.audio.drain_events();

    let anim_epoch_before = runtime.anim_assets.stats().generation_epoch;
    let audio_epoch_before = runtime.audio_assets.stats().generation_epoch;

    // Reset generation with full asset unload.
    runtime.reset_generation(10, true, &mut backend);

    assert_eq!(runtime.animations.active_count(), 0);
    assert!(!runtime.animations.is_all_paused());
    assert_eq!(runtime.animations.instance_state(old_anim_inst), None);
    assert_eq!(runtime.audio.active_voices(), 0);
    let reset_events = runtime.audio.drain_events();
    assert!(reset_events.iter().any(|ev| matches!(
        *ev,
        AudioEvent::Stopped { voice, bus, reason: StopReason::GenerationReset, tick: 10 }
            if voice == old_voice && bus == BUS_SFX
    )));

    assert_eq!(runtime.anim_assets.stats().loaded, 0);
    assert_eq!(runtime.audio_assets.stats().loaded, 0);
    assert_eq!(runtime.audio_assets.stats().loading, 0);
    assert_eq!(runtime.anim_assets.stats().generation_epoch, anim_epoch_before + 1);
    assert_eq!(runtime.audio_assets.stats().generation_epoch, audio_epoch_before + 1);
    assert_eq!(runtime.anim_assets.handle_by_key("scene/pulse"), None);
    assert_eq!(runtime.audio_assets.handle_by_key("scene/tone"), None);

    // All old handles are rejected as StaleHandle across stores, animation mixer, and audio mixer.
    assert_eq!(runtime.anim_assets.get(old_anim), Err(MediaError::StaleHandle));
    assert_eq!(runtime.anim_assets.unload(old_anim), Err(MediaError::StaleHandle));
    assert_eq!(runtime.audio_assets.get(old_audio), Err(MediaError::StaleHandle));
    assert_eq!(runtime.audio_assets.unload(old_audio), Err(MediaError::StaleHandle));
    assert_eq!(
        runtime.animations.play(old_anim, AnimPlayConfig::default(), &runtime.anim_assets),
        Err(MediaError::StaleHandle)
    );
    assert_eq!(
        runtime.audio.play(old_audio, AudioPlayParams::oneshot(BUS_SFX), 11, &runtime.audio_assets, &mut backend),
        AudioDecision::RejectedAsset(MediaError::StaleHandle)
    );

    // Pre-reset in-flight async load is cleanly discarded after generation reset.
    release_tx.send(()).expect("release inflight");
    let late = poll_until_events(&mut runtime.audio_assets, 1);
    assert_eq!(late, vec![AssetEvent::LateCompletionDiscarded { id: old_inflight.id() }]);
    assert_eq!(runtime.audio_assets.stats().late_discards, 1);

    // Fresh scene startup works cleanly with the same keys and zero leftover cooldown/pause/fade state.
    let fresh_anim = runtime
        .anim_assets
        .insert_loaded(
            "scene/pulse",
            AssetKind::AnimationClip,
            build_pulse_clip("pulse_v2", PROP_PULSE, 100, 40, 1.0, 88).expect("pulse_v2"),
        )
        .expect("insert fresh anim");
    let fresh_audio = runtime
        .audio_assets
        .insert_loaded(
            "scene/tone",
            AssetKind::AudioClip,
            AudioClip::synthesize_tone("tone_v2", 520, 200, SAMPLE_RATE_HZ, 0.5).expect("tone_v2"),
        )
        .expect("insert fresh audio");
    assert!(fresh_anim.generation() > old_anim.generation());
    assert!(fresh_audio.generation() > old_audio.generation());

    // Cooldown for DEDUP_KEY was cleared, so tick 11 (within old 100-tick cooldown) plays immediately.
    let fresh_voice = match runtime.audio.play(fresh_audio, dedup_params, 11, &runtime.audio_assets, &mut backend) {
        AudioDecision::Played(id) => id,
        other => panic!("expected fresh voice after reset_generation, got {other:?}"),
    };
    let fresh_anim_inst =
        runtime.animations.play(fresh_anim, AnimPlayConfig::default(), &runtime.anim_assets).expect("play fresh anim");

    let step1 = runtime.step(FIXED_DT_MS, 12, 8, &mut backend).expect("fresh step 1");
    let step2 = runtime.step(FIXED_DT_MS, 13, 8, &mut backend).expect("fresh step 2");
    assert_approx(step1.sampled_properties[&PROP_PULSE], 0.5, 1e-4);
    assert_approx(step2.sampled_properties[&PROP_PULSE], 1.0, 1e-4);
    assert_eq!(step2.animation_events.len(), 1);
    assert_eq!(step2.animation_events[0].instance, fresh_anim_inst);
    assert_eq!(step2.animation_events[0].event_id, 88);

    // Verify cleared bus fade: no spurious BusChanged event from pre-reset fade_bus.
    assert!(!step1.audio_events.iter().any(|ev| matches!(*ev, AudioEvent::BusChanged { .. })));
    assert!(!step2.audio_events.iter().any(|ev| matches!(*ev, AudioEvent::BusChanged { .. })));
    assert!(step1.audio_events.iter().any(|ev| matches!(
        *ev,
        AudioEvent::Started { voice, device_output: false, degraded_no_device: true, .. } if voice == fresh_voice
    )));

    let fresh_pcm = runtime.audio.render_pcm_step(FIXED_DT_MS, SAMPLE_RATE_HZ, &runtime.audio_assets).expect("pcm");
    assert_eq!(fresh_pcm.len(), 320);
    assert!(pcm_energy(&fresh_pcm) > 0);
    assert_eq!(runtime.audio.status(&backend).device_output_voices, 0);
}
