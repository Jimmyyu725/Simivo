#![forbid(unsafe_code)]

use bevy_app::{App, TaskPoolPlugin};
use bevy_asset::io::memory::{Dir, MemoryAssetReader};
use bevy_asset::io::{AssetSourceBuilder, AssetSourceId};
use bevy_asset::{AssetApp, AssetMetaCheck, AssetPlugin, AssetServer, Assets};
use bevy_math::Vec3;
use bevy_transform::components::Transform;
use simivo_bevy::{SimivoAnimated, SimivoAnimationAsset, SimivoAudioAsset, SimivoMediaPlugin, SimivoMediaResource};
use simivo_media::animation::{AnimPlayConfig, AnimationClip, PropertyTarget};
use simivo_media::asset::{AssetError, LoadState};
use simivo_media::audio::{AudioBusId, AudioDecision, AudioEvent, AudioPlayParams, BusConfig, StopReason};
use simivo_media::runtime::{ProceduralToneSpec, build_procedural_wav, build_pulse_clip};
use std::path::Path;
use std::time::Duration;

fn build_headless_media_app(dir: Dir) -> App {
    let mut app = App::new();
    app.register_asset_source(
        AssetSourceId::Default,
        AssetSourceBuilder::new(move || Box::new(MemoryAssetReader { root: dir.clone() })),
    )
    .add_plugins((
        TaskPoolPlugin::default(),
        AssetPlugin {
            watch_for_changes_override: Some(false),
            use_asset_processor_override: Some(false),
            meta_check: AssetMetaCheck::Never,
            ..Default::default()
        },
        SimivoMediaPlugin::default(),
    ));
    app
}

fn run_until(app: &mut App, mut predicate: impl FnMut(&App) -> bool) {
    for _ in 0..2_000 {
        app.update();
        if predicate(app) {
            return;
        }
        std::thread::sleep(Duration::from_millis(1));
    }
    panic!("bounded loop expired before media condition became true");
}

#[test]
fn bevy_asset_loaders_sync_wav_and_anim_into_simivo_runtime_and_drive_transform() {
    let target = PropertyTarget(1);
    let peak_event_id = 7;
    let tone = ProceduralToneSpec { freq_hz: 440, duration_ms: 100, sample_rate: 16_000, amplitude: 0.5 };
    let wav_bytes = build_procedural_wav("ping", tone).expect("build procedural wav");
    let pulse_clip = build_pulse_clip("pulse", target, 100, 40, 2.0, peak_event_id).expect("build pulse clip");
    let anim_json = serde_json::to_string(&pulse_clip).expect("serialize pulse clip");

    let dir = Dir::default();
    dir.insert_asset(Path::new("audio/ping.wav"), wav_bytes);
    dir.insert_asset_text(Path::new("anim/pulse.simivo_anim.json"), &anim_json);

    let mut app = build_headless_media_app(dir);
    let entity = app
        .world_mut()
        .spawn((
            Transform::IDENTITY,
            SimivoAnimated { translate_x: Some(target), uniform_scale: Some(target), ..Default::default() },
        ))
        .id();

    let (bevy_audio, bevy_anim) = {
        let server = app.world().resource::<AssetServer>();
        (
            server.load::<SimivoAudioAsset>("audio/ping.wav"),
            server.load::<SimivoAnimationAsset>("anim/pulse.simivo_anim.json"),
        )
    };

    let sfx_bus = AudioBusId(1);
    let (simivo_audio, simivo_anim) = {
        let mut media = app.world_mut().resource_mut::<SimivoMediaResource>();
        let audio = media.register_audio_handle("audio/ping.wav", &bevy_audio).expect("register audio handle");
        let anim = media.register_anim_handle("anim/pulse.simivo_anim.json", &bevy_anim).expect("register anim handle");
        assert_eq!(media.simivo_audio_handle(bevy_audio.id()), Some(audio));
        assert_eq!(media.simivo_anim_handle(bevy_anim.id()), Some(anim));
        media.runtime_mut().audio.define_bus(sfx_bus, BusConfig::default()).expect("define sfx bus");
        (audio, anim)
    };

    run_until(&mut app, |app| {
        let media = app.world().resource::<SimivoMediaResource>();
        let runtime = media.runtime();
        runtime.audio_assets.state(simivo_audio) == LoadState::Loaded
            && runtime.anim_assets.state(simivo_anim) == LoadState::Loaded
    });

    // Extra update flushes any queued Added event without spuriously bumping version above 1.
    app.update();
    {
        let media = app.world().resource::<SimivoMediaResource>();
        assert!(media.failed_loads().is_empty());
        let runtime = media.runtime();
        assert_eq!(runtime.audio_assets.version(simivo_audio), Some(1));
        assert_eq!(runtime.anim_assets.version(simivo_anim), Some(1));
        let loaded_wav = runtime.audio_assets.get(simivo_audio).expect("loaded wav clip");
        assert_eq!(loaded_wav.name, "audio/ping.wav");
        assert_eq!(loaded_wav.sample_rate, 16_000);
        assert_eq!(loaded_wav.duration_ms, 100);
    }

    let anim_inst = {
        let mut media = app.world_mut().resource_mut::<SimivoMediaResource>();
        let runtime = media.runtime_mut();
        runtime
            .animations
            .play(simivo_anim, AnimPlayConfig::default(), &runtime.anim_assets)
            .expect("play pulse animation")
    };

    // Tick 1 (20 ms): smoothstep midpoint -> 1.0, marker not yet crossed.
    app.world_mut().resource_mut::<SimivoMediaResource>().queue_step(20, 1);
    app.update();
    {
        let media = app.world().resource::<SimivoMediaResource>();
        assert!(media.last_output().animation_events.is_empty());
        let transform = app.world().get::<Transform>(entity).expect("animated entity transform");
        assert!((transform.translation.x - 1.0).abs() < 1e-4, "expected x ~ 1.0, got {}", transform.translation.x);
        assert!((transform.scale - Vec3::splat(1.0)).length() < 1e-4);
    }

    // Tick 2 (40 ms): peak value 2.0 and exact marker event on sim_tick 2.
    app.world_mut().resource_mut::<SimivoMediaResource>().queue_step(20, 2);
    app.update();
    {
        let media = app.world().resource::<SimivoMediaResource>();
        let events = &media.last_output().animation_events;
        assert_eq!(events.len(), 1);
        assert_eq!(events[0].instance, anim_inst);
        assert_eq!(events[0].clip, simivo_anim.id());
        assert_eq!(events[0].event_id, peak_event_id);
        assert_eq!(events[0].clip_time_ms, 40);
        assert_eq!(events[0].sim_tick, 2);

        let transform = app.world().get::<Transform>(entity).expect("animated entity transform");
        assert!((transform.translation.x - 2.0).abs() < 1e-4, "expected x ~ 2.0, got {}", transform.translation.x);
        assert!((transform.scale - Vec3::splat(2.0)).length() < 1e-4);
    }

    let decision = {
        let mut media = app.world_mut().resource_mut::<SimivoMediaResource>();
        let (runtime, backend) = media.runtime_and_backend_mut();
        runtime.audio.play(simivo_audio, AudioPlayParams::oneshot(sfx_bus), 2, &runtime.audio_assets, backend)
    };
    assert!(matches!(decision, AudioDecision::Played(_)));

    {
        let media = app.world().resource::<SimivoMediaResource>();
        let status = media.runtime().audio.status(media.backend());
        assert!(!status.device_available);
        assert!(status.degraded);
        assert_eq!(status.device_output_voices, 0);
        assert!(status.event_triggered > 0);
        assert!(status.scheduled_voice > 0);
        assert_eq!(status.active_voices, 1);
    }

    // Step ticks 3..=7 (20 ms each): animation returns to 0.0 (scale clamped to 0.001) and oneshot audio finishes.
    for tick in 3..=7u64 {
        app.world_mut().resource_mut::<SimivoMediaResource>().queue_step(20, tick);
        app.update();
    }

    {
        let transform = app.world().get::<Transform>(entity).expect("animated entity transform");
        assert!(transform.translation.x.abs() < 1e-4, "expected x ~ 0.0, got {}", transform.translation.x);
        assert!((transform.scale - Vec3::splat(0.001)).length() < 1e-5);

        let media = app.world().resource::<SimivoMediaResource>();
        let status = media.runtime().audio.status(media.backend());
        assert!(status.degraded);
        assert_eq!(status.device_output_voices, 0);
        assert_eq!(status.active_voices, 0);
        assert_eq!(status.finished_total, 1);
    }

    // Keep Bevy handles alive for the duration of the test.
    drop((bevy_audio, bevy_anim));
}

#[test]
fn bevy_asset_reload_removal_and_corrupt_load_failure_propagation() {
    let target = PropertyTarget(2);
    let tone_v1 = ProceduralToneSpec { freq_hz: 440, duration_ms: 200, sample_rate: 16_000, amplitude: 0.4 };
    let tone_v2 = ProceduralToneSpec { freq_hz: 880, duration_ms: 200, sample_rate: 16_000, amplitude: 0.6 };
    let wav_v1 = build_procedural_wav("beep_v1", tone_v1).expect("build wav v1");
    let wav_v2 = build_procedural_wav("beep_v2", tone_v2).expect("build wav v2");

    let anim_v1 = build_pulse_clip("lift_v1", target, 200, 100, 4.0, 11).expect("build lift clip");
    let anim_v1_json = serde_json::to_string(&anim_v1).expect("serialize lift clip");
    let invalid_zero_dur =
        AnimationClip { name: "zero".into(), duration_ms: 0, curves: Vec::new(), markers: Vec::new() };
    let zero_dur_json = serde_json::to_string(&invalid_zero_dur).expect("serialize invalid clip");

    let dir = Dir::default();
    dir.insert_asset(Path::new("audio/beep.wav"), wav_v1);
    dir.insert_asset_text(Path::new("anim/lift.anim.json"), &anim_v1_json);
    dir.insert_asset(Path::new("audio/corrupt.wav"), b"NOT_A_VALID_RIFF_WAVE".to_vec());
    dir.insert_asset_text(Path::new("anim/broken.anim.json"), "{ malformed json");
    dir.insert_asset_text(Path::new("anim/zero_dur.simivo_anim.json"), &zero_dur_json);

    let mut app = build_headless_media_app(dir.clone());
    let (bevy_audio, bevy_anim, bevy_corrupt_wav, bevy_broken_anim, bevy_zero_anim) = {
        let server = app.world().resource::<AssetServer>();
        (
            server.load::<SimivoAudioAsset>("audio/beep.wav"),
            server.load::<SimivoAnimationAsset>("anim/lift.anim.json"),
            server.load::<SimivoAudioAsset>("audio/corrupt.wav"),
            server.load::<SimivoAnimationAsset>("anim/broken.anim.json"),
            server.load::<SimivoAnimationAsset>("anim/zero_dur.simivo_anim.json"),
        )
    };

    let sfx_bus = AudioBusId(1);
    let (simivo_audio, simivo_anim, simivo_corrupt_wav, simivo_broken_anim, simivo_zero_anim) = {
        let mut media = app.world_mut().resource_mut::<SimivoMediaResource>();
        let audio = media.register_audio_handle("audio/beep.wav", &bevy_audio).expect("register beep");
        let anim = media.register_anim_handle("anim/lift.anim.json", &bevy_anim).expect("register lift");
        let corrupt =
            media.register_audio_handle("audio/corrupt.wav", &bevy_corrupt_wav).expect("register corrupt wav");
        let broken =
            media.register_anim_handle("anim/broken.anim.json", &bevy_broken_anim).expect("register broken anim");
        let zero = media
            .register_anim_handle("anim/zero_dur.simivo_anim.json", &bevy_zero_anim)
            .expect("register zero duration anim");
        media.runtime_mut().audio.define_bus(sfx_bus, BusConfig::default()).expect("define bus");
        (audio, anim, corrupt, broken, zero)
    };

    run_until(&mut app, |app| {
        let media = app.world().resource::<SimivoMediaResource>();
        let runtime = media.runtime();
        runtime.audio_assets.state(simivo_audio) == LoadState::Loaded
            && runtime.anim_assets.state(simivo_anim) == LoadState::Loaded
            && matches!(runtime.audio_assets.state(simivo_corrupt_wav), LoadState::Failed(_))
            && matches!(runtime.anim_assets.state(simivo_broken_anim), LoadState::Failed(_))
            && matches!(runtime.anim_assets.state(simivo_zero_anim), LoadState::Failed(_))
    });

    // Extra update confirms healthy versions stay at 1 and failures did not pollute healthy assets.
    app.update();
    let initial_audio_digest = {
        let media = app.world().resource::<SimivoMediaResource>();
        assert_eq!(media.failed_loads().len(), 3);
        assert!(media.failed_loads().iter().any(|(key, _)| key == "audio/corrupt.wav"));
        assert!(media.failed_loads().iter().any(|(key, _)| key == "anim/broken.anim.json"));
        assert!(media.failed_loads().iter().any(|(key, _)| key == "anim/zero_dur.simivo_anim.json"));

        let runtime = media.runtime();
        assert_eq!(runtime.audio_assets.state(simivo_corrupt_wav), LoadState::Failed(AssetError::InvalidFormat));
        assert_eq!(runtime.anim_assets.state(simivo_broken_anim), LoadState::Failed(AssetError::InvalidFormat));
        assert_eq!(runtime.anim_assets.state(simivo_zero_anim), LoadState::Failed(AssetError::InvalidFormat));
        assert_eq!(runtime.audio_assets.version(simivo_audio), Some(1));
        assert_eq!(runtime.anim_assets.version(simivo_anim), Some(1));
        runtime.audio_assets.get(simivo_audio).expect("healthy audio").digest()
    };

    // Reload audio via AssetServer::reload after replacing bytes, and modify animation in-place via Assets::get_mut.
    dir.insert_asset(Path::new("audio/beep.wav"), wav_v2);
    app.world().resource::<AssetServer>().reload("audio/beep.wav");
    {
        let mut anim_assets = app.world_mut().resource_mut::<Assets<SimivoAnimationAsset>>();
        let mut anim_asset = anim_assets.get_mut(&bevy_anim).expect("mutable anim asset");
        anim_asset.clip.name = "lift_v2".into();
    }

    run_until(&mut app, |app| {
        let media = app.world().resource::<SimivoMediaResource>();
        let runtime = media.runtime();
        runtime.audio_assets.version(simivo_audio) == Some(2) && runtime.anim_assets.version(simivo_anim) == Some(2)
    });

    {
        let media = app.world().resource::<SimivoMediaResource>();
        let runtime = media.runtime();
        assert_eq!(runtime.audio_assets.stats().reloaded_total, 1);
        assert_eq!(runtime.anim_assets.stats().reloaded_total, 1);
        assert_ne!(runtime.audio_assets.get(simivo_audio).expect("reloaded audio").digest(), initial_audio_digest);
        assert_eq!(runtime.anim_assets.get(simivo_anim).expect("modified anim").name, "lift_v2");
    }

    // Start looping playback on both healthy assets, then remove them from Bevy Assets to verify clean retirement.
    {
        let mut media = app.world_mut().resource_mut::<SimivoMediaResource>();
        let (runtime, backend) = media.runtime_and_backend_mut();
        runtime
            .animations
            .play(simivo_anim, AnimPlayConfig::looping(), &runtime.anim_assets)
            .expect("play looping animation");
        let decision =
            runtime.audio.play(simivo_audio, AudioPlayParams::looping(sfx_bus), 1, &runtime.audio_assets, backend);
        assert!(matches!(decision, AudioDecision::Played(_)));
        assert_eq!(runtime.animations.active_count(), 1);
        assert_eq!(runtime.audio.active_voices(), 1);
    }

    assert!(app.world_mut().resource_mut::<Assets<SimivoAudioAsset>>().remove(&bevy_audio).is_some());
    assert!(app.world_mut().resource_mut::<Assets<SimivoAnimationAsset>>().remove(&bevy_anim).is_some());

    let mut saw_unloaded_audio_stop = false;
    run_until(&mut app, |app| {
        let media = app.world().resource::<SimivoMediaResource>();
        if media
            .last_output()
            .audio_events
            .iter()
            .any(|ev| matches!(ev, AudioEvent::Stopped { reason: StopReason::AssetUnloaded, .. }))
        {
            saw_unloaded_audio_stop = true;
        }
        let runtime = media.runtime();
        runtime.audio_assets.state(simivo_audio) == LoadState::Unloaded
            && runtime.anim_assets.state(simivo_anim) == LoadState::Unloaded
    });

    assert!(saw_unloaded_audio_stop, "expected StopReason::AssetUnloaded when Bevy asset is removed");
    {
        let media = app.world().resource::<SimivoMediaResource>();
        assert!(media.simivo_audio_handle(bevy_audio.id()).is_none());
        assert!(media.simivo_anim_handle(bevy_anim.id()).is_none());
        let runtime = media.runtime();
        assert_eq!(runtime.animations.active_count(), 0);
        assert_eq!(runtime.animations.retired_unloaded_total(), 1);
        assert_eq!(runtime.audio.active_voices(), 0);
    }

    // Exercise reset_generation cleanly after removals.
    app.world_mut().resource_mut::<SimivoMediaResource>().reset_generation(true);
    {
        let media = app.world().resource::<SimivoMediaResource>();
        let runtime = media.runtime();
        assert_eq!(runtime.animations.active_count(), 0);
        assert_eq!(runtime.audio.active_voices(), 0);
    }

    drop((bevy_audio, bevy_anim, bevy_corrupt_wav, bevy_broken_anim, bevy_zero_anim));
}
