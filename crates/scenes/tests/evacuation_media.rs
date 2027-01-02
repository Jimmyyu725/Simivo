//! Integration tests for the production Evacuation `simivo-media` consumer
//! (`EvacuationMediaFeedback`), verifying honest 4-layer `NullAudioBackend`
//! reporting, deterministic replay parity, and clean generation resets.

use simivo_media::MediaError;
use simivo_media::asset::LoadState;
use simivo_scenes::evacuation_media::{
    EVAC_MEDIA_SAMPLE_RATE, EVAC_MEDIA_STEP_MS, EVENT_BEACON_SWEEP_PEAK, EVENT_SIREN_PEAK,
};
use simivo_scenes::{Command, EvacuationMediaReport, Scenario, Simulation};

const EVAC_STANDARD: Scenario = Scenario::Evacuation { civilians: 48, rescuers: 12 };
const TOTAL_TICKS: u64 = 120;
const AFTERSHOCK_TICK: u64 = 60;
const FRAMES_PER_TICK: u64 = (EVAC_MEDIA_STEP_MS as u64 * EVAC_MEDIA_SAMPLE_RATE as u64) / 1_000;

struct EvacuationMediaRun {
    sim_state_hash: u64,
    media_digest: u64,
    step_digests: Vec<u64>,
    event_triggered: u64,
    scheduled_voice: u64,
    rendered_pcm_frames: u64,
    device_output_voices: u64,
    degraded: bool,
    total_anim_events: u64,
    saw_beacon_marker: bool,
    saw_siren_marker: bool,
    total_pcm_energy: u64,
    report: EvacuationMediaReport,
}

fn run_evacuation_media_session() -> EvacuationMediaRun {
    let mut sim = Simulation::new(EVAC_STANDARD).expect("create evacuation simulation");
    let mut media = sim.create_evacuation_media().expect("create evacuation media feedback");

    let mut step_digests = Vec::with_capacity(TOTAL_TICKS as usize);
    let mut total_anim_events = 0_u64;
    let mut saw_beacon_marker = false;
    let mut saw_siren_marker = false;
    let mut total_pcm_energy = 0_u64;

    for tick in 1..=TOTAL_TICKS {
        let prev = sim.metrics();
        if tick == 30 {
            let all = Command::Select { a: [0.0, 0.0], b: [sim.extent(), sim.extent()] };
            sim.apply(all).expect("select all rescuers");
            sim.apply(Command::Move { to: [1024.0, 1024.0] }).expect("order rescuers");
        }
        if tick == AFTERSHOCK_TICK {
            sim.apply(Command::Jam(true)).expect("trigger aftershock at tick 60");
        }
        sim.step();
        let curr = sim.metrics();
        let step = media.step_from_metrics(&prev, &curr);

        assert_eq!(step.tick, tick);
        assert_eq!(step.generation, 1);
        assert!(step.degraded, "NullAudioBackend must always report degraded=true");
        assert_eq!(step.device_output_voices, 0, "NullAudioBackend must never claim device output");
        assert_eq!(step.rendered_pcm_frames, tick * FRAMES_PER_TICK);

        for ev in &step.anim_events {
            assert_eq!(ev.sim_tick, tick);
            if ev.event_id == EVENT_BEACON_SWEEP_PEAK {
                saw_beacon_marker = true;
            }
            if ev.event_id == EVENT_SIREN_PEAK {
                saw_siren_marker = true;
            }
        }
        total_anim_events = total_anim_events.saturating_add(step.anim_events.len() as u64);
        total_pcm_energy = total_pcm_energy.saturating_add(step.pcm_energy);
        step_digests.push(step.digest);
    }

    let status = media.audio_metrics();
    let report = media.report();

    EvacuationMediaRun {
        sim_state_hash: sim.metrics().state_hash,
        media_digest: media.digest(),
        step_digests,
        event_triggered: status.event_triggered,
        scheduled_voice: status.scheduled_voice,
        rendered_pcm_frames: status.rendered_pcm_frames,
        device_output_voices: status.device_output_voices,
        degraded: status.degraded,
        total_anim_events,
        saw_beacon_marker,
        saw_siren_marker,
        total_pcm_energy,
        report,
    }
}

#[test]
fn evacuation_media_runs_deterministically_with_honest_null_backend_accounting() {
    let first = run_evacuation_media_session();
    let second = run_evacuation_media_session();

    assert!(first.event_triggered > 0, "expected evacuation gameplay audio events");
    assert!(first.scheduled_voice > 0, "expected scheduled evacuation audio voices");
    assert_eq!(first.rendered_pcm_frames, TOTAL_TICKS * FRAMES_PER_TICK);
    assert!(first.rendered_pcm_frames > 0);
    assert!(first.total_pcm_energy > 0, "expected non-zero offline PCM software mix");
    assert_eq!(first.device_output_voices, 0);
    assert!(first.degraded);
    assert!(first.total_anim_events > 0);
    assert!(first.saw_beacon_marker, "expected looping beacon sweep animation marker");
    assert!(first.saw_siren_marker, "expected aftershock/shelter siren pulse animation marker");

    assert_eq!(first.report.backend, "NullAudioBackend");
    assert!(first.report.no_device);
    assert!(first.report.degraded);
    assert!(!first.report.real_audio_playback);
    assert_eq!(first.report.event_triggered, first.event_triggered);
    assert_eq!(first.report.scheduled_voice, first.scheduled_voice);
    assert_eq!(first.report.rendered_pcm_frames, first.rendered_pcm_frames);
    assert_eq!(first.report.device_output_voices, 0);
    assert_eq!(first.report.anim_events, first.total_anim_events);

    // Deterministic cross-run bitwise digest parity.
    assert_eq!(first.sim_state_hash, second.sim_state_hash);
    assert_eq!(first.media_digest, second.media_digest);
    assert_eq!(first.step_digests, second.step_digests);
    assert_eq!(first.event_triggered, second.event_triggered);
    assert_eq!(first.scheduled_voice, second.scheduled_voice);
    assert_eq!(first.rendered_pcm_frames, second.rendered_pcm_frames);
    assert_eq!(first.total_anim_events, second.total_anim_events);
    assert_eq!(first.total_pcm_energy, second.total_pcm_energy);
    assert_eq!(first.report, second.report);

    // Verify attaching EvacuationMediaFeedback never alters Simulation::metrics().state_hash.
    let mut control = Simulation::new(EVAC_STANDARD).expect("create control simulation");
    for tick in 1..=TOTAL_TICKS {
        if tick == 30 {
            let all = Command::Select { a: [0.0, 0.0], b: [control.extent(), control.extent()] };
            control.apply(all).expect("control select");
            control.apply(Command::Move { to: [1024.0, 1024.0] }).expect("control move");
        }
        if tick == AFTERSHOCK_TICK {
            control.apply(Command::Jam(true)).expect("control aftershock");
        }
        control.step();
    }
    assert_eq!(first.sim_state_hash, control.metrics().state_hash);
}

#[test]
fn evacuation_media_reset_for_generation_invalidates_old_handles_and_clears_voices() {
    let mut sim = Simulation::new(EVAC_STANDARD).expect("create evacuation simulation");
    let mut media = sim.create_evacuation_media().expect("create evacuation media");

    for tick in 1..=AFTERSHOCK_TICK {
        let prev = sim.metrics();
        if tick == AFTERSHOCK_TICK {
            sim.apply(Command::Jam(true)).expect("aftershock");
        }
        sim.step();
        let curr = sim.metrics();
        let _ = media.step_from_metrics(&prev, &curr);
    }

    assert!(media.runtime().audio.active_voices() > 0, "aftershock voices should be active at tick 60");
    assert!(media.runtime().animations.active_count() > 0, "evacuation animations should be active at tick 60");
    let old_handles = media.handles();

    sim.reset(EVAC_STANDARD).expect("reset evacuation to generation 2");
    let next_gen = sim.metrics().generation;
    assert_eq!(next_gen, 2);
    media.reset_for_generation(next_gen);

    assert_eq!(media.generation(), 2);
    assert_eq!(media.runtime().audio.active_voices(), 0, "reset must stop all prior-generation voices");
    assert_eq!(media.runtime().animations.active_count(), 0, "reset must clear all prior-generation animations");

    for stale_audio in [old_handles.alarm, old_handles.debris_clear, old_handles.aftershock, old_handles.chime] {
        assert_eq!(media.runtime().audio_assets.get(stale_audio), Err(MediaError::StaleHandle));
        assert_eq!(media.runtime().audio_assets.state(stale_audio), LoadState::Unloaded);
    }
    for stale_anim in [old_handles.siren_pulse, old_handles.beacon_sweep] {
        assert_eq!(media.runtime().anim_assets.get(stale_anim), Err(MediaError::StaleHandle));
        assert_eq!(media.runtime().anim_assets.state(stale_anim), LoadState::Unloaded);
    }

    let new_handles = media.handles();
    assert_ne!(new_handles.alarm, old_handles.alarm);
    assert_ne!(new_handles.siren_pulse, old_handles.siren_pulse);
    assert_eq!(media.runtime().audio_assets.state(new_handles.alarm), LoadState::Loaded);
    assert_eq!(media.runtime().anim_assets.state(new_handles.beacon_sweep), LoadState::Loaded);

    // Stepping generation 2 works cleanly with fresh handles.
    let pcm_before = media.audio_metrics().rendered_pcm_frames;
    for _ in 1..=20 {
        let prev = sim.metrics();
        sim.step();
        let curr = sim.metrics();
        let step = media.step_from_metrics(&prev, &curr);
        assert_eq!(step.generation, 2);
        assert!(step.degraded);
        assert_eq!(step.device_output_voices, 0);
    }
    assert_eq!(media.audio_metrics().rendered_pcm_frames, pcm_before + 20 * FRAMES_PER_TICK);
}

#[test]
fn non_evacuation_scenario_rejects_create_evacuation_media() {
    let sandbox = Simulation::new(Scenario::Sandbox { units: 16 }).expect("create sandbox");
    assert!(sandbox.create_evacuation_media().is_err());
}
