//! Playground scene media bridge driving `simivo-media` deterministically from aggregate metrics.
#![forbid(unsafe_code)]

use crate::Mode;
use serde::Serialize;
use simivo_media::MediaError;
use simivo_media::animation::{
    AnimInstanceId, AnimPlayConfig, AnimPlaybackState, AnimationClip, BlendMode, PropertyTarget,
};
use simivo_media::asset::{AssetHandle, AssetId, AssetKind};
use simivo_media::audio::{AudioBusId, AudioClip, AudioEvent, AudioPlayParams, BusConfig, NullAudioBackend};
use simivo_media::runtime::{MediaRuntime, ProceduralToneSpec, build_procedural_wav, build_pulse_clip};
use std::collections::BTreeMap;

const STEP_MS: u32 = 20;
const SAMPLE_RATE: u32 = 16_000;
const ASSET_CAPACITY: usize = 32;
const MAX_ANIMATIONS: usize = 32;
const GLOBAL_MAX_VOICES: usize = 8;
const MAX_ASSET_COMPLETIONS: usize = 8;

const BUS_SFX: AudioBusId = AudioBusId(1);
const BUS_ALERT: AudioBusId = AudioBusId(2);
const BUS_AMBIENT: AudioBusId = AudioBusId(3);

const PROP_PULSE: PropertyTarget = PropertyTarget(1);
const PROP_ALERT: PropertyTarget = PropertyTarget(2);

pub(super) struct MediaStepInput {
    pub mode: Mode,
    pub generation: u64,
    pub tick: u64,
    pub steps: u8,
    pub jam: bool,
    pub arrived: usize,
    pub queued: usize,
    pub engaged_a: usize,
    pub visible_hits: usize,
    pub bullets: usize,
    pub accepted_orders: usize,
    pub accepted_attacks: usize,
    pub accepted_jams: usize,
}

#[derive(Debug, Clone, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub(super) struct MediaCue {
    pub voice: u64,
    pub bus: &'static str,
    pub clip: &'static str,
    pub freq_hz: u32,
    pub duration_ms: u32,
    pub gain: f32,
    pub pitch: f32,
    pub tick: u64,
}

#[derive(Debug, Clone, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub(super) struct MediaSnapshot {
    pub generation: u64,
    pub scene: &'static str,
    pub assets_loaded: usize,
    pub assets_unloaded_total: u64,
    pub active_animations: usize,
    pub active_voices: usize,
    pub event_triggered: u64,
    pub scheduled_voice: u64,
    pub rendered_pcm_frames: u64,
    pub device_output_voices: u64,
    pub suppressed_total: u64,
    pub stolen_total: u64,
    pub degraded: bool,
    pub pulse_level: f32,
    pub alert_level: f32,
    pub anim_events_this_step: usize,
    pub digest: String,
    pub cues: Vec<MediaCue>,
}

#[derive(Clone, Copy)]
struct ClipMeta {
    name: &'static str,
    freq_hz: u32,
    duration_ms: u32,
}

#[derive(Clone, Copy)]
struct AudioClipSpec {
    key: &'static str,
    name: &'static str,
    freq_hz: u32,
    duration_ms: u32,
    amplitude: f32,
}

#[derive(Clone, Copy)]
struct PulseClipSpec {
    key: &'static str,
    name: &'static str,
    target: PropertyTarget,
    duration_ms: u32,
    peak_time_ms: u32,
    peak_value: f32,
    peak_event_id: u32,
}

#[derive(Clone, Copy)]
enum SceneBundle {
    Evacuation {
        rescue_pulse: AssetHandle<AnimationClip>,
        alert_pulse: AssetHandle<AnimationClip>,
        rescued: AssetHandle<AudioClip>,
        alarm: AssetHandle<AudioClip>,
        dispatch: AssetHandle<AudioClip>,
        beacon: AssetHandle<AudioClip>,
    },
    Battle {
        impact_pulse: AssetHandle<AnimationClip>,
        engage_pulse: AssetHandle<AnimationClip>,
        hit: AssetHandle<AudioClip>,
        volley: AssetHandle<AudioClip>,
        order: AssetHandle<AudioClip>,
        alert: AssetHandle<AudioClip>,
    },
    Generic {
        order_pulse: AssetHandle<AnimationClip>,
        jam_pulse: AssetHandle<AnimationClip>,
        order: AssetHandle<AudioClip>,
        jam: AssetHandle<AudioClip>,
    },
}

pub(super) struct PlaygroundMedia {
    runtime: MediaRuntime,
    backend: NullAudioBackend,
    mode: Option<Mode>,
    generation: u64,
    bundle: Option<SceneBundle>,
    clip_meta: BTreeMap<AssetId, ClipMeta>,
    pulse_anim: Option<AnimInstanceId>,
    alert_anim: Option<AnimInstanceId>,
    prev_jam: bool,
    prev_arrived: usize,
    prev_engaged_a: usize,
    prev_bullets: usize,
    last_tick: u64,
}

impl Default for PlaygroundMedia {
    fn default() -> Self {
        Self::new()
    }
}

impl PlaygroundMedia {
    fn new() -> Self {
        let mut runtime = MediaRuntime::new(ASSET_CAPACITY, MAX_ANIMATIONS, GLOBAL_MAX_VOICES)
            .expect("static Playground media capacities are valid");
        runtime
            .audio
            .define_bus(BUS_SFX, BusConfig { gain: 0.85, muted: false, max_voices: 4 })
            .expect("static SFX bus config is valid");
        runtime
            .audio
            .define_bus(BUS_ALERT, BusConfig { gain: 1.0, muted: false, max_voices: 4 })
            .expect("static alert bus config is valid");
        runtime
            .audio
            .define_bus(BUS_AMBIENT, BusConfig { gain: 0.80, muted: false, max_voices: 2 })
            .expect("static ambient bus config is valid");

        Self {
            runtime,
            backend: NullAudioBackend::default(),
            mode: None,
            generation: 0,
            bundle: None,
            clip_meta: BTreeMap::new(),
            pulse_anim: None,
            alert_anim: None,
            prev_jam: false,
            prev_arrived: 0,
            prev_engaged_a: 0,
            prev_bullets: 0,
            last_tick: 0,
        }
    }

    pub(super) fn on_scene_change(&mut self, mode: Mode, generation: u64) {
        if self.bundle.is_some() {
            self.runtime.reset_generation(self.last_tick, true, &mut self.backend);
            let _ = self.runtime.audio.drain_events();
            let _ = self.runtime.anim_assets.drain_events();
            let _ = self.runtime.audio_assets.drain_events();
        }
        self.clip_meta.clear();
        self.pulse_anim = None;
        self.alert_anim = None;
        self.prev_jam = false;
        self.prev_arrived = 0;
        self.prev_engaged_a = 0;
        self.prev_bullets = 0;

        let bundle = self.load_bundle(mode).expect("procedural Playground media bundle is valid");
        self.bundle = Some(bundle);
        self.mode = Some(mode);
        self.generation = generation;
    }

    pub(super) fn update(&mut self, input: &MediaStepInput) -> MediaSnapshot {
        if self.bundle.is_none() || self.generation != input.generation || self.mode != Some(input.mode) {
            self.on_scene_change(input.mode, input.generation);
        }

        let start_tick = input.tick.saturating_sub(u64::from(input.steps));
        self.trigger_command_cues(input, start_tick);

        let mut cues = Vec::new();
        let mut anim_events_this_step = 0usize;
        let mut sampled_properties = BTreeMap::new();

        if input.steps == 0 {
            if let Ok(out) = self.runtime.step(0, input.tick, MAX_ASSET_COMPLETIONS, &mut self.backend) {
                anim_events_this_step = anim_events_this_step.saturating_add(out.animation_events.len());
                sampled_properties = out.sampled_properties;
                self.collect_started_cues(&out.audio_events, &mut cues);
            }
        } else {
            let mut rendered_pcm = false;
            let last_step = input.steps - 1;
            for step_idx in 0..input.steps {
                let step_tick = start_tick.saturating_add(u64::from(step_idx) + 1);
                if step_idx == last_step {
                    self.trigger_simulation_cues(input, start_tick, step_tick);
                }
                if !rendered_pcm && self.runtime.audio.active_voices() > 0 {
                    let _ = self.runtime.audio.render_pcm_step(STEP_MS, SAMPLE_RATE, &self.runtime.audio_assets);
                    rendered_pcm = true;
                }
                if let Ok(out) = self.runtime.step(STEP_MS, step_tick, MAX_ASSET_COMPLETIONS, &mut self.backend) {
                    anim_events_this_step = anim_events_this_step.saturating_add(out.animation_events.len());
                    sampled_properties = out.sampled_properties;
                    self.collect_started_cues(&out.audio_events, &mut cues);
                }
                self.prune_finished_animations();
            }
        }

        let anim_stats = self.runtime.anim_assets.stats();
        let audio_stats = self.runtime.audio_assets.stats();
        let audio_status = self.runtime.audio.status(&self.backend);
        let pulse_level = canonical_f32(sampled_properties.get(&PROP_PULSE).copied().unwrap_or(0.0));
        let alert_level = canonical_f32(sampled_properties.get(&PROP_ALERT).copied().unwrap_or(0.0));

        self.prev_jam = input.jam;
        self.prev_arrived = input.arrived;
        self.prev_engaged_a = input.engaged_a;
        self.prev_bullets = input.bullets;
        self.last_tick = input.tick;

        MediaSnapshot {
            generation: input.generation,
            scene: mode_name(input.mode),
            assets_loaded: anim_stats.loaded.saturating_add(audio_stats.loaded),
            assets_unloaded_total: anim_stats.unloaded_total.saturating_add(audio_stats.unloaded_total),
            active_animations: self.runtime.animations.active_count(),
            active_voices: audio_status.active_voices,
            event_triggered: audio_status.event_triggered,
            scheduled_voice: audio_status.scheduled_voice,
            rendered_pcm_frames: audio_status.rendered_pcm_frames,
            device_output_voices: audio_status.device_output_voices,
            suppressed_total: audio_status.suppressed_total,
            stolen_total: audio_status.stolen_total,
            degraded: audio_status.degraded,
            pulse_level,
            alert_level,
            anim_events_this_step,
            digest: format!("{:016x}", self.runtime.digest()),
            cues,
        }
    }

    fn load_bundle(&mut self, mode: Mode) -> Result<SceneBundle, MediaError> {
        match mode {
            Mode::Evacuation => {
                let rescue_pulse = self.load_anim_clip(PulseClipSpec {
                    key: "evac/rescue_pulse",
                    name: "evac/rescue_pulse",
                    target: PROP_PULSE,
                    duration_ms: 180,
                    peak_time_ms: 60,
                    peak_value: 1.0,
                    peak_event_id: 101,
                })?;
                let alert_pulse = self.load_anim_clip(PulseClipSpec {
                    key: "evac/alert_pulse",
                    name: "evac/alert_pulse",
                    target: PROP_ALERT,
                    duration_ms: 240,
                    peak_time_ms: 80,
                    peak_value: 1.0,
                    peak_event_id: 102,
                })?;
                let rescued = self.load_audio_clip(AudioClipSpec {
                    key: "audio/evac_rescued.wav",
                    name: "evac_rescued",
                    freq_hz: 660,
                    duration_ms: 110,
                    amplitude: 0.45,
                })?;
                let alarm = self.load_audio_clip(AudioClipSpec {
                    key: "audio/evac_alarm.wav",
                    name: "evac_alarm",
                    freq_hz: 880,
                    duration_ms: 180,
                    amplitude: 0.55,
                })?;
                let dispatch = self.load_audio_clip(AudioClipSpec {
                    key: "audio/evac_dispatch.wav",
                    name: "evac_dispatch",
                    freq_hz: 520,
                    duration_ms: 80,
                    amplitude: 0.40,
                })?;
                let beacon = self.load_audio_clip(AudioClipSpec {
                    key: "audio/evac_beacon.wav",
                    name: "evac_beacon",
                    freq_hz: 330,
                    duration_ms: 160,
                    amplitude: 0.35,
                })?;
                Ok(SceneBundle::Evacuation { rescue_pulse, alert_pulse, rescued, alarm, dispatch, beacon })
            }
            Mode::Battle => {
                let impact_pulse = self.load_anim_clip(PulseClipSpec {
                    key: "battle/impact_pulse",
                    name: "battle/impact_pulse",
                    target: PROP_PULSE,
                    duration_ms: 140,
                    peak_time_ms: 40,
                    peak_value: 1.0,
                    peak_event_id: 201,
                })?;
                let engage_pulse = self.load_anim_clip(PulseClipSpec {
                    key: "battle/engage_pulse",
                    name: "battle/engage_pulse",
                    target: PROP_ALERT,
                    duration_ms: 200,
                    peak_time_ms: 60,
                    peak_value: 1.0,
                    peak_event_id: 202,
                })?;
                let hit = self.load_audio_clip(AudioClipSpec {
                    key: "audio/battle_hit.wav",
                    name: "battle_hit",
                    freq_hz: 240,
                    duration_ms: 90,
                    amplitude: 0.50,
                })?;
                let volley = self.load_audio_clip(AudioClipSpec {
                    key: "audio/battle_volley.wav",
                    name: "battle_volley",
                    freq_hz: 360,
                    duration_ms: 110,
                    amplitude: 0.45,
                })?;
                let order = self.load_audio_clip(AudioClipSpec {
                    key: "audio/battle_order.wav",
                    name: "battle_order",
                    freq_hz: 480,
                    duration_ms: 70,
                    amplitude: 0.40,
                })?;
                let alert = self.load_audio_clip(AudioClipSpec {
                    key: "audio/battle_alert.wav",
                    name: "battle_alert",
                    freq_hz: 740,
                    duration_ms: 140,
                    amplitude: 0.55,
                })?;
                Ok(SceneBundle::Battle { impact_pulse, engage_pulse, hit, volley, order, alert })
            }
            Mode::City | Mode::Sandbox => {
                let order_pulse = self.load_anim_clip(PulseClipSpec {
                    key: "ui/order_pulse",
                    name: "ui/order_pulse",
                    target: PROP_PULSE,
                    duration_ms: 140,
                    peak_time_ms: 40,
                    peak_value: 1.0,
                    peak_event_id: 301,
                })?;
                let jam_pulse = self.load_anim_clip(PulseClipSpec {
                    key: "ui/jam_pulse",
                    name: "ui/jam_pulse",
                    target: PROP_ALERT,
                    duration_ms: 180,
                    peak_time_ms: 60,
                    peak_value: 1.0,
                    peak_event_id: 302,
                })?;
                let order = self.load_audio_clip(AudioClipSpec {
                    key: "audio/ui_order.wav",
                    name: "ui_order",
                    freq_hz: 500,
                    duration_ms: 70,
                    amplitude: 0.40,
                })?;
                let jam = self.load_audio_clip(AudioClipSpec {
                    key: "audio/ui_jam.wav",
                    name: "ui_jam",
                    freq_hz: 300,
                    duration_ms: 120,
                    amplitude: 0.45,
                })?;
                Ok(SceneBundle::Generic { order_pulse, jam_pulse, order, jam })
            }
        }
    }

    fn load_anim_clip(&mut self, spec: PulseClipSpec) -> Result<AssetHandle<AnimationClip>, MediaError> {
        let clip = build_pulse_clip(
            spec.name,
            spec.target,
            spec.duration_ms,
            spec.peak_time_ms,
            spec.peak_value,
            spec.peak_event_id,
        )?;
        self.runtime.anim_assets.insert_loaded(spec.key, AssetKind::AnimationClip, clip)
    }

    fn load_audio_clip(&mut self, spec: AudioClipSpec) -> Result<AssetHandle<AudioClip>, MediaError> {
        let tone = ProceduralToneSpec {
            freq_hz: spec.freq_hz,
            duration_ms: spec.duration_ms,
            sample_rate: SAMPLE_RATE,
            amplitude: spec.amplitude,
        };
        let wav = build_procedural_wav(spec.name, tone)?;
        let clip = AudioClip::from_wav_bytes(spec.name, &wav).map_err(MediaError::AssetFailed)?;
        let handle = self.runtime.audio_assets.insert_loaded(spec.key, AssetKind::AudioClip, clip)?;
        self.clip_meta
            .insert(handle.id(), ClipMeta { name: spec.name, freq_hz: spec.freq_hz, duration_ms: spec.duration_ms });
        Ok(handle)
    }

    fn trigger_command_cues(&mut self, input: &MediaStepInput, cmd_tick: u64) {
        let Some(bundle) = self.bundle else {
            return;
        };
        match bundle {
            SceneBundle::Evacuation { alert_pulse, alarm, dispatch, .. } => {
                if input.accepted_orders > 0 {
                    let params = AudioPlayParams::oneshot(BUS_SFX).with_gain(0.60).with_priority(130).with_dedup(1, 2);
                    self.play_audio(dispatch, params, cmd_tick);
                }
                if input.jam && !self.prev_jam {
                    self.trigger_alert_anim(alert_pulse);
                    let params =
                        AudioPlayParams::oneshot(BUS_ALERT).with_gain(0.65).with_priority(200).with_dedup(10, 6);
                    self.play_audio(alarm, params, cmd_tick);
                } else if input.accepted_jams > 0 && !input.jam {
                    let params = AudioPlayParams::oneshot(BUS_SFX)
                        .with_gain(0.45)
                        .with_pitch(0.85)
                        .with_priority(120)
                        .with_dedup(3, 2);
                    self.play_audio(dispatch, params, cmd_tick);
                }
            }
            SceneBundle::Battle { order, .. } => {
                if input.accepted_orders > 0 {
                    let params = AudioPlayParams::oneshot(BUS_SFX).with_gain(0.60).with_priority(140).with_dedup(1, 2);
                    self.play_audio(order, params, cmd_tick);
                }
                if input.accepted_attacks > 0 {
                    let params = AudioPlayParams::oneshot(BUS_SFX)
                        .with_gain(0.70)
                        .with_pitch(1.15)
                        .with_priority(150)
                        .with_dedup(2, 2);
                    self.play_audio(order, params, cmd_tick);
                }
            }
            SceneBundle::Generic { order_pulse, jam_pulse, order, jam } => {
                if input.accepted_orders > 0 {
                    self.trigger_pulse_anim(order_pulse, AnimPlayConfig::default());
                    let params = AudioPlayParams::oneshot(BUS_SFX).with_gain(0.55).with_priority(130).with_dedup(1, 2);
                    self.play_audio(order, params, cmd_tick);
                }
                if input.jam && !self.prev_jam {
                    self.trigger_alert_anim(jam_pulse);
                    let params =
                        AudioPlayParams::oneshot(BUS_ALERT).with_gain(0.65).with_priority(190).with_dedup(10, 6);
                    self.play_audio(jam, params, cmd_tick);
                } else if input.accepted_jams > 0 && !input.jam {
                    let params = AudioPlayParams::oneshot(BUS_SFX)
                        .with_gain(0.45)
                        .with_pitch(0.85)
                        .with_priority(120)
                        .with_dedup(3, 2);
                    self.play_audio(order, params, cmd_tick);
                }
            }
        }
    }

    fn trigger_simulation_cues(&mut self, input: &MediaStepInput, start_tick: u64, sim_tick: u64) {
        let Some(bundle) = self.bundle else {
            return;
        };
        match bundle {
            SceneBundle::Evacuation { rescue_pulse, alert_pulse, rescued, alarm, beacon, .. } => {
                if input.arrived > self.prev_arrived {
                    let delta = input.arrived - self.prev_arrived;
                    self.trigger_pulse_anim(rescue_pulse, AnimPlayConfig::default());
                    let params = AudioPlayParams::oneshot(BUS_SFX).with_gain(0.65).with_priority(120).with_dedup(11, 4);
                    self.play_audio(rescued, params, sim_tick);
                    if delta >= 2 {
                        self.play_audio(rescued, params, sim_tick);
                    }
                }
                if input.jam && crossed_multiple(start_tick, input.tick, 25) {
                    self.trigger_alert_anim(alert_pulse);
                    let params =
                        AudioPlayParams::oneshot(BUS_ALERT).with_gain(0.65).with_priority(180).with_dedup(10, 10);
                    self.play_audio(alarm, params, sim_tick);
                }
                if input.queued > 0 && self.pulse_anim.is_none() && crossed_multiple(start_tick, input.tick, 30) {
                    self.trigger_pulse_anim(
                        rescue_pulse,
                        AnimPlayConfig::default().with_blend(BlendMode::Additive).with_weight(0.35),
                    );
                    let params =
                        AudioPlayParams::oneshot(BUS_AMBIENT).with_gain(0.35).with_priority(60).with_dedup(12, 20);
                    self.play_audio(beacon, params, sim_tick);
                }
            }
            SceneBundle::Battle { impact_pulse, engage_pulse, hit, volley, alert, .. } => {
                if input.visible_hits > 0 {
                    self.trigger_pulse_anim(impact_pulse, AnimPlayConfig::default());
                    let params = AudioPlayParams::oneshot(BUS_SFX).with_gain(0.65).with_priority(120).with_dedup(20, 3);
                    for _ in 0..input.visible_hits.min(4) {
                        self.play_audio(hit, params, sim_tick);
                    }
                } else if input.bullets > 0
                    && (self.prev_bullets == 0 || input.bullets > self.prev_bullets.saturating_add(8))
                {
                    let params = AudioPlayParams::oneshot(BUS_SFX).with_gain(0.50).with_priority(80).with_dedup(23, 6);
                    self.play_audio(volley, params, sim_tick);
                }
                if input.engaged_a > self.prev_engaged_a.saturating_add(4)
                    || (self.prev_engaged_a == 0 && input.engaged_a > 0)
                {
                    self.trigger_alert_anim(engage_pulse);
                    let params =
                        AudioPlayParams::oneshot(BUS_ALERT).with_gain(0.70).with_priority(180).with_dedup(21, 8);
                    self.play_audio(volley, params, sim_tick);
                }
                if input.visible_hits >= 8 {
                    let params =
                        AudioPlayParams::oneshot(BUS_ALERT).with_gain(0.75).with_priority(220).with_dedup(22, 15);
                    self.play_audio(alert, params, sim_tick);
                }
            }
            SceneBundle::Generic { .. } => {}
        }
    }

    fn trigger_pulse_anim(&mut self, clip: AssetHandle<AnimationClip>, config: AnimPlayConfig) {
        if let Some(old) = self.pulse_anim.take() {
            let _ = self.runtime.animations.stop(old);
        }
        self.pulse_anim = self.runtime.animations.play(clip, config, &self.runtime.anim_assets).ok();
    }

    fn trigger_alert_anim(&mut self, clip: AssetHandle<AnimationClip>) {
        if let Some(old) = self.alert_anim.take() {
            let _ = self.runtime.animations.stop(old);
        }
        self.alert_anim = self.runtime.animations.play(clip, AnimPlayConfig::default(), &self.runtime.anim_assets).ok();
    }

    fn prune_finished_animations(&mut self) {
        if let Some(id) = self.pulse_anim
            && self.runtime.animations.instance_state(id) != Some(AnimPlaybackState::Playing)
        {
            let _ = self.runtime.animations.stop(id);
            self.pulse_anim = None;
        }
        if let Some(id) = self.alert_anim
            && self.runtime.animations.instance_state(id) != Some(AnimPlaybackState::Playing)
        {
            let _ = self.runtime.animations.stop(id);
            self.alert_anim = None;
        }
    }

    fn play_audio(&mut self, clip: AssetHandle<AudioClip>, params: AudioPlayParams, sim_tick: u64) {
        let _ = self.runtime.audio.play(clip, params, sim_tick, &self.runtime.audio_assets, &mut self.backend);
    }

    fn collect_started_cues(&self, events: &[AudioEvent], out: &mut Vec<MediaCue>) {
        for event in events {
            if let AudioEvent::Started { voice, bus, clip, effective_gain, pitch, tick, .. } = *event {
                let meta = self.clip_meta.get(&clip);
                out.push(MediaCue {
                    voice: voice.0,
                    bus: bus_name(bus),
                    clip: meta.map_or("unknown", |m| m.name),
                    freq_hz: meta.map_or(440, |m| m.freq_hz),
                    duration_ms: meta.map_or(80, |m| m.duration_ms),
                    gain: canonical_f32(effective_gain),
                    pitch: canonical_f32(pitch),
                    tick,
                });
            }
        }
    }
}

const fn crossed_multiple(prev_tick: u64, cur_tick: u64, period: u64) -> bool {
    cur_tick > prev_tick && (cur_tick / period) > (prev_tick / period)
}

fn canonical_f32(value: f32) -> f32 {
    if !value.is_finite() || value == 0.0 { 0.0 } else { value }
}

const fn bus_name(bus: AudioBusId) -> &'static str {
    match bus {
        BUS_SFX => "sfx",
        BUS_ALERT => "alert",
        BUS_AMBIENT => "ambient",
        _ => "sfx",
    }
}

const fn mode_name(mode: Mode) -> &'static str {
    match mode {
        Mode::Evacuation => "evacuation",
        Mode::Battle => "battle",
        Mode::City => "city",
        Mode::Sandbox => "sandbox",
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn base_input(mode: Mode, generation: u64, tick: u64, steps: u8) -> MediaStepInput {
        MediaStepInput {
            mode,
            generation,
            tick,
            steps,
            jam: false,
            arrived: 0,
            queued: 0,
            engaged_a: 0,
            visible_hits: 0,
            bullets: 0,
            accepted_orders: 0,
            accepted_attacks: 0,
            accepted_jams: 0,
        }
    }

    #[test]
    fn battle_sfx_bus_exercises_dedup_suppression_and_priority_voice_stealing() {
        let mut media = PlaygroundMedia::default();

        // Fill BUS_SFX (max_voices = 4) with 2 command voices (prio 140, 150) + 1 volley (prio 80).
        let s1 = media.update(&MediaStepInput {
            accepted_orders: 1,
            accepted_attacks: 1,
            bullets: 12,
            ..base_input(Mode::Battle, 1, 1, 1)
        });
        assert_eq!(s1.assets_loaded, 6);
        assert_eq!(s1.active_voices, 3);
        assert!(s1.rendered_pcm_frames > 0);
        assert_eq!(s1.device_output_voices, 0);
        assert!(s1.degraded);

        // Add battle_hit (prio 120) with 3 visible hits: fills 4th BUS_SFX slot and suppresses 2 duplicates.
        let s2 = media.update(&MediaStepInput { visible_hits: 3, ..base_input(Mode::Battle, 1, 2, 1) });
        assert_eq!(s2.active_voices, 4);
        assert!(s2.suppressed_total >= 2);
        assert!(s2.pulse_level > 0.0);

        // Next tick with another accepted move order (prio 140 > volley prio 80) steals the lowest-priority SFX voice.
        let s3 = media.update(&MediaStepInput { accepted_orders: 1, ..base_input(Mode::Battle, 1, 3, 1) });
        assert!(s3.stolen_total >= 1);
        assert_eq!(s3.device_output_voices, 0);
        assert!(s3.degraded);
    }

    #[test]
    fn city_and_sandbox_use_lightweight_bundle_and_unload_on_switch() {
        let mut media = PlaygroundMedia::default();
        let city = media.update(&MediaStepInput { accepted_orders: 1, ..base_input(Mode::City, 1, 1, 1) });
        assert_eq!(city.scene, "city");
        assert_eq!(city.assets_loaded, 4);
        assert_eq!(city.assets_unloaded_total, 0);
        assert!(city.pulse_level > 0.0);
        assert_eq!(city.cues.len(), 1);
        assert_eq!(city.cues[0].clip, "ui_order");

        let sandbox =
            media.update(&MediaStepInput { jam: true, accepted_jams: 1, ..base_input(Mode::Sandbox, 2, 1, 1) });
        assert_eq!(sandbox.scene, "sandbox");
        assert_eq!(sandbox.assets_loaded, 4);
        assert_eq!(sandbox.assets_unloaded_total, 4);
        assert!(sandbox.alert_level > 0.0);
        assert_eq!(sandbox.cues.len(), 1);
        assert_eq!(sandbox.cues[0].clip, "ui_jam");
    }
}
