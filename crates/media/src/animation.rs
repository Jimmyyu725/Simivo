//! Deterministic fixed-step animation clips, curve blending, crossfades, speed/pause, and events.

use crate::asset::{AssetHandle, AssetId, AssetStore};
use crate::{Hasher64, MediaError};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// Generic animated property channel identifier defined by the host/scene.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct PropertyTarget(pub u32);

/// Curve interpolation mode between adjacent keyframes.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum Interpolation {
    Step,
    #[default]
    Linear,
    SmoothStep,
}

/// One time-value sample on an [`AnimationCurve`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Keyframe {
    pub time_ms: u32,
    pub value: f32,
}

/// Single-channel scalar curve targeting [`PropertyTarget`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct AnimationCurve {
    pub target: PropertyTarget,
    pub interpolation: Interpolation,
    pub keyframes: Vec<Keyframe>,
}

impl AnimationCurve {
    pub fn validate(&self) -> Result<(), MediaError> {
        let Some(first) = self.keyframes.first() else {
            return Err(MediaError::InvalidKeyframeOrder);
        };
        if !first.value.is_finite() {
            return Err(MediaError::NonFiniteValue);
        }
        let mut prev_time = first.time_ms;
        for kf in &self.keyframes[1..] {
            if !kf.value.is_finite() {
                return Err(MediaError::NonFiniteValue);
            }
            if prev_time >= kf.time_ms {
                return Err(MediaError::InvalidKeyframeOrder);
            }
            prev_time = kf.time_ms;
        }
        Ok(())
    }

    /// Evaluate the curve at `time_ms` (clamping to first/last keyframe outside range).
    pub fn sample(&self, time_ms: f32) -> f32 {
        let Some(first) = self.keyframes.first() else {
            return 0.0;
        };
        if time_ms.is_nan() || time_ms <= first.time_ms as f32 {
            return first.value;
        }
        let Some(last) = self.keyframes.last() else {
            return first.value;
        };
        if time_ms >= last.time_ms as f32 {
            return last.value;
        }

        let idx = self.keyframes.partition_point(|kf| (kf.time_ms as f32) <= time_ms);
        if idx == 0 {
            return first.value;
        }
        if idx >= self.keyframes.len() {
            return last.value;
        }

        let a = self.keyframes[idx - 1];
        let b = self.keyframes[idx];
        let span = b.time_ms.saturating_sub(a.time_ms);
        if span == 0 {
            return b.value;
        }
        let t = ((time_ms - a.time_ms as f32) / span as f32).clamp(0.0, 1.0);
        match self.interpolation {
            Interpolation::Step => {
                if time_ms >= b.time_ms as f32 {
                    b.value
                } else {
                    a.value
                }
            }
            Interpolation::Linear => a.value + (b.value - a.value) * t,
            Interpolation::SmoothStep => {
                let s = t * t * (3.0 - 2.0 * t);
                a.value + (b.value - a.value) * s
            }
        }
    }
}

/// Deterministic event marker embedded in an [`AnimationClip`].
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct AnimationMarker {
    pub time_ms: u32,
    pub event_id: u32,
    pub tag: String,
}

/// Immutable animation clip asset with curves and timed markers.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct AnimationClip {
    pub name: String,
    pub duration_ms: u32,
    pub curves: Vec<AnimationCurve>,
    pub markers: Vec<AnimationMarker>,
}

impl AnimationClip {
    pub fn validate(&self) -> Result<(), MediaError> {
        if self.duration_ms == 0 {
            return Err(MediaError::InvalidDuration);
        }
        for curve in &self.curves {
            curve.validate()?;
        }
        for marker in &self.markers {
            if marker.time_ms > self.duration_ms {
                return Err(MediaError::InvalidMarkerTime);
            }
        }
        Ok(())
    }

    pub fn digest(&self) -> u64 {
        let mut h = Hasher64::new();
        h.mix_bytes(self.name.as_bytes());
        h.mix_u32(self.duration_ms);
        h.mix_u64(self.curves.len() as u64);
        for curve in &self.curves {
            h.mix_u32(curve.target.0);
            let interp_tag = match curve.interpolation {
                Interpolation::Step => 0u8,
                Interpolation::Linear => 1u8,
                Interpolation::SmoothStep => 2u8,
            };
            h.mix_u8(interp_tag);
            h.mix_u64(curve.keyframes.len() as u64);
            for kf in &curve.keyframes {
                h.mix_u32(kf.time_ms);
                h.mix_f32(kf.value);
            }
        }
        let sorted_markers = sorted_clip_markers(self);
        h.mix_u64(sorted_markers.len() as u64);
        for marker in sorted_markers {
            h.mix_u32(marker.time_ms);
            h.mix_u32(marker.event_id);
            h.mix_bytes(marker.tag.as_bytes());
        }
        h.finish()
    }
}

/// Repeat behavior when playback reaches the end of a clip.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum RepeatMode {
    #[default]
    Once,
    Loop,
    Count(u32),
}

/// How an active animation layer combines onto shared [`PropertyTarget`] channels.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum BlendMode {
    #[default]
    Override,
    Additive,
}

/// Stable identifier for a playing animation instance inside [`AnimationMixer`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct AnimInstanceId(pub u64);

/// Current playback state of an animation instance.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum AnimPlaybackState {
    Playing,
    Paused,
    Finished,
}

/// Initial parameters when starting or crossfading an animation instance.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct AnimPlayConfig {
    pub repeat: RepeatMode,
    pub speed: f32,
    pub weight: f32,
    pub blend: BlendMode,
    pub start_time_ms: u32,
}

impl Default for AnimPlayConfig {
    fn default() -> Self {
        Self { repeat: RepeatMode::Once, speed: 1.0, weight: 1.0, blend: BlendMode::Override, start_time_ms: 0 }
    }
}

impl AnimPlayConfig {
    pub const fn looping() -> Self {
        Self { repeat: RepeatMode::Loop, speed: 1.0, weight: 1.0, blend: BlendMode::Override, start_time_ms: 0 }
    }

    pub const fn with_speed(mut self, speed: f32) -> Self {
        self.speed = speed;
        self
    }

    pub const fn with_weight(mut self, weight: f32) -> Self {
        self.weight = weight;
        self
    }

    pub const fn with_blend(mut self, blend: BlendMode) -> Self {
        self.blend = blend;
        self
    }
}

/// Event emitted deterministically when an animation crosses a clip marker.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct AnimationEventFired {
    pub instance: AnimInstanceId,
    pub clip: AssetId,
    pub event_id: u32,
    pub clip_time_ms: u32,
    pub sim_tick: u64,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
struct FadeRamp {
    start_weight: f32,
    target_weight: f32,
    elapsed_us: u64,
    duration_us: u64,
    stop_on_complete: bool,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
struct AnimInstance {
    clip: AssetId,
    repeat: RepeatMode,
    blend: BlendMode,
    speed: f32,
    weight: f32,
    cursor_us: u64,
    completed_loops: u32,
    state: AnimPlaybackState,
    started_fired: bool,
    fade: Option<FadeRamp>,
}

/// Deterministic multi-layer animation player supporting blending, crossfades,
/// pause/resume, variable speed, fixed-step events, save/load serialization,
/// and unloaded-clip retirement.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct AnimationMixer {
    max_instances: usize,
    next_id: u64,
    paused_all: bool,
    instances: BTreeMap<AnimInstanceId, AnimInstance>,
    events_emitted_total: u64,
    retired_unloaded_total: u64,
}

impl AnimationMixer {
    pub fn new(max_instances: usize) -> Result<Self, MediaError> {
        if max_instances == 0 {
            return Err(MediaError::InvalidCapacity);
        }
        Ok(Self {
            max_instances,
            next_id: 1,
            paused_all: false,
            instances: BTreeMap::new(),
            events_emitted_total: 0,
            retired_unloaded_total: 0,
        })
    }

    pub const fn max_instances(&self) -> usize {
        self.max_instances
    }

    pub fn active_count(&self) -> usize {
        self.instances.len()
    }

    pub const fn is_all_paused(&self) -> bool {
        self.paused_all
    }

    pub const fn events_emitted_total(&self) -> u64 {
        self.events_emitted_total
    }

    pub const fn retired_unloaded_total(&self) -> u64 {
        self.retired_unloaded_total
    }

    pub fn play(
        &mut self,
        clip: AssetHandle<AnimationClip>,
        config: AnimPlayConfig,
        clips: &AssetStore<AnimationClip>,
    ) -> Result<AnimInstanceId, MediaError> {
        if self.instances.len() >= self.max_instances {
            return Err(MediaError::CapacityExceeded);
        }
        let clip_data = clips.get(clip)?;
        validate_config(config, clip_data)?;
        let start_us = u64::from(config.start_time_ms.min(clip_data.duration_ms)) * 1_000;
        let id = self.alloc_id();
        self.instances.insert(
            id,
            AnimInstance {
                clip: clip.id(),
                repeat: config.repeat,
                blend: config.blend,
                speed: canonical_f32(config.speed),
                weight: canonical_f32(config.weight),
                cursor_us: start_us,
                completed_loops: 0,
                state: AnimPlaybackState::Playing,
                started_fired: false,
                fade: None,
            },
        );
        Ok(id)
    }

    /// Smoothly crossfade from an active instance `from` into `to_clip` over `fade_ms`.
    /// `from` ramps down to `0.0` and automatically stops at fade completion;
    /// the new instance ramps from `0.0` up to `config.weight`.
    pub fn crossfade(
        &mut self,
        from: AnimInstanceId,
        to_clip: AssetHandle<AnimationClip>,
        config: AnimPlayConfig,
        fade_ms: u32,
        clips: &AssetStore<AnimationClip>,
    ) -> Result<AnimInstanceId, MediaError> {
        if fade_ms == 0 {
            return Err(MediaError::InvalidDuration);
        }
        if !self.instances.contains_key(&from) {
            return Err(MediaError::InstanceNotFound);
        }
        if self.instances.len() >= self.max_instances {
            return Err(MediaError::CapacityExceeded);
        }
        let clip_data = clips.get(to_clip)?;
        validate_config(config, clip_data)?;

        let fade_us = u64::from(fade_ms) * 1_000;
        let start_us = u64::from(config.start_time_ms.min(clip_data.duration_ms)) * 1_000;

        if let Some(from_inst) = self.instances.get_mut(&from) {
            from_inst.fade = Some(FadeRamp {
                start_weight: from_inst.weight,
                target_weight: 0.0,
                elapsed_us: 0,
                duration_us: fade_us,
                stop_on_complete: true,
            });
        }

        let id = self.alloc_id();
        self.instances.insert(
            id,
            AnimInstance {
                clip: to_clip.id(),
                repeat: config.repeat,
                blend: config.blend,
                speed: canonical_f32(config.speed),
                weight: 0.0,
                cursor_us: start_us,
                completed_loops: 0,
                state: AnimPlaybackState::Playing,
                started_fired: false,
                fade: Some(FadeRamp {
                    start_weight: 0.0,
                    target_weight: canonical_f32(config.weight),
                    elapsed_us: 0,
                    duration_us: fade_us,
                    stop_on_complete: false,
                }),
            },
        );
        Ok(id)
    }

    pub fn pause(&mut self, id: AnimInstanceId) -> Result<(), MediaError> {
        let inst = self.instances.get_mut(&id).ok_or(MediaError::InstanceNotFound)?;
        if inst.state == AnimPlaybackState::Playing {
            inst.state = AnimPlaybackState::Paused;
        }
        Ok(())
    }

    pub fn resume(&mut self, id: AnimInstanceId) -> Result<(), MediaError> {
        let inst = self.instances.get_mut(&id).ok_or(MediaError::InstanceNotFound)?;
        if inst.state == AnimPlaybackState::Paused {
            inst.state = AnimPlaybackState::Playing;
        }
        Ok(())
    }

    pub fn pause_all(&mut self) {
        self.paused_all = true;
    }

    pub fn resume_all(&mut self) {
        self.paused_all = false;
    }

    pub fn set_speed(&mut self, id: AnimInstanceId, speed: f32) -> Result<(), MediaError> {
        let inst = self.instances.get_mut(&id).ok_or(MediaError::InstanceNotFound)?;
        validate_speed(speed)?;
        inst.speed = canonical_f32(speed);
        Ok(())
    }

    pub fn set_weight(&mut self, id: AnimInstanceId, weight: f32) -> Result<(), MediaError> {
        let inst = self.instances.get_mut(&id).ok_or(MediaError::InstanceNotFound)?;
        validate_weight(weight)?;
        inst.weight = canonical_f32(weight);
        inst.fade = None;
        Ok(())
    }

    pub fn stop(&mut self, id: AnimInstanceId) -> Result<(), MediaError> {
        self.instances.remove(&id).ok_or(MediaError::InstanceNotFound)?;
        Ok(())
    }

    pub fn stop_all(&mut self) {
        self.instances.clear();
    }

    pub fn reset_generation(&mut self) {
        self.instances.clear();
        self.paused_all = false;
    }

    pub fn instance_state(&self, id: AnimInstanceId) -> Option<AnimPlaybackState> {
        self.instances.get(&id).map(|inst| inst.state)
    }

    pub fn instance_time_ms(&self, id: AnimInstanceId) -> Option<u32> {
        self.instances.get(&id).map(|inst| (inst.cursor_us / 1_000) as u32)
    }

    pub fn instance_weight(&self, id: AnimInstanceId) -> Option<f32> {
        self.instances.get(&id).map(|inst| inst.weight)
    }

    /// Advance all playing animation instances by `dt_ms` at `sim_tick`.
    /// - Retires instances whose clip handle was unloaded from `clips`.
    /// - Emits zero events when paused or `dt_ms == 0`.
    /// - Emits every crossed marker (including multiple loops at high speed) in canonical order.
    pub fn advance(
        &mut self,
        dt_ms: u32,
        sim_tick: u64,
        clips: &AssetStore<AnimationClip>,
        events_out: &mut Vec<AnimationEventFired>,
    ) -> Result<(), MediaError> {
        let mut retired_ids = Vec::new();
        for (&id, inst) in &self.instances {
            if clips.get(AssetHandle::from_id(inst.clip)).is_err() {
                retired_ids.push(id);
            }
        }
        for id in retired_ids {
            self.instances.remove(&id);
            self.retired_unloaded_total = self.retired_unloaded_total.saturating_add(1);
        }

        if self.paused_all || dt_ms == 0 {
            return Ok(());
        }

        let dt_us = u64::from(dt_ms) * 1_000;
        let mut fade_completed_ids = Vec::new();

        for (&id, inst) in &mut self.instances {
            if inst.state == AnimPlaybackState::Paused {
                continue;
            }

            if let Some(mut fade) = inst.fade {
                fade.elapsed_us = fade.elapsed_us.saturating_add(dt_us).min(fade.duration_us);
                if fade.elapsed_us >= fade.duration_us {
                    inst.weight = canonical_f32(fade.target_weight);
                    inst.fade = None;
                    if fade.stop_on_complete {
                        fade_completed_ids.push(id);
                    }
                } else {
                    let ratio = (fade.elapsed_us as f64 / fade.duration_us as f64) as f32;
                    inst.weight = canonical_f32(fade.start_weight + (fade.target_weight - fade.start_weight) * ratio);
                    inst.fade = Some(fade);
                }
            }

            if inst.state != AnimPlaybackState::Playing {
                continue;
            }

            let clip = clips.get(AssetHandle::from_id(inst.clip))?;
            if clip.duration_ms == 0 {
                return Err(MediaError::InvalidDuration);
            }

            let delta_us = (f64::from(dt_ms) * 1_000.0 * f64::from(inst.speed)).max(0.0).round() as u64;
            if delta_us == 0 {
                continue;
            }

            let max_loops = match inst.repeat {
                RepeatMode::Once => Some(1),
                RepeatMode::Count(0) => {
                    inst.state = AnimPlaybackState::Finished;
                    continue;
                }
                RepeatMode::Count(n) => Some(n),
                RepeatMode::Loop => None,
            };

            let sorted_markers = sorted_clip_markers(clip);
            let duration_us = u64::from(clip.duration_ms) * 1_000;
            let mut emit_ctx = MarkerEmitCtx { instance: id, clip: inst.clip, sim_tick, events_out, emitted: 0 };

            if !inst.started_fired {
                if inst.cursor_us == 0 {
                    emit_ctx.emit_at_zero(&sorted_markers);
                }
                inst.started_fired = true;
            }

            let mut prev = inst.cursor_us;
            let mut remaining = delta_us;

            while remaining > 0 {
                let to_end = duration_us.saturating_sub(prev);
                if remaining < to_end {
                    let next = prev + remaining;
                    emit_ctx.emit_in_range(&sorted_markers, prev, next);
                    prev = next;
                    remaining = 0;
                } else {
                    emit_ctx.emit_in_range(&sorted_markers, prev, duration_us);
                    remaining -= to_end;
                    inst.completed_loops = inst.completed_loops.saturating_add(1);
                    if max_loops.is_some_and(|limit| inst.completed_loops >= limit) {
                        prev = duration_us;
                        inst.state = AnimPlaybackState::Finished;
                        break;
                    }
                    prev = 0;
                    emit_ctx.emit_at_zero(&sorted_markers);
                }
            }

            inst.cursor_us = prev;
            self.events_emitted_total = self.events_emitted_total.saturating_add(emit_ctx.emitted);
        }

        for id in fade_completed_ids {
            self.instances.remove(&id);
        }

        Ok(())
    }

    /// Evaluate blended output values for every active [`PropertyTarget`].
    pub fn sample(&self, clips: &AssetStore<AnimationClip>) -> BTreeMap<PropertyTarget, f32> {
        let mut accum: BTreeMap<PropertyTarget, ChannelAccum> = BTreeMap::new();

        for inst in self.instances.values() {
            if inst.weight <= 0.0 {
                continue;
            }
            let Ok(clip) = clips.get(AssetHandle::from_id(inst.clip)) else {
                continue;
            };
            let time_ms = (inst.cursor_us as f64 / 1_000.0) as f32;
            for curve in &clip.curves {
                let val = curve.sample(time_ms);
                let entry = accum.entry(curve.target).or_default();
                match inst.blend {
                    BlendMode::Override => {
                        entry.override_weighted_sum += val * inst.weight;
                        entry.override_weight_total += inst.weight;
                    }
                    BlendMode::Additive => {
                        entry.additive_sum += val * inst.weight;
                    }
                }
            }
        }

        accum
            .into_iter()
            .map(|(target, ch)| {
                let base = if ch.override_weight_total > 0.0 {
                    ch.override_weighted_sum / ch.override_weight_total
                } else {
                    0.0
                };
                (target, base + ch.additive_sum)
            })
            .collect()
    }

    pub fn digest(&self) -> u64 {
        let mut h = Hasher64::new();
        h.mix_u64(self.max_instances as u64);
        h.mix_u64(self.next_id);
        h.mix_bool(self.paused_all);
        h.mix_u64(self.events_emitted_total);
        h.mix_u64(self.retired_unloaded_total);
        h.mix_u64(self.instances.len() as u64);
        for (&id, inst) in &self.instances {
            h.mix_u64(id.0);
            h.mix_u64(inst.clip.raw());
            match inst.repeat {
                RepeatMode::Once => h.mix_u8(0),
                RepeatMode::Loop => h.mix_u8(1),
                RepeatMode::Count(n) => {
                    h.mix_u8(2);
                    h.mix_u32(n);
                }
            }
            match inst.blend {
                BlendMode::Override => h.mix_u8(0),
                BlendMode::Additive => h.mix_u8(1),
            }
            h.mix_f32(inst.speed);
            h.mix_f32(inst.weight);
            h.mix_u64(inst.cursor_us);
            h.mix_u32(inst.completed_loops);
            match inst.state {
                AnimPlaybackState::Playing => h.mix_u8(0),
                AnimPlaybackState::Paused => h.mix_u8(1),
                AnimPlaybackState::Finished => h.mix_u8(2),
            }
            h.mix_bool(inst.started_fired);
            match inst.fade {
                None => h.mix_u8(0),
                Some(fade) => {
                    h.mix_u8(1);
                    h.mix_f32(fade.start_weight);
                    h.mix_f32(fade.target_weight);
                    h.mix_u64(fade.elapsed_us);
                    h.mix_u64(fade.duration_us);
                    h.mix_bool(fade.stop_on_complete);
                }
            }
        }
        h.finish()
    }

    fn alloc_id(&mut self) -> AnimInstanceId {
        let id = AnimInstanceId(self.next_id);
        self.next_id = self.next_id.saturating_add(1);
        id
    }
}

#[derive(Default)]
struct ChannelAccum {
    override_weighted_sum: f32,
    override_weight_total: f32,
    additive_sum: f32,
}

struct MarkerEmitCtx<'a> {
    instance: AnimInstanceId,
    clip: AssetId,
    sim_tick: u64,
    events_out: &'a mut Vec<AnimationEventFired>,
    emitted: u64,
}

impl MarkerEmitCtx<'_> {
    fn emit_at_zero(&mut self, markers: &[&AnimationMarker]) {
        for marker in markers {
            if marker.time_ms == 0 {
                self.push(marker);
            } else {
                break;
            }
        }
    }

    fn emit_in_range(&mut self, markers: &[&AnimationMarker], start_exclusive_us: u64, end_inclusive_us: u64) {
        for marker in markers {
            let marker_us = u64::from(marker.time_ms) * 1_000;
            if marker_us > start_exclusive_us && marker_us <= end_inclusive_us {
                self.push(marker);
            } else if marker_us > end_inclusive_us {
                break;
            }
        }
    }

    fn push(&mut self, marker: &AnimationMarker) {
        self.events_out.push(AnimationEventFired {
            instance: self.instance,
            clip: self.clip,
            event_id: marker.event_id,
            clip_time_ms: marker.time_ms,
            sim_tick: self.sim_tick,
        });
        self.emitted = self.emitted.saturating_add(1);
    }
}

fn canonical_f32(value: f32) -> f32 {
    if value == 0.0 { 0.0 } else { value }
}

fn validate_speed(speed: f32) -> Result<(), MediaError> {
    if speed.is_finite() && (0.0..=16.0).contains(&speed) { Ok(()) } else { Err(MediaError::InvalidSpeed) }
}

fn validate_weight(weight: f32) -> Result<(), MediaError> {
    if weight.is_finite() && weight >= 0.0 { Ok(()) } else { Err(MediaError::InvalidWeight) }
}

fn validate_config(config: AnimPlayConfig, clip: &AnimationClip) -> Result<(), MediaError> {
    validate_speed(config.speed)?;
    validate_weight(config.weight)?;
    if matches!(config.repeat, RepeatMode::Count(0)) {
        return Err(MediaError::InvalidDuration);
    }
    clip.validate()
}

fn sorted_clip_markers(clip: &AnimationClip) -> Vec<&AnimationMarker> {
    let mut markers: Vec<&AnimationMarker> = clip.markers.iter().collect();
    markers.sort_by(|a, b| {
        a.time_ms
            .cmp(&b.time_ms)
            .then_with(|| a.event_id.cmp(&b.event_id))
            .then_with(|| a.tag.as_str().cmp(b.tag.as_str()))
    });
    markers
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::asset::AssetKind;
    use serde::de::DeserializeOwned;

    fn assert_approx(actual: f32, expected: f32, eps: f32) {
        assert!((actual - expected).abs() <= eps, "expected {expected} (+/- {eps}), got {actual}");
    }

    fn const_clip(name: &str, duration_ms: u32, target: PropertyTarget, value: f32) -> AnimationClip {
        AnimationClip {
            name: name.into(),
            duration_ms,
            curves: vec![AnimationCurve {
                target,
                interpolation: Interpolation::Linear,
                keyframes: vec![Keyframe { time_ms: 0, value }, Keyframe { time_ms: duration_ms, value }],
            }],
            markers: Vec::new(),
        }
    }

    fn marker_test_clip() -> AnimationClip {
        AnimationClip {
            name: "cycle".into(),
            duration_ms: 100,
            curves: vec![AnimationCurve {
                target: PropertyTarget(1),
                interpolation: Interpolation::Linear,
                keyframes: vec![Keyframe { time_ms: 0, value: 0.0 }, Keyframe { time_ms: 100, value: 10.0 }],
            }],
            // Intentionally unsorted to verify canonical (time_ms, event_id) ordering.
            markers: vec![
                AnimationMarker { time_ms: 100, event_id: 30, tag: "end".into() },
                AnimationMarker { time_ms: 40, event_id: 21, tag: "mid_b".into() },
                AnimationMarker { time_ms: 40, event_id: 20, tag: "mid_a".into() },
                AnimationMarker { time_ms: 0, event_id: 10, tag: "start".into() },
            ],
        }
    }

    #[test]
    fn curve_interpolation_and_clamping() {
        let keyframes = vec![
            Keyframe { time_ms: 0, value: 0.0 },
            Keyframe { time_ms: 100, value: 10.0 },
            Keyframe { time_ms: 200, value: 30.0 },
        ];

        let step = AnimationCurve {
            target: PropertyTarget(1),
            interpolation: Interpolation::Step,
            keyframes: keyframes.clone(),
        };
        assert_approx(step.sample(-10.0), 0.0, 1e-6);
        assert_approx(step.sample(0.0), 0.0, 1e-6);
        assert_approx(step.sample(99.9), 0.0, 1e-6);
        assert_approx(step.sample(100.0), 10.0, 1e-6);
        assert_approx(step.sample(199.5), 10.0, 1e-6);
        assert_approx(step.sample(200.0), 30.0, 1e-6);
        assert_approx(step.sample(500.0), 30.0, 1e-6);

        let linear = AnimationCurve { target: PropertyTarget(1), interpolation: Interpolation::Linear, keyframes };
        assert_approx(linear.sample(-5.0), 0.0, 1e-6);
        assert_approx(linear.sample(25.0), 2.5, 1e-6);
        assert_approx(linear.sample(50.0), 5.0, 1e-6);
        assert_approx(linear.sample(150.0), 20.0, 1e-6);
        assert_approx(linear.sample(250.0), 30.0, 1e-6);

        let smooth = AnimationCurve {
            target: PropertyTarget(1),
            interpolation: Interpolation::SmoothStep,
            keyframes: vec![Keyframe { time_ms: 0, value: 0.0 }, Keyframe { time_ms: 100, value: 1.0 }],
        };
        assert_approx(smooth.sample(0.0), 0.0, 1e-6);
        assert_approx(smooth.sample(25.0), 0.15625, 1e-6);
        assert_approx(smooth.sample(50.0), 0.5, 1e-6);
        assert_approx(smooth.sample(75.0), 0.84375, 1e-6);
        assert_approx(smooth.sample(100.0), 1.0, 1e-6);

        let empty =
            AnimationCurve { target: PropertyTarget(2), interpolation: Interpolation::Linear, keyframes: Vec::new() };
        assert_approx(empty.sample(50.0), 0.0, 1e-6);

        let single = AnimationCurve {
            target: PropertyTarget(3),
            interpolation: Interpolation::Linear,
            keyframes: vec![Keyframe { time_ms: 42, value: 7.5 }],
        };
        assert_approx(single.sample(0.0), 7.5, 1e-6);
        assert_approx(single.sample(42.0), 7.5, 1e-6);
        assert_approx(single.sample(100.0), 7.5, 1e-6);
        assert_approx(single.sample(f32::NAN), 7.5, 1e-6);
    }

    #[test]
    fn curve_and_clip_validation_errors_and_digest() {
        let empty_curve =
            AnimationCurve { target: PropertyTarget(1), interpolation: Interpolation::Linear, keyframes: Vec::new() };
        assert_eq!(empty_curve.validate(), Err(MediaError::InvalidKeyframeOrder));

        let dup_time_curve = AnimationCurve {
            target: PropertyTarget(1),
            interpolation: Interpolation::Linear,
            keyframes: vec![Keyframe { time_ms: 10, value: 0.0 }, Keyframe { time_ms: 10, value: 1.0 }],
        };
        assert_eq!(dup_time_curve.validate(), Err(MediaError::InvalidKeyframeOrder));

        let decreasing_curve = AnimationCurve {
            target: PropertyTarget(1),
            interpolation: Interpolation::Linear,
            keyframes: vec![Keyframe { time_ms: 20, value: 0.0 }, Keyframe { time_ms: 10, value: 1.0 }],
        };
        assert_eq!(decreasing_curve.validate(), Err(MediaError::InvalidKeyframeOrder));

        let nan_curve = AnimationCurve {
            target: PropertyTarget(1),
            interpolation: Interpolation::Linear,
            keyframes: vec![Keyframe { time_ms: 0, value: f32::NAN }],
        };
        assert_eq!(nan_curve.validate(), Err(MediaError::NonFiniteValue));

        let inf_curve = AnimationCurve {
            target: PropertyTarget(1),
            interpolation: Interpolation::Linear,
            keyframes: vec![Keyframe { time_ms: 0, value: 0.0 }, Keyframe { time_ms: 10, value: f32::INFINITY }],
        };
        assert_eq!(inf_curve.validate(), Err(MediaError::NonFiniteValue));

        let zero_dur = AnimationClip { name: "zero".into(), duration_ms: 0, curves: Vec::new(), markers: Vec::new() };
        assert_eq!(zero_dur.validate(), Err(MediaError::InvalidDuration));

        let bad_marker = AnimationClip {
            name: "bad_marker".into(),
            duration_ms: 100,
            curves: Vec::new(),
            markers: vec![AnimationMarker { time_ms: 101, event_id: 1, tag: "late".into() }],
        };
        assert_eq!(bad_marker.validate(), Err(MediaError::InvalidMarkerTime));

        let clip_a = marker_test_clip();
        assert_eq!(clip_a.validate(), Ok(()));

        let mut clip_b = clip_a.clone();
        clip_b.markers.reverse();
        assert_eq!(clip_a.digest(), clip_b.digest());

        clip_b.duration_ms = 120;
        assert_ne!(clip_a.digest(), clip_b.digest());
    }

    #[test]
    fn mixer_validation_and_capacity_guards() -> Result<(), MediaError> {
        assert_eq!(AnimationMixer::new(0), Err(MediaError::InvalidCapacity));

        let mut store = AssetStore::new(8)?;
        let handle =
            store.insert_loaded("c", AssetKind::AnimationClip, const_clip("c", 100, PropertyTarget(1), 1.0))?;
        let mut mixer = AnimationMixer::new(2)?;

        assert_eq!(
            mixer.play(handle, AnimPlayConfig::default().with_speed(-0.1), &store),
            Err(MediaError::InvalidSpeed)
        );
        assert_eq!(
            mixer.play(handle, AnimPlayConfig::default().with_speed(16.1), &store),
            Err(MediaError::InvalidSpeed)
        );
        assert_eq!(
            mixer.play(handle, AnimPlayConfig::default().with_speed(f32::NAN), &store),
            Err(MediaError::InvalidSpeed)
        );
        assert_eq!(
            mixer.play(handle, AnimPlayConfig::default().with_weight(-0.1), &store),
            Err(MediaError::InvalidWeight)
        );
        assert_eq!(
            mixer.play(handle, AnimPlayConfig::default().with_weight(f32::INFINITY), &store),
            Err(MediaError::InvalidWeight)
        );
        let zero_count = AnimPlayConfig { repeat: RepeatMode::Count(0), ..AnimPlayConfig::default() };
        assert_eq!(mixer.play(handle, zero_count, &store), Err(MediaError::InvalidDuration));

        let missing = AnimInstanceId(999);
        assert_eq!(mixer.pause(missing), Err(MediaError::InstanceNotFound));
        assert_eq!(mixer.resume(missing), Err(MediaError::InstanceNotFound));
        assert_eq!(mixer.set_speed(missing, 1.0), Err(MediaError::InstanceNotFound));
        assert_eq!(mixer.set_weight(missing, 1.0), Err(MediaError::InstanceNotFound));
        assert_eq!(mixer.stop(missing), Err(MediaError::InstanceNotFound));
        assert_eq!(
            mixer.crossfade(missing, handle, AnimPlayConfig::default(), 50, &store),
            Err(MediaError::InstanceNotFound)
        );

        let id1 = mixer.play(handle, AnimPlayConfig::default(), &store)?;
        assert_eq!(
            mixer.crossfade(id1, handle, AnimPlayConfig::default(), 0, &store),
            Err(MediaError::InvalidDuration)
        );
        assert_eq!(mixer.set_speed(id1, 17.0), Err(MediaError::InvalidSpeed));
        assert_eq!(mixer.set_weight(id1, -1.0), Err(MediaError::InvalidWeight));

        let id2 = mixer.play(handle, AnimPlayConfig::default().with_speed(16.0), &store)?;
        assert_eq!(mixer.active_count(), 2);
        assert_eq!(mixer.play(handle, AnimPlayConfig::default(), &store), Err(MediaError::CapacityExceeded));
        assert_eq!(
            mixer.crossfade(id1, handle, AnimPlayConfig::default(), 50, &store),
            Err(MediaError::CapacityExceeded)
        );

        // Verify failed crossfade did not attach a fade ramp to id1.
        let mut events = Vec::new();
        mixer.advance(100, 1, &store, &mut events)?;
        assert_eq!(mixer.instance_state(id1), Some(AnimPlaybackState::Finished));
        assert_eq!(mixer.instance_state(id2), Some(AnimPlaybackState::Finished));
        assert_approx(mixer.instance_weight(id1).unwrap_or(-1.0), 1.0, 1e-6);
        Ok(())
    }

    #[test]
    fn once_loop_count_and_multi_speed_marker_precision() -> Result<(), MediaError> {
        let mut store = AssetStore::new(8)?;
        let clip_handle = store.insert_loaded("cycle", AssetKind::AnimationClip, marker_test_clip())?;

        // 1. RepeatMode::Once at 1x speed.
        let mut once_mixer = AnimationMixer::new(4)?;
        let once_id = once_mixer.play(clip_handle, AnimPlayConfig::default(), &store)?;
        let mut fired = Vec::new();
        for tick in 1..=7u64 {
            once_mixer.advance(20, tick, &store, &mut fired)?;
        }
        let ids: Vec<u32> = fired.iter().map(|e| e.event_id).collect();
        assert_eq!(ids, [10, 20, 21, 30]);
        assert_eq!(fired[0].sim_tick, 1);
        assert_eq!(fired[1].sim_tick, 2);
        assert_eq!(fired[2].sim_tick, 2);
        assert_eq!(fired[3].sim_tick, 5);
        assert_eq!(once_mixer.instance_state(once_id), Some(AnimPlaybackState::Finished));
        assert_eq!(once_mixer.instance_time_ms(once_id), Some(100));
        assert_eq!(once_mixer.events_emitted_total(), 4);

        // 2. RepeatMode::Count(3) across 0.5x, 1.0x, 2.0x, 4.0x yields identical markers.
        let expected_count_ids = [10, 20, 21, 30, 10, 20, 21, 30, 10, 20, 21, 30];
        for (speed, ticks) in [(0.5f32, 35u64), (1.0, 20), (2.0, 12), (4.0, 8)] {
            let mut mixer = AnimationMixer::new(4)?;
            let cfg = AnimPlayConfig { repeat: RepeatMode::Count(3), speed, ..AnimPlayConfig::default() };
            let id = mixer.play(clip_handle, cfg, &store)?;
            let mut evs = Vec::new();
            for tick in 1..=ticks {
                mixer.advance(20, tick, &store, &mut evs)?;
            }
            let got: Vec<u32> = evs.iter().map(|e| e.event_id).collect();
            assert_eq!(got, expected_count_ids, "mismatch at speed {speed}");
            assert_eq!(mixer.instance_state(id), Some(AnimPlaybackState::Finished));
            assert_eq!(mixer.instance_time_ms(id), Some(100));
            assert_eq!(mixer.events_emitted_total(), expected_count_ids.len() as u64);
        }

        // 3. RepeatMode::Loop over exact 400 ms clip-time at 0.5x, 1x, 2x, 4x (zero drift, zero double-fire).
        let expected_loop_ids = [
            10, 20, 21, 30, // loop 0
            10, 20, 21, 30, // loop 1
            10, 20, 21, 30, // loop 2
            10, 20, 21, 30, // loop 3
            10, // loop 4 start at exact t = 400 ms
        ];
        for (speed, ticks) in [(0.5f32, 40u64), (1.0, 20), (2.0, 10), (4.0, 5)] {
            let mut mixer = AnimationMixer::new(4)?;
            let id = mixer.play(clip_handle, AnimPlayConfig::looping().with_speed(speed), &store)?;
            let mut evs = Vec::new();
            for tick in 1..=ticks {
                mixer.advance(20, tick, &store, &mut evs)?;
            }
            let got: Vec<u32> = evs.iter().map(|e| e.event_id).collect();
            assert_eq!(got, expected_loop_ids, "loop mismatch at speed {speed}");
            assert_eq!(mixer.instance_time_ms(id), Some(0));

            // Next tick starting from cursor 0 must NOT double-fire the time_ms == 0 marker.
            let before = evs.len();
            mixer.advance(5, ticks + 1, &store, &mut evs)?;
            let next_ids: Vec<u32> = evs[before..].iter().map(|e| e.event_id).collect();
            assert!(!next_ids.contains(&10), "duplicate zero-marker on tick after wrap at speed {speed}");
        }

        // 4. Multi-loop in a single tick (4 full loops of 20 ms clip at 4x speed in one 20 ms tick).
        let fast_clip = AnimationClip {
            name: "fast".into(),
            duration_ms: 20,
            curves: Vec::new(),
            markers: vec![AnimationMarker { time_ms: 10, event_id: 77, tag: "ping".into() }],
        };
        let fast_handle = store.insert_loaded("fast", AssetKind::AnimationClip, fast_clip)?;
        let mut fast_mixer = AnimationMixer::new(4)?;
        fast_mixer.play(fast_handle, AnimPlayConfig::looping().with_speed(4.0), &store)?;
        let mut fast_evs = Vec::new();
        fast_mixer.advance(20, 1, &store, &mut fast_evs)?;
        assert_eq!(fast_evs.len(), 4);
        assert!(fast_evs.iter().all(|e| e.event_id == 77 && e.sim_tick == 1));

        // 5. Non-zero start_time_ms on a looping clip does not double-fire time_ms == 0 after wrap.
        let mut offset_mixer = AnimationMixer::new(4)?;
        let offset_cfg = AnimPlayConfig { repeat: RepeatMode::Loop, start_time_ms: 50, ..AnimPlayConfig::default() };
        offset_mixer.play(clip_handle, offset_cfg, &store)?;
        let mut offset_evs = Vec::new();
        offset_mixer.advance(50, 1, &store, &mut offset_evs)?;
        offset_mixer.advance(20, 2, &store, &mut offset_evs)?;
        let offset_ids: Vec<u32> = offset_evs.iter().map(|e| e.event_id).collect();
        assert_eq!(offset_ids, [30, 10]);

        // 6. Zero speed emits zero events, then resuming speed fires start marker once.
        let mut zero_speed_mixer = AnimationMixer::new(4)?;
        let z_id = zero_speed_mixer.play(clip_handle, AnimPlayConfig::default().with_speed(0.0), &store)?;
        let mut z_evs = Vec::new();
        zero_speed_mixer.advance(20, 1, &store, &mut z_evs)?;
        zero_speed_mixer.advance(20, 2, &store, &mut z_evs)?;
        assert!(z_evs.is_empty());
        assert_eq!(zero_speed_mixer.instance_time_ms(z_id), Some(0));
        zero_speed_mixer.set_speed(z_id, 1.0)?;
        zero_speed_mixer.advance(20, 3, &store, &mut z_evs)?;
        assert_eq!(z_evs.len(), 1);
        assert_eq!(z_evs[0].event_id, 10);
        Ok(())
    }

    #[test]
    fn pause_resume_and_pause_all_emit_zero_duplicates() -> Result<(), MediaError> {
        let mut store = AssetStore::new(8)?;
        let clip_handle = store.insert_loaded("cycle", AssetKind::AnimationClip, marker_test_clip())?;
        let mut mixer = AnimationMixer::new(4)?;
        let id = mixer.play(clip_handle, AnimPlayConfig::default(), &store)?;

        let mut events = Vec::new();
        mixer.advance(40, 1, &store, &mut events)?;
        let first_ids: Vec<u32> = events.iter().map(|e| e.event_id).collect();
        assert_eq!(first_ids, [10, 20, 21]);
        assert_eq!(mixer.instance_time_ms(id), Some(40));

        // Per-instance pause: repeated ticks emit zero events and hold exact cursor.
        mixer.pause(id)?;
        assert_eq!(mixer.instance_state(id), Some(AnimPlaybackState::Paused));
        events.clear();
        for tick in 2..=6 {
            mixer.advance(20, tick, &store, &mut events)?;
        }
        assert!(events.is_empty());
        assert_eq!(mixer.instance_time_ms(id), Some(40));

        // Resume + zero-dt tick emits nothing; advancing 20 ms must not re-fire 40 ms markers.
        mixer.resume(id)?;
        assert_eq!(mixer.instance_state(id), Some(AnimPlaybackState::Playing));
        mixer.advance(0, 7, &store, &mut events)?;
        assert!(events.is_empty());
        mixer.advance(20, 8, &store, &mut events)?;
        assert!(events.is_empty());
        assert_eq!(mixer.instance_time_ms(id), Some(60));

        // Global pause_all freezes advancement cleanly.
        mixer.pause_all();
        assert!(mixer.is_all_paused());
        for tick in 9..=12 {
            mixer.advance(20, tick, &store, &mut events)?;
        }
        assert!(events.is_empty());
        assert_eq!(mixer.instance_time_ms(id), Some(60));

        mixer.resume_all();
        assert!(!mixer.is_all_paused());
        mixer.advance(40, 13, &store, &mut events)?;
        assert_eq!(events.len(), 1);
        assert_eq!(events[0].event_id, 30);
        assert_eq!(mixer.instance_state(id), Some(AnimPlaybackState::Finished));

        // Pausing/resuming a Finished instance keeps it Finished.
        mixer.pause(id)?;
        assert_eq!(mixer.instance_state(id), Some(AnimPlaybackState::Finished));
        mixer.resume(id)?;
        assert_eq!(mixer.instance_state(id), Some(AnimPlaybackState::Finished));
        Ok(())
    }

    #[test]
    fn crossfade_override_and_additive_blending() -> Result<(), MediaError> {
        let mut store = AssetStore::new(8)?;
        let clip_a = const_clip("a", 200, PropertyTarget(1), 10.0);
        let clip_b = AnimationClip {
            name: "b".into(),
            duration_ms: 200,
            curves: vec![
                AnimationCurve {
                    target: PropertyTarget(1),
                    interpolation: Interpolation::Linear,
                    keyframes: vec![Keyframe { time_ms: 0, value: 20.0 }, Keyframe { time_ms: 200, value: 20.0 }],
                },
                AnimationCurve {
                    target: PropertyTarget(2),
                    interpolation: Interpolation::Linear,
                    keyframes: vec![Keyframe { time_ms: 0, value: 5.0 }, Keyframe { time_ms: 200, value: 5.0 }],
                },
            ],
            markers: Vec::new(),
        };
        let clip_add = AnimationClip {
            name: "add".into(),
            duration_ms: 200,
            curves: vec![
                AnimationCurve {
                    target: PropertyTarget(1),
                    interpolation: Interpolation::Linear,
                    keyframes: vec![Keyframe { time_ms: 0, value: 4.0 }, Keyframe { time_ms: 200, value: 4.0 }],
                },
                AnimationCurve {
                    target: PropertyTarget(3),
                    interpolation: Interpolation::Linear,
                    keyframes: vec![Keyframe { time_ms: 0, value: 3.0 }, Keyframe { time_ms: 200, value: 3.0 }],
                },
            ],
            markers: Vec::new(),
        };

        let h_a = store.insert_loaded("a", AssetKind::AnimationClip, clip_a)?;
        let h_b = store.insert_loaded("b", AssetKind::AnimationClip, clip_b)?;
        let h_add = store.insert_loaded("add", AssetKind::AnimationClip, clip_add)?;

        let mut mixer = AnimationMixer::new(8)?;
        let id_a = mixer.play(h_a, AnimPlayConfig::looping(), &store)?;
        let id_b = mixer.crossfade(id_a, h_b, AnimPlayConfig::looping(), 100, &store)?;

        assert_approx(mixer.instance_weight(id_a).unwrap_or(-1.0), 1.0, 1e-6);
        assert_approx(mixer.instance_weight(id_b).unwrap_or(-1.0), 0.0, 1e-6);
        let s0 = mixer.sample(&store);
        assert_approx(s0[&PropertyTarget(1)], 10.0, 1e-5);
        assert!(!s0.contains_key(&PropertyTarget(2)));

        let mut events = Vec::new();
        mixer.advance(20, 1, &store, &mut events)?;
        assert_approx(mixer.instance_weight(id_a).unwrap_or(-1.0), 0.8, 1e-5);
        assert_approx(mixer.instance_weight(id_b).unwrap_or(-1.0), 0.2, 1e-5);
        let s1 = mixer.sample(&store);
        assert_approx(s1[&PropertyTarget(1)], 12.0, 1e-5);
        assert_approx(s1[&PropertyTarget(2)], 5.0, 1e-5);

        mixer.advance(30, 2, &store, &mut events)?;
        assert_approx(mixer.instance_weight(id_a).unwrap_or(-1.0), 0.5, 1e-5);
        assert_approx(mixer.instance_weight(id_b).unwrap_or(-1.0), 0.5, 1e-5);

        // Layer an additive clip at weight 0.5 on top of the active crossfade.
        let id_add =
            mixer.play(h_add, AnimPlayConfig::looping().with_blend(BlendMode::Additive).with_weight(0.5), &store)?;
        let s2 = mixer.sample(&store);
        assert_approx(s2[&PropertyTarget(1)], 17.0, 1e-5);
        assert_approx(s2[&PropertyTarget(2)], 5.0, 1e-5);
        assert_approx(s2[&PropertyTarget(3)], 1.5, 1e-5);

        // Complete the crossfade: outgoing instance id_a auto-retires cleanly.
        mixer.advance(50, 3, &store, &mut events)?;
        assert_eq!(mixer.instance_state(id_a), None);
        assert_eq!(mixer.active_count(), 2);
        assert_approx(mixer.instance_weight(id_b).unwrap_or(-1.0), 1.0, 1e-5);
        let s3 = mixer.sample(&store);
        assert_approx(s3[&PropertyTarget(1)], 22.0, 1e-5);
        assert_approx(s3[&PropertyTarget(2)], 5.0, 1e-5);
        assert_approx(s3[&PropertyTarget(3)], 1.5, 1e-5);

        // Manual set_weight cancels any active fade ramp.
        let id_c = mixer.crossfade(id_b, h_a, AnimPlayConfig::looping(), 100, &store)?;
        mixer.set_weight(id_c, 0.75)?;
        mixer.advance(100, 4, &store, &mut events)?;
        assert_approx(mixer.instance_weight(id_c).unwrap_or(-1.0), 0.75, 1e-5);
        assert_eq!(mixer.instance_state(id_b), None);

        // Outgoing Once clip that finishes mid-crossfade still completes fade and retires.
        mixer.stop(id_add)?;
        mixer.stop(id_c)?;
        let short_once =
            store.insert_loaded("short", AssetKind::AnimationClip, const_clip("short", 40, PropertyTarget(1), 8.0))?;
        let id_short = mixer.play(short_once, AnimPlayConfig::default(), &store)?;
        let id_target = mixer.crossfade(id_short, h_b, AnimPlayConfig::looping(), 100, &store)?;
        mixer.advance(50, 5, &store, &mut events)?;
        assert_eq!(mixer.instance_state(id_short), Some(AnimPlaybackState::Finished));
        assert_approx(mixer.instance_weight(id_short).unwrap_or(-1.0), 0.5, 1e-5);
        mixer.advance(50, 6, &store, &mut events)?;
        assert_eq!(mixer.instance_state(id_short), None);
        assert_approx(mixer.instance_weight(id_target).unwrap_or(-1.0), 1.0, 1e-5);
        Ok(())
    }

    #[test]
    fn unloading_active_clip_retires_instance_without_ghost_events() -> Result<(), MediaError> {
        let mut store = AssetStore::new(8)?;
        let h_a = store.insert_loaded("a", AssetKind::AnimationClip, marker_test_clip())?;
        let h_b = store.insert_loaded("b", AssetKind::AnimationClip, marker_test_clip())?;

        let mut mixer = AnimationMixer::new(4)?;
        let id_a = mixer.play(h_a, AnimPlayConfig::looping(), &store)?;
        let id_b = mixer.play(h_b, AnimPlayConfig::looping(), &store)?;

        store.unload(h_a)?;

        // sample() ignores unloaded clips safely even before advance().
        let pre_sample = mixer.sample(&store);
        assert_approx(pre_sample[&PropertyTarget(1)], 0.0, 1e-6);

        // Even while globally paused, advance() retires unloaded instances without emitting events.
        mixer.pause_all();
        let mut events = Vec::new();
        mixer.advance(20, 1, &store, &mut events)?;
        assert!(events.is_empty());
        assert_eq!(mixer.instance_state(id_a), None);
        assert_eq!(mixer.instance_state(id_b), Some(AnimPlaybackState::Playing));
        assert_eq!(mixer.retired_unloaded_total(), 1);
        assert_eq!(mixer.active_count(), 1);

        // Resuming advances only B with zero ghost events from A.
        mixer.resume_all();
        mixer.advance(40, 2, &store, &mut events)?;
        assert_eq!(events.len(), 3);
        assert!(events.iter().all(|e| e.instance == id_b));
        Ok(())
    }

    #[test]
    fn deterministic_digest_clone_and_serde_traits() -> Result<(), MediaError> {
        fn assert_serde<T: Serialize + DeserializeOwned>() {}

        assert_serde::<PropertyTarget>();
        assert_serde::<Interpolation>();
        assert_serde::<Keyframe>();
        assert_serde::<AnimationCurve>();
        assert_serde::<AnimationMarker>();
        assert_serde::<AnimationClip>();
        assert_serde::<RepeatMode>();
        assert_serde::<BlendMode>();
        assert_serde::<AnimInstanceId>();
        assert_serde::<AnimPlaybackState>();
        assert_serde::<AnimPlayConfig>();
        assert_serde::<AnimationEventFired>();
        assert_serde::<AnimationMixer>();

        let mut store = AssetStore::new(8)?;
        let h_cycle = store.insert_loaded("cycle", AssetKind::AnimationClip, marker_test_clip())?;
        let h_alt =
            store.insert_loaded("alt", AssetKind::AnimationClip, const_clip("alt", 100, PropertyTarget(1), 5.0))?;

        let mut mixer_a = AnimationMixer::new(8)?;
        let id1 = mixer_a.play(h_cycle, AnimPlayConfig::looping().with_speed(1.5), &store)?;
        let _id2 = mixer_a.crossfade(id1, h_alt, AnimPlayConfig::looping().with_weight(0.8), 80, &store)?;

        let mut ev_a = Vec::new();
        for tick in 1..=3u64 {
            mixer_a.advance(20, tick, &store, &mut ev_a)?;
        }

        // Snapshot mid-playback (mid-crossfade) via Clone and compare subsequent trajectory.
        let mut mixer_b = mixer_a.clone();
        assert_eq!(mixer_a.digest(), mixer_b.digest());

        let mut ev_b = Vec::new();
        ev_a.clear();
        for tick in 4..=12u64 {
            mixer_a.advance(20, tick, &store, &mut ev_a)?;
            mixer_b.advance(20, tick, &store, &mut ev_b)?;
            assert_eq!(mixer_a.digest(), mixer_b.digest());
            assert_eq!(mixer_a.sample(&store), mixer_b.sample(&store));
        }
        assert_eq!(ev_a, ev_b);

        // reset_generation clears instances & pause flag while keeping monotonic next_id.
        mixer_a.pause_all();
        mixer_a.reset_generation();
        assert_eq!(mixer_a.active_count(), 0);
        assert!(!mixer_a.is_all_paused());
        let id_after_reset = mixer_a.play(h_cycle, AnimPlayConfig::default(), &store)?;
        assert!(id_after_reset.0 > 2);
        Ok(())
    }
}
