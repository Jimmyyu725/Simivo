//! Display-only encoding. Neither quantization nor the heading cache feeds back into the simulation.
use simivo_scenes::{Actor, FrameStamp, ImpactEvent, Motion};

pub(super) const XY_MASK: u32 = 0x00ff_ffff;

fn xy(pos: [f32; 2]) -> u32 {
    let [x, y] = pos.map(|v| v.clamp(0., 4095.) as u32);
    x | y << 12
}

// Bits 0..11: x, 12..23: y, 24..26: type, 27..29: HP quarters,
// 30: selected, 31: visible to team A. Unchanged from R4.
pub(super) fn marker(pos: [f32; 2], kind: u32, hp: u8, selected: bool, visible: bool) -> u32 {
    xy(pos)
        | kind << 24
        | u32::from(hp.min(100).div_ceil(25)) << 27
        | u32::from(selected) << 30
        | u32::from(visible) << 31
}

pub(super) fn actor_marker(a: &Actor, battle: bool) -> u32 {
    let kind = if battle { 2 + u32::from(a.team == 1) } else { u32::from(a.vehicle) };
    marker(a.pos, kind, a.hp, a.hp != 0 && a.selected, a.hp != 0 && a.visible)
}

pub(super) fn evacuation_marker(a: &Actor) -> u32 {
    let kind = if a.team == 0 {
        2
    } else if a.hp >= 90 {
        0
    } else if a.hp >= 60 {
        3
    } else {
        1
    };
    marker(a.pos, kind, a.hp, a.hp != 0 && a.selected, a.hp != 0 && a.visible)
}

// Indexed by actor ID, never by the rank among survivors. Keep both ends of
// the turn so repeated requests for one tick emit the same incoming heading.
#[derive(Clone, Copy, Default)]
pub(super) struct Heading {
    world: u64,
    tick: u64,
    generation: u32,
    eligible: bool,
    drawable: bool,
    incoming: u8,
    outgoing: u8,
}

impl Heading {
    fn sample(&mut self, stamp: FrameStamp, a: &Actor, previous: [f32; 2], continuous: bool) -> u8 {
        let same = self.world == stamp.world_generation && self.generation == a.generation;
        if same && self.tick == stamp.tick {
            return self.incoming;
        }
        let default = if a.team == 1 { 64 } else { 0 };
        let incoming = if same && continuous && self.tick == stamp.previous_tick { self.outgoing } else { default };
        let outgoing = if continuous && previous != a.pos {
            let dx = a.pos[0] - previous[0];
            let dy = a.pos[1] - previous[1];
            let angle = dy.atan2(dx) * (128.0 / std::f32::consts::TAU);
            (angle.round() as i32 & 127) as u8
        } else {
            incoming
        };
        *self = Self {
            world: stamp.world_generation,
            tick: stamp.tick,
            generation: a.generation,
            eligible: continuous,
            drawable: a.hp > 0 && a.visible,
            incoming,
            outgoing,
        };
        incoming
    }
}

// Bits 0..23: previous XY, 24..30: heading at that endpoint, 31: continuous.
pub(super) fn motion_word(stamp: FrameStamp, a: &Actor, history: &Motion, heading: Option<&mut Heading>) -> u32 {
    // Multi-step replies may first expose a new generation after its first
    // movement. Even a legal final pair must not inherit a retired slot's pose.
    let packet_ok = heading.as_deref().is_none_or(|slot| {
        slot.world == 0
            || (slot.world == stamp.world_generation
                && slot.generation == a.generation
                && if slot.tick == stamp.tick { slot.eligible } else { slot.drawable })
    });
    let continuous = packet_ok && stamp.tick != 0 && history.continuous && a.hp != 0 && a.visible;
    let previous = if continuous { history.previous } else { a.pos };
    let direction = heading.map_or(0, |slot| slot.sample(stamp, a, previous, continuous));
    xy(previous) | u32::from(direction) << 24 | u32::from(continuous) << 31
}

pub(super) fn city_motion_word(stamp: FrameStamp, history: &Motion) -> u32 {
    // Engine guarantees current == previous on a cut.
    xy(history.previous) | u32::from(stamp.tick > 0 && history.continuous) << 31
}

pub(super) fn probe_generations(actors: &[Actor]) -> [u32; 8] {
    let n = actors.len();
    // A one-actor sandbox is valid; both neighbor probes collapse onto slot zero.
    [0, 1.min(n - 1), n / 4, (n / 2).saturating_sub(1), n / 2, n - 1, n / 10, n * 3 / 4]
        .map(|slot| actors[slot].generation)
}

pub(super) fn impact_key(event: &ImpactEvent) -> [u64; 3] {
    [event.world_generation, event.tick, u64::from(event.ordinal)]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn stamp(world: u64, tick: u64) -> FrameStamp {
        FrameStamp {
            version: 1,
            scene_id: 2,
            world_generation: world,
            tick,
            previous_tick: tick.saturating_sub(1),
            previous_ns: tick.saturating_sub(1) * 20_000_000,
            time_ns: tick * 20_000_000,
        }
    }

    #[test]
    fn previous_coordinates_share_quantization_and_snap_on_cuts() {
        let mut a = Actor { pos: [91.9, 23.3], visible: true, hp: 100, selected: true, ..Actor::default() };
        let m = Motion { previous: [-2., 5000.], continuous: true };
        let current = 91 | (23 << 12);
        assert_eq!(motion_word(stamp(1, 1), &a, &m, None), (4095 << 12) | (1 << 31));
        assert_eq!(motion_word(stamp(1, 0), &a, &m, None), current);
        assert_eq!(motion_word(stamp(1, 1), &a, &Motion { continuous: false, ..m }, None), current);
        a.visible = false;
        assert_eq!(actor_marker(&a, true) >> 31, 0);
        assert_eq!(motion_word(stamp(1, 2), &a, &m, None), current);
        a.visible = true;
        a.hp = 0;
        assert_eq!(actor_marker(&a, true), current | (2 << 24));
        assert_eq!(motion_word(stamp(1, 3), &a, &m, None), current);
    }

    #[test]
    fn incoming_heading_survives_pause_and_rest_but_not_cuts_or_reuse() {
        let mut slot = Heading::default();
        let mut a = Actor { team: 1, hp: 90, visible: true, pos: [10., 10.], ..Actor::default() };
        let down = Motion { previous: [10., 9.], continuous: true };
        let up = Motion { previous: [10., 11.], continuous: true };
        let rest = Motion { previous: a.pos, continuous: true };
        let mut direction = |world, tick, actor: &Actor, m: &Motion| {
            (motion_word(stamp(world, tick), actor, m, Some(&mut slot)) >> 24) & 127
        };
        assert_eq!(direction(1, 1, &a, &down), 64);
        assert_eq!(direction(1, 1, &a, &down), 64);
        assert_eq!(direction(1, 2, &a, &rest), 32);
        assert_eq!(direction(1, 3, &a, &up), 32);
        assert_eq!(direction(1, 4, &a, &rest), 96);
        assert_eq!(direction(1, 5, &a, &Motion::default()), 64);
        assert_eq!(direction(1, 6, &a, &down), 64);
        a.generation += 1;
        assert_eq!(direction(1, 7, &a, &up), 64);
        assert_eq!(direction(2, 7, &a, &rest), 64);
    }

    #[test]
    fn first_batch_after_respawn_is_a_cut_even_when_the_last_two_ticks_were_live() {
        let mut cache = Heading::default();
        let mut a = Actor { visible: true, hp: 100, pos: [973., 1270.], ..Actor::default() };
        let m = Motion { previous: [970., 1270.], continuous: true };
        motion_word(stamp(1, 33), &a, &m, Some(&mut cache));
        a.generation = 1;
        for _ in 0..2 {
            let v = motion_word(stamp(1, 36), &a, &m, Some(&mut cache));
            assert_eq!(v >> 31, 0);
            assert_eq!(v & XY_MASK, xy(a.pos));
        }
        assert_eq!(motion_word(stamp(1, 37), &a, &m, Some(&mut cache)) >> 31, 1);
    }

    #[test]
    fn probes_are_slot_based_including_dead_and_singleton_slots() {
        let actors: Vec<_> = (0..40).map(|generation| Actor { generation, ..Actor::default() }).collect();
        assert_eq!(probe_generations(&actors), [0, 1, 10, 19, 20, 39, 4, 30]);
        assert_eq!(probe_generations(&actors[7..8]), [7; 8]);
    }

    #[test]
    fn evacuation_marker_encodes_rescuer_and_civilian_states() {
        let pos = [120., 340.];
        let coords = 120 | (340 << 12);
        let rescuer = Actor { pos, team: 0, hp: 100, visible: true, selected: true, vehicle: true, ..Actor::default() };
        assert_eq!(evacuation_marker(&rescuer), coords | (2 << 24) | (4 << 27) | (1 << 30) | (1 << 31));

        let calm = Actor { pos, team: 1, hp: 100, visible: true, ..Actor::default() };
        let calm_word = evacuation_marker(&calm);
        assert_eq!(calm_word, coords | (4 << 27) | (1 << 31));
        assert_eq!((calm_word >> 24) & 7, 0);

        let escorted = Actor { pos, team: 1, hp: 75, visible: true, ..Actor::default() };
        assert_eq!(evacuation_marker(&escorted), coords | (3 << 24) | (3 << 27) | (1 << 31));

        let sheltering = Actor { pos, team: 1, hp: 25, visible: true, ..Actor::default() };
        assert_eq!(evacuation_marker(&sheltering), coords | (1 << 24) | (1 << 27) | (1 << 31));

        let evacuated = Actor { pos, team: 1, hp: 0, visible: false, ..Actor::default() };
        let evacuated_word = evacuation_marker(&evacuated);
        assert_eq!(evacuated_word, coords | (1 << 24));
        assert_eq!(evacuated_word >> 31, 0);

        // Zero HP clears visibility and selection bits even if stale flags are set.
        let evacuated_flags = Actor { pos, team: 1, hp: 0, visible: true, selected: true, ..Actor::default() };
        assert_eq!(evacuation_marker(&evacuated_flags), coords | (1 << 24));
    }
}
