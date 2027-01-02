//! Adjacent fixed-step state, independent of host clocks and display cadence.
use crate::{Scenario, Simulation};

pub const SNAPSHOT_VERSION: u32 = 1;
pub const MAX_BATCH_STEPS: u8 = 8;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FrameStamp {
    pub version: u32,
    pub scene_id: u8,
    pub world_generation: u64,
    pub previous_tick: u64,
    pub tick: u64,
    pub previous_ns: u64,
    pub time_ns: u64,
}

/// Slot-aligned history. On a cut both endpoints are the current position.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Motion {
    pub previous: [f32; 2],
    pub continuous: bool,
}

impl Motion {
    pub(crate) fn between(old: [f32; 2], new: [f32; 2], eligible: bool, limit: f32) -> Self {
        let continuous = eligible && (old[0] - new[0]).abs() <= limit && (old[1] - new[1]).abs() <= limit;
        Self { previous: if continuous { old } else { new }, continuous }
    }
}

/// Identity is (world_generation, tick, ordinal), never the location.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImpactEvent {
    pub world_generation: u64,
    pub tick: u64,
    pub ordinal: u32,
    pub pos: [f32; 2],
    pub team: u8,
    pub visible: bool,
}

impl Simulation {
    pub fn frame_stamp(&self) -> FrameStamp {
        let tick = self.metrics.tick;
        let previous_tick = tick.saturating_sub(1);
        let ns = crate::STEP.as_nanos() as u64;
        FrameStamp {
            version: SNAPSHOT_VERSION,
            scene_id: match self.scenario {
                Scenario::City { .. } => 1,
                Scenario::Battle { .. } => 2,
                Scenario::Sandbox { .. } => 3,
                Scenario::Evacuation { .. } => 4,
            },
            world_generation: self.metrics.generation,
            previous_tick,
            tick,
            previous_ns: previous_tick.saturating_mul(ns),
            time_ns: tick.saturating_mul(ns),
        }
    }

    /// Same length and order as actors(), including dead and hidden slots.
    pub fn motion(&self) -> &[Motion] {
        &self.motion
    }

    /// Consume exactly these fixed steps. Intermediate impacts use their own
    /// fog grid, even when the next step changes sight or recycles a slot.
    pub fn advance(&mut self, steps: u8) -> Result<Vec<ImpactEvent>, String> {
        if steps > MAX_BATCH_STEPS || self.metrics.tick.checked_add(u64::from(steps)).is_none() {
            return Err("invalid fixed-step batch".into());
        }
        // City and Sandbox have no transient hits, visibility or slot recycling.
        // Evolve every tick, but materialize only the final adjacent pair.
        // The final refresh must still compare against t-1, not the last request.
        let skip_exports = match self.scenario {
            Scenario::Battle { .. } => 0,
            _ => steps.saturating_sub(2),
        };
        for _ in 0..skip_exports {
            self.update();
        }
        let mut events = Vec::new();
        for _ in skip_exports..steps {
            self.step();
            let m = self.metrics;
            events.extend(self.impacts.iter().enumerate().map(|(ordinal, effect)| {
                let [x, y] = effect.pos.map(|v| v as usize / 16);
                ImpactEvent {
                    world_generation: m.generation,
                    tick: m.tick,
                    ordinal: ordinal as u32,
                    pos: effect.pos,
                    team: effect.team,
                    visible: self.fog[y * 128 + x] != 0,
                }
            }));
        }
        Ok(events)
    }
}
