use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub enum Scenario {
    City { entities: usize, vehicles: usize },
    Battle { side: usize, dense: bool },
    Sandbox { units: usize },
    Evacuation { civilians: usize, rescuers: usize },
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum Formation {
    #[default]
    Box,
    Line,
    Wedge,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub enum Command {
    Select { a: [f32; 2], b: [f32; 2] },
    Clear,
    Move { to: [f32; 2] },
    Attack { target: u32 },
    Formation(Formation),
    Jam(bool),
}

/// A held actor identity is the triple (world generation, id, generation).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Actor {
    pub id: u32,
    pub generation: u32,
    pub pos: [f32; 2],
    pub team: u8,
    pub hp: u8,
    pub visible: bool,
    pub selected: bool,
    pub vehicle: bool,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Effect {
    pub pos: [f32; 2],
    pub team: u8,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Metrics {
    pub tick: u64,
    pub generation: u64,
    pub state_hash: u64,
    pub selected: usize,
    pub queued: usize,
    pub moving: usize,
    pub arrived: usize,
    pub engaged: [usize; 2],
    pub jam: bool,
}
