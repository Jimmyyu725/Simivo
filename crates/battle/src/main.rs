//! Original synthetic unit combat. See docs/BATTLE.md for the measurement contract.
mod fog;
mod movement;
mod path;
mod roster;
mod target;
mod view;
mod weapons;

use simivo::core::{Schedule, Tick};
use simivo::gpu::Headless;
use std::error::Error;
use std::fs::File;
use std::io::{BufWriter, Write};
use std::time::{Duration, Instant};

pub const SIZE: i32 = 2048;
pub const RANGE: i32 = 144;
pub const SIGHT: i32 = 192;
pub const SEED: u32 = 0x5254_5331;
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Scene {
    Dispersed,
    Dense,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Pos {
    pub x: i32,
    pub y: i32,
}

impl Pos {
    pub fn new(x: i32, y: i32) -> Self {
        Self { x, y }
    }
    pub fn d2(self, b: Self) -> i32 {
        (self.x - b.x).pow(2) + (self.y - b.y).pow(2)
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Unit {
    pub pos: Pos,
    pub team: u8,
    pub sector: u8,
    pub gen_id: u32,
    pub hp: i32,
    pub cooldown: u16,
    pub aim: Pos,
    pub target: Option<usize>,
    pub ready_at: u64,
}
impl Unit {
    pub fn alive(&self) -> bool {
        self.hp > 0
    }
}

pub fn center(scene: Scene, sector: u8) -> Pos {
    match scene {
        Scene::Dispersed => Pos::new(256 + 512 * i32::from(sector % 4), 256 + 512 * i32::from(sector / 4)),
        Scene::Dense => Pos::new(1024, 1024),
    }
}

pub fn mix(mut x: u32) -> u32 {
    x ^= x >> 16;
    x = x.wrapping_mul(0x7feb352d);
    x ^= x >> 15;
    x = x.wrapping_mul(0x846ca68b);
    x ^ (x >> 16)
}

pub fn spawn(scene: Scene, id: usize, side: usize, gen_id: u32) -> Unit {
    let team = u8::from(id >= side);
    let sector = if scene == Scene::Dense { 0 } else { (id % side % 16) as u8 };
    let hub = center(scene, sector);
    let random = mix(SEED ^ id as u32 ^ gen_id.wrapping_mul(0x9e37_79b9));
    let half = if scene == Scene::Dense { 590 } else { 165 };
    let offset = 22 + (random % 79) as i32;
    let pos = Pos::new(
        hub.x + if team == 0 { -offset } else { offset },
        hub.y + (mix(random) % (2 * half + 1)) as i32 - half as i32,
    );
    Unit { pos, team, sector, gen_id, hp: 100, cooldown: (random % 15) as u16, aim: pos, ..Default::default() }
}

#[derive(Default)]
struct Frame {
    alive: [usize; 2],
    engaged: [usize; 2],
    respawns: [usize; 2],
    deaths: [usize; 2],
    shots: usize,
    hits: usize,
    paths: usize,
    formed: usize,
    avoided: usize,
    moved: usize,
    scanned: usize,
    aims: usize,
    cooling: usize,
    flights: usize,
    hurt: usize,
    revealed: usize,
    hash: u64,
    costs: [u128; 7],
}

struct Battle {
    scene: Scene,
    side: usize,
    paths: path::Paths,
    roster: roster::Roster,
    movement: movement::Movement,
    fog: fog::Fog,
    targeting: target::Targeting,
    weapons: weapons::Weapons,
    damage: Vec<i32>,
    frame: Frame,
}

fn word(h: u64, v: u64) -> u64 {
    (h ^ v).wrapping_mul(0x0100_0000_01b3)
}

fn pair(p: Pos) -> u64 {
    (p.x as u32 as u64) << 32 | p.y as u32 as u64
}

impl Battle {
    fn new(scene: Scene, side: usize) -> Self {
        let paths = path::Paths::new(scene);
        let roster = roster::Roster::new(scene, side, &paths);
        Self {
            scene,
            side,
            paths,
            roster,
            movement: movement::Movement::new(),
            fog: fog::Fog::new(),
            targeting: target::Targeting::new(),
            weapons: weapons::Weapons::new(),
            damage: vec![0; 2 * side],
            frame: Frame { alive: [side; 2], ..Frame::default() },
        }
    }

    fn step(&mut self, tick: Tick) {
        let start = Instant::now();
        let t = tick.index;
        let mut f =
            Frame { respawns: self.roster.respawn(t, &self.paths), paths: self.paths.refresh(t), ..Frame::default() };
        let path_end = Instant::now();
        let units = &mut self.roster.units;
        (f.formed, f.avoided, f.moved) = self.movement.step(units, &self.paths, self.scene, t);
        let move_end = Instant::now();
        f.revealed = self.fog.update(units, t);
        let fog_end = Instant::now();
        (f.scanned, f.aims, f.engaged) = self.targeting.step(units, &self.fog, t);
        // Count slots at a single instant, never counting a target or shot as an attacker.
        let mut actual = [0_usize; 2];
        for u in units.iter().filter(|u| u.alive()) {
            if let Some(id) = u.target {
                let v = &units[id];
                assert!(v.alive() && v.team != u.team && u.pos.d2(v.pos) <= RANGE * RANGE);
                assert!(self.fog.visible(u.team, v.pos));
                actual[u.team as usize] += 1;
            }
        }
        assert_eq!(f.engaged, actual);
        let target_end = Instant::now();
        self.damage.fill(0);
        (f.cooling, f.shots, f.flights, f.hits) = self.weapons.step(units, t, &mut self.damage);
        let weapons_end = Instant::now();
        (f.hurt, f.deaths) = self.roster.apply(t, &self.damage);
        let damage_end = Instant::now();
        let mut hash = word(self.fog.digest(), self.weapons.digest());
        for (id, u) in self.roster.units.iter().enumerate() {
            assert_eq!(u.team as usize, id / self.side);
            if u.alive() {
                assert!(!self.paths.blocked(u.pos));
                f.alive[u.team as usize] += 1;
            }
            for v in [
                pair(u.pos),
                pair(u.aim),
                u64::from(u.gen_id) << 32 | (u.hp as u32 as u64),
                u64::from(u.cooldown) << 32 | u.target.map_or(u32::MAX as u64, |id| id as u64),
                u.ready_at,
            ] {
                hash = word(hash, v);
            }
        }
        for team in 0..2 {
            assert_eq!(f.alive[team] + f.deaths[team], self.frame.alive[team] + f.respawns[team]);
            assert!(f.engaged[team] <= f.alive[team] + f.deaths[team]);
        }
        f.hash = hash;
        let times = [start, path_end, move_end, fog_end, target_end, weapons_end, damage_end, Instant::now()];
        f.costs = std::array::from_fn(|i| (times[i + 1] - times[i]).as_nanos());
        self.frame = f;
    }
}

const HEADER: &str = "tick,side,alive_a,alive_b,engaged_a,engaged_b,shots,hits,deaths,respawns,sim_ns,frame_ns,state_hash,wall_ns,seed,scenario,path,formation,avoidance,targeting,aim,cooldown,projectile,damage,fog,moved,deaths_a,deaths_b,respawns_a,respawns_b,path_ns,move_ns,fog_ns,target_ns,weapons_ns,damage_ns,hash_ns,gpu_ns,visible,mode";

fn main() -> Result<(), Box<dyn Error>> {
    let args: Vec<_> = std::env::args().skip(1).collect();
    if args.len() != 4 {
        return Err("usage: simivo-battle dispersed|dense SIDE sim|gpu NEW.csv".into());
    }
    let scenario = &args[0];
    let scene = match scenario.as_str() {
        "dispersed" => Scene::Dispersed,
        "dense" => Scene::Dense,
        _ => return Err("invalid scene".into()),
    };
    let side = args[1].parse::<usize>()?;
    if !(16..=25_000).contains(&side) {
        return Err("16 to 25000 units per side".into());
    }
    let mode = &args[2];
    let gpu = match mode.as_str() {
        "sim" => None,
        "gpu" => Some(Headless::new()?),
        _ => return Err("invalid mode".into()),
    };
    if let Some(gpu) = &gpu {
        let info = gpu.device.adapter_info();
        if !matches!(info.device_type, wgpu::DeviceType::IntegratedGpu | wgpu::DeviceType::DiscreteGpu) {
            return Err("hardware graphics adapter required".into());
        }
        eprintln!("adapter={} {:?} {:?}", info.name, info.backend, info.device_type);
    }
    let mut renderer = gpu.as_ref().map(|g| view::View::new(g, side * 2)).transpose()?;
    let mut b = Battle::new(scene, side);
    let mut sim = Schedule::new(Duration::from_millis(20), 1)?;
    sim.add_module(Battle::step);
    let mut out = BufWriter::new(File::create_new(&args[3])?);
    writeln!(out, "{HEADER}")?;
    let start = Instant::now();
    for tick in 1_u64..=700 {
        let frame = Instant::now();
        sim.run_ticks(&mut b, 1)?;
        let draw = Instant::now();
        if let Some(r) = &mut renderer {
            r.draw(&b.roster.units, &b.fog)?;
        }
        let end = Instant::now();
        let visible = if tick == 1 || tick.is_multiple_of(100) {
            if let Some(r) = &mut renderer { r.verify()? as i64 } else { -1 }
        } else {
            -1
        };
        let f = &b.frame;
        let sim_ns = (draw - frame).as_nanos();
        let gpu_ns = if renderer.is_some() { (end - draw).as_nanos() } else { 0 };
        let frame_ns = sim_ns + gpu_ns;
        let wall_ns = start.elapsed().as_nanos();
        let [a, b_alive] = f.alive;
        let [ea, eb] = f.engaged;
        let [da, db] = f.deaths;
        let [ra, rb] = f.respawns;
        let [paths, movement, fog, target, weapons, damage, hash] = f.costs;
        writeln!(
            out,
            "{tick},{side},{a},{b_alive},{ea},{eb},{},{},{},{},{sim_ns},{frame_ns},{:016x},{wall_ns},{SEED},{scenario},{},{},{},{},{},{},{},{},{},{},{da},{db},{ra},{rb},{paths},{movement},{fog},{target},{weapons},{damage},{hash},{gpu_ns},{visible},{mode}",
            f.shots,
            f.hits,
            da + db,
            ra + rb,
            f.hash,
            f.paths,
            f.formed,
            f.avoided,
            f.scanned,
            f.aims,
            f.cooling,
            f.flights,
            f.hurt,
            f.revealed,
            f.moved
        )?;
        if tick.is_multiple_of(100) {
            out.flush()?;
        }
    }
    eprintln!("scene={scenario} side={side} mode={mode} ticks={} wall={:?}", sim.completed_ticks(), start.elapsed());
    Ok(())
}
