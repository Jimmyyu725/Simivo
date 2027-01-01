//! A small, synchronous, single-writer scene service for the bundled Mac client.
//! Exactly one request can be in flight. Stdout is a binary protocol; diagnostics use stderr.
use serde::Deserialize;
use serde_json::{Value, json};
use simivo_scenes::{Command, Formation, Scenario, Simulation};
use std::io::{self, BufRead, Write};
use std::time::Instant;

#[derive(Debug, Clone, Copy, Deserialize, PartialEq)]
#[serde(rename_all = "lowercase")]
enum Mode {
    City,
    Battle,
    Sandbox,
}

#[derive(Deserialize)]
struct Request {
    scene: Mode,
    count: usize,
    dense: bool,
    reset: bool,
    steps: u8,
    commands: Vec<Intent>,
}

#[derive(Deserialize)]
struct Intent {
    id: u64,
    action: String,
    #[serde(default)]
    a: [f32; 2],
    #[serde(default)]
    b: [f32; 2],
    #[serde(default)]
    radius: f32,
    #[serde(default)]
    target: Option<u32>,
}

impl Request {
    fn scenario(&self) -> Result<Scenario, String> {
        let n = self.count;
        if self.steps > 8 || self.commands.len() > 256 {
            return Err("request limit exceeded".into());
        }
        match self.scene {
            Mode::City if (4096..=1_000_000).contains(&n) => Ok(Scenario::City { entities: n, vehicles: n / 10 }),
            Mode::Battle if (32..=50_000).contains(&n) && n.is_multiple_of(2) => {
                Ok(Scenario::Battle { side: n / 2, dense: self.dense })
            }
            Mode::Sandbox if (1..=1_000_000).contains(&n) => Ok(Scenario::Sandbox { units: n }),
            _ => Err("unsupported scene size".into()),
        }
    }
}

// Bits 0..11: x, 12..23: y, 24..26: type, 27..29: HP quarters,
// 30: selected, 31: visible to team A. All coordinate conversion is display-only.
fn marker(pos: [f32; 2], kind: u32, hp: u8, selected: bool, visible: bool) -> u32 {
    let [x, y] = pos.map(|v| v.clamp(0., 4095.) as u32);
    x | y << 12
        | kind << 24
        | u32::from(hp.min(100).div_ceil(25)) << 27
        | u32::from(selected) << 30
        | u32::from(visible) << 31
}
fn dispatch(sim: &mut Simulation, intent: &Intent) -> Value {
    let before = sim.metrics();
    let mut target = None;
    let command = match intent.action.as_str() {
        "select" => Ok(Command::Select { a: intent.a, b: intent.b }),
        "attack" if intent.target.is_some() => {
            target = intent.target;
            Ok(Command::Attack { target: intent.target.unwrap() })
        }
        "order" | "attack" => {
            let [x, y] = intent.a;
            let range = intent.radius.clamp(0., 96.).powi(2);
            target = sim
                .actors()
                .iter()
                .filter(|a| a.team == 1 && a.visible && a.hp > 0)
                .map(|a| ((a.pos[0] - x).powi(2) + (a.pos[1] - y).powi(2), a.id))
                .filter(|(d, _)| *d <= range)
                .min_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)))
                .map(|(_, id)| id);
            match target {
                Some(id) => Ok(Command::Attack { target: id }),
                None if intent.action == "order" => Ok(Command::Move { to: intent.a }),
                _ => Err("no visible enemy within the cursor radius".to_string()),
            }
        }
        "move" => Ok(Command::Move { to: intent.a }),
        "jam" => Ok(Command::Jam(!before.jam)),
        "clear" => Ok(Command::Clear),
        "box" => Ok(Command::Formation(Formation::Box)),
        "line" => Ok(Command::Formation(Formation::Line)),
        "wedge" => Ok(Command::Formation(Formation::Wedge)),
        _ => Err("unknown action".to_string()),
    };
    let result = command.and_then(|c| sim.apply(c));
    let after = sim.metrics();
    let executed = if target.is_some() {
        "attack"
    } else if intent.action == "order" {
        "move"
    } else {
        &intent.action
    };
    json!({"id":intent.id,"requested":intent.action,"action":executed,"target":target,
        "at":intent.a,"end":intent.b,"tick":before.tick,"generation":before.generation,
        "selectedBefore":before.selected,"selected":after.selected,"selectedHash":format!("{:016x}",sim.selection_hash()),
        "jamBefore":before.jam,"jam":after.jam,"ok":result.is_ok(),"affected":result.as_ref().copied().unwrap_or(0),
        "error":result.err()})
}

#[derive(Default)]
struct Host {
    simulation: Option<Simulation>,
    profile: Option<(Mode, usize, bool)>,
    points: Vec<u32>,
    field: Vec<u8>,
}

impl Host {
    fn process(&mut self, q: Request) -> Result<Value, String> {
        let scene = q.scenario()?;
        let profile = (q.scene, q.count, q.dense);
        if q.reset || self.profile != Some(profile) {
            if let Some(s) = &mut self.simulation {
                s.reset(scene)?;
            } else {
                self.simulation = Some(Simulation::new(scene)?);
            }
            self.profile = Some(profile);
        }
        let s = self.simulation.as_mut().expect("initialized scene");
        let responses = q.commands.iter().map(|c| dispatch(s, c)).collect::<Vec<_>>();
        let start = Instant::now();
        for _ in 0..q.steps {
            s.step();
        }
        let elapsed = start.elapsed().as_nanos() as u64;
        let m = s.metrics();
        self.points.clear();
        self.field.clear();
        let mut alive = [0usize; 2];
        let mut cursor_target = None;
        let mut near = f32::INFINITY;
        let mut sample = None;
        let mut selected_vehicles = 0;
        let center = s.extent() * 0.5;
        for a in s.actors() {
            if a.hp == 0 {
                continue;
            }
            if a.selected {
                selected_vehicles += usize::from(a.vehicle);
                if !a.vehicle && sample.is_none() {
                    sample = Some((a.id, a.generation, a.pos));
                }
            }
            let enemy = q.scene == Mode::Battle && a.team == 1;
            alive[usize::from(enemy)] += 1;
            let k = match q.scene {
                Mode::Battle => {
                    if enemy {
                        3
                    } else {
                        2
                    }
                }
                _ if a.vehicle => 1,
                _ => 0,
            };
            if enemy && a.visible {
                let d = (a.pos[0] - center).abs() + (a.pos[1] - center).abs();
                if d < near {
                    near = d;
                    cursor_target = Some(a.pos);
                }
            }
            self.points.push(marker(a.pos, k, a.hp, a.selected, !enemy || a.visible));
        }
        let population = self.points.len();
        for (k, effects) in [(4, s.projectiles()), (6, s.impacts())] {
            for effect in effects {
                let visible = q.scene != Mode::Battle || fog_visible(s.fog(), effect.pos);
                self.points.push(marker(effect.pos, k + u32::from(effect.team == 1), 0, false, visible));
            }
        }
        if q.scene == Mode::Battle {
            if s.fog().len() != 128 * 128 {
                return Err("unexpected fog grid".into());
            }
            self.field.extend(s.fog().iter().map(|&v| if v != 0 { 255 } else { 0 }));
        } else if q.scene == Mode::City {
            if s.queues().len() != 100 * 100 {
                return Err("unexpected traffic grid".into());
            }
            self.field.extend(s.queues().iter().map(|&q| q.min(255) as u8));
        }
        Ok(json!({
            "selectionHash":format!("{:016x}",s.selection_hash()),"sample":sample,"selectedVehicles":selected_vehicles,"tick":m.tick,"generation":m.generation,"hash":format!("{:016x}",m.state_hash),
            "steps":q.steps,"simNS":elapsed,"extent":s.extent(),"count":q.count,
            "scene":match q.scene{ Mode::Battle=>"battle",Mode::City=>"city",Mode::Sandbox=>"sandbox" },
            "dense":q.dense,"selected":m.selected,"jam":m.jam,"queued":m.queued,"moving":m.moving,
            "arrived":m.arrived,"engaged":m.engaged,"alive":alive,"markers":self.points.len(),
            "population":population,"field":self.field.len(),"bullets":s.projectiles().len(),
            "hits":s.impacts().len(),"enemy":cursor_target,"receipts":responses
        }))
    }
}
fn fog_visible(fog: &[u8], pos: [f32; 2]) -> bool {
    let [x, y] = pos.map(|c| (c / 16.).clamp(0., 127.) as usize);
    fog.get(y * 128 + x).is_some_and(|v| *v != 0)
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut host = Host::default();
    let mut out = io::stdout().lock();
    for input in io::stdin().lock().lines() {
        let line = input?;
        if line.len() > 131072 {
            return Err("oversize request".into());
        }
        let response = host.process(serde_json::from_str(&line)?)?;
        let header = serde_json::to_vec(&response)?;
        out.write_all(&u32::try_from(header.len())?.to_le_bytes())?;
        out.write_all(&header)?;
        out.write_all(bytemuck::cast_slice(&host.points))?;
        out.write_all(&host.field)?;
        out.flush()?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn marker_layout_is_shared_with_metal() {
        assert_eq!(
            marker([3199., 3089.], 3, 75, true, true),
            3199 | (3089 << 12) | (3 << 24) | (3 << 27) | (1 << 30) | (1 << 31)
        );
    }
    #[test]
    fn limits_are_checked_before_allocation() {
        let mut q = Request { scene: Mode::Battle, count: 1001, dense: true, reset: false, steps: 1, commands: vec![] };
        assert!(q.scenario().is_err());
        q.count = 50000;
        assert!(q.scenario().is_ok());
        q.steps = 9;
        assert!(q.scenario().is_err());
    }
}

#[cfg(test)]
mod contracts {
    use super::*;

    fn req(scene: Mode, count: usize, steps: u8) -> Request {
        Request { scene, count, steps, reset: false, dense: false, commands: Vec::new() }
    }

    #[test]
    fn switching_world_clears_selection_and_keeps_wire_shape() {
        let mut host = Host::default();
        let mut q = req(Mode::Sandbox, 10_000, 1);
        q.commands.push(serde_json::from_str(r#"{"id":1,"action":"select","a":[0,0],"b":[2048,2048]}"#).unwrap());
        let r = host.process(q).unwrap();
        assert_eq!(r["selected"], 10000);
        assert_eq!(r["tick"], 1);
        assert_eq!(host.points.len(), 10000);
        assert!(host.field.is_empty());
        let city = host.process(req(Mode::City, 10_000, 1)).unwrap();
        assert_eq!(city["generation"], 2);
        assert_eq!(city["selected"], 0);
        assert_eq!(city["field"], 10000);
        assert_eq!(host.points.len(), 10000);
        assert_eq!(host.field.len(), 10000);
        let fight = host.process(req(Mode::Battle, 2000, 2)).unwrap();
        assert_eq!(fight["generation"], 3);
        assert_eq!(fight["tick"], 2);
        assert_eq!(host.field.len(), 128 * 128);
        assert_eq!(fight["markers"].as_u64().unwrap() as usize, host.points.len());
    }

    #[test]
    fn stopped_scene_does_not_advance_and_invalid_attack_is_reported() {
        let mut host = Host::default();
        let start = host.process(req(Mode::Battle, 2000, 4)).unwrap();
        let mut q = req(Mode::Battle, 2000, 0);
        q.commands.push(serde_json::from_str(r#"{"id":1,"action":"attack","target":2001}"#).unwrap());
        let paused = host.process(q).unwrap();
        assert_eq!(paused["tick"], 4);
        assert_eq!(paused["hash"], start["hash"]);
        assert_eq!(paused["receipts"][0]["ok"], false);
        assert_eq!(host.process(req(Mode::Battle, 2000, 1)).unwrap()["tick"], 5);
    }
}
