//! A small, synchronous, single-writer scene service for the bundled Mac client.
//! Exactly one request can be in flight. Stdout is a binary protocol; diagnostics use stderr.
#![forbid(unsafe_code)]
mod media;
mod wire;

use media::{MediaStepInput, PlaygroundMedia};
use serde::Deserialize;
use serde_json::{Value, json};
use simivo_scenes::{Command, Formation, MAX_BATCH_STEPS, Scenario, Simulation};
use std::io::{self, BufRead, Write};
use std::time::Instant;
use wire::{Heading, XY_MASK, actor_marker, evacuation_marker, impact_key, marker, motion_word, probe_generations};

#[derive(Debug, Clone, Copy, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "lowercase")]
pub(crate) enum Mode {
    City,
    Battle,
    Sandbox,
    Evacuation,
}

fn legacy_wire() -> u8 {
    1
}

#[derive(Deserialize)]
struct Request {
    #[serde(default = "legacy_wire")]
    wire: u8,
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
        if !matches!(self.wire, 1 | 2) {
            return Err("unsupported Playground wire version".into());
        }
        let n = self.count;
        if self.steps > MAX_BATCH_STEPS || self.commands.len() > 256 {
            return Err("request limit exceeded".into());
        }
        match self.scene {
            Mode::City if (4096..=1_000_000).contains(&n) => Ok(Scenario::City { entities: n, vehicles: n / 10 }),
            Mode::Battle if (32..=50_000).contains(&n) && n.is_multiple_of(2) => {
                Ok(Scenario::Battle { side: n / 2, dense: self.dense })
            }
            Mode::Sandbox if (1..=1_000_000).contains(&n) => Ok(Scenario::Sandbox { units: n }),
            Mode::Evacuation if (6..=12_000).contains(&n) => {
                let rescuers = (n / 6).clamp(2, 2_000);
                Ok(Scenario::Evacuation { civilians: n - rescuers, rescuers })
            }
            _ => Err("unsupported scene size".into()),
        }
    }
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
        "order" if !matches!(sim.scenario(), Scenario::Battle { .. }) => Ok(Command::Move { to: intent.a }),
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
    motion: Vec<u32>,
    headings: Vec<Heading>,
    field: Vec<u8>,
    media: PlaygroundMedia,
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
        let v2 = q.wire == 2;
        let battle = q.scene == Mode::Battle;
        let evacuation = q.scene == Mode::Evacuation;
        let mut responses = Vec::with_capacity(q.commands.len());
        let mut accepted_orders = 0usize;
        let mut accepted_attacks = 0usize;
        let mut accepted_jams = 0usize;
        let apply_start = Instant::now();
        for command in &q.commands {
            let start = Instant::now();
            let mut receipt = dispatch(s, command);
            if v2 {
                receipt["applyNS"] = (start.elapsed().as_nanos() as u64).into();
                if receipt["ok"].as_bool() == Some(true) {
                    let affected = receipt["affected"].as_u64().unwrap_or(0);
                    match receipt["action"].as_str() {
                        Some("move" | "order") if affected > 0 => accepted_orders += 1,
                        Some("attack") if affected > 0 => accepted_attacks += 1,
                        Some("jam") => accepted_jams += 1,
                        _ => {}
                    }
                }
            }
            responses.push(receipt);
        }
        let apply_ns = apply_start.elapsed().as_nanos() as u64;
        let sim_start = Instant::now();
        let mut events = s.advance(q.steps)?;
        let sim_ns = sim_start.elapsed().as_nanos() as u64;

        let pack_start = Instant::now();
        let stamp = s.frame_stamp();
        let m = s.metrics();
        self.points.clear();
        self.motion.clear();
        self.field.clear();
        if v2 {
            // Visibility belongs to the event's step, not the final fog grid.
            events.retain(|event| event.visible);
            let markers = q.count + s.projectiles().len() + events.len();
            self.points.reserve(markers);
            self.motion.reserve(markers);
            if battle || evacuation {
                self.headings.resize(q.count, Heading::default());
            }
        }
        let mut alive = [0usize; 2];
        let mut cursor_target = None;
        let mut visible_enemies: usize = 0;
        let mut near = f32::INFINITY;
        let mut sample = None;
        let mut selected_vehicles = 0;
        let center = s.extent() * 0.5;
        if v2 && q.scene == Mode::City {
            // All City slots are permanent. Do not pay the selection scan when no actor is selected.
            self.points.extend(s.actors().iter().map(|a| actor_marker(a, false)));
            self.motion.extend(s.motion().iter().map(|h| wire::city_motion_word(stamp, h)));
            alive[0] = q.count;
            if m.selected != 0 {
                for a in s.actors().iter().filter(|a| a.selected) {
                    selected_vehicles += usize::from(a.vehicle);
                    if !a.vehicle && sample.is_none() {
                        sample = Some((a.id, a.generation, a.pos));
                    }
                }
            }
        } else {
            for (a, history) in s.actors().iter().zip(s.motion()) {
                if v2 {
                    debug_assert_eq!(a.id as usize, self.points.len());
                    let heading = if battle || evacuation { Some(&mut self.headings[a.id as usize]) } else { None };
                    self.motion.push(motion_word(stamp, a, history, heading));
                }
                if v2 || a.hp != 0 {
                    self.points.push(if evacuation { evacuation_marker(a) } else { actor_marker(a, battle) });
                }
                if a.hp == 0 {
                    continue;
                }
                if a.selected {
                    selected_vehicles += usize::from(a.vehicle);
                    if (evacuation || !a.vehicle) && sample.is_none() {
                        sample = Some((a.id, a.generation, a.pos));
                    }
                }
                let enemy = battle && a.team == 1;
                alive[usize::from((battle || evacuation) && a.team == 1)] += 1;
                if enemy && a.visible {
                    visible_enemies += 1;
                    let d = (a.pos[0] - center).abs() + (a.pos[1] - center).abs();
                    if d < near {
                        near = d;
                        cursor_target = Some(a.pos);
                    }
                }
            }
        }
        let population = self.points.len();
        // R4 includes all final-step effects, even on a paused read.
        let legacy_hits = if v2 { &[] } else { s.impacts() };
        for (k, effects) in [(4, s.projectiles()), (6, legacy_hits)] {
            for effect in effects {
                let visible = !battle || fog_visible(s.fog(), effect.pos);
                self.points.push(marker(effect.pos, k + u32::from(effect.team == 1), 0, false, visible));
            }
        }
        if v2 {
            for event in &events {
                self.points.push(marker(event.pos, 6 + u32::from(event.team == 1), 0, false, true));
            }
            self.motion.extend(self.points[population..].iter().map(|point| point & XY_MASK));
            debug_assert_eq!(self.motion.len(), self.points.len());
        }
        if battle {
            if s.fog().len() != 128 * 128 {
                return Err("unexpected fog grid".into());
            }
            self.field.extend(s.fog().iter().map(|&v| if v != 0 { 255 } else { 0 }));
        } else if q.scene == Mode::City {
            if s.queues().len() != 100 * 100 {
                return Err("unexpected traffic grid".into());
            }
            self.field.extend(s.queues().iter().map(|&q| q.min(255) as u8));
        } else if evacuation {
            if s.evacuation_field().len() != 128 * 128 {
                return Err("unexpected evacuation grid".into());
            }
            self.field.extend_from_slice(s.evacuation_field());
        }
        let hits = if v2 { events.len() } else { legacy_hits.len() };
        let mut header = json!({
            "selectionHash":format!("{:016x}",s.selection_hash()),"sample":sample,"selectedVehicles":selected_vehicles,
            "tick":stamp.tick,"generation":stamp.world_generation,"hash":format!("{:016x}",m.state_hash),
            "steps":q.steps,"simNS":sim_ns,"extent":s.extent(),"count":q.count,
            "scene": match q.scene {
                Mode::Battle => "battle",
                Mode::City => "city",
                Mode::Sandbox => "sandbox",
                Mode::Evacuation => "evacuation",
            },
            "dense":q.dense,"selected":m.selected,"jam":m.jam,"queued":m.queued,"moving":m.moving,
            "arrived":m.arrived,"engaged":m.engaged,"alive":alive,"markers":self.points.len(),
            "population":population,"field":self.field.len(),"bullets":s.projectiles().len(),
            "hits":hits,"enemy":cursor_target,"receipts":responses
        });
        if v2 {
            header["wire"] = 2.into();
            header["visibleEnemies"] = visible_enemies.into();
            header["snapshotVersion"] = stamp.version.into();
            header["sceneID"] = stamp.scene_id.into();
            header["previousTick"] = stamp.previous_tick.into();
            header["previousNS"] = stamp.previous_ns.into();
            header["timeNS"] = stamp.time_ns.into();
            header["applyNS"] = apply_ns.into();
            header["probeGenerations"] = json!(probe_generations(s.actors()));
            // Each run stores (tick, first ordinal, count), scoped by this packet's world.
            let mut runs: Vec<(u64, u32, u32)> = Vec::new();
            for hit in &events {
                if let Some((t, lo, len)) = runs.last_mut()
                    && *t == hit.tick
                    && *lo + *len == hit.ordinal
                {
                    *len += 1;
                } else {
                    runs.push((hit.tick, hit.ordinal, 1));
                }
            }
            header["impactRuns"] = json!(runs);
            header["impactFirst"] = json!(events.first().map(impact_key));
            header["impactLast"] = json!(events.last().map(impact_key));
            let media_snap = self.media.update(&MediaStepInput {
                mode: q.scene,
                generation: stamp.world_generation,
                tick: stamp.tick,
                steps: q.steps,
                jam: m.jam,
                arrived: m.arrived,
                queued: m.queued,
                engaged_a: m.engaged[0],
                visible_hits: hits,
                bullets: s.projectiles().len(),
                accepted_orders,
                accepted_attacks,
                accepted_jams,
            });
            header["media"] = serde_json::to_value(media_snap).map_err(|e| e.to_string())?;
            header["packNS"] = (pack_start.elapsed().as_nanos() as u64).into();
        }
        Ok(header)
    }

    fn write_body(&self, out: &mut impl Write) -> io::Result<()> {
        out.write_all(bytemuck::cast_slice(&self.points))?;
        out.write_all(bytemuck::cast_slice(&self.motion))?;
        out.write_all(&self.field)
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
        host.write_body(&mut out)?;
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
        let mut q = Request {
            wire: 1,
            scene: Mode::Battle,
            count: 1001,
            dense: true,
            reset: false,
            steps: 1,
            commands: vec![],
        };
        assert!(q.scenario().is_err());
        q.count = 50000;
        for invalid in [0, 3, 255] {
            q.wire = invalid;
            assert!(q.scenario().is_err());
        }
        q.wire = 2;
        assert!(q.scenario().is_ok());
        q.steps = 9;
        assert!(q.scenario().is_err());
    }

    #[test]
    fn evacuation_limits_and_split_match_scenes_contract() {
        let mut q: Request = serde_json::from_str(
            r#"{"wire":2,"scene":"evacuation","count":5,"dense":false,"reset":false,"steps":1,"commands":[]}"#,
        )
        .unwrap();
        assert_eq!(q.scene, Mode::Evacuation);
        assert!(q.scenario().is_err());
        q.count = 6;
        assert_eq!(q.scenario().unwrap(), Scenario::Evacuation { civilians: 4, rescuers: 2 });
        q.count = 240;
        assert_eq!(q.scenario().unwrap(), Scenario::Evacuation { civilians: 200, rescuers: 40 });
        q.count = 12_000;
        assert_eq!(q.scenario().unwrap(), Scenario::Evacuation { civilians: 10_000, rescuers: 2_000 });
        q.count = 12_001;
        assert!(q.scenario().is_err());
    }
}

#[cfg(test)]
mod contracts {
    use super::*;

    fn req(scene: Mode, count: usize, steps: u8) -> Request {
        Request { wire: 1, scene, count, steps, reset: false, dense: false, commands: Vec::new() }
    }

    #[test]
    fn wire_is_opt_in_per_request_and_body_is_planar() {
        let mut host = Host::default();
        let mut q = req(Mode::Battle, 32, 3);
        q.wire = 2;
        q.commands.push(serde_json::from_str(r#"{"id":1,"action":"clear"}"#).unwrap());
        let r = host.process(q).unwrap();
        assert_eq!(r["wire"], 2);
        assert_eq!(r["snapshotVersion"], 1);
        assert_eq!(r["sceneID"], 2);
        assert_eq!(r["previousTick"], 2);
        assert_eq!(r["previousNS"], 40_000_000);
        assert_eq!(r["timeNS"], 60_000_000);
        assert_eq!(r["probeGenerations"].as_array().unwrap().len(), 8);
        for name in ["applyNS", "simNS", "packNS"] {
            assert!(r[name].is_u64());
        }
        assert!(r["applyNS"].as_u64().unwrap() >= r["receipts"][0]["applyNS"].as_u64().unwrap());
        let mut body = Vec::new();
        host.write_body(&mut body).unwrap();
        let bytes = r["markers"].as_u64().unwrap() as usize * 4;
        assert_eq!(&body[..bytes], bytemuck::cast_slice::<_, u8>(&host.points));
        assert_eq!(&body[bytes..2 * bytes], bytemuck::cast_slice::<_, u8>(&host.motion));
        assert_eq!(&body[2 * bytes..], host.field.as_slice());

        let old = serde_json::from_str(
            r#"{"scene":"battle","dense":false,"count":32,"reset":false,"steps":0,
            "commands":[{"id":2,"action":"clear"}]}"#,
        )
        .unwrap();
        let r4 = host.process(old).unwrap();
        assert_eq!(r4["tick"], r["tick"]);
        assert_eq!(r4["hash"], r["hash"]);
        assert!(r4.get("wire").is_none());
        assert!(r4["receipts"][0].get("applyNS").is_none());
        body.clear();
        host.write_body(&mut body).unwrap();
        assert_eq!(body.len(), host.points.len() * 4 + 128 * 128);
    }

    #[test]
    fn battle_batches_keep_dead_slots_and_only_new_visible_hits() {
        let mut host = Host::default();
        let mut reference = Simulation::new(Scenario::Battle { side: 128, dense: true }).unwrap();
        let batch = |steps| Request { wire: 2, dense: true, ..req(Mode::Battle, 256, steps) };
        let mut saw_hit = false;
        let mut saw_death = false;
        for _ in 0..25 {
            let events = reference.advance(8).unwrap();
            let visible: Vec<_> = events.iter().filter(|e| e.visible).collect();
            let r = host.process(batch(8)).unwrap();
            assert_eq!(r["population"], 256);
            assert_eq!(r["hits"], visible.len());
            assert_eq!(r["impactFirst"], json!(visible.first().copied().map(impact_key)));
            assert_eq!(r["impactLast"], json!(visible.last().copied().map(impact_key)));
            let start = 256 + reference.projectiles().len();
            assert_eq!(host.points.len(), start + visible.len());
            for a in reference.actors() {
                let slot = a.id as usize;
                assert_eq!(host.points[slot], actor_marker(a, true));
                if a.hp == 0 {
                    saw_death = true;
                    assert_eq!(host.points[slot] >> 27, 0);
                    assert_eq!(host.motion[slot] & (XY_MASK | 1 << 31), host.points[slot] & XY_MASK);
                }
            }
            for (point, motion) in host.points[256..].iter().zip(&host.motion[256..]) {
                assert_eq!(*motion, point & XY_MASK);
            }
            if !visible.is_empty() {
                saw_hit = true;
                let motion = host.motion[..256].to_vec();
                let paused = host.process(batch(0)).unwrap();
                assert_eq!(paused["hits"], 0);
                assert_eq!(paused["impactFirst"], Value::Null);
                assert_eq!(paused["impactLast"], Value::Null);
                assert_eq!(host.motion[..256], motion);
            }
            if saw_hit && saw_death {
                return;
            }
        }
        panic!("expected visible damage and a dead slot in dense battle");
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

    #[test]
    fn evacuation_v2_wire_shape_and_body_layout() {
        let mut host = Host::default();
        let q: Request = serde_json::from_str(
            r#"{"wire":2,"scene":"evacuation","count":240,"dense":false,"reset":false,"steps":4,"commands":[]}"#,
        )
        .unwrap();
        let r = host.process(q).unwrap();
        assert_eq!(r["wire"], 2);
        assert_eq!(r["scene"], "evacuation");
        assert_eq!(r["sceneID"], 4);
        assert_eq!(r["extent"], 2048.0);
        assert_eq!(r["tick"], 4);
        assert_eq!(r["field"], 16384);
        assert_eq!(r["population"], 240);
        assert_eq!(r["markers"], 240);
        assert_eq!(r["bullets"], 0);
        assert_eq!(r["hits"], 0);
        assert_eq!(r["visibleEnemies"], 0);
        assert_eq!(r["enemy"], Value::Null);
        assert_eq!(r["alive"][0], 40);
        assert!(r["alive"][1].as_u64().unwrap() <= 200);
        assert_eq!((host.points[0] >> 24) & 7, 2);
        assert_eq!(host.points[0] >> 31, 1);
        let mut body = Vec::new();
        host.write_body(&mut body).unwrap();
        let markers = r["markers"].as_u64().unwrap() as usize;
        let bytes = markers * 4;
        assert_eq!(body.len(), markers * 4 * 2 + 16384);
        assert_eq!(&body[..bytes], bytemuck::cast_slice::<_, u8>(&host.points));
        assert_eq!(&body[bytes..2 * bytes], bytemuck::cast_slice::<_, u8>(&host.motion));
        assert_eq!(&body[2 * bytes..], host.field.as_slice());
    }

    #[test]
    fn evacuation_commands_select_move_jam_and_reject_attack() {
        let mut host = Host::default();
        let mut q = Request { wire: 2, ..req(Mode::Evacuation, 240, 2) };
        q.commands.push(serde_json::from_str(r#"{"id":1,"action":"select","a":[0,0],"b":[2048,2048]}"#).unwrap());
        q.commands.push(serde_json::from_str(r#"{"id":2,"action":"move","a":[1024,1024]}"#).unwrap());
        q.commands.push(serde_json::from_str(r#"{"id":3,"action":"jam"}"#).unwrap());
        q.commands.push(serde_json::from_str(r#"{"id":4,"action":"attack","target":40}"#).unwrap());
        let r = host.process(q).unwrap();
        assert_eq!(r["receipts"][0]["ok"], true);
        assert_eq!(r["receipts"][0]["selected"], 40);
        assert_eq!(r["receipts"][1]["ok"], true);
        assert_eq!(r["receipts"][1]["action"], "move");
        assert_eq!(r["receipts"][1]["affected"], 40);
        assert_eq!(r["receipts"][2]["ok"], true);
        assert_eq!(r["receipts"][2]["jamBefore"], false);
        assert_eq!(r["receipts"][2]["jam"], true);
        assert_eq!(r["receipts"][3]["ok"], false);
        assert_eq!(r["receipts"][3]["action"], "attack");
        assert_eq!(r["selected"], 40);
        assert_eq!(r["selectedVehicles"], 40);
        assert!(r["sample"].is_array());
        assert_eq!(r["sample"][0], 0);
        assert_eq!(r["jam"], true);

        let mut next = Request { wire: 2, ..req(Mode::Evacuation, 240, 1) };
        next.commands.push(serde_json::from_str(r#"{"id":5,"action":"jam"}"#).unwrap());
        next.commands.push(serde_json::from_str(r#"{"id":6,"action":"order","a":[512,512],"radius":96}"#).unwrap());
        let r2 = host.process(next).unwrap();
        assert_eq!(r2["receipts"][0]["ok"], true);
        assert_eq!(r2["receipts"][0]["jamBefore"], true);
        assert_eq!(r2["receipts"][0]["jam"], false);
        assert_eq!(r2["receipts"][1]["ok"], true);
        assert_eq!(r2["receipts"][1]["action"], "move");
        assert_eq!(r2["receipts"][1]["affected"], 40);
        assert_eq!(r2["jam"], false);
    }

    #[test]
    fn switching_evacuation_and_battle_advances_generation_and_resets_selection() {
        let mut host = Host::default();
        let mut evac = Request { wire: 2, ..req(Mode::Evacuation, 240, 1) };
        evac.commands.push(serde_json::from_str(r#"{"id":1,"action":"select","a":[0,0],"b":[2048,2048]}"#).unwrap());
        let r1 = host.process(evac).unwrap();
        assert_eq!(r1["scene"], "evacuation");
        assert_eq!(r1["generation"], 1);
        assert_eq!(r1["selected"], 40);

        let r2 = host.process(Request { wire: 2, ..req(Mode::Battle, 256, 1) }).unwrap();
        assert_eq!(r2["scene"], "battle");
        assert_eq!(r2["sceneID"], 2);
        assert_eq!(r2["generation"], 2);
        assert_eq!(r2["selected"], 0);
        assert_eq!(r2["field"], 16384);

        let mut select_battle = Request { wire: 2, ..req(Mode::Battle, 256, 1) };
        select_battle
            .commands
            .push(serde_json::from_str(r#"{"id":2,"action":"select","a":[0,0],"b":[2048,2048]}"#).unwrap());
        let r3 = host.process(select_battle).unwrap();
        assert_eq!(r3["generation"], 2);
        assert!(r3["selected"].as_u64().unwrap() > 0);

        let r4 = host.process(Request { wire: 2, ..req(Mode::Evacuation, 240, 1) }).unwrap();
        assert_eq!(r4["scene"], "evacuation");
        assert_eq!(r4["sceneID"], 4);
        assert_eq!(r4["generation"], 3);
        assert_eq!(r4["selected"], 0);
        assert_eq!(r4["field"], 16384);
        assert_eq!(r4["population"], 240);
    }

    #[test]
    fn evacuation_and_battle_emit_observable_media_feedback_and_unload_on_switch() {
        let mut host = Host::default();

        // Evacuation phase: trigger aftershock alarm via jam command.
        let mut alarm_req = Request { wire: 2, ..req(Mode::Evacuation, 60, 4) };
        alarm_req.commands.push(serde_json::from_str(r#"{"id":1,"action":"jam"}"#).unwrap());
        let r_alarm = host.process(alarm_req).unwrap();
        let m_alarm = &r_alarm["media"];

        let mut media_keys: Vec<&str> = m_alarm.as_object().unwrap().keys().map(String::as_str).collect();
        media_keys.sort_unstable();
        assert_eq!(
            media_keys,
            [
                "activeAnimations",
                "activeVoices",
                "alertLevel",
                "animEventsThisStep",
                "assetsLoaded",
                "assetsUnloadedTotal",
                "cues",
                "degraded",
                "deviceOutputVoices",
                "digest",
                "eventTriggered",
                "generation",
                "pulseLevel",
                "renderedPcmFrames",
                "scene",
                "scheduledVoice",
                "stolenTotal",
                "suppressedTotal",
            ]
        );
        assert_eq!(m_alarm["generation"], 1);
        assert_eq!(m_alarm["scene"], "evacuation");
        assert_eq!(m_alarm["assetsLoaded"], 6);
        assert_eq!(m_alarm["assetsUnloadedTotal"], 0);
        assert!(m_alarm["eventTriggered"].as_u64().unwrap() > 0);
        assert!(m_alarm["scheduledVoice"].as_u64().unwrap() > 0);
        assert!(m_alarm["renderedPcmFrames"].as_u64().unwrap() > 0);
        assert_eq!(m_alarm["deviceOutputVoices"], 0);
        assert_eq!(m_alarm["degraded"], true);
        assert!(m_alarm["alertLevel"].as_f64().unwrap() > 0.0);
        assert!(m_alarm["animEventsThisStep"].as_u64().unwrap() >= 1);
        assert_eq!(m_alarm["digest"].as_str().unwrap().len(), 16);

        let alarm_cues = m_alarm["cues"].as_array().unwrap();
        assert!(!alarm_cues.is_empty());
        let mut cue_keys: Vec<&str> = alarm_cues[0].as_object().unwrap().keys().map(String::as_str).collect();
        cue_keys.sort_unstable();
        assert_eq!(cue_keys, ["bus", "clip", "durationMs", "freqHz", "gain", "pitch", "tick", "voice"]);
        assert!(alarm_cues.iter().any(|c| c["clip"] == "evac_alarm" && c["bus"] == "alert" && c["freqHz"] == 880));

        // Clear aftershock so exits clear quickly, then step until civilian rescues emit pulse + chime.
        let mut clear_jam = Request { wire: 2, ..req(Mode::Evacuation, 60, 1) };
        clear_jam.commands.push(serde_json::from_str(r#"{"id":2,"action":"jam"}"#).unwrap());
        let _ = host.process(clear_jam).unwrap();

        let mut saw_rescue_pulse = false;
        let mut saw_rescue_chime = false;
        let mut suppressed_before_battle = m_alarm["suppressedTotal"].as_u64().unwrap();
        for _ in 0..35 {
            let r = host.process(Request { wire: 2, ..req(Mode::Evacuation, 60, 8) }).unwrap();
            let media = &r["media"];
            suppressed_before_battle = media["suppressedTotal"].as_u64().unwrap();
            assert_eq!(media["deviceOutputVoices"], 0);
            assert_eq!(media["degraded"], true);
            if media["pulseLevel"].as_f64().unwrap() > 0.0 {
                saw_rescue_pulse = true;
            }
            if media["cues"]
                .as_array()
                .unwrap()
                .iter()
                .any(|c| c["clip"] == "evac_rescued" && c["bus"] == "sfx" && c["freqHz"] == 660)
            {
                saw_rescue_chime = true;
            }
            if saw_rescue_pulse && saw_rescue_chime {
                break;
            }
        }
        assert!(saw_rescue_pulse, "expected Evacuation rescue pulse animation");
        assert!(saw_rescue_chime, "expected Evacuation rescue chime cue");

        // Switch to dense Battle: verify prior Evacuation assets unload cleanly and generation advances.
        let r_switch = host.process(Request { wire: 2, dense: true, ..req(Mode::Battle, 256, 8) }).unwrap();
        let m_switch = &r_switch["media"];
        assert_eq!(m_switch["generation"], 2);
        assert_eq!(m_switch["scene"], "battle");
        assert_eq!(m_switch["assetsLoaded"], 6);
        assert_eq!(m_switch["assetsUnloadedTotal"], 6);
        assert_eq!(m_switch["deviceOutputVoices"], 0);
        assert_eq!(m_switch["degraded"], true);

        let mut saw_battle_pulse = m_switch["pulseLevel"].as_f64().unwrap() > 0.0;
        let mut saw_battle_cue = m_switch["cues"].as_array().unwrap().iter().any(|c| c["clip"] == "battle_hit");
        let mut saw_battle_suppressed = m_switch["suppressedTotal"].as_u64().unwrap() > suppressed_before_battle;
        let mut last_battle = r_switch;

        for _ in 0..25 {
            if saw_battle_pulse && saw_battle_cue && saw_battle_suppressed {
                break;
            }
            let r = host.process(Request { wire: 2, dense: true, ..req(Mode::Battle, 256, 8) }).unwrap();
            let media = &r["media"];
            assert_eq!(media["deviceOutputVoices"], 0);
            assert_eq!(media["degraded"], true);
            if media["pulseLevel"].as_f64().unwrap() > 0.0 {
                saw_battle_pulse = true;
            }
            if media["cues"].as_array().unwrap().iter().any(|c| c["clip"] == "battle_hit") {
                saw_battle_cue = true;
            }
            if media["suppressedTotal"].as_u64().unwrap() > suppressed_before_battle {
                saw_battle_suppressed = true;
            }
            last_battle = r;
        }
        assert!(saw_battle_pulse, "expected Battle impact pulse animation");
        assert!(saw_battle_cue, "expected Battle impact audio cue");
        assert!(saw_battle_suppressed, "expected Battle duplicate hit suppression");

        // Paused read (steps == 0, no commands) emits zero cues and zero animation events.
        let paused = host.process(Request { wire: 2, dense: true, ..req(Mode::Battle, 256, 0) }).unwrap();
        let m_paused = &paused["media"];
        assert!(m_paused["cues"].as_array().unwrap().is_empty());
        assert_eq!(m_paused["animEventsThisStep"], 0);
        assert_eq!(m_paused["eventTriggered"], last_battle["media"]["eventTriggered"]);
        assert_eq!(m_paused["renderedPcmFrames"], last_battle["media"]["renderedPcmFrames"]);
        assert_eq!(m_paused["digest"], last_battle["media"]["digest"]);

        // Legacy wire == 1 request must omit "media" completely.
        let legacy = host.process(Request { wire: 1, dense: true, ..req(Mode::Battle, 256, 0) }).unwrap();
        assert!(legacy.get("media").is_none());
        assert!(legacy.get("wire").is_none());
    }

    #[test]
    fn media_feedback_is_deterministic_across_independent_hosts() {
        fn run_sequence() -> Vec<Value> {
            let mut host = Host::default();
            let mut replies = Vec::new();

            let mut evac_start = Request { wire: 2, ..req(Mode::Evacuation, 60, 4) };
            evac_start
                .commands
                .push(serde_json::from_str(r#"{"id":1,"action":"select","a":[0,0],"b":[2048,2048]}"#).unwrap());
            evac_start.commands.push(serde_json::from_str(r#"{"id":2,"action":"move","a":[1024,1024]}"#).unwrap());
            evac_start.commands.push(serde_json::from_str(r#"{"id":3,"action":"jam"}"#).unwrap());
            replies.push(host.process(evac_start).unwrap());

            let mut evac_clear = Request { wire: 2, ..req(Mode::Evacuation, 60, 1) };
            evac_clear.commands.push(serde_json::from_str(r#"{"id":4,"action":"jam"}"#).unwrap());
            replies.push(host.process(evac_clear).unwrap());

            for _ in 0..25 {
                replies.push(host.process(Request { wire: 2, ..req(Mode::Evacuation, 60, 8) }).unwrap());
            }
            replies.push(host.process(Request { wire: 2, ..req(Mode::Evacuation, 60, 0) }).unwrap());

            let mut battle_start = Request { wire: 2, dense: true, ..req(Mode::Battle, 256, 4) };
            battle_start
                .commands
                .push(serde_json::from_str(r#"{"id":5,"action":"select","a":[0,0],"b":[2048,2048]}"#).unwrap());
            replies.push(host.process(battle_start).unwrap());

            for _ in 0..15 {
                replies.push(host.process(Request { wire: 2, dense: true, ..req(Mode::Battle, 256, 8) }).unwrap());
            }
            replies.push(host.process(Request { wire: 2, dense: true, ..req(Mode::Battle, 256, 0) }).unwrap());
            replies
        }

        let run_a = run_sequence();
        let run_b = run_sequence();
        assert_eq!(run_a.len(), run_b.len());

        let mut saw_any_cue = false;
        for (idx, (a, b)) in run_a.iter().zip(&run_b).enumerate() {
            let ma = &a["media"];
            let mb = &b["media"];
            assert_eq!(ma["digest"], mb["digest"], "step {idx}: media digest mismatch");
            assert_eq!(ma["cues"], mb["cues"], "step {idx}: media cues mismatch");
            assert_eq!(ma["pulseLevel"], mb["pulseLevel"], "step {idx}: pulseLevel mismatch");
            assert_eq!(ma["alertLevel"], mb["alertLevel"], "step {idx}: alertLevel mismatch");
            assert_eq!(ma["eventTriggered"], mb["eventTriggered"], "step {idx}: eventTriggered mismatch");
            assert_eq!(ma["scheduledVoice"], mb["scheduledVoice"], "step {idx}: scheduledVoice mismatch");
            assert_eq!(ma["renderedPcmFrames"], mb["renderedPcmFrames"], "step {idx}: renderedPcmFrames mismatch");
            assert_eq!(ma["deviceOutputVoices"], mb["deviceOutputVoices"], "step {idx}: deviceOutputVoices mismatch");
            assert_eq!(ma, mb, "step {idx}: full media snapshot diverged");
            if !ma["cues"].as_array().unwrap().is_empty() {
                saw_any_cue = true;
            }
        }
        assert!(saw_any_cue, "expected at least one audio cue across the deterministic run");
        let last = &run_a.last().unwrap()["media"];
        assert!(last["eventTriggered"].as_u64().unwrap() > 0);
        assert!(last["scheduledVoice"].as_u64().unwrap() > 0);
        assert!(last["renderedPcmFrames"].as_u64().unwrap() > 0);
        assert_eq!(last["deviceOutputVoices"], 0);
        assert!(last["assetsUnloadedTotal"].as_u64().unwrap() > 0);
    }
}
