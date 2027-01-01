//! A self-contained input stream. The recorder only accepts operations through
//! the live simulation. A player constructs a new simulation from the file.
use crate::{Command, Metrics, Scenario, Simulation};
use serde::{Deserialize, Serialize};
use std::fmt::Write as _;

const MAGIC: &str = "SIMIVO-REPLAY/1";
pub const MAX_BYTES: usize = 32 * 1024 * 1024;
const MAX_STEPS: usize = 100_000;
const MAX_EVENTS: usize = 4096;
const HEADER: &str = "step,scenario,generation,tick,state_hash,selected,selection_hash,commands,command_hash,affected,jam,queued,moving,arrived,engaged_a,engaged_b";

// Accidental corruption and deterministic divergence checks, not authentication.
fn digest(bytes: &[u8]) -> u64 {
    bytes.iter().fold(0xcbf29ce484222325, |h, b| (h ^ u64::from(*b)).wrapping_mul(0x100000001b3))
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
enum Input {
    Apply { generation: u64, command: Command },
    Reset { generation: u64, scenario: Scenario },
}

fn execute(sim: &mut Simulation, event: Input) -> Result<usize, String> {
    match event {
        Input::Apply { generation, command } => sim.apply_at(generation, command),
        Input::Reset { generation, scenario } => {
            if sim.metrics().generation != generation {
                return Err("stale reset".into());
            }
            sim.reset(scenario)?;
            Ok(0)
        }
    }
}

#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Frame {
    step: usize,
    inputs: Vec<Input>,
    expected: u64,
}

#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Archive {
    start: Scenario,
    step_ms: u32,
    steps: usize,
    events: usize,
    frames: Vec<Frame>,
}

/// Capture after the fixed update, not at a render boundary.
fn row(sim: &Simulation, step: usize, inputs: &[Input], affected: usize) -> String {
    let Metrics { generation, tick, state_hash, selected, jam, queued, moving, arrived, engaged, .. } = sim.metrics();
    let name = match sim.scenario() {
        Scenario::Battle { .. } => "battle",
        Scenario::City { .. } => "city",
        Scenario::Sandbox { .. } => "sandbox",
    };
    let order = digest(&serde_json::to_vec(inputs).expect("validated finite inputs"));
    format!(
        "{step},{name},{generation},{tick},{state_hash:016x},{selected},{:016x},{},{order:016x},{affected},{},{queued},{moving},{arrived},{},{}",
        sim.selection_hash(),
        inputs.len(),
        u8::from(jam),
        engaged[0],
        engaged[1]
    )
}

/// A live session that records successful commands, including their order
/// within a step. Dropping the recorder does not finalize an incomplete tape.
pub struct Recorder {
    sim: Simulation,
    archive: Archive,
    pending: Vec<Input>,
    affected: usize,
    trace: String,
}

impl Recorder {
    pub fn new(start: Scenario) -> Result<Self, String> {
        Ok(Self {
            sim: Simulation::new(start)?,
            archive: Archive {
                start,
                step_ms: crate::STEP.as_millis() as u32,
                steps: 0,
                events: 0,
                frames: Vec::new(),
            },
            pending: Vec::new(),
            affected: 0,
            trace: format!("{HEADER}\n"),
        })
    }

    pub fn simulation(&self) -> &Simulation {
        &self.sim
    }

    pub fn apply(&mut self, command: Command) -> Result<usize, String> {
        self.enqueue(Input::Apply { generation: self.sim.metrics().generation, command })
    }

    pub fn reset(&mut self, scenario: Scenario) -> Result<(), String> {
        self.enqueue(Input::Reset { generation: self.sim.metrics().generation, scenario }).map(|_| ())
    }

    fn enqueue(&mut self, input: Input) -> Result<usize, String> {
        if self.archive.events >= MAX_EVENTS || self.archive.steps >= MAX_STEPS {
            return Err("recording limit".into());
        }
        let touched = execute(&mut self.sim, input)?;
        self.pending.push(input);
        self.affected += touched;
        self.archive.events += 1;
        Ok(touched)
    }

    pub fn step(&mut self) -> Result<(), String> {
        if self.archive.steps >= MAX_STEPS {
            return Err("step limit".into());
        }
        self.sim.step();
        self.archive.steps += 1;
        let inputs = std::mem::take(&mut self.pending);
        let line = row(&self.sim, self.archive.steps, &inputs, std::mem::take(&mut self.affected));
        self.archive.frames.push(Frame { step: self.archive.steps, inputs, expected: digest(line.as_bytes()) });
        writeln!(self.trace, "{line}").unwrap();
        Ok(())
    }

    /// Return the exact archive bytes and the recording process's CSV.
    pub fn finish(self) -> Result<(Vec<u8>, String), String> {
        if self.archive.frames.is_empty() || !self.pending.is_empty() {
            return Err("incomplete recording".into());
        }
        let data = serde_json::to_string(&self.archive).map_err(|e| e.to_string())?;
        let tape = format!("{MAGIC}\n{data}\nEND {:016x}\n", digest(data.as_bytes())).into_bytes();
        if tape.len() > MAX_BYTES {
            return Err("recording too large".into());
        }
        Ok((tape, self.trace))
    }
}

/// Strict standalone replay. No scenario script is evaluated on playback.
/// Nothing is returned until every row, including the final one, agrees.
pub fn replay(tape: &[u8]) -> Result<String, String> {
    if tape.len() > MAX_BYTES {
        return Err("recording too large".into());
    }
    let text = std::str::from_utf8(tape).map_err(|e| e.to_string())?;
    let mut lines = text.split('\n');
    if lines.next() != Some(MAGIC) {
        return Err("unknown replay version".into());
    }
    let data = lines.next().ok_or("missing frames")?;
    let end = lines.next().ok_or("missing trailer")?;
    if lines.next() != Some("") || lines.next().is_some() || end != format!("END {:016x}", digest(data.as_bytes())) {
        return Err("truncated, corrupt or trailing data".into());
    }
    let archive: Archive = serde_json::from_str(data).map_err(|e| e.to_string())?;
    if archive.step_ms != crate::STEP.as_millis() as u32
        || !(1..=MAX_STEPS).contains(&archive.steps)
        || archive.steps != archive.frames.len()
        || archive.events > MAX_EVENTS
        || archive.events != archive.frames.iter().map(|f| f.inputs.len()).sum::<usize>()
    {
        return Err("invalid replay length or clock".into());
    }
    let mut sim = Simulation::new(archive.start)?;
    let mut trace = format!("{HEADER}\n");
    for (index, frame) in archive.frames.into_iter().enumerate() {
        if frame.step != index + 1 {
            return Err(format!("out of order at step {}", index + 1));
        }
        let mut affected = 0;
        for &event in &frame.inputs {
            affected += execute(&mut sim, event).map_err(|e| format!("step {}: {e}", frame.step))?;
        }
        sim.step();
        let line = row(&sim, frame.step, &frame.inputs, affected);
        if digest(line.as_bytes()) != frame.expected {
            return Err(format!("diverged at step {}", frame.step));
        }
        writeln!(trace, "{line}").unwrap();
    }
    Ok(trace)
}
