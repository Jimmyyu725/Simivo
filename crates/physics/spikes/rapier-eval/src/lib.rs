//! Standalone Rapier 2D rigid-body determinism, replay, and snapshot-resume evaluation spike.
//!
//! Aligned with Simivo Round 8's unified cross-architecture and snapshot-restoration verification
//! contract (`dt = 1.0 / 50.0`, 500-tick horizon, standard seeds `0x524F554E` / `1`, dual cut-points
//! at ticks `120` and `250`, and V's 11-column per-body CSV trace schema) while remaining isolated
//! from Simivo's root workspace and root `Cargo.lock`.

#![forbid(unsafe_code)]

use std::fmt;

pub use rapier2d::prelude::Real;
use rapier2d::prelude::{
    CCDSolver, ColliderBuilder, ColliderSet, DefaultBroadPhase, ImpulseJointSet, IntegrationParameters, IslandManager,
    MultibodyJointSet, NarrowPhase, PhysicsPipeline, RigidBody, RigidBodyBuilder, RigidBodyHandle, RigidBodySet,
    RigidBodyType, Rotation, Vector, vector,
};
use serde::{Deserialize, Serialize};

/// Simivo fixed simulation frequency (50 Hz).
pub const FIXED_HZ: u32 = 50;

/// Fixed 20 ms timestep matching Simivo's 50 Hz simulation loop.
pub const FIXED_DT: Real = 1.0 / FIXED_HZ as Real;

/// Default gravity vector in 2D meter-scale Y-up coordinates (m/s^2).
pub const DEFAULT_GRAVITY_Y: Real = -9.81;

/// Unified R8 standard seed (`0x524F554E` == `1380930894`, ASCII "ROUN").
pub const SEED_STANDARD: u64 = 0x524F_554E;

/// Unified R8 alternate seed for dual-seed determinism and trajectory divergence checks.
pub const SEED_ALT: u64 = 1;

/// Both standard R8 evaluation seeds in canonical order.
pub const STANDARD_SEEDS: [u64; 2] = [SEED_STANDARD, SEED_ALT];

/// Unified R8 simulation horizon in fixed 20 ms ticks (10.0 s at 50 Hz).
pub const STANDARD_TICKS: u32 = 500;

/// First unified R8 snapshot cut-point (2.4 s; mid-collapse in Scenario A, exact pre-gate boundary in Scenario B).
pub const SNAPSHOT_CUT_1: u32 = 120;

/// Second unified R8 snapshot cut-point (5.0 s; late settling / post-gate cascade).
pub const SNAPSHOT_CUT_2: u32 = 250;

/// Both unified R8 snapshot cut-points verified against continuous 500-tick runs.
pub const STANDARD_SNAPSHOT_CUTS: [u32; 2] = [SNAPSHOT_CUT_1, SNAPSHOT_CUT_2];

/// Scenario A: tick at which the horizontal impulse strikes the stacked boxes.
pub const SCENARIO_A_STRIKE_TICK: u32 = 30;

/// Scenario A: standard simulation duration in ticks (10.0 s at 50 Hz).
pub const SCENARIO_A_TICKS: u32 = STANDARD_TICKS;

/// Scenario A: primary snapshot tick (first unified R8 cut-point).
pub const SCENARIO_A_SNAPSHOT_TICK: u32 = SNAPSHOT_CUT_1;

/// Scenario B: tick at which the dynamic chute gate is removed.
pub const SCENARIO_B_GATE_REMOVE_TICK: u32 = 120;

/// Scenario B: standard simulation duration in ticks (10.0 s at 50 Hz).
pub const SCENARIO_B_TICKS: u32 = STANDARD_TICKS;

/// Scenario B: primary snapshot tick (second unified R8 cut-point).
pub const SCENARIO_B_SNAPSHOT_TICK: u32 = SNAPSHOT_CUT_2;

/// Canonical 11-column CSV header matching V's cross-architecture rigid-body verification schema.
pub const BODY_TRACE_CSV_HEADER: &str = "step,body_id,px,py,rot,vx,vy,ang_vel,sleeping,contacts,digest";

const FNV1A_OFFSET_BASIS: u64 = 0xcbf2_9ce4_8422_2325;
const FNV1A_PRIME: u64 = 0x0000_0100_0000_01b3;

/// Built-in deterministic rigid-body evaluation scenarios.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum ScenarioKind {
    /// Six dynamic boxes stacked on a static floor, hit by a horizontal moving sphere at tick 30.
    StackedBoxesImpulse,
    /// Eight circles and six rotated boxes tumbling down dual ramps into a narrow gated chute.
    RampCorridorDebris,
}

impl ScenarioKind {
    /// All built-in evaluation scenarios in canonical order.
    pub const ALL: [Self; 2] = [Self::StackedBoxesImpulse, Self::RampCorridorDebris];

    /// Stable CLI and CSV identifier for this scenario.
    pub const fn id(self) -> &'static str {
        match self {
            Self::StackedBoxesImpulse => "stacked-boxes-impulse",
            Self::RampCorridorDebris => "ramp-corridor-debris",
        }
    }

    /// Parses a scenario from its stable CLI identifier.
    pub fn from_id(id: &str) -> Option<Self> {
        match id {
            "stacked-boxes-impulse" => Some(Self::StackedBoxesImpulse),
            "ramp-corridor-debris" => Some(Self::RampCorridorDebris),
            _ => None,
        }
    }

    /// Default total simulation ticks for this scenario (unified R8 500-tick horizon).
    pub const fn default_ticks(self) -> u32 {
        match self {
            Self::StackedBoxesImpulse => SCENARIO_A_TICKS,
            Self::RampCorridorDebris => SCENARIO_B_TICKS,
        }
    }

    /// Primary single snapshot tick for backward-compatible callers.
    pub const fn default_snapshot_tick(self) -> u32 {
        match self {
            Self::StackedBoxesImpulse => SCENARIO_A_SNAPSHOT_TICK,
            Self::RampCorridorDebris => SCENARIO_B_SNAPSHOT_TICK,
        }
    }

    /// Standard R8 snapshot cut-points (`[120, 250]`) verified for this scenario.
    pub const fn default_snapshot_cuts(self) -> &'static [u32] {
        &STANDARD_SNAPSHOT_CUTS
    }
}

/// Builds fixed-step integration parameters aligned with Simivo's 50 Hz tick.
pub fn fixed_integration_parameters() -> IntegrationParameters {
    IntegrationParameters { dt: FIXED_DT, min_ccd_dt: FIXED_DT / 100.0, ..IntegrationParameters::default() }
}

/// Normalizes `-0.0` to `+0.0` so signed zeroes never alter CSV traces or digests.
#[inline]
pub fn canonical_f32(value: Real) -> Real {
    if value == 0.0 { 0.0 } else { value }
}

/// Canonical per-body state row matching V's 11-column deterministic CSV schema.
///
/// Equality compares canonicalized IEEE-754 `f32` bit patterns (with `-0.0` normalized to `+0.0`)
/// alongside integer and boolean fields so even a 1-ULP drift is detected immediately.
#[derive(Clone, Debug)]
pub struct BodyTraceRow {
    pub step: u32,
    pub body_id: u128,
    pub px: Real,
    pub py: Real,
    pub rot: Real,
    pub vx: Real,
    pub vy: Real,
    pub ang_vel: Real,
    pub sleeping: bool,
    pub contacts: usize,
    pub digest: u64,
}

impl PartialEq for BodyTraceRow {
    fn eq(&self, other: &Self) -> bool {
        self.step == other.step
            && self.body_id == other.body_id
            && canonical_f32_bits(self.px) == canonical_f32_bits(other.px)
            && canonical_f32_bits(self.py) == canonical_f32_bits(other.py)
            && canonical_f32_bits(self.rot) == canonical_f32_bits(other.rot)
            && canonical_f32_bits(self.vx) == canonical_f32_bits(other.vx)
            && canonical_f32_bits(self.vy) == canonical_f32_bits(other.vy)
            && canonical_f32_bits(self.ang_vel) == canonical_f32_bits(other.ang_vel)
            && self.sleeping == other.sleeping
            && self.contacts == other.contacts
            && self.digest == other.digest
    }
}

impl Eq for BodyTraceRow {}

impl BodyTraceRow {
    /// Writes this row (without trailing newline) matching [`BODY_TRACE_CSV_HEADER`].
    pub fn write_csv_line(&self, out: &mut impl fmt::Write) -> fmt::Result {
        write!(
            out,
            "{},{},{},{},{},{},{},{},{},{},{:016x}",
            self.step,
            self.body_id,
            canonical_f32(self.px),
            canonical_f32(self.py),
            canonical_f32(self.rot),
            canonical_f32(self.vx),
            canonical_f32(self.vy),
            canonical_f32(self.ang_vel),
            self.sleeping,
            self.contacts,
            self.digest,
        )
    }

    /// Formats this row as a single CSV line matching [`BODY_TRACE_CSV_HEADER`] (without trailing newline).
    pub fn to_csv_line(&self) -> String {
        let mut line = String::with_capacity(96);
        let _ = self.write_csv_line(&mut line);
        line
    }
}

/// Complete serializable Rapier 2D simulation state for snapshot/resume testing.
///
/// `PhysicsPipeline` holds only per-step scratch buffers and is intentionally reconstructed fresh
/// via `PhysicsPipeline::new()` upon snapshot restore.
#[derive(Serialize, Deserialize)]
pub struct SimSnapshot {
    pub scenario: ScenarioKind,
    pub seed: u64,
    pub tick: u32,
    pub gravity: Vector<Real>,
    pub integration_parameters: IntegrationParameters,
    pub island_manager: IslandManager,
    pub broad_phase: DefaultBroadPhase,
    pub narrow_phase: NarrowPhase,
    pub bodies: RigidBodySet,
    pub colliders: ColliderSet,
    pub impulse_joints: ImpulseJointSet,
    pub multibody_joints: MultibodyJointSet,
    pub ccd_solver: CCDSolver,
    pub striker_handle: Option<RigidBodyHandle>,
    pub strike_impulse: Vector<Real>,
    pub gate_handle: Option<RigidBodyHandle>,
}

/// Deterministic Rapier 2D simulation harness for a single scenario and seed.
pub struct SimWorld {
    pipeline: PhysicsPipeline,
    state: SimSnapshot,
}

impl SimWorld {
    /// Creates a fresh deterministic world for `scenario` using [`SEED_STANDARD`] at tick 0.
    pub fn new(scenario: ScenarioKind) -> Self {
        Self::with_seed(scenario, SEED_STANDARD)
    }

    /// Creates a fresh deterministic world for `scenario` and `seed` at tick 0.
    pub fn with_seed(scenario: ScenarioKind, seed: u64) -> Self {
        let state = match scenario {
            ScenarioKind::StackedBoxesImpulse => build_stacked_boxes_impulse(seed),
            ScenarioKind::RampCorridorDebris => build_ramp_corridor_debris(seed),
        };
        Self { pipeline: PhysicsPipeline::new(), state }
    }

    /// Returns the scenario represented by this world.
    pub fn scenario(&self) -> ScenarioKind {
        self.state.scenario
    }

    /// Returns the deterministic seed used to configure this world.
    pub fn seed(&self) -> u64 {
        self.state.seed
    }

    /// Returns the number of completed fixed simulation steps.
    pub fn tick(&self) -> u32 {
        self.state.tick
    }

    /// Returns a read-only reference to the rigid-body set.
    pub fn bodies(&self) -> &RigidBodySet {
        &self.state.bodies
    }

    /// Returns a read-only reference to the collider set.
    pub fn colliders(&self) -> &ColliderSet {
        &self.state.colliders
    }

    /// Returns a read-only reference to the narrow-phase contact graph.
    pub fn narrow_phase(&self) -> &NarrowPhase {
        &self.state.narrow_phase
    }

    /// Computes the deterministic FNV-1a state digest of all rigid bodies.
    pub fn digest(&self) -> u64 {
        world_digest(&self.state.bodies)
    }

    /// Captures all live rigid bodies at the current tick sorted canonically by `body.user_data`.
    pub fn body_trace_rows(&self) -> Vec<BodyTraceRow> {
        let digest = self.digest();
        let step = self.state.tick;
        let mut entries: Vec<(u128, (u32, u32), &RigidBody)> =
            self.state.bodies.iter().map(|(handle, body)| (body.user_data, handle.into_raw_parts(), body)).collect();
        entries.sort_unstable_by_key(|&(tag, raw_handle, _)| (tag, raw_handle));

        let mut rows = Vec::with_capacity(entries.len());
        for (body_id, _, body) in entries {
            let pos = body.translation();
            let rot = body.rotation().angle();
            let vel = body.linvel();
            let ang_vel = body.angvel();
            let sleeping = body.is_sleeping();
            let contacts = active_contact_count(&self.state.narrow_phase, body);

            rows.push(BodyTraceRow {
                step,
                body_id,
                px: canonical_f32(pos.x),
                py: canonical_f32(pos.y),
                rot: canonical_f32(rot),
                vx: canonical_f32(vel.x),
                vy: canonical_f32(vel.y),
                ang_vel: canonical_f32(ang_vel),
                sleeping,
                contacts,
                digest,
            });
        }
        rows
    }

    /// Formats deterministic CSV rows for the current tick matching [`BODY_TRACE_CSV_HEADER`].
    pub fn format_body_trace_rows(&self) -> String {
        let rows = self.body_trace_rows();
        let mut out = String::with_capacity(rows.len() * 96);
        for row in &rows {
            let _ = row.write_csv_line(&mut out);
            out.push('\n');
        }
        out
    }

    /// Serializes the full simulation state to JSON.
    pub fn to_json(&self) -> Result<String, serde_json::Error> {
        serde_json::to_string(&self.state)
    }

    /// Restores a simulation world from a JSON snapshot with a fresh `PhysicsPipeline`.
    pub fn from_json(json: &str) -> Result<Self, serde_json::Error> {
        let state: SimSnapshot = serde_json::from_str(json)?;
        Ok(Self { pipeline: PhysicsPipeline::new(), state })
    }

    /// Advances the simulation by one fixed 20 ms tick and returns the resulting state digest.
    pub fn step(&mut self) -> u64 {
        self.apply_scheduled_events();

        let physics_hooks = ();
        let event_handler = ();
        self.pipeline.step(
            &self.state.gravity,
            &self.state.integration_parameters,
            &mut self.state.island_manager,
            &mut self.state.broad_phase,
            &mut self.state.narrow_phase,
            &mut self.state.bodies,
            &mut self.state.colliders,
            &mut self.state.impulse_joints,
            &mut self.state.multibody_joints,
            &mut self.state.ccd_solver,
            None,
            &physics_hooks,
            &event_handler,
        );

        self.state.tick += 1;
        self.digest()
    }

    fn apply_scheduled_events(&mut self) {
        match self.state.scenario {
            ScenarioKind::StackedBoxesImpulse if self.state.tick == SCENARIO_A_STRIKE_TICK => {
                if let Some(handle) = self.state.striker_handle
                    && let Some(striker) = self.state.bodies.get_mut(handle)
                {
                    striker.apply_impulse(self.state.strike_impulse, true);
                }
            }
            ScenarioKind::RampCorridorDebris if self.state.tick == SCENARIO_B_GATE_REMOVE_TICK => {
                if let Some(gate_handle) = self.state.gate_handle.take() {
                    self.state.bodies.remove(
                        gate_handle,
                        &mut self.state.island_manager,
                        &mut self.state.colliders,
                        &mut self.state.impulse_joints,
                        &mut self.state.multibody_joints,
                        true,
                    );
                    wake_dynamic_bodies_deterministically(&mut self.state.island_manager, &mut self.state.bodies);
                }
            }
            _ => {}
        }
    }
}

/// Verification result for one JSON snapshot cut-point resumed into a fresh `PhysicsPipeline`.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct SnapshotCutReport {
    pub cut_tick: u32,
    pub snapshot_bytes: usize,
    pub digest_matches: bool,
    pub first_digest_mismatch: Option<u32>,
    pub body_state_matches: bool,
    pub first_body_mismatch: Option<u32>,
    pub first_body_mismatch_id: Option<u128>,
}

impl SnapshotCutReport {
    /// Returns `true` when both digest and per-body state matched at every tick through the horizon.
    pub fn passed(&self) -> bool {
        self.digest_matches && self.body_state_matches
    }
}

/// Summary of continuous baseline, fresh replay, and multi-cut-point snapshot verification.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ReplayReport {
    pub scenario: ScenarioKind,
    pub seed: u64,
    pub total_ticks: u32,
    pub initial_digest: u64,
    pub final_digest: u64,
    /// Per-tick digests indexed by tick `0..=total_ticks` (`trace[0]` is tick 0).
    pub trace: Vec<u64>,
    /// Per-tick canonical per-body rows indexed by tick `0..=total_ticks`.
    pub body_trace: Vec<Vec<BodyTraceRow>>,
    pub all_finite: bool,
    pub fresh_replay_matches: bool,
    pub first_fresh_mismatch: Option<u32>,
    pub fresh_body_state_matches: bool,
    pub first_fresh_body_mismatch: Option<u32>,
    pub snapshot_cuts: Vec<SnapshotCutReport>,
}

impl ReplayReport {
    /// Returns `true` when all bodies stayed finite, fresh replay matched (digest + per-body),
    /// and every snapshot cut-point matched (digest + per-body) through `total_ticks`.
    pub fn all_passed(&self) -> bool {
        self.all_finite
            && self.fresh_replay_matches
            && self.fresh_body_state_matches
            && self.snapshot_cuts.iter().all(SnapshotCutReport::passed)
    }

    /// Total number of per-body CSV rows across ticks `0..=total_ticks`.
    pub fn body_row_count(&self) -> usize {
        self.body_trace.iter().map(Vec::len).sum()
    }
}

/// Runs the standard R8 verification suite (`500` ticks, cut-points `120` and `250`) for one
/// scenario and seed.
pub fn verify_scenario(scenario: ScenarioKind, seed: u64) -> Result<ReplayReport, serde_json::Error> {
    verify_scenario_with_options(scenario, seed, scenario.default_ticks(), scenario.default_snapshot_cuts())
}

/// Executes full determinism and snapshot-resume checks on a scenario with explicit options:
///
/// 1. Run 1: continuous `0..=total_ticks`, recording every tick's digest and per-body state rows.
/// 2. Run 2: fresh pipeline `0..=total_ticks`, asserting bit-exact digest and per-body equality.
/// 3. Run 3 (for each `cut_tick` in `snapshot_cuts`): run `0..=cut_tick`, round-trip full Rapier
///    state through `serde_json` into a fresh `PhysicsPipeline`, continue `cut_tick..=total_ticks`,
///    and verify bit-exact digest AND per-body state equality at `cut_tick` and every resumed tick.
pub fn verify_scenario_with_options(
    scenario: ScenarioKind,
    seed: u64,
    total_ticks: u32,
    snapshot_cuts: &[u32],
) -> Result<ReplayReport, serde_json::Error> {
    for &cut_tick in snapshot_cuts {
        assert!(cut_tick <= total_ticks, "snapshot cut_tick ({cut_tick}) must not exceed total_ticks ({total_ticks})");
    }

    let step_capacity = total_ticks as usize + 1;

    // Run 1: continuous baseline run 0..=total_ticks.
    let mut run1 = SimWorld::with_seed(scenario, seed);
    let mut trace = Vec::with_capacity(step_capacity);
    let mut body_trace = Vec::with_capacity(step_capacity);
    let initial_digest = run1.digest();
    let mut all_finite = all_bodies_finite(run1.bodies());
    trace.push(initial_digest);
    body_trace.push(run1.body_trace_rows());

    for _ in 0..total_ticks {
        trace.push(run1.step());
        all_finite &= all_bodies_finite(run1.bodies());
        body_trace.push(run1.body_trace_rows());
    }
    let final_digest = *trace.last().expect("trace always contains at least tick 0");

    // Run 2: fresh pipeline replay 0..=total_ticks.
    let mut run2 = SimWorld::with_seed(scenario, seed);
    let mut first_fresh_mismatch = if run2.digest() == trace[0] { None } else { Some(0) };
    let mut first_fresh_body_mismatch = first_body_diff(&body_trace[0], &run2.body_trace_rows()).map(|_| 0);

    for tick in 1..=total_ticks {
        let digest = run2.step();
        let idx = tick as usize;
        if first_fresh_mismatch.is_none() && digest != trace[idx] {
            first_fresh_mismatch = Some(tick);
        }
        if first_fresh_body_mismatch.is_none() && first_body_diff(&body_trace[idx], &run2.body_trace_rows()).is_some() {
            first_fresh_body_mismatch = Some(tick);
        }
    }

    // Run 3: verify every requested JSON snapshot cut-point independently against baseline Run 1.
    let mut snapshot_cut_reports = Vec::with_capacity(snapshot_cuts.len());
    for &cut_tick in snapshot_cuts {
        let cut_report = verify_snapshot_cut(scenario, seed, total_ticks, cut_tick, &trace, &body_trace)?;
        snapshot_cut_reports.push(cut_report);
    }

    Ok(ReplayReport {
        scenario,
        seed,
        total_ticks,
        initial_digest,
        final_digest,
        trace,
        body_trace,
        all_finite,
        fresh_replay_matches: first_fresh_mismatch.is_none(),
        first_fresh_mismatch,
        fresh_body_state_matches: first_fresh_body_mismatch.is_none(),
        first_fresh_body_mismatch,
        snapshot_cuts: snapshot_cut_reports,
    })
}

fn verify_snapshot_cut(
    scenario: ScenarioKind,
    seed: u64,
    total_ticks: u32,
    cut_tick: u32,
    baseline_trace: &[u64],
    baseline_bodies: &[Vec<BodyTraceRow>],
) -> Result<SnapshotCutReport, serde_json::Error> {
    let mut pre = SimWorld::with_seed(scenario, seed);
    let mut first_digest_mismatch = if pre.digest() == baseline_trace[0] { None } else { Some(0) };
    let mut first_body_mismatch: Option<u32> = None;
    let mut first_body_mismatch_id: Option<u128> = None;

    if let Some(body_id) = first_body_diff(&baseline_bodies[0], &pre.body_trace_rows()) {
        first_body_mismatch = Some(0);
        first_body_mismatch_id = Some(body_id);
    }

    for tick in 1..=cut_tick {
        let digest = pre.step();
        let idx = tick as usize;
        if first_digest_mismatch.is_none() && digest != baseline_trace[idx] {
            first_digest_mismatch = Some(tick);
        }
        if first_body_mismatch.is_none()
            && let Some(body_id) = first_body_diff(&baseline_bodies[idx], &pre.body_trace_rows())
        {
            first_body_mismatch = Some(tick);
            first_body_mismatch_id = Some(body_id);
        }
    }

    let snapshot_json = pre.to_json()?;
    let snapshot_bytes = snapshot_json.len();
    let mut resumed = SimWorld::from_json(&snapshot_json)?;

    let cut_idx = cut_tick as usize;
    if first_digest_mismatch.is_none()
        && (resumed.tick() != cut_tick || resumed.seed() != seed || resumed.digest() != baseline_trace[cut_idx])
    {
        first_digest_mismatch = Some(cut_tick);
    }
    if first_body_mismatch.is_none()
        && let Some(body_id) = first_body_diff(&baseline_bodies[cut_idx], &resumed.body_trace_rows())
    {
        first_body_mismatch = Some(cut_tick);
        first_body_mismatch_id = Some(body_id);
    }

    for tick in (cut_tick + 1)..=total_ticks {
        let digest = resumed.step();
        let idx = tick as usize;
        if first_digest_mismatch.is_none() && digest != baseline_trace[idx] {
            first_digest_mismatch = Some(tick);
        }
        if first_body_mismatch.is_none()
            && let Some(body_id) = first_body_diff(&baseline_bodies[idx], &resumed.body_trace_rows())
        {
            first_body_mismatch = Some(tick);
            first_body_mismatch_id = Some(body_id);
        }
    }

    Ok(SnapshotCutReport {
        cut_tick,
        snapshot_bytes,
        digest_matches: first_digest_mismatch.is_none(),
        first_digest_mismatch,
        body_state_matches: first_body_mismatch.is_none(),
        first_body_mismatch,
        first_body_mismatch_id,
    })
}

fn first_body_diff(expected: &[BodyTraceRow], actual: &[BodyTraceRow]) -> Option<u128> {
    for (exp, act) in expected.iter().zip(actual.iter()) {
        if exp != act {
            return Some(exp.body_id);
        }
    }
    if expected.len() != actual.len() {
        return Some(expected.get(actual.len()).or_else(|| actual.get(expected.len())).map_or(0, |row| row.body_id));
    }
    None
}

/// Computes a deterministic 64-bit FNV-1a digest over all rigid bodies in `bodies`.
///
/// Bodies are sorted by their deterministic `body.user_data` tag (tie-broken by raw handle
/// `(slot, generation)`). Each body contributes its tag, handle parts, canonicalized translation
/// `(x, y)`, rotation `(cos, sin)`, linear velocity `(vx, vy)`, angular velocity `angvel`, and
/// sleep flag `is_sleeping()`, with `-0.0` normalized to `+0.0`.
pub fn world_digest(bodies: &RigidBodySet) -> u64 {
    let mut entries: Vec<(u128, (u32, u32), &RigidBody)> =
        bodies.iter().map(|(handle, body)| (body.user_data, handle.into_raw_parts(), body)).collect();
    entries.sort_unstable_by_key(|&(tag, raw_handle, _)| (tag, raw_handle));

    let mut hash = FNV1A_OFFSET_BASIS;
    fnv1a_update(&mut hash, &(entries.len() as u64).to_le_bytes());

    for (tag, (slot, generation), body) in entries {
        let pos = body.translation();
        let rot = body.rotation();
        let vel = body.linvel();
        let angvel = body.angvel();

        fnv1a_update(&mut hash, &tag.to_le_bytes());
        fnv1a_update(&mut hash, &slot.to_le_bytes());
        fnv1a_update(&mut hash, &generation.to_le_bytes());
        fnv1a_update(&mut hash, &canonical_f32_bits(pos.x).to_le_bytes());
        fnv1a_update(&mut hash, &canonical_f32_bits(pos.y).to_le_bytes());
        fnv1a_update(&mut hash, &canonical_f32_bits(rot.cos_angle()).to_le_bytes());
        fnv1a_update(&mut hash, &canonical_f32_bits(rot.sin_angle()).to_le_bytes());
        fnv1a_update(&mut hash, &canonical_f32_bits(vel.x).to_le_bytes());
        fnv1a_update(&mut hash, &canonical_f32_bits(vel.y).to_le_bytes());
        fnv1a_update(&mut hash, &canonical_f32_bits(angvel).to_le_bytes());
        fnv1a_update(&mut hash, &[u8::from(body.is_sleeping())]);
    }

    hash
}

/// Returns `true` if every rigid body has finite position, rotation, and velocity components.
pub fn all_bodies_finite(bodies: &RigidBodySet) -> bool {
    bodies.iter().all(|(_, body)| {
        let pos = body.translation();
        let rot = body.rotation();
        let vel = body.linvel();
        pos.x.is_finite()
            && pos.y.is_finite()
            && rot.cos_angle().is_finite()
            && rot.sin_angle().is_finite()
            && vel.x.is_finite()
            && vel.y.is_finite()
            && body.angvel().is_finite()
    })
}

fn active_contact_count(narrow_phase: &NarrowPhase, body: &RigidBody) -> usize {
    let colliders = body.colliders();
    if colliders.is_empty() {
        0
    } else if colliders.len() == 1 {
        narrow_phase.contact_pairs_with(colliders[0]).filter(|pair| pair.has_any_active_contact).count()
    } else {
        let mut pairs: Vec<[(u32, u32); 2]> = Vec::new();
        for &collider_handle in colliders {
            for pair in narrow_phase.contact_pairs_with(collider_handle) {
                if pair.has_any_active_contact {
                    let a = pair.collider1.into_raw_parts();
                    let b = pair.collider2.into_raw_parts();
                    let key = if a <= b { [a, b] } else { [b, a] };
                    pairs.push(key);
                }
            }
        }
        pairs.sort_unstable();
        pairs.dedup();
        pairs.len()
    }
}

fn canonical_f32_bits(value: Real) -> u32 {
    if value == 0.0 {
        0.0_f32.to_bits()
    } else if value.is_nan() {
        0x7fc0_0000
    } else {
        value.to_bits()
    }
}

fn fnv1a_update(hash: &mut u64, bytes: &[u8]) {
    for &byte in bytes {
        *hash ^= u64::from(byte);
        *hash = hash.wrapping_mul(FNV1A_PRIME);
    }
}

/// Pure-integer SplitMix64 PRNG for deterministic, architecture-independent scenario perturbations.
struct DetRng {
    state: u64,
}

impl DetRng {
    const fn new(seed: u64) -> Self {
        Self { state: seed }
    }

    fn next_u64(&mut self) -> u64 {
        self.state = self.state.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.state;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }

    /// Returns a deterministic sample in `[-1.0, 1.0)` using 24-bit integer mantissa precision
    /// and exact power-of-two scaling (zero rounding ambiguity across IEEE-754 targets).
    fn next_signed_unit(&mut self) -> Real {
        let mantissa = (self.next_u64() >> 40) as i32;
        let centered = mantissa - (1 << 23);
        (centered as Real) / 8_388_608.0
    }
}

fn wake_dynamic_bodies_deterministically(islands: &mut IslandManager, bodies: &mut RigidBodySet) {
    let mut dynamic_handles: Vec<(u128, (u32, u32), RigidBodyHandle)> = bodies
        .iter()
        .filter(|(_, body)| body.body_type() == RigidBodyType::Dynamic)
        .map(|(handle, body)| (body.user_data, handle.into_raw_parts(), handle))
        .collect();
    dynamic_handles.sort_unstable_by_key(|&(tag, raw_handle, _)| (tag, raw_handle));

    for (_, _, handle) in dynamic_handles {
        islands.wake_up(bodies, handle, true);
    }
}

fn build_stacked_boxes_impulse(seed: u64) -> SimSnapshot {
    let mut rng = DetRng::new(seed);
    let mut bodies = RigidBodySet::new();
    let mut colliders = ColliderSet::new();

    // Static floor: top surface at y = 0.0.
    let floor = bodies.insert(RigidBodyBuilder::fixed().translation(vector![0.0, -0.5]).user_data(1).build());
    colliders.insert_with_parent(
        ColliderBuilder::cuboid(20.0, 0.5).friction(0.7).restitution(0.15).build(),
        floor,
        &mut bodies,
    );

    // Static launch pedestal for the striker sphere: top surface at y = 1.75.
    let pedestal = bodies.insert(RigidBodyBuilder::fixed().translation(vector![-3.5, 1.5]).user_data(2).build());
    colliders.insert_with_parent(
        ColliderBuilder::cuboid(0.75, 0.25).friction(0.2).restitution(0.1).build(),
        pedestal,
        &mut bodies,
    );

    // Six dynamic 1.0 x 1.0 boxes stacked vertically above the floor with bounded seed jitter.
    for index in 0..6_u32 {
        let jitter_x = rng.next_signed_unit() * 0.03;
        let y = 0.502 + index as Real * 1.002;
        let box_body = bodies.insert(
            RigidBodyBuilder::dynamic().translation(vector![jitter_x, y]).user_data(101 + u128::from(index)).build(),
        );
        colliders.insert_with_parent(
            ColliderBuilder::cuboid(0.5, 0.5).density(1.0).friction(0.6).restitution(0.15).build(),
            box_body,
            &mut bodies,
        );
    }

    // Horizontal striker sphere resting on the launch pedestal; receives impulse at tick 30.
    // CCD is enabled intentionally so CCDSolver snapshot/resume determinism is exercised.
    let striker_x = -3.5 + rng.next_signed_unit() * 0.05;
    let striker = bodies.insert(
        RigidBodyBuilder::dynamic().translation(vector![striker_x, 2.202]).ccd_enabled(true).user_data(200).build(),
    );
    colliders.insert_with_parent(
        ColliderBuilder::ball(0.45).density(3.5).friction(0.2).restitution(0.3).build(),
        striker,
        &mut bodies,
    );

    let strike_impulse = vector![42.0 + rng.next_signed_unit() * 2.0, 2.0 + rng.next_signed_unit() * 0.5];

    SimSnapshot {
        scenario: ScenarioKind::StackedBoxesImpulse,
        seed,
        tick: 0,
        gravity: vector![0.0, DEFAULT_GRAVITY_Y],
        integration_parameters: fixed_integration_parameters(),
        island_manager: IslandManager::new(),
        broad_phase: DefaultBroadPhase::new(),
        narrow_phase: NarrowPhase::new(),
        bodies,
        colliders,
        impulse_joints: ImpulseJointSet::new(),
        multibody_joints: MultibodyJointSet::new(),
        ccd_solver: CCDSolver::new(),
        striker_handle: Some(striker),
        strike_impulse,
        gate_handle: None,
    }
}

fn build_ramp_corridor_debris(seed: u64) -> SimSnapshot {
    let mut rng = DetRng::new(seed);
    let mut bodies = RigidBodySet::new();
    let mut colliders = ColliderSet::new();

    // Left ramp sloping down-right toward the chute entrance.
    let left_ramp_angle: Real = -0.35;
    let left_ramp_center = vector![-4.2, 5.2];
    let left_ramp = bodies.insert(
        RigidBodyBuilder::fixed().translation(left_ramp_center).rotation(left_ramp_angle).user_data(10).build(),
    );
    colliders.insert_with_parent(
        ColliderBuilder::cuboid(3.2, 0.25).friction(0.35).restitution(0.15).build(),
        left_ramp,
        &mut bodies,
    );

    // Right ramp sloping down-left toward the chute entrance.
    let right_ramp_angle: Real = 0.35;
    let right_ramp_center = vector![4.2, 5.2];
    let right_ramp = bodies.insert(
        RigidBodyBuilder::fixed().translation(right_ramp_center).rotation(right_ramp_angle).user_data(11).build(),
    );
    colliders.insert_with_parent(
        ColliderBuilder::cuboid(3.2, 0.25).friction(0.35).restitution(0.15).build(),
        right_ramp,
        &mut bodies,
    );

    // Narrow vertical chute walls: inner clearance x in [-1.15, +1.15], y in [-0.8, 3.8].
    let left_wall = bodies.insert(RigidBodyBuilder::fixed().translation(vector![-1.35, 1.5]).user_data(12).build());
    colliders.insert_with_parent(
        ColliderBuilder::cuboid(0.2, 2.3).friction(0.3).restitution(0.15).build(),
        left_wall,
        &mut bodies,
    );

    let right_wall = bodies.insert(RigidBodyBuilder::fixed().translation(vector![1.35, 1.5]).user_data(13).build());
    colliders.insert_with_parent(
        ColliderBuilder::cuboid(0.2, 2.3).friction(0.3).restitution(0.15).build(),
        right_wall,
        &mut bodies,
    );

    // Catch basin floor and retaining walls beneath the chute.
    let floor = bodies.insert(RigidBodyBuilder::fixed().translation(vector![0.0, -3.5]).user_data(14).build());
    colliders.insert_with_parent(
        ColliderBuilder::cuboid(12.0, 0.4).friction(0.55).restitution(0.2).build(),
        floor,
        &mut bodies,
    );

    let left_bumper = bodies.insert(RigidBodyBuilder::fixed().translation(vector![-11.6, -1.5]).user_data(15).build());
    colliders.insert_with_parent(
        ColliderBuilder::cuboid(0.4, 2.4).friction(0.4).restitution(0.2).build(),
        left_bumper,
        &mut bodies,
    );

    let right_bumper = bodies.insert(RigidBodyBuilder::fixed().translation(vector![11.6, -1.5]).user_data(16).build());
    colliders.insert_with_parent(
        ColliderBuilder::cuboid(0.4, 2.4).friction(0.4).restitution(0.2).build(),
        right_bumper,
        &mut bodies,
    );

    // Dynamic locked gate sealing the chute until tick 120, when it is removed from the world.
    let gate = bodies.insert(
        RigidBodyBuilder::dynamic()
            .translation(vector![0.0, 0.6])
            .lock_translations()
            .lock_rotations()
            .user_data(50)
            .build(),
    );
    colliders.insert_with_parent(
        ColliderBuilder::cuboid(1.12, 0.18).density(2.0).friction(0.45).restitution(0.1).build(),
        gate,
        &mut bodies,
    );

    // Eight dynamic circles (4 per ramp) placed cleanly above each ramp surface with seed jitter.
    let left_circle_specs: [(Real, Real, Real, u128); 4] =
        [(-2.4, 0.72, 0.30, 301), (-1.1, 0.74, 0.32, 302), (0.2, 0.72, 0.29, 303), (1.4, 0.75, 0.33, 304)];
    for (along, above, radius, tag) in left_circle_specs {
        let along_j = along + rng.next_signed_unit() * 0.08;
        let above_j = above + rng.next_signed_unit() * 0.04;
        let pos = ramp_world_point(left_ramp_center, left_ramp_angle, along_j, 0.25 + above_j);
        let body = bodies.insert(RigidBodyBuilder::dynamic().translation(pos).user_data(tag).build());
        colliders.insert_with_parent(
            ColliderBuilder::ball(radius).density(1.2).friction(0.35).restitution(0.25).build(),
            body,
            &mut bodies,
        );
    }

    let right_circle_specs: [(Real, Real, Real, u128); 4] =
        [(2.4, 0.72, 0.31, 305), (1.0, 0.75, 0.28, 306), (-0.3, 0.73, 0.33, 307), (-1.5, 0.72, 0.30, 308)];
    for (along, above, radius, tag) in right_circle_specs {
        let along_j = along + rng.next_signed_unit() * 0.08;
        let above_j = above + rng.next_signed_unit() * 0.04;
        let pos = ramp_world_point(right_ramp_center, right_ramp_angle, along_j, 0.25 + above_j);
        let body = bodies.insert(RigidBodyBuilder::dynamic().translation(pos).user_data(tag).build());
        colliders.insert_with_parent(
            ColliderBuilder::ball(radius).density(1.2).friction(0.35).restitution(0.25).build(),
            body,
            &mut bodies,
        );
    }

    // Six rotated dynamic boxes (3 per ramp) in a second staggered layer above the circles.
    let left_box_specs: [(Real, Real, Real, u128); 3] =
        [(-1.8, 1.70, 0.45, 401), (-0.4, 1.75, 0.90, 402), (0.9, 1.72, 1.25, 403)];
    for (along, above, angle, tag) in left_box_specs {
        let along_j = along + rng.next_signed_unit() * 0.08;
        let above_j = above + rng.next_signed_unit() * 0.04;
        let angle_j = angle + rng.next_signed_unit() * 0.15;
        let pos = ramp_world_point(left_ramp_center, left_ramp_angle, along_j, 0.25 + above_j);
        let body = bodies.insert(RigidBodyBuilder::dynamic().translation(pos).rotation(angle_j).user_data(tag).build());
        colliders.insert_with_parent(
            ColliderBuilder::cuboid(0.26, 0.20).density(1.5).friction(0.45).restitution(0.18).build(),
            body,
            &mut bodies,
        );
    }

    let right_box_specs: [(Real, Real, Real, u128); 3] =
        [(1.7, 1.72, -0.55, 404), (0.3, 1.76, -1.05, 405), (-1.0, 1.70, -0.30, 406)];
    for (along, above, angle, tag) in right_box_specs {
        let along_j = along + rng.next_signed_unit() * 0.08;
        let above_j = above + rng.next_signed_unit() * 0.04;
        let angle_j = angle + rng.next_signed_unit() * 0.15;
        let pos = ramp_world_point(right_ramp_center, right_ramp_angle, along_j, 0.25 + above_j);
        let body = bodies.insert(RigidBodyBuilder::dynamic().translation(pos).rotation(angle_j).user_data(tag).build());
        colliders.insert_with_parent(
            ColliderBuilder::cuboid(0.26, 0.20).density(1.5).friction(0.45).restitution(0.18).build(),
            body,
            &mut bodies,
        );
    }

    SimSnapshot {
        scenario: ScenarioKind::RampCorridorDebris,
        seed,
        tick: 0,
        gravity: vector![0.0, DEFAULT_GRAVITY_Y],
        integration_parameters: fixed_integration_parameters(),
        island_manager: IslandManager::new(),
        broad_phase: DefaultBroadPhase::new(),
        narrow_phase: NarrowPhase::new(),
        bodies,
        colliders,
        impulse_joints: ImpulseJointSet::new(),
        multibody_joints: MultibodyJointSet::new(),
        ccd_solver: CCDSolver::new(),
        striker_handle: None,
        strike_impulse: vector![0.0, 0.0],
        gate_handle: Some(gate),
    }
}

fn ramp_world_point(center: Vector<Real>, angle: Real, along: Real, normal_offset: Real) -> Vector<Real> {
    // Route sin/cos through Rapier's Rotation::new (simba/libm_force under enhanced-determinism)
    // instead of host OS libm so tick-0 coordinates match across macOS arm64 and Linux x86_64.
    let rot = Rotation::new(angle);
    let cos_a = rot.cos_angle();
    let sin_a = rot.sin_angle();
    vector![center.x + along * cos_a - normal_offset * sin_a, center.y + along * sin_a + normal_offset * cos_a]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn standard_constants_match_r8_contract() {
        assert_eq!(FIXED_HZ, 50);
        assert_eq!(FIXED_DT.to_bits(), 0.02_f32.to_bits());
        assert_eq!(SEED_STANDARD, 0x524F_554E);
        assert_eq!(SEED_STANDARD, 1_380_930_894);
        assert_eq!(SEED_ALT, 1);
        assert_eq!(STANDARD_SEEDS, [SEED_STANDARD, SEED_ALT]);
        assert_eq!(STANDARD_TICKS, 500);
        assert_eq!(STANDARD_SNAPSHOT_CUTS, [120, 250]);
        assert_eq!(BODY_TRACE_CSV_HEADER, "step,body_id,px,py,rot,vx,vy,ang_vel,sleeping,contacts,digest");

        for scenario in ScenarioKind::ALL {
            assert_eq!(scenario.default_ticks(), 500);
            assert_eq!(scenario.default_snapshot_cuts(), &[120, 250]);
            assert_eq!(ScenarioKind::from_id(scenario.id()), Some(scenario));
        }
        assert_eq!(ScenarioKind::from_id("unknown-scenario"), None);
    }

    #[test]
    fn world_digest_normalizes_negative_zero_and_detects_state_changes() {
        let mut set_a = RigidBodySet::new();
        set_a.insert(
            RigidBodyBuilder::dynamic()
                .translation(vector![-0.0, 1.5])
                .linvel(vector![-0.0, -0.0])
                .user_data(10)
                .build(),
        );
        set_a.insert(RigidBodyBuilder::dynamic().translation(vector![2.0, -0.0]).angvel(-0.0).user_data(20).build());

        let mut set_b = RigidBodySet::new();
        set_b.insert(
            RigidBodyBuilder::dynamic().translation(vector![0.0, 1.5]).linvel(vector![0.0, 0.0]).user_data(10).build(),
        );
        set_b.insert(RigidBodyBuilder::dynamic().translation(vector![2.0, 0.0]).angvel(0.0).user_data(20).build());

        assert_eq!(world_digest(&set_a), world_digest(&set_b));

        // Perturbing velocity must change the digest.
        let mut set_c = RigidBodySet::new();
        set_c.insert(
            RigidBodyBuilder::dynamic()
                .translation(vector![0.0, 1.5])
                .linvel(vector![0.001, 0.0])
                .user_data(10)
                .build(),
        );
        set_c.insert(RigidBodyBuilder::dynamic().translation(vector![2.0, 0.0]).angvel(0.0).user_data(20).build());
        assert_ne!(world_digest(&set_a), world_digest(&set_c));

        // Sleep state differences must also change the digest.
        let mut set_d = RigidBodySet::new();
        set_d.insert(
            RigidBodyBuilder::dynamic()
                .translation(vector![0.0, 1.5])
                .linvel(vector![0.0, 0.0])
                .sleeping(true)
                .user_data(10)
                .build(),
        );
        set_d.insert(RigidBodyBuilder::dynamic().translation(vector![2.0, 0.0]).angvel(0.0).user_data(20).build());
        assert_ne!(world_digest(&set_a), world_digest(&set_d));
    }

    #[test]
    fn body_trace_row_csv_schema_normalizes_negative_zero_and_counts_contacts() {
        let neg_zero = BodyTraceRow {
            step: 7,
            body_id: 101,
            px: -0.0,
            py: -0.0,
            rot: -0.0,
            vx: -0.0,
            vy: -0.0,
            ang_vel: -0.0,
            sleeping: false,
            contacts: 2,
            digest: 0x0123_4567_89ab_cdef,
        };
        let pos_zero = BodyTraceRow { px: 0.0, py: 0.0, rot: 0.0, vx: 0.0, vy: 0.0, ang_vel: 0.0, ..neg_zero.clone() };
        assert_eq!(neg_zero, pos_zero);
        let csv_line = neg_zero.to_csv_line();
        assert_eq!(csv_line, "7,101,0,0,0,0,0,0,false,2,0123456789abcdef");
        assert_eq!(csv_line.split(',').count(), BODY_TRACE_CSV_HEADER.split(',').count());
        assert!(!csv_line.contains("-0"));

        let mut world = SimWorld::with_seed(ScenarioKind::StackedBoxesImpulse, SEED_STANDARD);
        let rows_t0 = world.body_trace_rows();
        assert_eq!(rows_t0.len(), world.bodies().len());
        assert!(rows_t0.windows(2).all(|pair| pair[0].body_id < pair[1].body_id));

        for _ in 0..20 {
            world.step();
        }
        let rows_t20 = world.body_trace_rows();
        assert!(rows_t20.windows(2).all(|pair| pair[0].body_id < pair[1].body_id));
        assert!(rows_t20.iter().any(|row| row.contacts > 0), "stacked boxes should report active contacts by tick 20");

        let formatted = world.format_body_trace_rows();
        let lines: Vec<&str> = formatted.lines().collect();
        assert_eq!(lines.len(), rows_t20.len());
        for (line, row) in lines.iter().zip(rows_t20.iter()) {
            assert_eq!(*line, row.to_csv_line());
            assert_eq!(line.split(',').count(), 11);
        }
    }

    #[test]
    fn standard_seeds_produce_distinct_deterministic_trajectories() {
        for scenario in ScenarioKind::ALL {
            let mut world_std = SimWorld::with_seed(scenario, SEED_STANDARD);
            let mut world_alt = SimWorld::with_seed(scenario, SEED_ALT);
            assert_ne!(
                world_std.digest(),
                world_alt.digest(),
                "scenario {} must differ at tick 0 between standard seeds",
                scenario.id()
            );

            for _ in 0..STANDARD_TICKS {
                world_std.step();
                world_alt.step();
            }

            assert!(all_bodies_finite(world_std.bodies()));
            assert!(all_bodies_finite(world_alt.bodies()));
            assert_ne!(
                world_std.digest(),
                world_alt.digest(),
                "scenario {} must produce distinct tick-500 digests for standard seeds",
                scenario.id()
            );
        }
    }

    #[test]
    fn scenario_a_stacked_boxes_impulse_both_seeds_and_cut_points_to_500_ticks() {
        for seed in STANDARD_SEEDS {
            let report = verify_scenario(ScenarioKind::StackedBoxesImpulse, seed)
                .expect("Scenario A JSON snapshot round-trip must succeed");

            assert_eq!(report.seed, seed);
            assert_eq!(report.total_ticks, STANDARD_TICKS);
            assert_eq!(report.trace.len(), STANDARD_TICKS as usize + 1);
            assert_eq!(report.body_trace.len(), STANDARD_TICKS as usize + 1);
            assert!(report.all_finite, "Scenario A (seed={seed}) produced non-finite body state");
            assert_ne!(
                report.initial_digest, report.final_digest,
                "Scenario A (seed={seed}) must evolve over 500 ticks"
            );
            assert!(
                report.fresh_replay_matches,
                "Scenario A (seed={seed}) fresh replay digest diverged at tick {:?}",
                report.first_fresh_mismatch
            );
            assert!(
                report.fresh_body_state_matches,
                "Scenario A (seed={seed}) fresh replay per-body state diverged at tick {:?}",
                report.first_fresh_body_mismatch
            );

            assert_eq!(report.snapshot_cuts.len(), STANDARD_SNAPSHOT_CUTS.len());
            for (cut, &expected_tick) in report.snapshot_cuts.iter().zip(STANDARD_SNAPSHOT_CUTS.iter()) {
                assert_eq!(cut.cut_tick, expected_tick);
                assert!(cut.snapshot_bytes > 0);
                assert!(
                    cut.digest_matches,
                    "Scenario A (seed={seed}) snapshot cut {} digest diverged at tick {:?}",
                    cut.cut_tick, cut.first_digest_mismatch
                );
                assert!(
                    cut.body_state_matches,
                    "Scenario A (seed={seed}) snapshot cut {} per-body state diverged at tick {:?} (body_id={:?})",
                    cut.cut_tick, cut.first_body_mismatch, cut.first_body_mismatch_id
                );
            }
        }

        // Also verify snapshotting BEFORE the tick-30 striker impulse preserves the scheduled strike to tick 500.
        let baseline =
            verify_scenario_with_options(ScenarioKind::StackedBoxesImpulse, SEED_STANDARD, STANDARD_TICKS, &[20])
                .expect("Scenario A pre-strike JSON snapshot round-trip must succeed");
        assert!(baseline.all_passed(), "Scenario A pre-strike cut 20 failed: {:?}", baseline.snapshot_cuts);
    }

    #[test]
    fn scenario_b_ramp_corridor_debris_both_seeds_and_cut_points_to_500_ticks() {
        for seed in STANDARD_SEEDS {
            let report = verify_scenario(ScenarioKind::RampCorridorDebris, seed)
                .expect("Scenario B JSON snapshot round-trip must succeed");

            assert_eq!(report.seed, seed);
            assert_eq!(report.total_ticks, STANDARD_TICKS);
            assert_eq!(report.trace.len(), STANDARD_TICKS as usize + 1);
            assert_eq!(report.body_trace.len(), STANDARD_TICKS as usize + 1);
            assert!(report.all_finite, "Scenario B (seed={seed}) produced non-finite body state");
            assert_ne!(
                report.initial_digest, report.final_digest,
                "Scenario B (seed={seed}) must evolve over 500 ticks"
            );
            assert!(
                report.fresh_replay_matches,
                "Scenario B (seed={seed}) fresh replay digest diverged at tick {:?}",
                report.first_fresh_mismatch
            );
            assert!(
                report.fresh_body_state_matches,
                "Scenario B (seed={seed}) fresh replay per-body state diverged at tick {:?}",
                report.first_fresh_body_mismatch
            );

            assert_eq!(report.snapshot_cuts.len(), STANDARD_SNAPSHOT_CUTS.len());
            for (cut, &expected_tick) in report.snapshot_cuts.iter().zip(STANDARD_SNAPSHOT_CUTS.iter()) {
                assert_eq!(cut.cut_tick, expected_tick);
                assert!(cut.snapshot_bytes > 0);
                assert!(
                    cut.digest_matches,
                    "Scenario B (seed={seed}) snapshot cut {} digest diverged at tick {:?}",
                    cut.cut_tick, cut.first_digest_mismatch
                );
                assert!(
                    cut.body_state_matches,
                    "Scenario B (seed={seed}) snapshot cut {} per-body state diverged at tick {:?} (body_id={:?})",
                    cut.cut_tick, cut.first_body_mismatch, cut.first_body_mismatch_id
                );
            }
        }

        // Also verify snapshotting BEFORE the tick-120 dynamic gate removal preserves handle removal to tick 500.
        let pre_gate =
            verify_scenario_with_options(ScenarioKind::RampCorridorDebris, SEED_STANDARD, STANDARD_TICKS, &[90])
                .expect("Scenario B pre-gate JSON snapshot round-trip must succeed");
        assert!(pre_gate.all_passed(), "Scenario B pre-gate cut 90 failed: {:?}", pre_gate.snapshot_cuts);
    }

    #[test]
    fn scenarios_remain_finite_and_trigger_expected_dynamics_for_both_seeds() {
        for seed in STANDARD_SEEDS {
            let mut world_a = SimWorld::with_seed(ScenarioKind::StackedBoxesImpulse, seed);
            for _ in 0..STANDARD_TICKS {
                world_a.step();
            }
            assert!(all_bodies_finite(world_a.bodies()), "Scenario A (seed={seed}) produced non-finite body state");
            let striker_moved =
                world_a.bodies().iter().any(|(_, body)| body.user_data == 200 && body.translation().x > -3.0);
            assert!(striker_moved, "Scenario A (seed={seed}) striker sphere should launch rightward after tick 30");

            let mut world_b = SimWorld::with_seed(ScenarioKind::RampCorridorDebris, seed);
            let initial_body_count = world_b.bodies().len();
            let mut saw_contacts = false;
            for _ in 0..STANDARD_TICKS {
                world_b.step();
                if !saw_contacts && world_b.body_trace_rows().iter().any(|row| row.contacts > 0) {
                    saw_contacts = true;
                }
            }
            assert!(all_bodies_finite(world_b.bodies()), "Scenario B (seed={seed}) produced non-finite body state");
            assert_eq!(
                world_b.bodies().len(),
                initial_body_count - 1,
                "Scenario B (seed={seed}) dynamic gate should have been removed at tick 120"
            );
            let debris_below_gate =
                world_b.bodies().iter().filter(|(_, body)| body.user_data >= 300 && body.translation().y < 0.0).count();
            assert!(debris_below_gate > 0, "Scenario B (seed={seed}) debris should fall past the removed gate");
            assert!(saw_contacts, "Scenario B (seed={seed}) should observe active narrow-phase contacts");
        }
    }
}
