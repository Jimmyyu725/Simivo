//! Standalone Rapier 2D rigid-body determinism, replay, and snapshot-resume evaluation spike.
//!
//! Designed to match Simivo's 50 Hz fixed simulation step (`dt = 1.0 / 50.0`) while remaining
//! completely isolated from Simivo's workspace and root `Cargo.lock` until compatibility and
//! cross-architecture bit-exactness are verified centrally.

#![forbid(unsafe_code)]

use rapier2d::prelude::{
    CCDSolver, ColliderBuilder, ColliderSet, DefaultBroadPhase, ImpulseJointSet, IntegrationParameters, IslandManager,
    MultibodyJointSet, NarrowPhase, PhysicsPipeline, Real, RigidBody, RigidBodyBuilder, RigidBodyHandle, RigidBodySet,
    RigidBodyType, Rotation, Vector, vector,
};
use serde::{Deserialize, Serialize};

/// Simivo fixed simulation frequency (50 Hz).
pub const FIXED_HZ: u32 = 50;

/// Fixed 20 ms timestep matching Simivo's 50 Hz simulation loop.
pub const FIXED_DT: Real = 1.0 / FIXED_HZ as Real;

/// Default gravity vector in 2D meter-scale Y-up coordinates (m/s^2).
pub const DEFAULT_GRAVITY_Y: Real = -9.81;

/// Scenario A: tick at which the horizontal impulse strikes the stacked boxes.
pub const SCENARIO_A_STRIKE_TICK: u32 = 30;

/// Scenario A: default simulation duration in ticks (6.0 s at 50 Hz).
pub const SCENARIO_A_TICKS: u32 = 300;

/// Scenario A: default midpoint tick for JSON snapshot/resume verification.
pub const SCENARIO_A_SNAPSHOT_TICK: u32 = 150;

/// Scenario B: tick at which the dynamic chute gate is removed.
pub const SCENARIO_B_GATE_REMOVE_TICK: u32 = 120;

/// Scenario B: default simulation duration in ticks (8.0 s at 50 Hz).
pub const SCENARIO_B_TICKS: u32 = 400;

/// Scenario B: default midpoint tick for JSON snapshot/resume verification.
pub const SCENARIO_B_SNAPSHOT_TICK: u32 = 200;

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

    /// Default total simulation ticks for this scenario.
    pub const fn default_ticks(self) -> u32 {
        match self {
            Self::StackedBoxesImpulse => SCENARIO_A_TICKS,
            Self::RampCorridorDebris => SCENARIO_B_TICKS,
        }
    }

    /// Default snapshot split tick for mid-run serialization/resume checks.
    pub const fn default_snapshot_tick(self) -> u32 {
        match self {
            Self::StackedBoxesImpulse => SCENARIO_A_SNAPSHOT_TICK,
            Self::RampCorridorDebris => SCENARIO_B_SNAPSHOT_TICK,
        }
    }
}

/// Builds fixed-step integration parameters aligned with Simivo's 50 Hz tick.
pub fn fixed_integration_parameters() -> IntegrationParameters {
    IntegrationParameters { dt: FIXED_DT, min_ccd_dt: FIXED_DT / 100.0, ..IntegrationParameters::default() }
}

/// Complete serializable Rapier 2D simulation state for snapshot/resume testing.
///
/// `PhysicsPipeline` holds only per-step scratch buffers and is intentionally reconstructed fresh
/// via `PhysicsPipeline::new()` upon snapshot restore.
#[derive(Serialize, Deserialize)]
pub struct SimSnapshot {
    pub scenario: ScenarioKind,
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
    pub gate_handle: Option<RigidBodyHandle>,
}

/// Deterministic Rapier 2D simulation harness for a single scenario.
pub struct SimWorld {
    pipeline: PhysicsPipeline,
    state: SimSnapshot,
}

impl SimWorld {
    /// Creates a fresh deterministic world for the requested scenario at tick 0.
    pub fn new(scenario: ScenarioKind) -> Self {
        let state = match scenario {
            ScenarioKind::StackedBoxesImpulse => build_stacked_boxes_impulse(),
            ScenarioKind::RampCorridorDebris => build_ramp_corridor_debris(),
        };
        Self { pipeline: PhysicsPipeline::new(), state }
    }

    /// Returns the scenario represented by this world.
    pub fn scenario(&self) -> ScenarioKind {
        self.state.scenario
    }

    /// Returns the number of completed fixed simulation steps.
    pub fn tick(&self) -> u32 {
        self.state.tick
    }

    /// Returns a read-only reference to the rigid-body set.
    pub fn bodies(&self) -> &RigidBodySet {
        &self.state.bodies
    }

    /// Computes the deterministic FNV-1a state digest of all rigid bodies.
    pub fn digest(&self) -> u64 {
        world_digest(&self.state.bodies)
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
                    striker.apply_impulse(vector![42.0, 2.0], true);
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

/// Summary of the three-run determinism and snapshot-resume verification for one scenario.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ReplayReport {
    pub scenario: ScenarioKind,
    pub total_ticks: u32,
    pub snapshot_tick: u32,
    pub snapshot_bytes: usize,
    pub initial_digest: u64,
    pub final_digest: u64,
    /// Per-tick digests indexed by tick `0..=total_ticks` (`trace[0]` is the initial state).
    pub trace: Vec<u64>,
    pub fresh_replay_matches: bool,
    pub first_fresh_mismatch: Option<u32>,
    pub snapshot_resume_matches: bool,
    pub first_snapshot_mismatch: Option<u32>,
}

impl ReplayReport {
    /// Returns `true` when both the fresh replay and JSON snapshot resume matched at every tick.
    pub fn all_passed(&self) -> bool {
        self.fresh_replay_matches && self.snapshot_resume_matches
    }
}

/// Executes all three determinism checks on a scenario:
///
/// 1. Run 1: continuous `0..=total_ticks`, recording every tick's digest.
/// 2. Run 2: fresh pipeline `0..=total_ticks`, asserting bit-exact equality at every tick.
/// 3. Run 3: run `0..=snapshot_tick`, round-trip full state through `serde_json` into a fresh
///    `PhysicsPipeline`, continue `snapshot_tick..=total_ticks`, and assert bit-exact equality at
///    every resumed tick.
pub fn verify_scenario(
    scenario: ScenarioKind,
    total_ticks: u32,
    snapshot_tick: u32,
) -> Result<ReplayReport, serde_json::Error> {
    assert!(
        snapshot_tick <= total_ticks,
        "snapshot_tick ({snapshot_tick}) must not exceed total_ticks ({total_ticks})"
    );

    // Run 1: continuous baseline run 0..=total_ticks.
    let mut run1 = SimWorld::new(scenario);
    let mut trace = Vec::with_capacity(total_ticks as usize + 1);
    let initial_digest = run1.digest();
    trace.push(initial_digest);
    for _ in 0..total_ticks {
        trace.push(run1.step());
    }
    let final_digest = *trace.last().expect("trace always contains at least tick 0");

    // Run 2: fresh pipeline replay 0..=total_ticks.
    let mut run2 = SimWorld::new(scenario);
    let mut first_fresh_mismatch = if run2.digest() == trace[0] { None } else { Some(0) };
    for tick in 1..=total_ticks {
        let digest = run2.step();
        if first_fresh_mismatch.is_none() && digest != trace[tick as usize] {
            first_fresh_mismatch = Some(tick);
        }
    }

    // Run 3: run 0..=snapshot_tick, serialize via serde_json, deserialize into a fresh world,
    // and continue through total_ticks.
    let mut run3 = SimWorld::new(scenario);
    let mut first_snapshot_mismatch = if run3.digest() == trace[0] { None } else { Some(0) };
    for tick in 1..=snapshot_tick {
        let digest = run3.step();
        if first_snapshot_mismatch.is_none() && digest != trace[tick as usize] {
            first_snapshot_mismatch = Some(tick);
        }
    }

    let snapshot_json = run3.to_json()?;
    let snapshot_bytes = snapshot_json.len();
    let mut resumed = SimWorld::from_json(&snapshot_json)?;

    if first_snapshot_mismatch.is_none()
        && (resumed.tick() != snapshot_tick || resumed.digest() != trace[snapshot_tick as usize])
    {
        first_snapshot_mismatch = Some(snapshot_tick);
    }

    for tick in (snapshot_tick + 1)..=total_ticks {
        let digest = resumed.step();
        if first_snapshot_mismatch.is_none() && digest != trace[tick as usize] {
            first_snapshot_mismatch = Some(tick);
        }
    }

    Ok(ReplayReport {
        scenario,
        total_ticks,
        snapshot_tick,
        snapshot_bytes,
        initial_digest,
        final_digest,
        trace,
        fresh_replay_matches: first_fresh_mismatch.is_none(),
        first_fresh_mismatch,
        snapshot_resume_matches: first_snapshot_mismatch.is_none(),
        first_snapshot_mismatch,
    })
}

/// Computes a deterministic 64-bit FNV-1a digest over all rigid bodies in `bodies`.
///
/// Bodies are sorted by their deterministic `body.user_data` tag (tie-broken by raw handle
/// `(slot, generation)`). Each body contributes its tag, handle parts, canonicalized translation
/// `(x, y)`, rotation `(cos, sin)`, linear velocity `(vx, vy)`, and angular velocity `angvel`,
/// with `-0.0` normalized to `+0.0`.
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

fn build_stacked_boxes_impulse() -> SimSnapshot {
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

    // Six dynamic 1.0 x 1.0 boxes stacked vertically above the floor.
    for index in 0..6_u32 {
        let y = 0.502 + index as Real * 1.002;
        let box_body = bodies.insert(
            RigidBodyBuilder::dynamic().translation(vector![0.0, y]).user_data(101 + u128::from(index)).build(),
        );
        colliders.insert_with_parent(
            ColliderBuilder::cuboid(0.5, 0.5).density(1.0).friction(0.6).restitution(0.15).build(),
            box_body,
            &mut bodies,
        );
    }

    // Horizontal striker sphere resting on the launch pedestal; receives impulse at tick 30.
    // CCD is enabled intentionally so CCDSolver snapshot/resume determinism is exercised.
    let striker = bodies
        .insert(RigidBodyBuilder::dynamic().translation(vector![-3.5, 2.202]).ccd_enabled(true).user_data(200).build());
    colliders.insert_with_parent(
        ColliderBuilder::ball(0.45).density(3.5).friction(0.2).restitution(0.3).build(),
        striker,
        &mut bodies,
    );

    SimSnapshot {
        scenario: ScenarioKind::StackedBoxesImpulse,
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
        gate_handle: None,
    }
}

fn build_ramp_corridor_debris() -> SimSnapshot {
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

    // Eight dynamic circles (4 per ramp) placed cleanly above each ramp surface.
    let left_circle_specs: [(Real, Real, Real, u128); 4] =
        [(-2.4, 0.72, 0.30, 301), (-1.1, 0.74, 0.32, 302), (0.2, 0.72, 0.29, 303), (1.4, 0.75, 0.33, 304)];
    for (along, above, radius, tag) in left_circle_specs {
        let pos = ramp_world_point(left_ramp_center, left_ramp_angle, along, 0.25 + above);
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
        let pos = ramp_world_point(right_ramp_center, right_ramp_angle, along, 0.25 + above);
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
        let pos = ramp_world_point(left_ramp_center, left_ramp_angle, along, 0.25 + above);
        let body = bodies.insert(RigidBodyBuilder::dynamic().translation(pos).rotation(angle).user_data(tag).build());
        colliders.insert_with_parent(
            ColliderBuilder::cuboid(0.26, 0.20).density(1.5).friction(0.45).restitution(0.18).build(),
            body,
            &mut bodies,
        );
    }

    let right_box_specs: [(Real, Real, Real, u128); 3] =
        [(1.7, 1.72, -0.55, 404), (0.3, 1.76, -1.05, 405), (-1.0, 1.70, -0.30, 406)];
    for (along, above, angle, tag) in right_box_specs {
        let pos = ramp_world_point(right_ramp_center, right_ramp_angle, along, 0.25 + above);
        let body = bodies.insert(RigidBodyBuilder::dynamic().translation(pos).rotation(angle).user_data(tag).build());
        colliders.insert_with_parent(
            ColliderBuilder::cuboid(0.26, 0.20).density(1.5).friction(0.45).restitution(0.18).build(),
            body,
            &mut bodies,
        );
    }

    SimSnapshot {
        scenario: ScenarioKind::RampCorridorDebris,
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

        // Perturbing velocity or handle order must change the digest.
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
    }

    #[test]
    fn scenario_a_stacked_boxes_impulse_replay_and_snapshot_resume_are_bit_exact() {
        let report = verify_scenario(ScenarioKind::StackedBoxesImpulse, SCENARIO_A_TICKS, SCENARIO_A_SNAPSHOT_TICK)
            .expect("Scenario A JSON snapshot round-trip must succeed");

        assert_eq!(report.trace.len(), SCENARIO_A_TICKS as usize + 1);
        assert_ne!(report.initial_digest, report.final_digest, "Scenario A state must evolve over 300 ticks");
        assert!(
            report.fresh_replay_matches,
            "Scenario A fresh replay diverged at tick {:?}",
            report.first_fresh_mismatch
        );
        assert!(
            report.snapshot_resume_matches,
            "Scenario A snapshot resume at tick {} diverged at tick {:?}",
            report.snapshot_tick, report.first_snapshot_mismatch
        );

        // Also verify snapshotting BEFORE the tick-30 striker impulse preserves the scheduled strike.
        let pre_strike = verify_scenario(ScenarioKind::StackedBoxesImpulse, SCENARIO_A_TICKS, 20)
            .expect("Scenario A pre-strike JSON snapshot round-trip must succeed");
        assert!(
            pre_strike.snapshot_resume_matches,
            "Scenario A pre-strike snapshot resume diverged at tick {:?}",
            pre_strike.first_snapshot_mismatch
        );
        assert_eq!(pre_strike.final_digest, report.final_digest);
    }

    #[test]
    fn scenario_b_ramp_corridor_debris_replay_and_snapshot_resume_are_bit_exact() {
        let report = verify_scenario(ScenarioKind::RampCorridorDebris, SCENARIO_B_TICKS, SCENARIO_B_SNAPSHOT_TICK)
            .expect("Scenario B JSON snapshot round-trip must succeed");

        assert_eq!(report.trace.len(), SCENARIO_B_TICKS as usize + 1);
        assert_ne!(report.initial_digest, report.final_digest, "Scenario B state must evolve over 400 ticks");
        assert!(
            report.fresh_replay_matches,
            "Scenario B fresh replay diverged at tick {:?}",
            report.first_fresh_mismatch
        );
        assert!(
            report.snapshot_resume_matches,
            "Scenario B snapshot resume at tick {} diverged at tick {:?}",
            report.snapshot_tick, report.first_snapshot_mismatch
        );

        // Also verify snapshotting BEFORE the tick-120 dynamic gate removal preserves handle removal.
        let pre_gate = verify_scenario(ScenarioKind::RampCorridorDebris, SCENARIO_B_TICKS, 90)
            .expect("Scenario B pre-gate JSON snapshot round-trip must succeed");
        assert!(
            pre_gate.snapshot_resume_matches,
            "Scenario B pre-gate snapshot resume diverged at tick {:?}",
            pre_gate.first_snapshot_mismatch
        );
        assert_eq!(pre_gate.final_digest, report.final_digest);
    }

    #[test]
    fn scenarios_remain_finite_and_trigger_expected_dynamics() {
        let mut world_a = SimWorld::new(ScenarioKind::StackedBoxesImpulse);
        for _ in 0..SCENARIO_A_TICKS {
            world_a.step();
        }
        assert!(all_bodies_finite(world_a.bodies()), "Scenario A produced non-finite body state");
        let striker_moved =
            world_a.bodies().iter().any(|(_, body)| body.user_data == 200 && body.translation().x > -3.0);
        assert!(striker_moved, "Scenario A striker sphere should have launched rightward after tick 30");

        let mut world_b = SimWorld::new(ScenarioKind::RampCorridorDebris);
        let initial_body_count = world_b.bodies().len();
        for _ in 0..SCENARIO_B_TICKS {
            world_b.step();
        }
        assert!(all_bodies_finite(world_b.bodies()), "Scenario B produced non-finite body state");
        assert_eq!(
            world_b.bodies().len(),
            initial_body_count - 1,
            "Scenario B dynamic gate should have been removed at tick 120"
        );
        let debris_below_gate =
            world_b.bodies().iter().filter(|(_, body)| body.user_data >= 300 && body.translation().y < 0.0).count();
        assert!(debris_below_gate > 0, "Scenario B debris should have fallen past the removed gate");
    }
}
