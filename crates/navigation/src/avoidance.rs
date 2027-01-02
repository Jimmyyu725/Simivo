use crate::{
    AvoidanceAgent, AvoidanceConfig, AvoidanceResult, GridCrowdConfig, GridStepAgent, GridStepDecision, NavError,
    NavGrid,
};

/// Deterministic local crowd avoidance backed by [`simivo_spatial::PointGrid`].
#[derive(Debug, Default)]
pub struct LocalAvoidance;

impl LocalAvoidance {
    /// Compute permutation-invariant integer avoidance velocities and next
    /// positions inside `config.bounds_min..=config.bounds_max`.
    pub fn solve(
        config: &AvoidanceConfig,
        agents: &[AvoidanceAgent],
        out: &mut Vec<AvoidanceResult>,
    ) -> Result<(), NavError> {
        let _ = (config, agents, out);
        todo!("implemented by E04")
    }

    /// Same as [`Self::solve`], plus axis-separated obstacle sliding against `grid`
    /// where each grid cell spans `cell_scale x cell_scale` world units.
    pub fn solve_on_grid(
        config: &AvoidanceConfig,
        grid: &NavGrid,
        cell_scale: u32,
        agents: &[AvoidanceAgent],
        out: &mut Vec<AvoidanceResult>,
    ) -> Result<(), NavError> {
        let _ = (config, grid, cell_scale, agents, out);
        todo!("implemented by E04")
    }
}

/// Resolve discrete tile-step contention, opposing corridor passing,
/// anti-oscillation, and occupied-goal settling deterministically.
pub fn resolve_grid_crowd(
    grid: &NavGrid,
    config: &GridCrowdConfig,
    agents: &[GridStepAgent],
    out: &mut Vec<GridStepDecision>,
) -> Result<(), NavError> {
    let _ = (grid, config, agents, out);
    todo!("implemented by E04")
}
