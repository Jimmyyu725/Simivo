use crate::{
    Cell, InvalidationPolicy, NavError, NavGrid, NavPath, PathOutcome, PathRequest, PlanStatus,
};

/// Reusable search workspace for zero-allocation repeated single-agent queries.
#[derive(Clone, Debug, Default)]
pub struct PathScratch {
    stamp: u32,
    seen: Vec<u32>,
    g_cost: Vec<u64>,
    hops: Vec<u32>,
    next_cell: Vec<u32>,
}

impl PathScratch {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn with_capacity(cell_count: usize) -> Self {
        Self {
            stamp: 0,
            seen: vec![0; cell_count],
            g_cost: vec![u64::MAX; cell_count],
            hops: vec![u32::MAX; cell_count],
            next_cell: vec![u32::MAX; cell_count],
        }
    }
}

/// Deterministic shortest-path query minimizing `(total_cost, hop_count, tie_break)`.
pub fn find_path(
    grid: &NavGrid,
    request: &PathRequest,
    scratch: &mut PathScratch,
) -> Result<PathOutcome, NavError> {
    let _ = (grid, request, scratch);
    todo!("implemented by E02")
}

/// Check whether an existing cached path remains valid under `policy`.
pub fn validate_path(
    grid: &NavGrid,
    current: Cell,
    request: &PathRequest,
    path: Option<&NavPath>,
    next_step_index: usize,
    waited_ticks: u32,
    max_wait_before_replan: Option<u32>,
    policy: InvalidationPolicy,
) -> Result<PlanStatus, NavError> {
    let _ = (grid, current, request, path, next_step_index, waited_ticks, max_wait_before_replan, policy);
    todo!("implemented by E02")
}

/// Validate an existing path and automatically compute a replacement when
/// [`validate_path`] reports [`PlanStatus::NeedsReplan`].
pub fn replan_if_needed(
    grid: &NavGrid,
    current: Cell,
    request: &PathRequest,
    existing: Option<&NavPath>,
    next_step_index: usize,
    waited_ticks: u32,
    max_wait_before_replan: Option<u32>,
    policy: InvalidationPolicy,
    scratch: &mut PathScratch,
) -> Result<(PlanStatus, Option<PathOutcome>), NavError> {
    let _ = (grid, current, request, existing, next_step_index, waited_ticks, max_wait_before_replan, policy, scratch);
    todo!("implemented by E02")
}
