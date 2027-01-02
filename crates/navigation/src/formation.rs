use crate::{
    AgentFootprint, Cell, GroupAgentOrigin, GroupSlotAssignment, NavError, NavGrid, TieBreak, Topology,
};

/// Deterministically assign distinct, reachable, passable destination slots near
/// `center` for a group of agents. Invariant to the input order of `origins`;
/// boxed-in agents fall back to their original cell with `reachable = false`.
pub fn assign_group_slots(
    grid: &NavGrid,
    center: Cell,
    origins: &[GroupAgentOrigin],
    topology: Topology,
    agent_footprint: AgentFootprint,
    tie_break: TieBreak,
) -> Result<Vec<GroupSlotAssignment>, NavError> {
    let _ = (grid, center, origins, topology, agent_footprint, tie_break);
    todo!("implemented by E05")
}
