//! Generic kinematic sweep-and-slide motion built on [`crate::CollisionWorld`].

use crate::{
    CollisionWorld, InitialOverlapPolicy, PhysicsError, Pose2, QueryFilter, Shape, SlideConfig, SlideResult, Vec2,
};

/// Move `shape` from `pose` by `motion`, sliding deterministically along blocking surfaces.
///
/// Validates all inputs up front, then runs up to [`SlideConfig::max_iterations`] sweep passes
/// against `world` using [`InitialOverlapPolicy::ReportAtZero`].
///
/// - If a sweep starts already overlapping a matching collider, sliding stops immediately with
///   [`SlideResult::blocked`] set to `true` without teleporting the shape.
/// - On each non-initial hit, the shape advances up to the blocking surface backed off by
///   `min(hit.distance, config.skin_width)` along the travel direction (never stepping backwards),
///   then projects the leftover motion onto the blocking surface tangent.
/// - If leftover motion drops to or below [`SlideConfig::min_step_epsilon`] after a hit, or if
///   iterations finish with remaining motion above [`SlideConfig::min_step_epsilon`],
///   [`SlideResult::blocked`] is set to `true`.
pub fn slide_move(
    world: &CollisionWorld,
    shape: Shape,
    pose: Pose2,
    motion: Vec2,
    filter: QueryFilter,
    config: SlideConfig,
) -> Result<SlideResult, PhysicsError> {
    shape.validate()?;
    pose.validate()?;
    if !motion.is_finite() {
        return Err(PhysicsError::NonFiniteValue);
    }
    config.validate()?;

    let start_translation = pose.translation.canonical_zero();
    let mut current = Pose2::new(start_translation, pose.rotation);
    let mut remaining = motion.canonical_zero();
    let mut hits = Vec::new();
    let mut blocked = false;

    for _ in 0..config.max_iterations {
        if remaining.length() <= config.min_step_epsilon {
            break;
        }

        let hit = world.sweep_first(shape, current, remaining, filter, InitialOverlapPolicy::ReportAtZero)?;
        let Some(hit) = hit else {
            current.translation = (current.translation + remaining).canonical_zero();
            remaining = Vec2::ZERO;
            break;
        };

        hits.push(hit);

        if hit.started_overlapping {
            blocked = true;
            break;
        }

        if let Some(rem_dir) = remaining.try_normalize() {
            let backoff = hit.distance.min(config.skin_width);
            let travel = (hit.distance - backoff).max(0.0);
            if travel > 0.0 {
                current.translation = (current.translation + rem_dir * travel).canonical_zero();
            }
        }

        let mut leftover = remaining * (1.0 - hit.toi);
        let into = leftover.dot(hit.normal);
        if into < 0.0 {
            leftover -= hit.normal * into;
        }
        leftover = leftover.canonical_zero();

        if leftover.length() <= config.min_step_epsilon {
            remaining = Vec2::ZERO;
            blocked = true;
            break;
        }

        remaining = leftover;
    }

    if remaining.length() > config.min_step_epsilon {
        blocked = true;
    }

    let moved = (current.translation - start_translation).canonical_zero();
    Ok(SlideResult { pose: current, moved, hits, blocked })
}
