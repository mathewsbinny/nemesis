//! Local path following, anti-clumping separation steering, and stuck detection.

use nemesis_proto::Vec3;

use crate::backend::NavPath;

/// Computes a deterministic horizontal separation vector pushing `self_pos` away from nearby
/// `neighbors` within `min_separation` meters (prevents squadmates clumping in corridors).
pub fn compute_separation(self_pos: Vec3, neighbors: &[Vec3], min_separation: f32) -> Vec3 {
    if min_separation <= 1e-4 {
        return Vec3::ZERO;
    }
    let mut push = Vec3::ZERO;
    for &other in neighbors {
        let delta = Vec3::new(self_pos.x - other.x, self_pos.y - other.y, 0.0);
        let dist = delta.length();
        if dist > 1e-4 && dist < min_separation {
            let strength = (min_separation - dist) / min_separation;
            push = push + delta.scale(strength / dist);
        }
    }
    push.normalize_or_zero()
}

/// Blends desired path-following direction with local separation force.
pub fn blend_steering(path_dir: Vec3, separation: Vec3, separation_weight: f32) -> Vec3 {
    let w = separation_weight.clamp(0.0, 1.0);
    (path_dir.scale(1.0 - w) + separation.scale(w)).normalize_or_zero()
}

/// Tracks progress along a `NavPath` and detects when an agent is stuck.
#[derive(Clone, Debug)]
pub struct PathFollower {
    path: NavPath,
    cursor: usize,
    arrival_radius: f32,
    last_progress_pos: Option<Vec3>,
    stuck_ticks: u32,
    stuck_threshold_ticks: u32,
}

impl PathFollower {
    pub fn new(arrival_radius: f32, stuck_threshold_ticks: u32) -> Self {
        Self {
            path: NavPath::default(),
            cursor: 0,
            arrival_radius,
            last_progress_pos: None,
            stuck_ticks: 0,
            stuck_threshold_ticks,
        }
    }

    pub fn set_path(&mut self, path: NavPath) {
        self.path = path;
        self.cursor = 0;
        self.stuck_ticks = 0;
        self.last_progress_pos = None;
    }

    pub fn clear(&mut self) {
        self.path.waypoints.clear();
        self.cursor = 0;
        self.stuck_ticks = 0;
        self.last_progress_pos = None;
    }

    #[inline]
    pub fn has_active_path(&self) -> bool {
        self.cursor < self.path.waypoints.len()
    }

    #[inline]
    pub fn remaining_waypoints(&self) -> usize {
        self.path.waypoints.len().saturating_sub(self.cursor)
    }

    #[inline]
    pub fn is_stuck(&self) -> bool {
        self.stuck_ticks >= self.stuck_threshold_ticks
    }

    /// Computes normalized steering direction toward the current waypoint and advances cursor.
    /// Returns `None` once the final waypoint has been reached.
    pub fn steer(&mut self, current_pos: Vec3) -> Option<Vec3> {
        while self.cursor < self.path.waypoints.len() {
            let target = self.path.waypoints[self.cursor];
            let delta = Vec3::new(target.x - current_pos.x, target.y - current_pos.y, 0.0);
            if delta.length() <= self.arrival_radius {
                self.cursor += 1;
                self.stuck_ticks = 0;
                self.last_progress_pos = Some(current_pos);
            } else {
                // Stuck detection: check if agent moved meaningfully since last tick.
                if let Some(prev) = self.last_progress_pos {
                    if current_pos.distance(prev) < 0.02 {
                        self.stuck_ticks += 1;
                    } else {
                        self.stuck_ticks = 0;
                        self.last_progress_pos = Some(current_pos);
                    }
                } else {
                    self.last_progress_pos = Some(current_pos);
                }
                return Some(delta.normalize_or_zero());
            }
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn separation_pushes_clumped_agents_apart() {
        let a = Vec3::new(0.0, 0.0, 1.0);
        let b = Vec3::new(0.5, 0.0, 1.0);
        let sep = compute_separation(a, &[b], 2.0);
        assert!(
            sep.x < -0.9,
            "expected separation away from +X neighbor; got {sep:?}"
        );
    }
}
