//! Local path following, obstacle-aware steering, and stuck detection.

use nemesis_proto::Vec3;

use crate::backend::NavPath;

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
