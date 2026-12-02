//! Pluggable navigation backend trait and path smoothing utilities.

use nemesis_core::SpatialProxy;
use nemesis_proto::{LocomotionDomain, Vec3};

/// Ordered sequence of world-space waypoints from start toward goal.
#[derive(Clone, PartialEq, Default, Debug)]
pub struct NavPath {
    pub waypoints: Vec<Vec3>,
}

impl NavPath {
    #[inline]
    pub fn is_empty(&self) -> bool {
        self.waypoints.is_empty()
    }

    #[inline]
    pub fn len(&self) -> usize {
        self.waypoints.len()
    }

    /// Removes redundant intermediate waypoints when direct movement line-of-sight is clear.
    pub fn smooth(&mut self, spatial: &SpatialProxy) {
        if self.waypoints.len() <= 2 {
            return;
        }
        let mut smoothed = Vec::with_capacity(self.waypoints.len());
        let mut anchor = 0usize;
        smoothed.push(self.waypoints[anchor]);

        while anchor + 1 < self.waypoints.len() {
            let mut furthest = anchor + 1;
            for candidate in (anchor + 2)..self.waypoints.len() {
                if spatial
                    .raycast_movement(self.waypoints[anchor], self.waypoints[candidate])
                    .is_none()
                {
                    furthest = candidate;
                } else {
                    break;
                }
            }
            smoothed.push(self.waypoints[furthest]);
            anchor = furthest;
        }

        self.waypoints = smoothed;
    }
}

/// Pluggable navigation backend contract (NavGrid, WaypointGraph, future NavMesh).
pub trait NavBackend {
    /// Returns `true` if `point` is traversable for `domain`.
    fn is_traversable(&self, point: Vec3, domain: LocomotionDomain) -> bool;

    /// Computes a deterministic path from `start` to `goal` for `domain`.
    fn find_path(&self, start: Vec3, goal: Vec3, domain: LocomotionDomain) -> Option<NavPath>;
}
