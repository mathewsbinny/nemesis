//! Deterministic 2D uniform navigation grid built from `SpatialProxy` with A* pathfinding.

use std::cmp::Ordering;
use std::collections::{BTreeMap, BinaryHeap};

use nemesis_core::SpatialProxy;
use nemesis_proto::{Aabb, LocomotionDomain, Vec3};

use crate::backend::{NavBackend, NavPath};

/// Deterministic 2D navigation grid derived from a `SpatialProxy`.
#[derive(Clone, Debug)]
pub struct NavGrid2D {
    origin_x: f32,
    origin_y: f32,
    plane_z: f32,
    cell_size: f32,
    width: usize,
    height: usize,
    agent_radius: f32,
    blocked: Vec<bool>,
}

impl NavGrid2D {
    /// Builds a navigation grid covering `bounds` at resolution `cell_size`.
    pub fn from_spatial(
        bounds: Aabb,
        cell_size: f32,
        agent_radius: f32,
        plane_z: f32,
        spatial: &SpatialProxy,
    ) -> Self {
        let width = (((bounds.max.x - bounds.min.x) / cell_size).ceil().max(1.0)) as usize;
        let height = (((bounds.max.y - bounds.min.y) / cell_size).ceil().max(1.0)) as usize;
        let mut grid = Self {
            origin_x: bounds.min.x,
            origin_y: bounds.min.y,
            plane_z,
            cell_size,
            width,
            height,
            agent_radius,
            blocked: vec![false; width * height],
        };
        grid.rebuild_from_spatial(spatial);
        grid
    }

    /// Rebuilds blocked cells from the current `SpatialProxy` obstacles (e.g., after destruction).
    pub fn rebuild_from_spatial(&mut self, spatial: &SpatialProxy) {
        self.blocked.fill(false);
        for y in 0..self.height {
            for x in 0..self.width {
                let center = self.cell_center(x, y);
                let cell_box = Aabb::new(
                    Vec3::new(
                        center.x - self.agent_radius,
                        center.y - self.agent_radius,
                        self.plane_z - 0.5,
                    ),
                    Vec3::new(
                        center.x + self.agent_radius,
                        center.y + self.agent_radius,
                        self.plane_z + 1.5,
                    ),
                );
                let is_blocked = spatial
                    .obstacles()
                    .any(|o| o.blocks_movement && o.bounds.intersects_aabb(cell_box));
                self.blocked[y * self.width + x] = is_blocked;
            }
        }
    }

    #[inline]
    pub fn world_to_cell(&self, pos: Vec3) -> Option<(usize, usize)> {
        let gx = ((pos.x - self.origin_x) / self.cell_size).floor() as isize;
        let gy = ((pos.y - self.origin_y) / self.cell_size).floor() as isize;
        if gx < 0 || gy < 0 {
            return None;
        }
        let (ux, uy) = (gx as usize, gy as usize);
        if ux < self.width && uy < self.height {
            Some((ux, uy))
        } else {
            None
        }
    }

    #[inline]
    pub fn cell_center(&self, x: usize, y: usize) -> Vec3 {
        Vec3::new(
            self.origin_x + (x as f32 + 0.5) * self.cell_size,
            self.origin_y + (y as f32 + 0.5) * self.cell_size,
            self.plane_z,
        )
    }

    #[inline]
    fn is_cell_blocked(&self, x: usize, y: usize) -> bool {
        self.blocked[y * self.width + x]
    }

    fn nearest_walkable_cell(&self, start: (usize, usize)) -> Option<(usize, usize)> {
        if !self.is_cell_blocked(start.0, start.1) {
            return Some(start);
        }
        for radius in 1..=4isize {
            for dy in -radius..=radius {
                for dx in -radius..=radius {
                    let nx = start.0 as isize + dx;
                    let ny = start.1 as isize + dy;
                    if nx >= 0 && ny >= 0 {
                        let (ux, uy) = (nx as usize, ny as usize);
                        if ux < self.width && uy < self.height && !self.is_cell_blocked(ux, uy) {
                            return Some((ux, uy));
                        }
                    }
                }
            }
        }
        None
    }
    /// Deterministic 8-connected A* pathfinder with an optional per-cell extra traversal cost
    /// callback (e.g., learned kill-zone danger or enemy threat influence).
    pub fn find_path_with_cost<F>(
        &self,
        start: Vec3,
        goal: Vec3,
        domain: LocomotionDomain,
        extra_cost: F,
    ) -> Option<NavPath>
    where
        F: Fn(Vec3) -> f32,
    {
        if matches!(
            domain,
            LocomotionDomain::RotaryAir | LocomotionDomain::FixedWingAir
        ) {
            return Some(NavPath {
                waypoints: vec![start, goal],
            });
        }

        let start_cell = self.nearest_walkable_cell(self.world_to_cell(start)?)?;
        let goal_cell = self.nearest_walkable_cell(self.world_to_cell(goal)?)?;

        let start_idx = start_cell.1 * self.width + start_cell.0;
        let goal_idx = goal_cell.1 * self.width + goal_cell.0;

        if start_idx == goal_idx {
            return Some(NavPath {
                waypoints: vec![goal],
            });
        }

        let mut open = BinaryHeap::new();
        let mut g_score: BTreeMap<usize, f32> = BTreeMap::new();
        let mut came_from: BTreeMap<usize, usize> = BTreeMap::new();

        g_score.insert(start_idx, 0.0);
        open.push(OpenNode {
            f_milli: (octile_heuristic(start_cell, goal_cell) * 1000.0) as u64,
            cell_idx: start_idx,
        });

        const DIRS: [(isize, isize, f32); 8] = [
            (1, 0, 1.0),
            (-1, 0, 1.0),
            (0, 1, 1.0),
            (0, -1, 1.0),
            (1, 1, core::f32::consts::SQRT_2),
            (1, -1, core::f32::consts::SQRT_2),
            (-1, 1, core::f32::consts::SQRT_2),
            (-1, -1, core::f32::consts::SQRT_2),
        ];

        while let Some(current) = open.pop() {
            if current.cell_idx == goal_idx {
                let mut rev_cells = Vec::new();
                let mut cur = goal_idx;
                rev_cells.push(cur);
                while let Some(&prev) = came_from.get(&cur) {
                    cur = prev;
                    rev_cells.push(cur);
                }
                rev_cells.reverse();

                let mut waypoints: Vec<Vec3> = rev_cells
                    .into_iter()
                    .skip(1) // Skip start cell center to avoid backtracking on replan.
                    .map(|idx| self.cell_center(idx % self.width, idx / self.width))
                    .collect();
                if let Some(last) = waypoints.last_mut() {
                    *last = goal;
                } else {
                    waypoints.push(goal);
                }
                return Some(NavPath { waypoints });
            }

            let cx = current.cell_idx % self.width;
            let cy = current.cell_idx / self.width;
            let cur_g = g_score.get(&current.cell_idx).copied().unwrap_or(f32::MAX);

            for (dx, dy, step_cost) in DIRS {
                let nx = cx as isize + dx;
                let ny = cy as isize + dy;
                if nx < 0 || ny < 0 {
                    continue;
                }
                let (ux, uy) = (nx as usize, ny as usize);
                if ux >= self.width || uy >= self.height || self.is_cell_blocked(ux, uy) {
                    continue;
                }
                if dx != 0
                    && dy != 0
                    && (self.is_cell_blocked(ux, cy) || self.is_cell_blocked(cx, uy))
                {
                    continue;
                }

                let n_idx = uy * self.width + ux;
                let penalty = extra_cost(self.cell_center(ux, uy)).max(0.0);
                let tentative_g = cur_g + step_cost + penalty;
                if tentative_g < g_score.get(&n_idx).copied().unwrap_or(f32::MAX) {
                    came_from.insert(n_idx, current.cell_idx);
                    g_score.insert(n_idx, tentative_g);
                    let f = tentative_g + octile_heuristic((ux, uy), goal_cell);
                    open.push(OpenNode {
                        f_milli: (f * 1000.0) as u64,
                        cell_idx: n_idx,
                    });
                }
            }
        }

        None
    }
}

#[derive(Copy, Clone, Eq, PartialEq)]
struct OpenNode {
    /// Fixed-point millicost (`f_score * 1000`) for exact deterministic ordering.
    f_milli: u64,
    /// Deterministic tie-breaker (`y * width + x`).
    cell_idx: usize,
}

impl Ord for OpenNode {
    fn cmp(&self, other: &Self) -> Ordering {
        // Reverse for min-heap behavior in `BinaryHeap`.
        other
            .f_milli
            .cmp(&self.f_milli)
            .then_with(|| other.cell_idx.cmp(&self.cell_idx))
    }
}

impl PartialOrd for OpenNode {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl NavBackend for NavGrid2D {
    fn is_traversable(&self, point: Vec3, domain: LocomotionDomain) -> bool {
        if matches!(
            domain,
            LocomotionDomain::RotaryAir | LocomotionDomain::FixedWingAir
        ) {
            return true;
        }
        self.world_to_cell(point)
            .is_some_and(|(x, y)| !self.is_cell_blocked(x, y))
    }

    fn find_path(&self, start: Vec3, goal: Vec3, domain: LocomotionDomain) -> Option<NavPath> {
        self.find_path_with_cost(start, goal, domain, |_| 0.0)
    }
}

fn octile_heuristic(a: (usize, usize), b: (usize, usize)) -> f32 {
    let dx = a.0.abs_diff(b.0) as f32;
    let dy = a.1.abs_diff(b.1) as f32;
    let (min_d, max_d) = if dx < dy { (dx, dy) } else { (dy, dx) };
    (max_d - min_d) + core::f32::consts::SQRT_2 * min_d
}

#[cfg(test)]
mod tests {
    use nemesis_proto::{ObstacleDelta, ObstacleId};

    use super::*;

    #[test]
    fn astar_routes_around_wall_and_uses_shortcut_after_destruction() {
        let mut spatial = SpatialProxy::new();
        spatial.apply_delta(&ObstacleDelta::Upsert {
            id: ObstacleId(1),
            bounds: Aabb::new(Vec3::new(-1.0, -6.0, 0.0), Vec3::new(1.0, 6.0, 3.0)),
            blocks_sight: true,
            blocks_movement: true,
        });

        let bounds = Aabb::new(Vec3::new(-12.0, -12.0, 0.0), Vec3::new(12.0, 12.0, 4.0));
        let mut grid = NavGrid2D::from_spatial(bounds, 1.0, 0.4, 1.0, &spatial);

        let start = Vec3::new(-8.0, 0.0, 1.0);
        let goal = Vec3::new(8.0, 0.0, 1.0);

        let blocked_path = grid.find_path(start, goal, LocomotionDomain::Foot);
        assert!(blocked_path.is_some());
        if let Some(p) = blocked_path {
            // Path must detour around y = +/-6.
            assert!(p.waypoints.iter().any(|w| w.y.abs() >= 5.5));
        }

        // Destroy the wall and rebuild.
        spatial.apply_delta(&ObstacleDelta::Remove(ObstacleId(1)));
        grid.rebuild_from_spatial(&spatial);

        let open_path = grid.find_path(start, goal, LocomotionDomain::Foot);
        assert!(open_path.is_some());
        if let Some(p) = open_path {
            assert!(p.waypoints.iter().all(|w| w.y.abs() <= 1.5));
        }
    }
}
