//! Semantic waypoint graph navigation backend (Omni-bot inspired, with dynamic edge flags).

use std::cmp::Ordering;
use std::collections::{BTreeMap, BinaryHeap};

use nemesis_proto::{LocomotionDomain, Vec3};

use crate::backend::{NavBackend, NavPath};

/// Unique waypoint node identifier.
#[derive(Copy, Clone, Eq, PartialEq, Ord, PartialOrd, Hash, Debug)]
pub struct WaypointId(pub u32);

/// Semantic flags describing traversal requirements on a waypoint or edge.
#[derive(Copy, Clone, Eq, PartialEq, Hash, Default, Debug)]
pub struct WaypointFlags(pub u32);

impl WaypointFlags {
    pub const NONE: Self = Self(0);
    pub const FOOT_ONLY: Self = Self(1 << 0);
    pub const VEHICLE_OK: Self = Self(1 << 1);
    pub const LADDER: Self = Self(1 << 2);
    pub const BLOCKED: Self = Self(1 << 3);

    #[inline]
    pub const fn contains(self, other: Self) -> bool {
        (self.0 & other.0) == other.0
    }
}

/// Directed edge between two waypoints.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct WaypointEdge {
    pub target: WaypointId,
    pub cost_multiplier: f32,
    pub flags: WaypointFlags,
}

/// Waypoint vertex in a `WaypointGraph`.
#[derive(Clone, PartialEq, Debug)]
pub struct WaypointNode {
    pub id: WaypointId,
    pub position: Vec3,
    pub flags: WaypointFlags,
    pub edges: Vec<WaypointEdge>,
}

/// Deterministic waypoint graph supporting semantic traversal flags and A* routing.
#[derive(Clone, Default, Debug)]
pub struct WaypointGraph {
    nodes: BTreeMap<WaypointId, WaypointNode>,
}

impl WaypointGraph {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn add_node(&mut self, id: WaypointId, position: Vec3, flags: WaypointFlags) {
        self.nodes.insert(
            id,
            WaypointNode {
                id,
                position,
                flags,
                edges: Vec::new(),
            },
        );
    }

    pub fn connect_bidirectional(
        &mut self,
        a: WaypointId,
        b: WaypointId,
        cost_multiplier: f32,
        flags: WaypointFlags,
    ) {
        if let Some(na) = self.nodes.get_mut(&a) {
            na.edges.push(WaypointEdge {
                target: b,
                cost_multiplier,
                flags,
            });
        }
        if let Some(nb) = self.nodes.get_mut(&b) {
            nb.edges.push(WaypointEdge {
                target: a,
                cost_multiplier,
                flags,
            });
        }
    }

    fn nearest_node(&self, pos: Vec3, domain: LocomotionDomain) -> Option<WaypointId> {
        let mut best: Option<(WaypointId, f32)> = None;
        for node in self.nodes.values() {
            if !domain_allowed(node.flags, domain) {
                continue;
            }
            let d = node.position.distance_sq(pos);
            let better = match best {
                Some((_, best_d)) => d < best_d,
                None => true,
            };
            if better {
                best = Some((node.id, d));
            }
        }
        best.map(|(id, _)| id)
    }
}

fn domain_allowed(flags: WaypointFlags, domain: LocomotionDomain) -> bool {
    if flags.contains(WaypointFlags::BLOCKED) {
        return false;
    }
    match domain {
        LocomotionDomain::Wheeled | LocomotionDomain::Tracked => {
            !flags.contains(WaypointFlags::FOOT_ONLY) && !flags.contains(WaypointFlags::LADDER)
        }
        _ => true,
    }
}

#[derive(Copy, Clone, Eq, PartialEq)]
struct GraphOpen {
    f_milli: u64,
    id: WaypointId,
}

impl Ord for GraphOpen {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .f_milli
            .cmp(&self.f_milli)
            .then_with(|| other.id.cmp(&self.id))
    }
}

impl PartialOrd for GraphOpen {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl NavBackend for WaypointGraph {
    fn is_traversable(&self, point: Vec3, domain: LocomotionDomain) -> bool {
        self.nearest_node(point, domain).is_some()
    }

    fn find_path(&self, start: Vec3, goal: Vec3, domain: LocomotionDomain) -> Option<NavPath> {
        let start_id = self.nearest_node(start, domain)?;
        let goal_id = self.nearest_node(goal, domain)?;
        let goal_pos = self.nodes.get(&goal_id)?.position;

        let mut open = BinaryHeap::new();
        let mut g_score: BTreeMap<WaypointId, f32> = BTreeMap::new();
        let mut came_from: BTreeMap<WaypointId, WaypointId> = BTreeMap::new();

        g_score.insert(start_id, 0.0);
        let h0 = self.nodes.get(&start_id)?.position.distance(goal_pos);
        open.push(GraphOpen {
            f_milli: (h0 * 1000.0) as u64,
            id: start_id,
        });

        while let Some(cur) = open.pop() {
            if cur.id == goal_id {
                let mut rev = vec![goal_id];
                let mut node = goal_id;
                while let Some(&prev) = came_from.get(&node) {
                    node = prev;
                    rev.push(node);
                }
                rev.reverse();
                let mut waypoints: Vec<Vec3> = rev
                    .into_iter()
                    .filter_map(|id| self.nodes.get(&id).map(|n| n.position))
                    .collect();
                waypoints.push(goal);
                return Some(NavPath { waypoints });
            }

            let Some(cur_node) = self.nodes.get(&cur.id) else {
                continue;
            };
            let cur_g = g_score.get(&cur.id).copied().unwrap_or(f32::MAX);

            for edge in &cur_node.edges {
                if !domain_allowed(edge.flags, domain) {
                    continue;
                }
                let Some(next_node) = self.nodes.get(&edge.target) else {
                    continue;
                };
                if !domain_allowed(next_node.flags, domain) {
                    continue;
                }
                let step = cur_node.position.distance(next_node.position) * edge.cost_multiplier;
                let tentative_g = cur_g + step;
                if tentative_g < g_score.get(&edge.target).copied().unwrap_or(f32::MAX) {
                    came_from.insert(edge.target, cur.id);
                    g_score.insert(edge.target, tentative_g);
                    let f = tentative_g + next_node.position.distance(goal_pos);
                    open.push(GraphOpen {
                        f_milli: (f * 1000.0) as u64,
                        id: edge.target,
                    });
                }
            }
        }

        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn waypoint_graph_respects_vehicle_vs_foot_flags() {
        let mut graph = WaypointGraph::new();
        graph.add_node(WaypointId(1), Vec3::new(0.0, 0.0, 0.0), WaypointFlags::NONE);
        graph.add_node(
            WaypointId(2),
            Vec3::new(5.0, 0.0, 0.0),
            WaypointFlags::LADDER,
        );
        graph.add_node(
            WaypointId(3),
            Vec3::new(5.0, 10.0, 0.0),
            WaypointFlags::VEHICLE_OK,
        );
        graph.add_node(
            WaypointId(4),
            Vec3::new(10.0, 0.0, 0.0),
            WaypointFlags::NONE,
        );

        graph.connect_bidirectional(WaypointId(1), WaypointId(2), 1.0, WaypointFlags::LADDER);
        graph.connect_bidirectional(WaypointId(2), WaypointId(4), 1.0, WaypointFlags::NONE);
        graph.connect_bidirectional(
            WaypointId(1),
            WaypointId(3),
            1.0,
            WaypointFlags::VEHICLE_OK,
        );
        graph.connect_bidirectional(
            WaypointId(3),
            WaypointId(4),
            1.0,
            WaypointFlags::VEHICLE_OK,
        );

        let foot_path = graph.find_path(
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(10.0, 0.0, 0.0),
            LocomotionDomain::Foot,
        );
        let tank_path = graph.find_path(
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(10.0, 0.0, 0.0),
            LocomotionDomain::Tracked,
        );

        assert!(foot_path.is_some());
        assert!(tank_path.is_some());
        if let (Some(fp), Some(tp)) = (foot_path, tank_path) {
            // Foot takes the shorter ladder route (y == 0); tank detours via node 3 (y == 10).
            assert!(fp.waypoints.iter().all(|p| p.y.abs() < 0.1));
            assert!(tp.waypoints.iter().any(|p| (p.y - 10.0).abs() < 0.1));
        }
    }
}
