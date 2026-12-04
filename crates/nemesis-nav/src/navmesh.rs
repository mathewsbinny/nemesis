//! 3D Polygon Navigation Mesh (`NavMesh`) supporting multi-level geometry (bridges, floors),
//! dynamic polygon traversal flags, and deterministic A* pathfinding across portal edges.

use std::cmp::Ordering;
use std::collections::{BTreeMap, BinaryHeap};

use nemesis_proto::{LocomotionDomain, Vec3};

use crate::backend::{NavBackend, NavPath};

/// Unique polygon identifier inside a `NavMesh`.
#[derive(Copy, Clone, Eq, PartialEq, Ord, PartialOrd, Hash, Debug)]
pub struct PolyId(pub u32);

/// Semantic flags attached to a navmesh polygon (supports dynamic destruction / area costs).
#[derive(Copy, Clone, Eq, PartialEq, Hash, Default, Debug)]
pub struct PolyFlags(pub u32);

impl PolyFlags {
    pub const WALKABLE: Self = Self(1 << 0);
    pub const VEHICLE_OK: Self = Self(1 << 1);
    pub const WATER: Self = Self(1 << 2);
    pub const DISABLED: Self = Self(1 << 3);

    #[inline]
    pub const fn contains(self, other: Self) -> bool {
        (self.0 & other.0) == other.0
    }
}

/// Shared portal edge connecting two adjacent polygons.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct PolyPortal {
    pub neighbor: PolyId,
    pub portal_left: Vec3,
    pub portal_right: Vec3,
    pub portal_midpoint: Vec3,
    pub cost_multiplier: f32,
}

/// Convex 3D polygon in a `NavMesh` (vertices ordered CCW in XY plane, Z interpolated via centroid).
#[derive(Clone, PartialEq, Debug)]
pub struct NavPoly {
    pub id: PolyId,
    pub vertices: Vec<Vec3>,
    pub centroid: Vec3,
    pub min_z: f32,
    pub max_z: f32,
    pub flags: PolyFlags,
    pub portals: Vec<PolyPortal>,
}

impl NavPoly {
    /// Point-in-convex-polygon test in XY with vertical Z tolerance (supports overlapping floors).
    pub fn contains_point_3d(&self, p: Vec3, vertical_tolerance: f32) -> bool {
        if p.z < self.min_z - vertical_tolerance || p.z > self.max_z + vertical_tolerance {
            return false;
        }
        let n = self.vertices.len();
        if n < 3 {
            return false;
        }
        let mut pos_sign = 0usize;
        let mut neg_sign = 0usize;
        for i in 0..n {
            let a = self.vertices[i];
            let b = self.vertices[(i + 1) % n];
            let cross = (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
            if cross > 1e-5 {
                pos_sign += 1;
            } else if cross < -1e-5 {
                neg_sign += 1;
            }
            if pos_sign > 0 && neg_sign > 0 {
                return false;
            }
        }
        true
    }
}

/// Engine-agnostic 3D Polygon Navigation Mesh implementing `NavBackend`.
#[derive(Clone, Default, Debug)]
pub struct NavMesh {
    polys: BTreeMap<PolyId, NavPoly>,
    vertical_tolerance: f32,
}

impl NavMesh {
    pub fn new(vertical_tolerance: f32) -> Self {
        Self {
            polys: BTreeMap::new(),
            vertical_tolerance: vertical_tolerance.max(0.5),
        }
    }

    /// Adds a convex polygon to the navmesh.
    pub fn add_polygon(&mut self, id: PolyId, vertices: Vec<Vec3>, flags: PolyFlags) {
        if vertices.len() < 3 {
            return;
        }
        let mut sum = Vec3::ZERO;
        let mut min_z = f32::MAX;
        let mut max_z = f32::MIN;
        for &v in &vertices {
            sum = sum + v;
            min_z = min_z.min(v.z);
            max_z = max_z.max(v.z);
        }
        let centroid = sum.scale(1.0 / (vertices.len() as f32));
        self.polys.insert(
            id,
            NavPoly {
                id,
                vertices,
                centroid,
                min_z,
                max_z,
                flags,
                portals: Vec::new(),
            },
        );
    }

    /// Connects two polygons bidirectionally across an explicit portal edge `(left, right)`
    /// for optimal funnel/string-pulling smoothing.
    pub fn connect_portal_edge(
        &mut self,
        a: PolyId,
        b: PolyId,
        left: Vec3,
        right: Vec3,
        cost_multiplier: f32,
    ) {
        let mid = (left + right).scale(0.5);
        let mult = cost_multiplier.max(0.1);
        if let Some(pa) = self.polys.get_mut(&a) {
            pa.portals.push(PolyPortal {
                neighbor: b,
                portal_left: left,
                portal_right: right,
                portal_midpoint: mid,
                cost_multiplier: mult,
            });
        }
        if let Some(pb) = self.polys.get_mut(&b) {
            pb.portals.push(PolyPortal {
                neighbor: a,
                portal_left: right,
                portal_right: left,
                portal_midpoint: mid,
                cost_multiplier: mult,
            });
        }
    }

    /// Connects two polygons bidirectionally across a shared portal midpoint.
    pub fn connect_portals(
        &mut self,
        a: PolyId,
        b: PolyId,
        portal_midpoint: Vec3,
        cost_multiplier: f32,
    ) {
        self.connect_portal_edge(a, b, portal_midpoint, portal_midpoint, cost_multiplier);
    }

    /// Dynamically updates polygon flags (e.g., disabling a destroyed bridge polygon).
    pub fn set_polygon_flags(&mut self, id: PolyId, flags: PolyFlags) {
        if let Some(p) = self.polys.get_mut(&id) {
            p.flags = flags;
        }
    }

    /// Finds the polygon containing `point` with the closest vertical Z match (handles stacked floors).
    pub fn locate_polygon(&self, point: Vec3, domain: LocomotionDomain) -> Option<PolyId> {
        let mut best: Option<(PolyId, f32)> = None;
        for poly in self.polys.values() {
            if !poly_allows_domain(poly.flags, domain) {
                continue;
            }
            if poly.contains_point_3d(point, self.vertical_tolerance) {
                let dz = (poly.centroid.z - point.z).abs();
                let better = match best {
                    Some((_, best_dz)) => dz < best_dz,
                    None => true,
                };
                if better {
                    best = Some((poly.id, dz));
                }
            }
        }
        best.map(|(id, _)| id)
    }
}

fn poly_allows_domain(flags: PolyFlags, domain: LocomotionDomain) -> bool {
    if flags.contains(PolyFlags::DISABLED) {
        return false;
    }
    match domain {
        LocomotionDomain::Foot => flags.contains(PolyFlags::WALKABLE),
        LocomotionDomain::Wheeled | LocomotionDomain::Tracked => {
            flags.contains(PolyFlags::VEHICLE_OK)
        }
        LocomotionDomain::Naval => flags.contains(PolyFlags::WATER),
        LocomotionDomain::Amphibious => {
            flags.contains(PolyFlags::VEHICLE_OK) || flags.contains(PolyFlags::WATER)
        }
        LocomotionDomain::RotaryAir | LocomotionDomain::FixedWingAir => true,
        LocomotionDomain::Stationary => false,
    }
}

#[derive(Copy, Clone, Eq, PartialEq)]
struct MeshOpen {
    f_milli: u64,
    poly: PolyId,
}

impl Ord for MeshOpen {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .f_milli
            .cmp(&self.f_milli)
            .then_with(|| other.poly.cmp(&self.poly))
    }
}

impl PartialOrd for MeshOpen {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl NavBackend for NavMesh {
    fn is_traversable(&self, point: Vec3, domain: LocomotionDomain) -> bool {
        if matches!(
            domain,
            LocomotionDomain::RotaryAir | LocomotionDomain::FixedWingAir
        ) {
            return true;
        }
        self.locate_polygon(point, domain).is_some()
    }

    fn find_path(&self, start: Vec3, goal: Vec3, domain: LocomotionDomain) -> Option<NavPath> {
        if matches!(
            domain,
            LocomotionDomain::RotaryAir | LocomotionDomain::FixedWingAir
        ) {
            return Some(NavPath {
                waypoints: vec![start, goal],
            });
        }

        let start_poly = self.locate_polygon(start, domain)?;
        let goal_poly = self.locate_polygon(goal, domain)?;
        if start_poly == goal_poly {
            return Some(NavPath {
                waypoints: vec![goal],
            });
        }

        let mut open = BinaryHeap::new();
        let mut g_score: BTreeMap<PolyId, f32> = BTreeMap::new();
        let mut came_from: BTreeMap<PolyId, (PolyId, Vec3, Vec3)> = BTreeMap::new();

        g_score.insert(start_poly, 0.0);
        open.push(MeshOpen {
            f_milli: (start.distance(goal) * 1000.0) as u64,
            poly: start_poly,
        });

        while let Some(cur) = open.pop() {
            if cur.poly == goal_poly {
                let mut portals: Vec<(Vec3, Vec3)> = Vec::new();
                let mut node = goal_poly;
                while let Some(&(prev, left, right)) = came_from.get(&node) {
                    portals.push((left, right));
                    node = prev;
                }
                portals.reverse();
                let waypoints = funnel_smooth(start, goal, &portals);
                return Some(NavPath { waypoints });
            }

            let Some(cur_poly) = self.polys.get(&cur.poly) else {
                continue;
            };
            let cur_g = g_score.get(&cur.poly).copied().unwrap_or(f32::MAX);

            for portal in &cur_poly.portals {
                let Some(next_poly) = self.polys.get(&portal.neighbor) else {
                    continue;
                };
                if !poly_allows_domain(next_poly.flags, domain) {
                    continue;
                }
                let step = cur_poly.centroid.distance(next_poly.centroid) * portal.cost_multiplier;
                let tentative_g = cur_g + step;
                if tentative_g < g_score.get(&portal.neighbor).copied().unwrap_or(f32::MAX) {
                    came_from.insert(
                        portal.neighbor,
                        (cur.poly, portal.portal_left, portal.portal_right),
                    );
                    g_score.insert(portal.neighbor, tentative_g);
                    let f = tentative_g + next_poly.centroid.distance(goal);
                    open.push(MeshOpen {
                        f_milli: (f * 1000.0) as u64,
                        poly: portal.neighbor,
                    });
                }
            }
        }

        None
    }
}

/// 2D/3D Simple Stupid Funnel Algorithm (portal string-pulling) eliminating polygon-midpoint
/// zigzagging across multi-polygon corridors.
fn funnel_smooth(start: Vec3, goal: Vec3, portals: &[(Vec3, Vec3)]) -> Vec<Vec3> {
    if portals.is_empty() {
        return vec![goal];
    }

    let mut full_portals = Vec::with_capacity(portals.len() + 1);
    full_portals.extend_from_slice(portals);
    full_portals.push((goal, goal));

    let mut path = Vec::new();
    let mut apex = start;
    let mut left = start;
    let mut right = start;
    let mut left_idx = 0usize;
    let mut right_idx = 0usize;

    let mut i = 0usize;
    while i < full_portals.len() {
        let (p_left, p_right) = full_portals[i];

        // Update right vertex.
        if tri_area_2d(apex, right, p_right) <= 0.0 {
            if apex.distance_sq(right) < 1e-8 || tri_area_2d(apex, left, p_right) > 0.0 {
                right = p_right;
                right_idx = i;
            } else {
                // Right crossed over left -> commit left as new apex.
                if path
                    .last()
                    .is_none_or(|p: &Vec3| p.distance_sq(left) > 1e-6)
                {
                    path.push(left);
                }
                let apex_idx = left_idx;
                apex = left;
                right = apex;
                left_idx = apex_idx;
                right_idx = apex_idx;
                i = apex_idx + 1;
                continue;
            }
        }

        // Update left vertex.
        if tri_area_2d(apex, left, p_left) >= 0.0 {
            if apex.distance_sq(left) < 1e-8 || tri_area_2d(apex, right, p_left) < 0.0 {
                left = p_left;
                left_idx = i;
            } else {
                // Left crossed over right -> commit right as new apex.
                if path
                    .last()
                    .is_none_or(|p: &Vec3| p.distance_sq(right) > 1e-6)
                {
                    path.push(right);
                }
                let apex_idx = right_idx;
                apex = right;
                left = apex;
                left_idx = apex_idx;
                right_idx = apex_idx;
                i = apex_idx + 1;
                continue;
            }
        }

        i += 1;
    }

    if path
        .last()
        .is_none_or(|p: &Vec3| p.distance_sq(goal) > 1e-6)
    {
        path.push(goal);
    }
    path
}

#[inline]
fn tri_area_2d(a: Vec3, b: Vec3, c: Vec3) -> f32 {
    (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn navmesh_handles_overlapping_3d_bridge_and_destruction() {
        let mut mesh = NavMesh::new(1.5);
        let walk_and_veh = PolyFlags(PolyFlags::WALKABLE.0 | PolyFlags::VEHICLE_OK.0);

        // Ground floor (z = 0): West -> Underpass -> East
        mesh.add_polygon(
            PolyId(1),
            vec![
                Vec3::new(-10.0, -4.0, 0.0),
                Vec3::new(-2.0, -4.0, 0.0),
                Vec3::new(-2.0, 4.0, 0.0),
                Vec3::new(-10.0, 4.0, 0.0),
            ],
            walk_and_veh,
        );
        mesh.add_polygon(
            PolyId(2),
            vec![
                Vec3::new(-2.0, -4.0, 0.0),
                Vec3::new(2.0, -4.0, 0.0),
                Vec3::new(2.0, 4.0, 0.0),
                Vec3::new(-2.0, 4.0, 0.0),
            ],
            walk_and_veh,
        );
        mesh.add_polygon(
            PolyId(3),
            vec![
                Vec3::new(2.0, -4.0, 0.0),
                Vec3::new(10.0, -4.0, 0.0),
                Vec3::new(10.0, 4.0, 0.0),
                Vec3::new(2.0, 4.0, 0.0),
            ],
            walk_and_veh,
        );
        mesh.connect_portals(PolyId(1), PolyId(2), Vec3::new(-2.0, 0.0, 0.0), 1.0);
        mesh.connect_portals(PolyId(2), PolyId(3), Vec3::new(2.0, 0.0, 0.0), 1.0);

        // Elevated bridge directly above Underpass at z = 6.0 (overlapping XY!)
        mesh.add_polygon(
            PolyId(10),
            vec![
                Vec3::new(-2.0, -4.0, 6.0),
                Vec3::new(2.0, -4.0, 6.0),
                Vec3::new(2.0, 4.0, 6.0),
                Vec3::new(-2.0, 4.0, 6.0),
            ],
            walk_and_veh,
        );

        // Locate correctly distinguishes z=0 underpass from z=6 bridge!
        assert_eq!(
            mesh.locate_polygon(Vec3::new(0.0, 0.0, 0.2), LocomotionDomain::Foot),
            Some(PolyId(2))
        );
        assert_eq!(
            mesh.locate_polygon(Vec3::new(0.0, 0.0, 6.1), LocomotionDomain::Foot),
            Some(PolyId(10))
        );

        // Path across ground succeeds, then fails cleanly when PolyId(2) is disabled (destroyed).
        let path = mesh.find_path(
            Vec3::new(-8.0, 0.0, 0.0),
            Vec3::new(8.0, 0.0, 0.0),
            LocomotionDomain::Tracked,
        );
        assert!(path.is_some());

        mesh.set_polygon_flags(PolyId(2), PolyFlags::DISABLED);
        let blocked = mesh.find_path(
            Vec3::new(-8.0, 0.0, 0.0),
            Vec3::new(8.0, 0.0, 0.0),
            LocomotionDomain::Tracked,
        );
        assert!(blocked.is_none());
    }
}
