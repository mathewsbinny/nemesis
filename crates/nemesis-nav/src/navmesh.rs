//! 3D Polygon Navigation Mesh (`NavMesh`) supporting multi-level geometry (bridges, floors),
//! dynamic polygon traversal flags, and deterministic A* pathfinding across portal edges.

use std::cmp::Ordering;
use std::collections::{BTreeMap, BinaryHeap};

use nemesis_proto::{LocomotionDomain, Vec3};

use crate::backend::{NavBackend, NavPath};
use crate::blocking::{AreaBlocks, FENCE_COST, STEEP_SLOPE_COST, WATER_COST};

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
    /// A breachable barrier (a fence, a low wall): walkable at [`FENCE_COST`], and a path across it is marked
    /// `breach_required` (ROADMAP 11.1).
    pub const FENCE: Self = Self(1 << 4);
    /// A slope steep enough to slide on: walkable at [`STEEP_SLOPE_COST`] (ROADMAP 11.1).
    pub const STEEP_SLOPE: Self = Self(1 << 5);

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
    /// Timed runtime blocks (ROADMAP 11.1).
    blocks: AreaBlocks,
}

/// A path with per-waypoint breach metadata (ROADMAP 11.1): `breach_required[i]` is set when the stretch that ends
/// at waypoint `i` crosses a [`PolyFlags::FENCE`] polygon.
#[derive(Clone, PartialEq, Default, Debug)]
pub struct MeshPath {
    pub path: NavPath,
    pub breach_required: Vec<bool>,
}

/// The traversal cost multiplier of a polygon's area for a domain (ROADMAP 11.1): [`FENCE_COST`],
/// [`STEEP_SLOPE_COST`] and, for land domains, [`WATER_COST`] multiply; air ignores area costs.
pub fn area_cost(flags: PolyFlags, domain: LocomotionDomain) -> f32 {
    if matches!(
        domain,
        LocomotionDomain::RotaryAir | LocomotionDomain::FixedWingAir
    ) {
        return 1.0;
    }
    let mut k = 1.0;
    if flags.contains(PolyFlags::FENCE) {
        k *= FENCE_COST;
    }
    if flags.contains(PolyFlags::STEEP_SLOPE) {
        k *= STEEP_SLOPE_COST;
    }
    if flags.contains(PolyFlags::WATER)
        && !matches!(
            domain,
            LocomotionDomain::Naval | LocomotionDomain::Amphibious
        )
    {
        k *= WATER_COST;
    }
    k
}

impl NavMesh {
    pub fn new(vertical_tolerance: f32) -> Self {
        Self {
            polys: BTreeMap::new(),
            vertical_tolerance: vertical_tolerance.max(0.5),
            blocks: AreaBlocks::new(),
        }
    }

    /// Advances the mesh's clock (runtime blocks lapse); true if a block lapsed.
    pub fn set_now(&mut self, now: u64) -> bool {
        self.blocks.set_now(now)
    }

    /// Penalises the ways through a circle (plan) of `radius` metres around `pos` for `duration_ticks` (ROADMAP 11.1):
    /// an unbreakable barrier or a live stuck spot, routed around without rebuilding the mesh.
    pub fn block_area(&mut self, pos: Vec3, radius: f32, duration_ticks: u64) {
        self.blocks.block_area(pos, radius, duration_ticks);
    }

    /// Lifts the blocks centred within `radius` metres of `pos`; returns how many.
    pub fn unblock_area(&mut self, pos: Vec3, radius: f32) -> usize {
        self.blocks.unblock_area(pos, radius)
    }

    /// The runtime blocks.
    pub fn blocks(&self) -> &AreaBlocks {
        &self.blocks
    }

    /// Whether a stretch (plan) passes through a live block. A stretch that starts inside or on a block's rim (an
    /// agent at the block it just set ahead of itself) counts only if it goes deeper, so the way back stays open.
    fn seg_blocked(&self, a: Vec3, b: Vec3) -> bool {
        self.blocks.blocks().iter().any(|blk| {
            let (dx, dy) = (b.x - a.x, b.y - a.y);
            let l2 = dx * dx + dy * dy;
            let k = if l2 > 1e-9 {
                (((blk.center.x - a.x) * dx + (blk.center.y - a.y) * dy) / l2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let (px, py) = (a.x + dx * k - blk.center.x, a.y + dy * k - blk.center.y);
            let closest = (px * px + py * py).sqrt();
            let (ax, ay) = (a.x - blk.center.x, a.y - blk.center.y);
            let from_a = (ax * ax + ay * ay).sqrt();
            closest < blk.radius && (from_a > blk.radius + 0.05 || closest < from_a - 0.25)
        })
    }

    /// A step's cost multiplier: the entered polygon's area cost, times [`crate::BLOCKED_COST`] when the step's way
    /// (from `from` through the portal to the polygon's centroid) passes through a live block.
    fn step_cost(&self, from: Vec3, portal: Vec3, next: &NavPoly, domain: LocomotionDomain) -> f32 {
        let blocked = !self.blocks.is_empty()
            && (self.seg_blocked(from, portal) || self.seg_blocked(portal, next.centroid));
        let k = if blocked {
            crate::blocking::BLOCKED_COST
        } else {
            1.0
        };
        area_cost(next.flags, domain) * k
    }

    /// A path with breach metadata (ROADMAP 11.1; see [`MeshPath`]).
    pub fn find_path_annotated(
        &self,
        start: Vec3,
        goal: Vec3,
        domain: LocomotionDomain,
    ) -> Option<MeshPath> {
        let (path, corridor) = self.search(start, goal, domain)?;
        let fences: Vec<&NavPoly> = corridor
            .iter()
            .filter_map(|id| self.polys.get(id))
            .filter(|p| p.flags.contains(PolyFlags::FENCE))
            .collect();
        let mut prev = start;
        let breach_required = path
            .waypoints
            .iter()
            .map(|&w| {
                let len = Vec3::new(w.x - prev.x, w.y - prev.y, 0.0).length();
                let n = ((len / 0.5).ceil() as usize).max(1);
                let crosses = (0..=n).any(|k| {
                    let q = prev + (w - prev).scale(k as f32 / n as f32);
                    fences
                        .iter()
                        .any(|f| f.contains_point_3d(q, self.vertical_tolerance))
                });
                prev = w;
                crosses
            })
            .collect();
        Some(MeshPath {
            path,
            breach_required,
        })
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

/// Whether a polygon admits a domain (a fence or a steep slope stays walkable at its area cost).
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
        self.search(start, goal, domain).map(|(p, _)| p)
    }
}

impl NavMesh {
    /// A* over the polygons, priced by distance x portal multiplier x the entered polygon's area cost and blocks
    /// (every factor is at least 1, so the straight-line heuristic stays admissible); the path and its corridor.
    fn search(
        &self,
        start: Vec3,
        goal: Vec3,
        domain: LocomotionDomain,
    ) -> Option<(NavPath, Vec<PolyId>)> {
        if matches!(
            domain,
            LocomotionDomain::RotaryAir | LocomotionDomain::FixedWingAir
        ) {
            return Some((
                NavPath {
                    waypoints: vec![start, goal],
                },
                Vec::new(),
            ));
        }

        let start_poly = self.locate_polygon(start, domain)?;
        let goal_poly = self.locate_polygon(goal, domain)?;
        if start_poly == goal_poly {
            return Some((
                NavPath {
                    waypoints: vec![goal],
                },
                vec![start_poly],
            ));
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
                let mut corridor = vec![goal_poly];
                let mut node = goal_poly;
                while let Some(&(prev, left, right)) = came_from.get(&node) {
                    portals.push((left, right));
                    corridor.push(prev);
                    node = prev;
                }
                portals.reverse();
                corridor.reverse();
                let waypoints = funnel_smooth(start, goal, &portals);
                return Some((NavPath { waypoints }, corridor));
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
                // The way out of the start polygon starts at the agent, not at its centroid (a block just ahead
                // of an agent must not price every way out).
                let from = if cur.poly == start_poly {
                    start
                } else {
                    cur_poly.centroid
                };
                let step = cur_poly.centroid.distance(next_poly.centroid)
                    * portal.cost_multiplier
                    * self.step_cost(from, portal.portal_midpoint, next_poly, domain);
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
#[allow(clippy::expect_used)]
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

    fn rect(x0: f32, y0: f32, x1: f32, y1: f32) -> Vec<Vec3> {
        vec![
            Vec3::new(x0, y0, 0.0),
            Vec3::new(x1, y0, 0.0),
            Vec3::new(x1, y1, 0.0),
            Vec3::new(x0, y1, 0.0),
        ]
    }

    /// Two rooms (A west, B east) joined by a short way (M2, y 6-8) and a longer one (M1, y 0-2).
    fn two_ways(short_flags: PolyFlags) -> NavMesh {
        let mut mesh = NavMesh::new(1.5);
        mesh.add_polygon(PolyId(1), rect(0.0, 0.0, 2.0, 10.0), PolyFlags::WALKABLE);
        mesh.add_polygon(PolyId(2), rect(8.0, 0.0, 10.0, 10.0), PolyFlags::WALKABLE);
        mesh.add_polygon(PolyId(3), rect(2.0, 0.0, 8.0, 2.0), PolyFlags::WALKABLE);
        mesh.add_polygon(PolyId(4), rect(2.0, 6.0, 8.0, 8.0), short_flags);
        mesh.connect_portals(PolyId(1), PolyId(3), Vec3::new(2.0, 1.0, 0.0), 1.0);
        mesh.connect_portals(PolyId(3), PolyId(2), Vec3::new(8.0, 1.0, 0.0), 1.0);
        mesh.connect_portals(PolyId(1), PolyId(4), Vec3::new(2.0, 7.0, 0.0), 1.0);
        mesh.connect_portals(PolyId(4), PolyId(2), Vec3::new(8.0, 7.0, 0.0), 1.0);
        mesh
    }

    fn goes_north(p: &NavPath) -> bool {
        p.waypoints.iter().any(|w| w.y > 5.0)
    }

    const A: Vec3 = Vec3::new(1.0, 5.0, 0.0);
    const B: Vec3 = Vec3::new(9.0, 5.0, 0.0);

    #[test]
    fn area_costs_price_fences_slopes_and_water() {
        let foot = LocomotionDomain::Foot;
        assert_eq!(area_cost(PolyFlags::WALKABLE, foot), 1.0);
        assert_eq!(
            area_cost(PolyFlags(PolyFlags::WALKABLE.0 | PolyFlags::FENCE.0), foot),
            FENCE_COST
        );
        assert_eq!(
            area_cost(
                PolyFlags(PolyFlags::WALKABLE.0 | PolyFlags::STEEP_SLOPE.0),
                foot
            ),
            STEEP_SLOPE_COST
        );
        let ford = PolyFlags(PolyFlags::WALKABLE.0 | PolyFlags::WATER.0);
        assert_eq!(area_cost(ford, foot), WATER_COST);
        assert_eq!(area_cost(ford, LocomotionDomain::Naval), 1.0);
        assert_eq!(area_cost(ford, LocomotionDomain::RotaryAir), 1.0);
        // The short way is taken while plain, avoided as a fence (4x), a slope (3x) or a ford (10x).
        assert!(goes_north(
            &two_ways(PolyFlags::WALKABLE)
                .find_path(A, B, foot)
                .expect("path")
        ));
        for f in [PolyFlags::FENCE, PolyFlags::STEEP_SLOPE, PolyFlags::WATER] {
            let mesh = two_ways(PolyFlags(PolyFlags::WALKABLE.0 | f.0));
            let p = mesh.find_path(A, B, foot).expect("path");
            assert!(!goes_north(&p), "{f:?}: {p:?}");
        }
    }

    #[test]
    fn a_path_across_a_fence_is_marked_breach_required() {
        let mut mesh = two_ways(PolyFlags(PolyFlags::WALKABLE.0 | PolyFlags::FENCE.0));
        let around = mesh
            .find_path_annotated(A, B, LocomotionDomain::Foot)
            .expect("path");
        assert_eq!(around.breach_required.len(), around.path.waypoints.len());
        assert!(around.breach_required.iter().all(|b| !b), "{around:?}");
        // With the long way gone, the only way crosses the fence: still routed (a cost, not a wall), and marked.
        mesh.set_polygon_flags(PolyId(3), PolyFlags::DISABLED);
        let through = mesh
            .find_path_annotated(A, B, LocomotionDomain::Foot)
            .expect("path through the fence");
        assert!(goes_north(&through.path));
        assert!(through.breach_required.iter().any(|b| *b), "{through:?}");
    }

    #[test]
    fn runtime_blocks_detour_until_they_lapse() {
        let mut mesh = two_ways(PolyFlags::WALKABLE);
        let foot = LocomotionDomain::Foot;
        mesh.set_now(100);
        mesh.block_area(Vec3::new(5.0, 7.0, 0.0), 1.0, 60);
        assert!(!goes_north(&mesh.find_path(A, B, foot).expect("path")));
        // Still routed when the block covers the only way.
        let mut only = mesh.clone();
        only.set_polygon_flags(PolyId(3), PolyFlags::DISABLED);
        assert!(only.find_path(A, B, foot).is_some());
        // Lapsed, or lifted: the short way again.
        let mut lifted = mesh.clone();
        assert_eq!(lifted.unblock_area(Vec3::new(5.0, 7.0, 0.0), 0.5), 1);
        assert!(goes_north(&lifted.find_path(A, B, foot).expect("path")));
        assert!(mesh.set_now(160));
        assert!(goes_north(&mesh.find_path(A, B, foot).expect("path")));
    }
}
