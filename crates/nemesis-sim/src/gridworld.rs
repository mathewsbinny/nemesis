//! A synthetic [`NavWorld`] for the proof harness (round NM-AAA-5): a grid of floor cells with walls, destructible
//! parts, low ceilings, raised floors and vehicle clearance, which plans, checks, refines and releases plans the way
//! causeway's bridge does, so the bot code runs against the whole NavWorld contract without EA data.
//!
//! It is a fixture, not a navigation backend: a plain A* over 8-connected cells, plans with one foot leg, or a foot
//! leg to a vehicle and a drive (multimodal boarding), cover beside walls, sight over wall tops. What it models on
//! purpose, because past bot bugs lived there:
//! - destruction: a part's cells open (a wall breached) or close (rubble) on `PartState` / `ObjectCollapsed`, the
//!   world's version moves, and [`NavWorld::check_plan`] fails only the plans whose cells changed (per tile
//!   revisions, as causeway's `VersionStamp`), or every plan ([`CheckMode::AnyChange`]);
//! - vehicle clearance: ground vehicles plan on cells at least [`GridWorld::ground_clearance_m`] from a wall; set it
//!   to a jeep's half width and a tank's route squeezes through gaps its hull does not fit (VEH-0 cause 4);
//! - postures: [`NavWorld::posture_at`] from per-cell ceilings;
//! - islands: a raised floor more than a step above its neighbours is not joined to them;
//! - the planner's own work limit, answered as `NoPath` (review BP1 S1).
//!
//! Counters ([`GridCounters`]) are shared through an `Rc`, so a scenario reads them after it gave the world to the
//! agents' manager.

use std::cell::{Cell, RefCell};
use std::collections::{BTreeMap, BTreeSet, BinaryHeap};
use std::rc::Rc;

use nemesis_nav::{
    CostOverlay, LegMode, LegTransition, LegWaypoint, NavCaps, NavChange, NavCover, NavCoverQuery,
    NavEvent, NavLeg, NavPath, NavPlan, NavPlanRequest, NavPosture, NavStart, NavVehicleState,
    NavWorld, PlanError, PlanId, ReplanReason, SeatRole,
};
use nemesis_proto::{Aabb, EntityId, LocomotionDomain, Tick, Vec3};

/// Cells per tile side for plan checks.
const TILE: usize = 8;

/// What a destroyed part does to its cells.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub enum PartEffect {
    /// A wall: blocks while intact, open once destroyed (a breach).
    Breaks,
    /// A floor or anything that falls into the way: open while intact, rubble once destroyed.
    Collapses,
}

/// A destructible part's key: (object, part).
pub type PartKey = (u32, u16);

#[derive(Copy, Clone, PartialEq, Debug)]
struct GridCell {
    /// The floor's height.
    floor: f32,
    /// A wall standing this high over the floor (0: none).
    wall_h: f32,
    /// The part the wall (or the floor) belongs to.
    part: Option<PartKey>,
    ceiling: NavPosture,
    /// Water: not walkable, boats only.
    water: bool,
}

#[derive(Copy, Clone, PartialEq, Debug)]
struct PartState {
    effect: PartEffect,
    intact: bool,
}

/// How [`GridWorld::check_plan`] judges a world change.
#[derive(Copy, Clone, Eq, PartialEq, Default, Debug)]
pub enum CheckMode {
    /// Only plans whose tiles changed fail (causeway's per-tile stamp).
    #[default]
    Touched,
    /// Every plan made before the change fails.
    AnyChange,
}

/// The world's counters (shared with the scenario).
#[derive(Debug, Default)]
pub struct GridCounters {
    pub plans: Cell<u32>,
    pub no_path: Cell<u32>,
    pub off_mesh: Cell<u32>,
    pub searches: Cell<u32>,
    pub expansions: Cell<u64>,
    pub checks: Cell<u32>,
    pub checks_failed: Cell<u32>,
    pub events: Cell<u32>,
    pub parts_destroyed: Cell<u32>,
    pub boardings_planned: Cell<u32>,
    /// Plans put off by the per-tick budget (`WorkLimit`).
    pub deferred: Cell<u32>,
}

fn bump(c: &Cell<u32>) {
    c.set(c.get().wrapping_add(1));
}

#[derive(Clone, Debug)]
struct HeldPlan {
    entity: EntityId,
    tiles: BTreeSet<usize>,
    made_version: u64,
    legs: Vec<NavLeg>,
    seat: Option<(EntityId, u8)>,
}

/// The synthetic navigation world.
#[derive(Debug)]
pub struct GridWorld {
    origin: [f32; 2],
    cell: f32,
    nx: usize,
    ny: usize,
    cells: Vec<GridCell>,
    parts: BTreeMap<PartKey, PartState>,
    blockers: BTreeMap<u32, (Vec3, f32)>,
    version: u64,
    tile_rev: Vec<u64>,
    plans: BTreeMap<PlanId, HeldPlan>,
    next_plan: u32,
    vehicles: BTreeMap<EntityId, NavVehicleState>,
    occupants: BTreeMap<(EntityId, u8), EntityId>,
    reservations: BTreeMap<(EntityId, u8), EntityId>,
    /// Seats per vehicle the world plans boardings for (seat 0 drives).
    seat_count: BTreeMap<EntityId, u8>,
    pub check_mode: CheckMode,
    /// Foot clearance from a wall, metres (cells nearer are not walkable).
    pub foot_clearance_m: f32,
    /// Ground-vehicle clearance from a wall, metres.
    pub ground_clearance_m: f32,
    /// The highest step between neighbouring floors, metres.
    pub max_step_m: f32,
    /// A plan boards a friendly vehicle only for a goal at least this far (BFBC2 ruling: 250 m) ...
    pub board_min_m: f32,
    /// ... and a vehicle within this walk.
    pub board_reach_m: f32,
    /// Cells a search may expand before it gives up (`NoPath`, as causeway's own limit; review BP1 S1).
    pub max_expansions: u64,
    /// How far `nearest` snaps a start or goal onto a walkable cell, metres.
    pub snap_m: f32,
    /// Plans answered per tick before the rest are put off with `WorkLimit` (causeway's plan budget; `None`: no
    /// budget).
    pub plan_budget_per_tick: Option<u32>,
    budget_tick: u64,
    budget_used: u32,
    pub counters: Rc<GridCounters>,
    /// Build edits (walls, floors, water) so far: part of the regions' cache key.
    edits: u64,
    /// Per mode: its free cells and their connected regions at one world state (searches use the mask, and a goal
    /// in another region than the start is `NoPath` without a search: an islet answers at once, as causeway's
    /// island test does).
    regions: RefCell<BTreeMap<u8, Rc<Regions>>>,
}

/// One mode's free cells and connected regions, and the world state they were taken at.
#[derive(Debug)]
struct Regions {
    key: (u64, u64, u32, u32, u32),
    free: Vec<bool>,
    label: Vec<u32>,
}

impl GridWorld {
    /// An open grid `nx x ny` cells of `cell` metres from `origin`, floor at `floor_z`.
    pub fn open(origin: [f32; 2], cell: f32, nx: usize, ny: usize, floor_z: f32) -> Self {
        let n = nx * ny;
        let tiles = nx.div_ceil(TILE) * ny.div_ceil(TILE);
        Self {
            origin,
            cell,
            nx,
            ny,
            cells: vec![
                GridCell {
                    floor: floor_z,
                    wall_h: 0.0,
                    part: None,
                    ceiling: NavPosture::Stand,
                    water: false,
                };
                n
            ],
            parts: BTreeMap::new(),
            blockers: BTreeMap::new(),
            version: 1,
            tile_rev: vec![0; tiles],
            plans: BTreeMap::new(),
            next_plan: 1,
            vehicles: BTreeMap::new(),
            occupants: BTreeMap::new(),
            reservations: BTreeMap::new(),
            seat_count: BTreeMap::new(),
            check_mode: CheckMode::Touched,
            foot_clearance_m: 0.0,
            ground_clearance_m: 1.9,
            max_step_m: 0.6,
            board_min_m: 250.0,
            board_reach_m: 80.0,
            max_expansions: 400_000,
            snap_m: 3.0,
            plan_budget_per_tick: None,
            budget_tick: 0,
            budget_used: 0,
            counters: Rc::new(GridCounters::default()),
            edits: 0,
            regions: RefCell::new(BTreeMap::new()),
        }
    }

    /// The shared counters.
    pub fn counters(&self) -> Rc<GridCounters> {
        Rc::clone(&self.counters)
    }

    fn cells_in(&self, area: Aabb) -> Vec<usize> {
        let mut out = Vec::new();
        let lo =
            |v: f32, o: f32, n: usize| (((v - o) / self.cell).floor().max(0.0) as usize).min(n);
        let hi =
            |v: f32, o: f32, n: usize| (((v - o) / self.cell).ceil().max(0.0) as usize + 1).min(n);
        let (x0, x1) = (
            lo(area.min.x, self.origin[0], self.nx),
            hi(area.max.x, self.origin[0], self.nx),
        );
        let (y0, y1) = (
            lo(area.min.y, self.origin[1], self.ny),
            hi(area.max.y, self.origin[1], self.ny),
        );
        for y in y0..y1 {
            for x in x0..x1 {
                // Every cell the area overlaps (a wall thinner than a cell still fills one).
                let (cx, cy) = self.center_xy(x, y);
                let h = self.cell * 0.5;
                if cx - h < area.max.x
                    && cx + h > area.min.x
                    && cy - h < area.max.y
                    && cy + h > area.min.y
                {
                    out.push(y * self.nx + x);
                }
            }
        }
        out
    }

    /// A wall over `area` (plan), `height` metres over the floor, optionally a destructible part.
    pub fn add_wall(&mut self, area: Aabb, height: f32, part: Option<(PartKey, PartEffect)>) {
        self.edits += 1;
        if let Some((k, effect)) = part {
            self.parts.insert(
                k,
                PartState {
                    effect,
                    intact: true,
                },
            );
        }
        for i in self.cells_in(area) {
            let c = &mut self.cells[i];
            match part {
                Some((k, PartEffect::Collapses)) => c.part = Some(k),
                Some((k, PartEffect::Breaks)) => {
                    c.part = Some(k);
                    c.wall_h = height;
                }
                None => c.wall_h = height,
            }
        }
    }

    /// A low ceiling over `area`.
    pub fn add_ceiling(&mut self, area: Aabb, posture: NavPosture) {
        for i in self.cells_in(area) {
            self.cells[i].ceiling = posture;
        }
    }

    /// The floor over `area` at `z` (a platform, a storey, a pit).
    pub fn set_floor(&mut self, area: Aabb, z: f32) {
        self.edits += 1;
        for i in self.cells_in(area) {
            self.cells[i].floor = z;
        }
    }

    /// Water over `area`.
    pub fn add_water(&mut self, area: Aabb) {
        self.edits += 1;
        for i in self.cells_in(area) {
            self.cells[i].water = true;
        }
    }

    /// The vehicles the world may plan boardings for, with their seat counts.
    pub fn register_vehicle(&mut self, vehicle: EntityId, seats: u8) {
        self.seat_count.insert(vehicle, seats);
    }

    /// The world's version (moves on every change).
    pub fn version_now(&self) -> u64 {
        self.version
    }

    fn center_xy(&self, x: usize, y: usize) -> (f32, f32) {
        (
            self.origin[0] + (x as f32 + 0.5) * self.cell,
            self.origin[1] + (y as f32 + 0.5) * self.cell,
        )
    }

    fn center(&self, i: usize) -> Vec3 {
        let (x, y) = self.center_xy(i % self.nx, i / self.nx);
        Vec3::new(x, y, self.cells[i].floor)
    }

    fn index_of(&self, p: Vec3) -> Option<usize> {
        let fx = ((p.x - self.origin[0]) / self.cell).floor();
        let fy = ((p.y - self.origin[1]) / self.cell).floor();
        if fx < 0.0 || fy < 0.0 {
            return None;
        }
        let (x, y) = (fx as usize, fy as usize);
        (x < self.nx && y < self.ny).then_some(y * self.nx + x)
    }

    fn tile_of(&self, i: usize) -> usize {
        let (x, y) = (i % self.nx, i / self.nx);
        (y / TILE) * self.nx.div_ceil(TILE) + x / TILE
    }

    /// Whether a cell stops movement (a wall, an intact breakable part, rubble, a blocker).
    fn solid(&self, i: usize) -> bool {
        let c = &self.cells[i];
        let part_solid = c.part.is_some_and(|k| {
            self.parts.get(&k).is_some_and(|p| match p.effect {
                PartEffect::Breaks => p.intact,
                PartEffect::Collapses => !p.intact,
            })
        });
        let wall = c.wall_h > 0.0 && c.part.is_none();
        if wall || part_solid {
            return true;
        }
        let p = self.center(i);
        self.blockers
            .values()
            .any(|(c, r)| Vec3::new(c.x - p.x, c.y - p.y, 0.0).length() <= *r)
    }

    fn clearance_for(&self, mode: LegMode) -> f32 {
        match mode {
            LegMode::Ground => self.ground_clearance_m,
            _ => self.foot_clearance_m,
        }
    }

    /// Whether a cell is free for `mode`: not solid, no water (boats: only water), clear of solid cells by the mode's
    /// clearance.
    fn free(&self, i: usize, mode: LegMode) -> bool {
        if self.solid(i) {
            return false;
        }
        let water = self.cells[i].water;
        match mode {
            LegMode::Boat => {
                if !water {
                    return false;
                }
            }
            LegMode::Heli | LegMode::Plane => return true,
            _ => {
                if water {
                    return false;
                }
            }
        }
        let r = self.clearance_for(mode);
        if r <= 0.0 {
            return true;
        }
        let k = (r / self.cell).ceil() as i64;
        let (x0, y0) = ((i % self.nx) as i64, (i / self.nx) as i64);
        let c = self.center(i);
        for dy in -k..=k {
            for dx in -k..=k {
                let (x, y) = (x0 + dx, y0 + dy);
                if x < 0 || y < 0 || x >= self.nx as i64 || y >= self.ny as i64 {
                    return false;
                }
                let j = y as usize * self.nx + x as usize;
                if self.solid(j) {
                    // Distance from the centre to the solid cell's nearest edge.
                    let (cx, cy) = self.center_xy(x as usize, y as usize);
                    let h = self.cell * 0.5;
                    let ddx = ((cx - c.x).abs() - h).max(0.0);
                    let ddy = ((cy - c.y).abs() - h).max(0.0);
                    if (ddx * ddx + ddy * ddy).sqrt() < r {
                        return false;
                    }
                }
            }
        }
        true
    }

    fn mode_of(domain: LocomotionDomain) -> LegMode {
        match domain {
            LocomotionDomain::Wheeled
            | LocomotionDomain::Tracked
            | LocomotionDomain::Amphibious => LegMode::Ground,
            LocomotionDomain::Naval => LegMode::Boat,
            LocomotionDomain::RotaryAir => LegMode::Heli,
            LocomotionDomain::FixedWingAir => LegMode::Plane,
            _ => LegMode::Foot,
        }
    }

    /// The free cell nearest `p` within `max` metres (plan) on about the same floor.
    fn snap(&self, p: Vec3, mode: LegMode, max: f32) -> Option<usize> {
        let k = (max / self.cell).ceil() as i64 + 1;
        let fx = ((p.x - self.origin[0]) / self.cell).floor() as i64;
        let fy = ((p.y - self.origin[1]) / self.cell).floor() as i64;
        let mut best: Option<(f32, usize)> = None;
        for dy in -k..=k {
            for dx in -k..=k {
                let (x, y) = (fx + dx, fy + dy);
                if x < 0 || y < 0 || x >= self.nx as i64 || y >= self.ny as i64 {
                    continue;
                }
                let i = y as usize * self.nx + x as usize;
                if !self.free(i, mode) {
                    continue;
                }
                let c = self.center(i);
                let flat = Vec3::new(c.x - p.x, c.y - p.y, 0.0).length();
                let dz = (c.z - p.z).abs();
                if flat > max || (!matches!(mode, LegMode::Heli | LegMode::Plane) && dz > 2.5) {
                    continue;
                }
                let score = flat + dz * 3.0;
                if best.is_none_or(|(b, j)| score < b || (score == b && i < j)) {
                    best = Some((score, i));
                }
            }
        }
        best.map(|(_, i)| i)
    }

    /// The 8 neighbours of cell `i` a move of `mode` may enter (`free`: the mode's free test), with the step lengths.
    fn neighbours_by(
        &self,
        i: usize,
        mode: LegMode,
        free: &dyn Fn(usize) -> bool,
        out: &mut Vec<(usize, f32)>,
    ) {
        out.clear();
        let (x0, y0) = ((i % self.nx) as i64, (i / self.nx) as i64);
        let z0 = self.cells[i].floor;
        for (dx, dy) in [
            (1, 0),
            (-1, 0),
            (0, 1),
            (0, -1),
            (1, 1),
            (1, -1),
            (-1, 1),
            (-1, -1),
        ] {
            let (x, y) = (x0 + dx, y0 + dy);
            if x < 0 || y < 0 || x >= self.nx as i64 || y >= self.ny as i64 {
                continue;
            }
            let j = y as usize * self.nx + x as usize;
            if !free(j) {
                continue;
            }
            if dx != 0 && dy != 0 {
                // No corner cutting.
                let a = y0 as usize * self.nx + x as usize;
                let b = y as usize * self.nx + x0 as usize;
                if !free(a) || !free(b) {
                    continue;
                }
            }
            if !matches!(mode, LegMode::Heli | LegMode::Plane)
                && (self.cells[j].floor - z0).abs() > self.max_step_m
            {
                continue;
            }
            let len = if dx != 0 && dy != 0 {
                self.cell * core::f32::consts::SQRT_2
            } else {
                self.cell
            };
            out.push((j, len));
        }
    }

    /// `mode`'s free cells and connected regions now (built again after any change to the world or its clearances).
    fn regions(&self, mode: LegMode) -> Rc<Regions> {
        let key = (
            self.version,
            self.edits,
            self.foot_clearance_m.to_bits(),
            self.ground_clearance_m.to_bits(),
            self.max_step_m.to_bits(),
        );
        if let Some(r) = self.regions.borrow().get(&(mode as u8))
            && r.key == key
        {
            return Rc::clone(r);
        }
        let n = self.cells.len();
        let free: Vec<bool> = (0..n).map(|i| self.free(i, mode)).collect();
        let mut label = vec![u32::MAX; n];
        let mut next = 0u32;
        let mut stack = Vec::new();
        let mut nb = Vec::with_capacity(8);
        for s in 0..n {
            if !free[s] || label[s] != u32::MAX {
                continue;
            }
            label[s] = next;
            stack.push(s);
            while let Some(i) = stack.pop() {
                self.neighbours_by(i, mode, &|j| free[j], &mut nb);
                for &(j, _) in &nb {
                    if label[j] == u32::MAX {
                        label[j] = next;
                        stack.push(j);
                    }
                }
            }
            next += 1;
        }
        let r = Rc::new(Regions { key, free, label });
        self.regions.borrow_mut().insert(mode as u8, Rc::clone(&r));
        r
    }

    /// A* from cell `s` to cell `g`; the cells in order.
    fn search(
        &self,
        s: usize,
        g: usize,
        mode: LegMode,
        cost: &dyn CostOverlay,
    ) -> Result<Vec<usize>, PlanError> {
        bump(&self.counters.searches);
        let regions = self.regions(mode);
        if regions.label[s] != regions.label[g] {
            return Err(PlanError::NoPath);
        }
        let goal = self.center(g);
        let h = |i: usize| {
            let c = self.center(i);
            Vec3::new(c.x - goal.x, c.y - goal.y, 0.0).length()
        };
        let mut open = BinaryHeap::new();
        let mut best = vec![f32::INFINITY; self.cells.len()];
        let mut came = vec![usize::MAX; self.cells.len()];
        best[s] = 0.0;
        open.push(Open {
            f: h(s),
            g: 0.0,
            cell: s,
        });
        let mut nb = Vec::with_capacity(8);
        let mut expanded = 0u64;
        while let Some(Open { g: gc, cell, .. }) = open.pop() {
            if cell == g {
                self.counters
                    .expansions
                    .set(self.counters.expansions.get() + expanded);
                let mut path = vec![g];
                let mut at = g;
                while came[at] != usize::MAX {
                    at = came[at];
                    path.push(at);
                }
                path.reverse();
                return Ok(path);
            }
            if gc > best[cell] {
                continue;
            }
            expanded += 1;
            if expanded > self.max_expansions {
                self.counters
                    .expansions
                    .set(self.counters.expansions.get() + expanded);
                return Err(PlanError::NoPath);
            }
            self.neighbours_by(cell, mode, &|j| regions.free[j], &mut nb);
            for &(j, len) in &nb {
                let extra = cost.cost_per_mille(mode, self.center(j)) as f32 / 1000.0;
                let ng = gc + len * (1.0 + extra);
                if ng < best[j] {
                    best[j] = ng;
                    came[j] = cell;
                    open.push(Open {
                        f: ng + h(j),
                        g: ng,
                        cell: j,
                    });
                }
            }
        }
        self.counters
            .expansions
            .set(self.counters.expansions.get() + expanded);
        Err(PlanError::NoPath)
    }

    /// Whether the straight move between two cells' centres stays on free cells of `mode` on one floor.
    fn walkable_line(&self, a: usize, b: usize, mode: LegMode) -> bool {
        let (pa, pb) = (self.center(a), self.center(b));
        let d = Vec3::new(pb.x - pa.x, pb.y - pa.y, 0.0).length();
        let n = (d / (self.cell * 0.25)).ceil().max(1.0) as usize;
        let mut prev = a;
        for k in 1..=n {
            let t = k as f32 / n as f32;
            let p = Vec3::new(pa.x + (pb.x - pa.x) * t, pa.y + (pb.y - pa.y) * t, pa.z);
            let Some(i) = self.index_of(p) else {
                return false;
            };
            if !self.free(i, mode)
                || (!matches!(mode, LegMode::Heli | LegMode::Plane)
                    && (self.cells[i].floor - self.cells[prev].floor).abs() > self.max_step_m)
            {
                return false;
            }
            prev = i;
        }
        true
    }

    /// Corners of a cell path (string pulling over walkable lines).
    fn corners(&self, cells: &[usize], mode: LegMode) -> Vec<Vec3> {
        let mut out = Vec::new();
        let Some(&first) = cells.first() else {
            return out;
        };
        out.push(self.center(first));
        let mut anchor = 0;
        let mut k = 1;
        while k < cells.len() {
            if !self.walkable_line(cells[anchor], cells[k], mode) {
                anchor = k - 1;
                out.push(self.center(cells[anchor]));
            }
            k += 1;
        }
        if let Some(&last) = cells.last()
            && cells.len() > 1
        {
            out.push(self.center(last));
        }
        out
    }

    fn path(
        &self,
        start: Vec3,
        goal: Vec3,
        mode: LegMode,
        cost: &dyn CostOverlay,
    ) -> Result<(Vec<Vec3>, BTreeSet<usize>), PlanError> {
        let (Some(s), Some(g)) = (
            self.snap(start, mode, self.snap_m),
            self.snap(goal, mode, self.snap_m),
        ) else {
            bump(&self.counters.off_mesh);
            return Err(PlanError::OffMesh);
        };
        let cells = self.search(s, g, mode, cost).inspect_err(|_| {
            bump(&self.counters.no_path);
        })?;
        let tiles = cells.iter().map(|&i| self.tile_of(i)).collect();
        let mut pts = self.corners(&cells, mode);
        // The plan starts where the agent is.
        if let Some(p0) = pts.first_mut() {
            *p0 = Vec3::new(start.x, start.y, p0.z);
        }
        Ok((pts, tiles))
    }

    fn leg(
        mode: LegMode,
        vehicle: Option<(EntityId, u8, SeatRole)>,
        pts: Vec<Vec3>,
        enter: LegTransition,
        exit: LegTransition,
    ) -> NavLeg {
        let start = pts.first().copied().unwrap_or(Vec3::ZERO);
        let end = pts.last().copied().unwrap_or(start);
        NavLeg {
            mode,
            vehicle: vehicle.map(|v| v.0),
            seat: vehicle.map(|v| v.1),
            role: vehicle.map(|v| v.2),
            start,
            end,
            points: pts.into_iter().map(LegWaypoint::at).collect(),
            refined: true,
            enter,
            exit,
            t_start_s: 0.0,
            eta_s: 0.0,
            danger: 0.0,
            end_yaw: None,
        }
    }

    fn hold(
        &mut self,
        entity: EntityId,
        now: Tick,
        legs: Vec<NavLeg>,
        tiles: BTreeSet<usize>,
        seat: Option<(EntityId, u8)>,
    ) -> NavPlan {
        let id = PlanId(self.next_plan);
        self.next_plan = self.next_plan.wrapping_add(1).max(1);
        bump(&self.counters.plans);
        self.plans.insert(
            id,
            HeldPlan {
                entity,
                tiles,
                made_version: self.version,
                legs: legs.clone(),
                seat,
            },
        );
        if let Some(k) = seat {
            self.reservations.insert(k, entity);
        }
        NavPlan {
            id,
            legs,
            eta_s: 0.0,
            cost: 0.0,
            danger: 0.0,
            made_at: now,
        }
    }

    /// A friendly vehicle with a free, unreserved driver's seat within the walk, nearest first.
    fn boardable(&self, req: &NavPlanRequest, from: Vec3) -> Option<NavVehicleState> {
        let mut best: Option<(f32, NavVehicleState)> = None;
        for v in self.vehicles.values() {
            if !v.alive
                || v.faction != req.faction
                || !matches!(Self::mode_of(v.domain), LegMode::Ground)
                || req
                    .vehicles
                    .as_ref()
                    .is_some_and(|l| !l.contains(&v.entity))
                || !self.seat_count.contains_key(&v.entity)
            {
                continue;
            }
            let k = (v.entity, 0u8);
            if self.occupants.contains_key(&k)
                || self.reservations.get(&k).is_some_and(|e| *e != req.entity)
            {
                continue;
            }
            let d = v.position.distance(from);
            if d <= self.board_reach_m && best.as_ref().is_none_or(|(b, _)| d < *b) {
                best = Some((d, *v));
            }
        }
        best.map(|(_, v)| v)
    }
}

#[derive(Copy, Clone, Debug)]
struct Open {
    f: f32,
    g: f32,
    cell: usize,
}

impl PartialEq for Open {
    fn eq(&self, o: &Self) -> bool {
        self.cmp(o) == core::cmp::Ordering::Equal
    }
}
impl Eq for Open {}
impl PartialOrd for Open {
    fn partial_cmp(&self, o: &Self) -> Option<core::cmp::Ordering> {
        Some(self.cmp(o))
    }
}
impl Ord for Open {
    fn cmp(&self, o: &Self) -> core::cmp::Ordering {
        // A min-heap on f, then g, then the cell (deterministic ties).
        o.f.total_cmp(&self.f)
            .then_with(|| o.g.total_cmp(&self.g))
            .then_with(|| o.cell.cmp(&self.cell))
    }
}

impl NavWorld for GridWorld {
    fn is_traversable(&self, point: Vec3, domain: LocomotionDomain) -> bool {
        self.index_of(point)
            .is_some_and(|i| self.free(i, Self::mode_of(domain)))
    }

    fn find_path(
        &self,
        start: Vec3,
        goal: Vec3,
        domain: LocomotionDomain,
        cost: &dyn CostOverlay,
    ) -> Option<NavPath> {
        self.path(start, goal, Self::mode_of(domain), cost)
            .ok()
            .map(|(waypoints, _)| NavPath { waypoints })
    }

    fn capabilities(&self) -> NavCaps {
        NavCaps {
            multimodal: true,
            seats: true,
            cover: true,
            visibility: true,
            exposure: false,
            perches: false,
            lanes: false,
            events: true,
        }
    }

    fn nearest(&self, point: Vec3, domain: LocomotionDomain, max_dist: f32) -> Option<Vec3> {
        self.snap(point, Self::mode_of(domain), max_dist)
            .map(|i| self.center(i))
            .filter(|c| c.distance(point) <= max_dist + self.cell)
    }

    fn raycast(&self, from: Vec3, to: Vec3, domain: LocomotionDomain) -> Option<Vec3> {
        let mode = Self::mode_of(domain);
        let d = Vec3::new(to.x - from.x, to.y - from.y, 0.0).length();
        let n = (d / (self.cell * 0.25)).ceil().max(1.0) as usize;
        let mut last = from;
        let mut prev_floor = self.index_of(from).map(|i| self.cells[i].floor);
        for k in 1..=n {
            let t = k as f32 / n as f32;
            let p = from + (to - from).scale(t);
            let Some(i) = self.index_of(p) else {
                return Some(last);
            };
            let step =
                prev_floor.is_some_and(|z| (self.cells[i].floor - z).abs() > self.max_step_m);
            if !self.free(i, mode) || step {
                return Some(last);
            }
            prev_floor = Some(self.cells[i].floor);
            last = p;
        }
        None
    }

    fn posture_at(&self, point: Vec3, _domain: LocomotionDomain) -> NavPosture {
        self.index_of(point)
            .map_or(NavPosture::Stand, |i| self.cells[i].ceiling)
    }

    fn plan(&mut self, req: &NavPlanRequest, cost: &dyn CostOverlay) -> Result<NavPlan, PlanError> {
        if let Some(budget) = self.plan_budget_per_tick {
            if req.now.0 != self.budget_tick {
                self.budget_tick = req.now.0;
                self.budget_used = 0;
            }
            if self.budget_used >= budget {
                bump(&self.counters.deferred);
                return Err(PlanError::WorkLimit);
            }
            self.budget_used += 1;
        }
        match req.start {
            NavStart::Foot(start)
            | NavStart::Swimming(start)
            | NavStart::Falling { pos: start, .. } => {
                let far = Vec3::new(req.goal.x - start.x, req.goal.y - start.y, 0.0).length()
                    >= self.board_min_m;
                if far
                    && req.profile.may_drive
                    && let Some(v) = self.boardable(req, start)
                {
                    let walk = self.path(start, v.position, LegMode::Foot, cost);
                    let drive = self.path(v.position, req.goal, LegMode::Ground, cost);
                    if let (Ok((w, mut tiles)), Ok((d, dt))) = (walk, drive) {
                        let last = self.path(
                            d.last().copied().unwrap_or(req.goal),
                            req.goal,
                            LegMode::Foot,
                            cost,
                        );
                        if let Ok((f, ft)) = last {
                            tiles.extend(dt);
                            tiles.extend(ft);
                            bump(&self.counters.boardings_planned);
                            let board = LegTransition::Board {
                                vehicle: v.entity,
                                seat: 0,
                                role: SeatRole::Driver,
                                wait_s: 0.0,
                            };
                            let out = LegTransition::Dismount {
                                vehicle: v.entity,
                                seat: 0,
                            };
                            let legs = vec![
                                Self::leg(LegMode::Foot, None, w, LegTransition::None, board),
                                Self::leg(
                                    LegMode::Ground,
                                    Some((v.entity, 0, SeatRole::Driver)),
                                    d,
                                    board,
                                    out,
                                ),
                                Self::leg(LegMode::Foot, None, f, out, LegTransition::None),
                            ];
                            return Ok(self.hold(
                                req.entity,
                                req.now,
                                legs,
                                tiles,
                                Some((v.entity, 0)),
                            ));
                        }
                    }
                }
                let (pts, tiles) = self.path(start, req.goal, LegMode::Foot, cost)?;
                let legs = vec![Self::leg(
                    LegMode::Foot,
                    None,
                    pts,
                    LegTransition::None,
                    LegTransition::None,
                )];
                Ok(self.hold(req.entity, req.now, legs, tiles, None))
            }
            NavStart::InVehicle { vehicle, seat, pos } => {
                let domain = self
                    .vehicles
                    .get(&vehicle)
                    .map_or(LocomotionDomain::Tracked, |v| v.domain);
                let mode = Self::mode_of(domain);
                if seat != 0 {
                    // A rider: get out and walk.
                    let (pts, tiles) = self.path(pos, req.goal, LegMode::Foot, cost)?;
                    let out = LegTransition::Dismount { vehicle, seat };
                    let legs = vec![Self::leg(
                        LegMode::Foot,
                        None,
                        pts,
                        out,
                        LegTransition::None,
                    )];
                    return Ok(self.hold(req.entity, req.now, legs, tiles, None));
                }
                let (pts, tiles) = if matches!(mode, LegMode::Heli | LegMode::Plane) {
                    (vec![pos, req.goal], BTreeSet::new())
                } else {
                    self.path(pos, req.goal, mode, cost)?
                };
                let out = if matches!(mode, LegMode::Heli | LegMode::Plane) {
                    LegTransition::Land { vehicle }
                } else {
                    LegTransition::Dismount { vehicle, seat }
                };
                let legs = vec![Self::leg(
                    mode,
                    Some((vehicle, seat, SeatRole::Driver)),
                    pts,
                    LegTransition::None,
                    out,
                )];
                Ok(self.hold(req.entity, req.now, legs, tiles, None))
            }
        }
    }

    fn refine_leg(&mut self, plan: PlanId, leg: usize, _from: Option<Vec3>) -> Option<NavLeg> {
        self.plans.get(&plan).and_then(|p| p.legs.get(leg).cloned())
    }

    fn check_plan(&self, plan: PlanId, entity: EntityId, _now: Tick) -> Result<(), ReplanReason> {
        bump(&self.counters.checks);
        let Some(p) = self.plans.get(&plan) else {
            bump(&self.counters.checks_failed);
            return Err(ReplanReason::UnknownPlan);
        };
        let changed = match self.check_mode {
            CheckMode::AnyChange => self.version > p.made_version,
            CheckMode::Touched => p.tiles.iter().any(|&t| self.tile_rev[t] > p.made_version),
        };
        if changed {
            bump(&self.counters.checks_failed);
            return Err(ReplanReason::WorldChanged);
        }
        if let Some((v, s)) = p.seat {
            if self.vehicles.get(&v).is_some_and(|st| !st.alive) {
                bump(&self.counters.checks_failed);
                return Err(ReplanReason::VehicleGone(v));
            }
            if self.occupants.get(&(v, s)).is_some_and(|o| *o != entity) {
                bump(&self.counters.checks_failed);
                return Err(ReplanReason::SeatTaken {
                    vehicle: v,
                    seat: s,
                });
            }
        }
        let _ = p.entity;
        Ok(())
    }

    fn release_plan(&mut self, plan: PlanId, entity: EntityId) {
        if let Some(p) = self.plans.remove(&plan)
            && let Some(k) = p.seat
            && self.reservations.get(&k) == Some(&entity)
        {
            self.reservations.remove(&k);
        }
    }

    fn reserve_seat(
        &mut self,
        vehicle: EntityId,
        seat: u8,
        entity: EntityId,
        _now: Tick,
        _until: Tick,
    ) -> bool {
        let k = (vehicle, seat);
        if self.reservations.get(&k).is_some_and(|e| *e != entity)
            || self.occupants.get(&k).is_some_and(|e| *e != entity)
        {
            return false;
        }
        self.reservations.insert(k, entity);
        true
    }

    fn release_seat(&mut self, vehicle: EntityId, seat: u8, entity: EntityId) {
        let k = (vehicle, seat);
        if self.reservations.get(&k) == Some(&entity) {
            self.reservations.remove(&k);
        }
    }

    fn observe(&mut self, _now: Tick, vehicles: &[NavVehicleState]) {
        for v in vehicles {
            self.vehicles.insert(v.entity, *v);
        }
    }

    fn apply_event(&mut self, event: &NavEvent) -> NavChange {
        bump(&self.counters.events);
        let mut touched: Vec<usize> = Vec::new();
        let mut change = NavChange::default();
        match *event {
            NavEvent::PartState {
                object,
                part,
                state,
            } => {
                if let Some(p) = self.parts.get_mut(&(object, part)) {
                    let intact = state == 0;
                    if p.intact != intact {
                        p.intact = intact;
                        if !intact {
                            bump(&self.counters.parts_destroyed);
                        }
                        touched.extend(
                            (0..self.cells.len())
                                .filter(|&i| self.cells[i].part == Some((object, part))),
                        );
                    }
                }
            }
            NavEvent::ObjectCollapsed { object } => {
                let keys: Vec<PartKey> = self
                    .parts
                    .keys()
                    .copied()
                    .filter(|k| k.0 == object)
                    .collect();
                for k in keys {
                    if let Some(p) = self.parts.get_mut(&k)
                        && p.intact
                    {
                        p.intact = false;
                        bump(&self.counters.parts_destroyed);
                        touched.extend(
                            (0..self.cells.len()).filter(|&i| self.cells[i].part == Some(k)),
                        );
                    }
                }
            }
            NavEvent::BlockerCylinder {
                id, center, radius, ..
            } => {
                self.blockers.insert(id, (center, radius));
                touched.extend(self.cells_in(Aabb::new(
                    Vec3::new(center.x - radius, center.y - radius, -1e9),
                    Vec3::new(center.x + radius, center.y + radius, 1e9),
                )));
            }
            NavEvent::BlockerRemove { id } => {
                if let Some((center, radius)) = self.blockers.remove(&id) {
                    touched.extend(self.cells_in(Aabb::new(
                        Vec3::new(center.x - radius, center.y - radius, -1e9),
                        Vec3::new(center.x + radius, center.y + radius, 1e9),
                    )));
                }
            }
            NavEvent::SeatOccupancy {
                vehicle,
                seat,
                occupant,
            } => {
                match occupant {
                    Some(o) => {
                        self.occupants.insert((vehicle, seat), o);
                    }
                    None => {
                        self.occupants.remove(&(vehicle, seat));
                    }
                }
                change.vehicles_changed = true;
            }
            NavEvent::VehicleGone { vehicle } => {
                if let Some(v) = self.vehicles.get_mut(&vehicle) {
                    v.alive = false;
                }
                change.vehicles_changed = true;
            }
            NavEvent::LinkState { .. } | NavEvent::Custom(_) => {}
        }
        if !touched.is_empty() {
            self.version += 1;
            // Cells within the clearance of a changed cell change too (their freedom depends on it).
            let k = (self.ground_clearance_m.max(self.foot_clearance_m) / self.cell).ceil() as i64;
            let mut tiles = BTreeSet::new();
            for &i in &touched {
                let (x0, y0) = ((i % self.nx) as i64, (i / self.nx) as i64);
                for dy in -k..=k {
                    for dx in -k..=k {
                        let (x, y) = (x0 + dx, y0 + dy);
                        if x >= 0 && y >= 0 && x < self.nx as i64 && y < self.ny as i64 {
                            tiles.insert(self.tile_of(y as usize * self.nx + x as usize));
                        }
                    }
                }
            }
            for t in tiles {
                self.tile_rev[t] = self.version;
            }
            change.world_changed = true;
        }
        change
    }

    fn version(&self) -> u64 {
        self.version
    }

    fn cover(&self, q: &NavCoverQuery, out: &mut Vec<NavCover>) {
        let area = Aabb::new(
            Vec3::new(q.center.x - q.radius, q.center.y - q.radius, -1e9),
            Vec3::new(q.center.x + q.radius, q.center.y + q.radius, 1e9),
        );
        for i in self.cells_in(area) {
            if !self.free(i, LegMode::Foot) {
                continue;
            }
            let p = self.center(i);
            if Vec3::new(p.x - q.center.x, p.y - q.center.y, 0.0).length() > q.radius {
                continue;
            }
            let (x0, y0) = ((i % self.nx) as i64, (i / self.nx) as i64);
            for (dx, dy) in [(1i64, 0i64), (-1, 0), (0, 1), (0, -1)] {
                let (x, y) = (x0 + dx, y0 + dy);
                if x < 0 || y < 0 || x >= self.nx as i64 || y >= self.ny as i64 {
                    continue;
                }
                let j = y as usize * self.nx + x as usize;
                let c = &self.cells[j];
                if !self.solid(j) || c.wall_h <= 0.0 {
                    continue;
                }
                let dir = Vec3::new(dx as f32, dy as f32, 0.0);
                if let Some(t) = q.threat {
                    let to = Vec3::new(t.x - p.x, t.y - p.y, 0.0).normalize_or_zero();
                    if to.dot(dir) < 0.5 {
                        continue;
                    }
                }
                let full = c.wall_h >= 1.4;
                if q.full_only && !full {
                    continue;
                }
                out.push(NavCover {
                    pos: p,
                    dir,
                    height: c.wall_h,
                    full,
                    destructible: c.part.is_some(),
                    exposure: 0,
                });
                break;
            }
            if out.len() >= 64 {
                return;
            }
        }
    }

    fn visible(&self, from: Vec3, to: Vec3) -> Option<bool> {
        let d = Vec3::new(to.x - from.x, to.y - from.y, 0.0).length();
        let n = (d / (self.cell * 0.5)).ceil().max(1.0) as usize;
        let (a, b) = (self.index_of(from), self.index_of(to));
        for k in 1..n {
            let t = k as f32 / n as f32;
            let p = from + (to - from).scale(t);
            let Some(i) = self.index_of(p) else {
                continue;
            };
            if Some(i) == a || Some(i) == b {
                continue;
            }
            let c = &self.cells[i];
            if self.solid(i) && c.wall_h > 0.0 && p.z < c.floor + c.wall_h {
                return Some(false);
            }
            if p.z < c.floor - 0.05 {
                return Some(false);
            }
        }
        Some(true)
    }

    fn air_floor(&self, x: f32, y: f32) -> Option<f32> {
        let i = self.index_of(Vec3::new(x, y, 0.0))?;
        let c = &self.cells[i];
        Some(c.floor + if self.solid(i) { c.wall_h } else { 0.0 })
    }
}

#[cfg(test)]
#[allow(clippy::expect_used)]
mod tests {
    use super::*;
    use nemesis_nav::{NavAgentProfile, NoOverlay};
    use nemesis_proto::{AgentId, FactionId};

    fn req(start: Vec3, goal: Vec3) -> NavPlanRequest {
        NavPlanRequest {
            agent: AgentId::new(0, 0),
            entity: EntityId::new(0, 0),
            faction: FactionId(1),
            start: NavStart::Foot(start),
            goal,
            now: Tick(1),
            profile: NavAgentProfile::default(),
            vehicles: None,
        }
    }

    fn walled() -> GridWorld {
        let mut w = GridWorld::open([-20.0, -20.0], 0.5, 80, 80, 0.0);
        // A wall at x = 0 with a breakable part in its middle.
        w.add_wall(
            Aabb::new(Vec3::new(-0.25, -20.0, 0.0), Vec3::new(0.25, -1.0, 3.0)),
            3.0,
            None,
        );
        w.add_wall(
            Aabb::new(Vec3::new(-0.25, 1.0, 0.0), Vec3::new(0.25, 20.0, 3.0)),
            3.0,
            None,
        );
        w.add_wall(
            Aabb::new(Vec3::new(-0.25, -1.0, 0.0), Vec3::new(0.25, 1.0, 3.0)),
            3.0,
            Some(((7, 1), PartEffect::Breaks)),
        );
        w
    }

    #[test]
    fn a_breach_opens_the_wall_and_fails_only_plans_through_it() {
        let mut w = walled();
        assert_eq!(
            w.plan(
                &req(Vec3::new(-5.0, 0.0, 0.0), Vec3::new(5.0, 0.0, 0.0)),
                &NoOverlay
            )
            .err(),
            Some(PlanError::NoPath)
        );
        let far = w
            .plan(
                &req(Vec3::new(-15.0, -15.0, 0.0), Vec3::new(-15.0, -10.0, 0.0)),
                &NoOverlay,
            )
            .expect("plan on the far side");
        let ch = w.apply_event(&NavEvent::PartState {
            object: 7,
            part: 1,
            state: 1,
        });
        assert!(ch.world_changed);
        let through = w
            .plan(
                &req(Vec3::new(-5.0, 0.0, 0.0), Vec3::new(5.0, 0.0, 0.0)),
                &NoOverlay,
            )
            .expect("through the breach");
        assert!(w.check_plan(far.id, EntityId::new(0, 0), Tick(2)).is_ok());
        assert!(
            w.check_plan(through.id, EntityId::new(0, 0), Tick(2))
                .is_ok()
        );
        w.apply_event(&NavEvent::PartState {
            object: 7,
            part: 1,
            state: 0,
        });
        assert_eq!(
            w.check_plan(through.id, EntityId::new(0, 0), Tick(3)),
            Err(ReplanReason::WorldChanged)
        );
        assert!(w.check_plan(far.id, EntityId::new(0, 0), Tick(3)).is_ok());
    }

    #[test]
    fn the_wall_hides_and_raycasts_stop_at_it() {
        let w = walled();
        assert_eq!(
            w.visible(Vec3::new(-5.0, 5.0, 1.6), Vec3::new(5.0, 5.0, 1.6)),
            Some(false)
        );
        assert_eq!(
            w.visible(Vec3::new(-5.0, 5.0, 1.6), Vec3::new(-5.0, 15.0, 1.6)),
            Some(true)
        );
        let hit = w
            .raycast(
                Vec3::new(-5.0, 5.0, 0.0),
                Vec3::new(5.0, 5.0, 0.0),
                LocomotionDomain::Foot,
            )
            .expect("stops");
        assert!(hit.x < 0.0);
    }

    #[test]
    fn a_gap_a_jeep_fits_is_shut_to_a_tank_class() {
        let mut w = GridWorld::open([-20.0, -20.0], 0.5, 80, 80, 0.0);
        w.add_wall(
            Aabb::new(Vec3::new(-0.25, -20.0, 0.0), Vec3::new(0.25, -1.5, 3.0)),
            3.0,
            None,
        );
        w.add_wall(
            Aabb::new(Vec3::new(-0.25, 1.5, 0.0), Vec3::new(0.25, 20.0, 3.0)),
            3.0,
            None,
        );
        let (a, b) = (Vec3::new(-8.0, 0.0, 0.0), Vec3::new(8.0, 0.0, 0.0));
        w.ground_clearance_m = 1.1;
        assert!(
            w.find_path(a, b, LocomotionDomain::Tracked, &NoOverlay)
                .is_some()
        );
        w.ground_clearance_m = 1.85;
        assert!(
            w.find_path(a, b, LocomotionDomain::Tracked, &NoOverlay)
                .is_none()
        );
    }
}
