//! The [`NavWorld`] conformance suite (round TEST-GAPS1): the contract's rules that every implementation must keep,
//! as one check a backend's own tests run on a small level of its own.
//!
//! `nemesis-nav` runs it on [`crate::BackendWorld`] over a grid, a waypoint graph and a mesh; an adapter crate (causeway's
//! `causeway-nemesis`) runs it on its world, so both sides of the contract are pinned by the same rules instead of
//! each re-deriving them.
//!
//! The rules checked:
//! - **Frames:** a foot path from `start` to `goal` exists, every point is finite and traversable, and it ends within
//!   `snap` metres of `goal` (it may leave the start out: the agent walks from where it is to the first point); both
//!   ends are traversable. `nearest` answers within its radius, on a traversable point; `raycast` stops on the
//!   segment. A plan's first leg, unlike a path, starts at the request's position.
//! - **Determinism:** two worlds built alike answer alike (paths and plans), and asking twice changes nothing.
//! - **Plans:** a plan (when the backend plans at all) starts at the request's position and ends near the goal; its
//!   legs join up (each leg's `enter` is the previous leg's `exit`, its start the previous end, or within
//!   [`SEAT_REACH`] of it across a vehicle transition); the first leg enters and the last leg exits with
//!   [`LegTransition::None`]; a vehicle leg names its vehicle, a foot leg none; every mode is in the profile (a foot-only profile gives a foot-only plan); refined legs have points; `made_at` is the request's
//!   tick. A backend that holds plans (multimodal) does not reuse an id while it is held, and forgets a released
//!   plan (`UnknownPlan`).
//! - **Events and versions:** the version never goes back; a custom event (kind `>= 0x8000`) changes nothing; an event
//!   that reports `world_changed` moves the version, one that doesn't leaves it; the same event twice changes nothing
//!   the second time; `observe` on a tick with no vehicles and no pending work keeps the version and the paths.
//! - **Adapters:** [`crate::WorldAsBackend`] answers as the world does with no overlay; a zero overlay plans as no overlay.
//!
//! [`check`] returns the broken rules as text (empty: conformant), so a caller can `assert!` with every problem at once.

use nemesis_proto::{AgentId, EntityId, FactionId, LocomotionDomain, NavEventRecord, Tick, Vec3};

use crate::backend::NavBackend;
use crate::world::{
    CostOverlay, LegMode, LegTransition, ModeSet, NavAgentProfile, NavEvent, NavPlan,
    NavPlanRequest, NavStart, NavWorld, NoOverlay, PlanError, ReplanReason, WorldAsBackend,
};

/// The level a backend's conformance run uses.
#[derive(Clone, Debug)]
pub struct Fixture {
    /// Two points a foot agent can walk between.
    pub start: Vec3,
    pub goal: Vec3,
    /// How far a path's ends may sit from the requested points (a grid's cell centres, a graph's nodes), metres.
    pub snap: f32,
    /// An event that changes the navigation data (a wall breached, a gate opened), when the backend takes events.
    pub world_event: Option<NavEvent>,
}

/// A cost overlay that adds nothing, but is not [`NoOverlay`] (plumbing must not depend on the type).
#[derive(Copy, Clone, Debug)]
struct Zero;

impl CostOverlay for Zero {
    fn cost_per_mille(&self, _mode: LegMode, _p: Vec3) -> u32 {
        0
    }
}

/// How far a seat's entry or exit may lie from its vehicle's position, metres (a joint across a board or a dismount).
pub const SEAT_REACH: f32 = 6.0;

/// The suite's agent and entity index: far from the ids a fixture gives its own vehicles and agents.
const PROBE: u32 = 0x7FFF_FFF0;

fn request(start: Vec3, goal: Vec3, now: Tick, modes: ModeSet) -> NavPlanRequest {
    NavPlanRequest {
        agent: AgentId::new(PROBE, 0),
        entity: EntityId::new(PROBE, 0),
        faction: FactionId(1),
        start: NavStart::Foot(start),
        goal,
        now,
        profile: NavAgentProfile {
            modes,
            ..NavAgentProfile::default()
        },
        vehicles: None,
    }
}

fn near(a: Vec3, b: Vec3, d: f32) -> bool {
    a.distance(b) <= d + 1e-3
}

/// The problems of one plan against its request.
fn plan_problems(p: &NavPlan, req: &NavPlanRequest, fx: &Fixture, out: &mut Vec<String>) {
    let mut bad = |s: String| out.push(format!("plan: {s}"));
    let (Some(first), Some(last)) = (p.legs.first(), p.legs.last()) else {
        bad("no legs".into());
        return;
    };
    if p.made_at != req.now {
        bad(format!(
            "made_at {:?}, requested at {:?}",
            p.made_at, req.now
        ));
    }
    if !near(first.start, req.start.position(), fx.snap) {
        bad(format!(
            "starts at {:?}, not at the request's {:?}",
            first.start,
            req.start.position()
        ));
    }
    if !near(last.end, req.goal, fx.snap) {
        bad(format!(
            "ends at {:?}, not near the goal {:?}",
            last.end, req.goal
        ));
    }
    if first.enter != LegTransition::None {
        bad(format!(
            "the first leg enters with {:?} from a foot start",
            first.enter
        ));
    }
    if last.exit != LegTransition::None {
        bad(format!(
            "the last leg exits with {:?}; the goal is reached on foot",
            last.exit
        ));
    }
    if last.mode.in_vehicle() {
        bad(format!(
            "the last leg is {:?}; the goal is reached on foot",
            last.mode
        ));
    }
    for (i, w) in p.legs.windows(2).enumerate() {
        if w[1].enter != w[0].exit {
            bad(format!(
                "leg {} enters with {:?}, leg {i} exits with {:?}",
                i + 1,
                w[1].enter,
                w[0].exit
            ));
        }
        // across a vehicle transition the agent moves between a seat's entry / exit and the vehicle
        let reach = if w[0].exit.vehicle().is_some() {
            fx.snap + SEAT_REACH
        } else {
            fx.snap
        };
        if !near(w[1].start, w[0].end, reach) {
            bad(format!(
                "leg {} starts at {:?}, leg {i} ends at {:?}",
                i + 1,
                w[1].start,
                w[0].end
            ));
        }
    }
    for (i, l) in p.legs.iter().enumerate() {
        if !req.profile.modes.contains(l.mode) {
            bad(format!(
                "leg {i} is {:?}, not in the profile's modes",
                l.mode
            ));
        }
        if l.mode.in_vehicle() != l.vehicle.is_some() {
            bad(format!(
                "leg {i} is {:?} with vehicle {:?}",
                l.mode, l.vehicle
            ));
        }
        if l.refined && l.points.is_empty() {
            bad(format!("leg {i} is refined but has no points"));
        }
        if !l.points.iter().all(|w| w.pos.is_finite()) || !l.start.is_finite() || !l.end.is_finite()
        {
            bad(format!("leg {i} has a non-finite point"));
        }
        if !(l.eta_s.is_finite() && l.t_start_s.is_finite() && l.eta_s >= l.t_start_s) {
            bad(format!(
                "leg {i}: start {} s, arrival {} s",
                l.t_start_s, l.eta_s
            ));
        }
    }
    if !(p.eta_s.is_finite() && p.cost.is_finite() && p.danger.is_finite()) {
        bad(format!(
            "eta {} / cost {} / danger {}",
            p.eta_s, p.cost, p.danger
        ));
    }
}

/// Runs the suite on worlds made by `make` (called more than once: each call must build the same world) over `fx`.
/// Returns the broken rules (empty: conformant).
pub fn check<W: NavWorld>(make: impl Fn() -> W, fx: &Fixture) -> Vec<String> {
    let mut out = Vec::new();
    let foot = LocomotionDomain::Foot;
    let mut w = make();
    let caps = w.capabilities();

    // --- frames
    for (what, p) in [("start", fx.start), ("goal", fx.goal)] {
        if !w.is_traversable(p, foot) {
            out.push(format!(
                "frames: the {what} {p:?} is not traversable on foot"
            ));
        }
    }
    let Some(path) = w.find_path(fx.start, fx.goal, foot, &NoOverlay) else {
        out.push("frames: no foot path from start to goal".into());
        return out;
    };
    // the start itself may be left out (a grid skips its start cell so a replan never backtracks; a mesh path
    // inside two polygons can be the goal alone): a follower walks from where the agent is to the first waypoint
    match path.waypoints.last() {
        Some(&b) => {
            if !near(b, fx.goal, fx.snap) {
                out.push(format!(
                    "frames: the path ends at {b:?}, {} m from the goal",
                    b.distance(fx.goal)
                ));
            }
        }
        None => out.push("frames: an empty path".into()),
    }
    if !path.waypoints.iter().all(|p| p.is_finite()) {
        out.push("frames: a non-finite path point".into());
    }
    if let Some(p) = path.waypoints.iter().find(|&&p| !w.is_traversable(p, foot)) {
        out.push(format!("frames: the path point {p:?} is not traversable"));
    }
    for (p, r) in [
        (fx.start, 2.0f32),
        (fx.goal, 2.0),
        (fx.start + Vec3::new(0.0, 0.0, 0.5), 1.0),
    ] {
        if let Some(n) = w.nearest(p, foot, r) {
            if !near(n, p, r) {
                out.push(format!(
                    "frames: nearest({p:?}, {r} m) answered {n:?}, {} m away",
                    n.distance(p)
                ));
            }
            if !w.is_traversable(n, foot) {
                out.push(format!(
                    "frames: nearest({p:?}) answered an untraversable {n:?}"
                ));
            }
        }
    }
    if let Some(hit) = w.raycast(fx.start, fx.goal, foot) {
        let len = fx.start.distance(fx.goal);
        if !hit.is_finite()
            || hit.distance(fx.start) > len + fx.snap
            || hit.distance(fx.goal) > len + fx.snap
        {
            out.push(format!(
                "frames: raycast stopped at {hit:?}, off the segment"
            ));
        }
    }

    // --- determinism and adapters
    let twin = make();
    if twin.find_path(fx.start, fx.goal, foot, &NoOverlay) != Some(path.clone()) {
        out.push("determinism: a world built alike answers another path".into());
    }
    if w.find_path(fx.start, fx.goal, foot, &NoOverlay) != Some(path.clone()) {
        out.push("determinism: asking twice answers another path".into());
    }
    if w.find_path(fx.start, fx.goal, foot, &Zero) != Some(path.clone()) {
        out.push("adapters: a zero cost overlay changes the path".into());
    }
    if NavBackend::find_path(&WorldAsBackend(&w), fx.start, fx.goal, foot) != Some(path.clone()) {
        out.push("adapters: WorldAsBackend answers another path".into());
    }
    if NavBackend::is_traversable(&WorldAsBackend(&w), fx.start, foot)
        != w.is_traversable(fx.start, foot)
    {
        out.push("adapters: WorldAsBackend answers another traversability".into());
    }

    // --- plans
    let now = Tick(10);
    for modes in [ModeSet::ALL, ModeSet::FOOT_ONLY] {
        let req = request(fx.start, fx.goal, now, modes);
        match w.plan(&req, &NoOverlay) {
            Ok(p) => {
                plan_problems(&p, &req, fx, &mut out);
                if modes == ModeSet::FOOT_ONLY && p.legs.iter().any(|l| l.mode != LegMode::Foot) {
                    out.push("plan: a foot-only profile got a non-foot leg".into());
                }
                // a fresh world numbers its plans from its own start: compare everything but the id
                let mut twin = make();
                match twin.plan(&req, &NoOverlay) {
                    Ok(q)
                        if NavPlan {
                            id: p.id,
                            ..q.clone()
                        } == p => {}
                    other => out.push(format!("determinism: a world built alike plans {other:?}")),
                }
                let second = w.plan(&req, &NoOverlay);
                if caps.multimodal
                    && let Ok(q) = &second
                    && q.id == p.id
                {
                    out.push(format!("plan: id {:?} handed out twice while held", p.id));
                }
                if let Ok(q) = second {
                    w.release_plan(q.id, req.entity);
                }
                w.release_plan(p.id, req.entity);
                if caps.multimodal
                    && w.check_plan(p.id, req.entity, Tick(11)) != Err(ReplanReason::UnknownPlan)
                {
                    out.push("plan: a released plan is still held".into());
                }
            }
            Err(PlanError::Unsupported) if !caps.multimodal => {}
            Err(e) => out.push(format!("plan: {e:?} for a walkable pair ({modes:?})")),
        }
    }
    if caps.multimodal {
        let unknown = crate::world::PlanId(u32::MAX);
        if w.check_plan(unknown, EntityId::new(PROBE, 0), now) != Err(ReplanReason::UnknownPlan) {
            out.push("plan: check_plan of a plan never made is not UnknownPlan".into());
        }
    }

    // --- events and versions
    let v0 = w.version();
    w.observe(Tick(12), &[]);
    if w.version() != v0 {
        out.push("events: observe with no vehicles and no pending work moved the version".into());
    }
    if w.find_path(fx.start, fx.goal, foot, &NoOverlay) != Some(path.clone()) {
        out.push("events: observe with no vehicles changed the path".into());
    }
    let custom = NavEvent::Custom(NavEventRecord {
        kind: 0x8001,
        payload: vec![1, 2, 3],
    });
    let change = w.apply_event(&custom);
    if change.world_changed || w.version() != v0 {
        out.push("events: a custom event changed the world".into());
    }
    if let Some(ev) = &fx.world_event {
        let before = w.version();
        let change = w.apply_event(ev);
        let after = w.version();
        if after < before {
            out.push(format!(
                "events: the version went back ({before} -> {after})"
            ));
        }
        if change.world_changed && after == before {
            out.push("events: world_changed without a version move".into());
        }
        if !change.world_changed && after != before {
            out.push("events: the version moved without world_changed".into());
        }
        if caps.events && !change.world_changed {
            out.push(format!(
                "events: the fixture's event {ev:?} changed nothing"
            ));
        }
        let again = w.apply_event(ev);
        if again.world_changed || w.version() != after {
            out.push("events: the same event twice changed the world again".into());
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        BackendWorld, NavGrid2D, NavMesh, PolyFlags, PolyId, WaypointFlags, WaypointGraph,
        WaypointId,
    };
    use nemesis_core::SpatialProxy;
    use nemesis_proto::Aabb;

    fn assert_conformant(problems: Vec<String>) {
        assert!(
            problems.is_empty(),
            "{} broken rule(s):\n{}",
            problems.len(),
            problems.join("\n")
        );
    }

    #[test]
    fn a_grid_world_conforms() {
        let make = || {
            let bounds = Aabb::new(Vec3::new(-12.0, -12.0, 0.0), Vec3::new(12.0, 12.0, 4.0));
            BackendWorld::new(NavGrid2D::from_spatial(
                bounds,
                1.0,
                0.4,
                1.0,
                &SpatialProxy::new(),
            ))
        };
        let fx = Fixture {
            start: Vec3::new(-8.0, 0.0, 1.0),
            goal: Vec3::new(8.0, 0.0, 1.0),
            snap: 1.0,
            world_event: None,
        };
        assert_conformant(check(make, &fx));
    }

    #[test]
    fn a_waypoint_graph_world_conforms() {
        let make = || {
            let mut g = WaypointGraph::new();
            for (id, x, y) in [
                (0, 0.0, 0.0),
                (1, 10.0, 0.0),
                (2, 10.0, 10.0),
                (3, 20.0, 10.0),
            ] {
                g.add_node(WaypointId(id), Vec3::new(x, y, 0.0), WaypointFlags::NONE);
            }
            for (a, b) in [(0, 1), (1, 2), (2, 3)] {
                g.connect_bidirectional(WaypointId(a), WaypointId(b), 1.0, WaypointFlags::NONE);
            }
            BackendWorld::new(g)
        };
        let fx = Fixture {
            start: Vec3::new(0.5, 0.0, 0.0),
            goal: Vec3::new(19.5, 10.0, 0.0),
            snap: 1.0,
            world_event: Some(NavEvent::LinkState {
                link: 1,
                open: true,
            }),
        };
        assert_conformant(check(make, &fx));
    }

    #[test]
    fn a_mesh_world_conforms() {
        let make = || {
            let mut m = NavMesh::new(1.5);
            let square = |x0: f32| {
                vec![
                    Vec3::new(x0, -4.0, 0.0),
                    Vec3::new(x0 + 8.0, -4.0, 0.0),
                    Vec3::new(x0 + 8.0, 4.0, 0.0),
                    Vec3::new(x0, 4.0, 0.0),
                ]
            };
            m.add_polygon(PolyId(1), square(-8.0), PolyFlags::WALKABLE);
            m.add_polygon(PolyId(2), square(0.0), PolyFlags::WALKABLE);
            m.connect_portal_edge(
                PolyId(1),
                PolyId(2),
                Vec3::new(0.0, -4.0, 0.0),
                Vec3::new(0.0, 4.0, 0.0),
                1.0,
            );
            BackendWorld::new(m)
        };
        let fx = Fixture {
            start: Vec3::new(-6.0, 0.0, 0.0),
            goal: Vec3::new(6.0, 1.0, 0.0),
            snap: 0.5,
            world_event: None,
        };
        assert_conformant(check(make, &fx));
    }

    /// The suite catches a world that breaks the rules (a version that goes back, a path that ends elsewhere).
    #[test]
    fn a_broken_world_fails() {
        #[derive(Debug)]
        struct Broken(u64);
        impl NavWorld for Broken {
            fn is_traversable(&self, _p: Vec3, _d: LocomotionDomain) -> bool {
                true
            }
            fn find_path(
                &self,
                start: Vec3,
                _goal: Vec3,
                _d: LocomotionDomain,
                _c: &dyn CostOverlay,
            ) -> Option<crate::NavPath> {
                Some(crate::NavPath {
                    waypoints: vec![start, start + Vec3::new(1.0, 0.0, 0.0)],
                })
            }
            fn apply_event(&mut self, _e: &NavEvent) -> crate::NavChange {
                self.0 = self.0.saturating_sub(1);
                crate::NavChange {
                    world_changed: true,
                    vehicles_changed: false,
                }
            }
            fn version(&self) -> u64 {
                self.0
            }
        }
        let fx = Fixture {
            start: Vec3::ZERO,
            goal: Vec3::new(10.0, 0.0, 0.0),
            snap: 0.5,
            world_event: Some(NavEvent::ObjectCollapsed { object: 1 }),
        };
        let problems = check(|| Broken(5), &fx);
        for rule in [
            "the path ends",
            "custom event",
            "version went back",
            "twice",
        ] {
            assert!(
                problems.iter().any(|p| p.contains(rule)),
                "{rule}: {problems:?}"
            );
        }
    }
}
