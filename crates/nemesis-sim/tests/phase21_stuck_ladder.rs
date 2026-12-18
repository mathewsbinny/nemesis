//! ROADMAP 11.1 / 11.2 (round BOT-44), headless: an agent walking a `NavMesh` meets a barrier its plan does not
//! know. At a fence (a breach on its way) the stuck ladder swings melee first; where nothing breaks, it side-steps,
//! then blocks the area ahead (11.1's runtime blocking) and detours round it to the goal.

use nemesis_ai::{AgentIntents, LegAgent, LegExecutor, LegStatus};
use nemesis_nav::{
    CostOverlay, LegMode, LegTransition, LegWaypoint, NavAgentProfile, NavBackend, NavLeg, NavMesh,
    NavPath, NavPlan, NavPlanRequest, NavStart, NavWorld, NoOverlay, PlanError, PlanId, PolyFlags,
    PolyId, WaypointAction,
};
use nemesis_proto::{AgentId, EntityId, FactionId, LocomotionDomain, Tick, Vec3};

fn rect(x0: f32, y0: f32, x1: f32, y1: f32) -> Vec<Vec3> {
    vec![
        Vec3::new(x0, y0, 0.0),
        Vec3::new(x1, y0, 0.0),
        Vec3::new(x1, y1, 0.0),
        Vec3::new(x0, y1, 0.0),
    ]
}

/// Room A (x 0-2) and room B (x 8-10) joined by a short way (y 6-8) and a long one (y 0-2).
fn mesh(short_flags: PolyFlags) -> NavMesh {
    let mut m = NavMesh::new(1.5);
    m.add_polygon(PolyId(1), rect(0.0, 0.0, 2.0, 10.0), PolyFlags::WALKABLE);
    m.add_polygon(PolyId(2), rect(8.0, 0.0, 10.0, 10.0), PolyFlags::WALKABLE);
    m.add_polygon(PolyId(3), rect(2.0, 0.0, 8.0, 2.0), PolyFlags::WALKABLE);
    m.add_polygon(PolyId(4), rect(2.0, 6.0, 8.0, 8.0), short_flags);
    m.connect_portals(PolyId(1), PolyId(3), Vec3::new(2.0, 1.0, 0.0), 1.0);
    m.connect_portals(PolyId(3), PolyId(2), Vec3::new(8.0, 1.0, 0.0), 1.0);
    m.connect_portals(PolyId(1), PolyId(4), Vec3::new(2.0, 7.0, 0.0), 1.0);
    m.connect_portals(PolyId(4), PolyId(2), Vec3::new(8.0, 7.0, 0.0), 1.0);
    m
}

/// A `NavWorld` over the mesh: one foot leg per plan, breach waypoints where the path crosses a fence.
#[derive(Debug)]
struct MeshWorld {
    mesh: NavMesh,
    plans: u32,
}

impl NavWorld for MeshWorld {
    fn is_traversable(&self, p: Vec3, d: LocomotionDomain) -> bool {
        self.mesh.is_traversable(p, d)
    }
    fn find_path(
        &self,
        s: Vec3,
        g: Vec3,
        d: LocomotionDomain,
        _c: &dyn CostOverlay,
    ) -> Option<NavPath> {
        self.mesh.find_path(s, g, d)
    }
    fn version(&self) -> u64 {
        self.mesh.blocks().version()
    }
    fn plan(&mut self, req: &NavPlanRequest, _c: &dyn CostOverlay) -> Result<NavPlan, PlanError> {
        let NavStart::Foot(start) = req.start else {
            return Err(PlanError::Unsupported);
        };
        let p = self
            .mesh
            .find_path_annotated(start, req.goal, LocomotionDomain::Foot)
            .ok_or(PlanError::NoPath)?;
        self.plans += 1;
        let mut points = vec![LegWaypoint::at(start)];
        for (i, &w) in p.path.waypoints.iter().enumerate() {
            // A stretch that crosses a fence starts at a breach.
            if p.breach_required[i]
                && let Some(last) = points.last_mut()
            {
                last.action = WaypointAction::Breach { part: 1 };
            }
            points.push(LegWaypoint::at(w));
        }
        Ok(NavPlan {
            id: PlanId(self.plans),
            legs: vec![NavLeg {
                mode: LegMode::Foot,
                vehicle: None,
                seat: None,
                role: None,
                start,
                end: req.goal,
                points,
                refined: true,
                enter: LegTransition::None,
                exit: LegTransition::None,
                t_start_s: 0.0,
                eta_s: 0.0,
                danger: 0.0,
                end_yaw: None,
            }],
            eta_s: 0.0,
            cost: 0.0,
            danger: 0.0,
            made_at: req.now,
        })
    }
}

struct Run {
    arrived: Option<u64>,
    melee: u32,
    max_y_after_block: f32,
    blocks: u32,
    ex: LegExecutor,
}

/// Walks from room A to room B; an unknown barrier stands across the short way at x = 4.7 (y 5-9). `long_way`:
/// the long way exists; `breakable`: a melee swing breaks the barrier.
fn walk(short_flags: PolyFlags, long_way: bool, breakable: bool) -> Run {
    let mut nav = MeshWorld {
        mesh: mesh(short_flags),
        plans: 0,
    };
    if !long_way {
        nav.mesh.set_polygon_flags(PolyId(3), PolyFlags::DISABLED);
    }
    let mut broken = false;
    let mut ex = LegExecutor::default();
    let mut a = LegAgent {
        agent: AgentId::new(0, 0),
        entity: EntityId::new(0, 0),
        faction: FactionId(1),
        pos: Vec3::new(1.0, 7.0, 0.0),
        vel: Vec3::ZERO,
        yaw: 0.0,
        in_vehicle: false,
        profile: NavAgentProfile::default(),
    };
    let goal = Vec3::new(9.0, 5.0, 0.0);
    let mut run = Run {
        arrived: None,
        melee: 0,
        max_y_after_block: f32::MIN,
        blocks: 0,
        ex: LegExecutor::default(),
    };
    for t in 1..3000u64 {
        nav.mesh.set_now(t);
        let mut out = AgentIntents::default();
        if ex.tick(&mut nav, &a, Some(goal), Tick(t), &NoOverlay, &mut out) == LegStatus::Arrived {
            run.arrived = Some(t);
            break;
        }
        if out.engagement.melee {
            run.melee += 1;
            broken |= breakable;
        }
        if let Some((c, r)) = ex.take_block_request() {
            nav.mesh.block_area(c, r, u64::from(ex.tuning.block_ticks));
            run.blocks += 1;
        }
        let step = out
            .locomotion
            .move_dir
            .normalize_or_zero()
            .scale(out.locomotion.desired_speed / 30.0);
        let mut p = a.pos + step;
        // The barrier the plan does not know.
        if !broken && (5.0..=9.0).contains(&p.y) && a.pos.x <= 4.7 && p.x > 4.7 {
            p.x = 4.7;
        }
        // Collision slides along walls, as a game's does.
        if !nav.mesh.is_traversable(p, LocomotionDomain::Foot) {
            let x_only = Vec3::new(p.x, a.pos.y, p.z);
            let y_only = Vec3::new(a.pos.x, p.y, p.z);
            p = if nav.mesh.is_traversable(x_only, LocomotionDomain::Foot) {
                x_only
            } else if nav.mesh.is_traversable(y_only, LocomotionDomain::Foot) {
                y_only
            } else {
                a.pos
            };
        }
        a.pos = p;
        if run.blocks > 0 && (5.0..8.0).contains(&a.pos.x) {
            run.max_y_after_block = run.max_y_after_block.max(a.pos.y);
        }
    }
    run.ex = ex;
    run
}

#[test]
fn an_unbreakable_barrier_is_blocked_and_detoured() {
    let r = walk(PolyFlags::WALKABLE, true, false);
    let s = r.ex.stats;
    assert!(r.arrived.is_some(), "never arrived: {s:?}");
    assert_eq!(r.melee, 0, "no breach on the way: no melee");
    assert!(s.stuck_sidesteps >= 1 && s.stuck_blocks >= 1, "{s:?}");
    // Past the barrier's line only by the long way (y 0-2).
    assert!(
        r.max_y_after_block < 2.5,
        "crossed at y {}",
        r.max_y_after_block
    );
}

#[test]
fn a_fence_on_the_way_is_meleed_first() {
    // The only way is a fence (4x, still routed): the plan crosses it with a breach; the agent stuck at it swings
    // first, and the swing breaks it.
    let mut flags = PolyFlags::WALKABLE;
    flags.0 |= PolyFlags::FENCE.0;
    let r = walk(flags, false, true);
    let s = r.ex.stats;
    assert!(
        s.stuck_melee >= 1 && r.melee >= 1,
        "{s:?} melee {}",
        r.melee
    );
    assert_eq!(s.stuck_blocks, 0, "{s:?}");
    assert!(r.arrived.is_some(), "never arrived: {s:?}");
}
