//! Phase 26 (BOT-PERF-2): a bot walking its route crouches under a ceiling too low to stand under.
//!
//! causeway marks the places a soldier fits only crouched (crouch-only polygons) and plans through them; the bots
//! never crouched for them, so in the game they stood at the edge of the gap (MP_012GR: the only way from the east
//! to M-COM 106 is a crouch-high gap, and attackers stood at its mouth until their claims ran out). The navigation
//! world now says which posture a place needs ([`NavWorld::posture_at`]) and the bot takes it there and a step ahead.

#![allow(clippy::expect_used)]

use nemesis_ai::{SensorConfig, TacticalAgentManager, TelemetryMask};
use nemesis_core::{NemesisRuntime, RuntimeConfig};
use nemesis_nav::{
    CostOverlay, NavBackend, NavPath, NavPosture, NavWorld, WaypointFlags, WaypointGraph,
    WaypointId,
};
use nemesis_proto::{Aabb, ActionFlags, FactionId, LocomotionDomain, Tick, Vec3, WorldSeed};
use nemesis_sim::SimArena;

const GROUND_Z: f32 = 1.0;

/// A straight corridor from x = -15 to x = 15 with a gap `x0..x1` that needs `need`.
#[derive(Debug)]
struct GapWorld {
    graph: WaypointGraph,
    x0: f32,
    x1: f32,
    need: NavPosture,
    /// A ledge jump (`WaypointAction::JumpUp`) from the route's waypoint nearest this x (review BP4 N2).
    jump_at: Option<f32>,
}

impl GapWorld {
    fn new(x0: f32, x1: f32, need: NavPosture) -> Self {
        let mut graph = WaypointGraph::new();
        for (id, x) in [(0, -15.0), (1, 0.5), (2, 15.0)] {
            graph.add_node(
                WaypointId(id),
                Vec3::new(x, 0.0, GROUND_Z),
                WaypointFlags::NONE,
            );
        }
        for (a, b) in [(0, 1), (1, 2)] {
            graph.connect_bidirectional(WaypointId(a), WaypointId(b), 1.0, WaypointFlags::NONE);
        }
        Self {
            graph,
            x0,
            x1,
            need,
            jump_at: None,
        }
    }
}

impl NavWorld for GapWorld {
    fn is_traversable(&self, point: Vec3, domain: LocomotionDomain) -> bool {
        self.graph.is_traversable(point, domain)
    }

    fn find_path(
        &self,
        start: Vec3,
        goal: Vec3,
        domain: LocomotionDomain,
        _cost: &dyn CostOverlay,
    ) -> Option<NavPath> {
        self.graph.find_path(start, goal, domain)
    }

    fn plan(
        &mut self,
        req: &nemesis_nav::NavPlanRequest,
        cost: &dyn CostOverlay,
    ) -> Result<nemesis_nav::NavPlan, nemesis_nav::PlanError> {
        let mut plan = nemesis_nav::BackendWorld::new(self.graph.clone()).plan(req, cost)?;
        if let Some(x) = self.jump_at
            && let Some(leg) = plan.legs.first_mut()
            && let Some(w) = leg
                .points
                .iter_mut()
                .min_by(|a, b| (a.pos.x - x).abs().total_cmp(&(b.pos.x - x).abs()))
        {
            w.action = nemesis_nav::WaypointAction::JumpUp;
        }
        Ok(plan)
    }

    fn posture_at(&self, point: Vec3, _domain: LocomotionDomain) -> NavPosture {
        if point.x >= self.x0 && point.x <= self.x1 {
            self.need
        } else {
            NavPosture::Stand
        }
    }
}

/// What one bot's walk from x = -15 to x = 15 through the gap showed.
#[derive(Default, Debug)]
struct Walk {
    /// Ticks inside the gap, and of those with the flag.
    inside: u32,
    inside_flag: u32,
    /// Ticks in the 0.4 m before the gap (the look-ahead's reach), and of those with the flag.
    before: u32,
    before_flag: u32,
    /// Ticks well clear of the gap with the flag.
    clear_flag: u32,
    /// Ticks sprinting inside or just before the gap, and well clear of it.
    sprint_near: u32,
    sprint_clear: u32,
    max_x: f32,
    /// Moves the arena's ceiling refused (body kinematics on: a soldier still standing at the edge).
    ceiling_stops: u32,
    /// Ticks with the jump input, and of those also crouched.
    jump: u32,
    jump_crouch: u32,
}

fn walk(need: NavPosture, flag: ActionFlags) -> Walk {
    walk_with(need, flag, false, None)
}

/// [`walk`] with the arena's stance kinematics and the gap as a real ceiling (`body`), and a ledge jump.
fn walk_with(need: NavPosture, flag: ActionFlags, body: bool, jump_at: Option<f32>) -> Walk {
    let bounds = Aabb::new(Vec3::new(-50.0, -50.0, 0.0), Vec3::new(50.0, 50.0, 5.0));
    let mut a = SimArena::new(bounds, 1.0 / 30.0);
    if body {
        a = a.with_body(nemesis_sim::BodyTuning::default());
        a.add_ceiling(
            Aabb::new(Vec3::new(0.0, -3.0, -10.0), Vec3::new(1.0, 3.0, 10.0)),
            need,
        );
    }
    let bot = a.spawn_entity(
        FactionId(1),
        LocomotionDomain::Foot,
        Vec3::new(-15.0, 0.0, GROUND_Z),
        1.0e9,
        true,
    );
    let mut rt = NemesisRuntime::new(RuntimeConfig {
        seed: WorldSeed(2601),
        ..RuntimeConfig::default()
    });
    let mut m = TacticalAgentManager::new(
        bounds,
        1.0,
        0.5,
        GROUND_Z,
        SensorConfig::default(),
        TelemetryMask::NONE,
    );
    m.set_nav_world(Box::new(GapWorld {
        jump_at,
        ..GapWorld::new(0.0, 1.0, need)
    }));
    m.set_objective(bot.index(), Vec3::new(15.0, 0.0, GROUND_Z));
    let mut w = Walk {
        max_x: f32::MIN,
        ..Walk::default()
    };
    for t in 1..=900 {
        let input = a.build_step_input(Tick(t));
        let o = rt.step(&input, &mut m);
        let x = a.entity(bot).expect("bot").transform.position.x;
        w.max_x = w.max_x.max(x);
        if let Some(c) = o.commands.iter().find(|c| c.entity_id == bot) {
            let on = u32::from(c.actions.contains(flag));
            let sprint = u32::from(c.actions.contains(ActionFlags::SPRINT));
            if c.actions.contains(ActionFlags::JUMP) {
                w.jump += 1;
                w.jump_crouch += u32::from(c.actions.contains(ActionFlags::CROUCH));
            }
            if (0.0..=1.0).contains(&x) {
                w.inside += 1;
                w.inside_flag += on;
                w.sprint_near += sprint;
            } else if (-0.4..0.0).contains(&x) {
                w.before += 1;
                w.before_flag += on;
                w.sprint_near += sprint;
            } else if !(-3.0..=4.0).contains(&x) {
                w.clear_flag += on;
                w.sprint_clear += sprint;
            }
        }
        a.apply_step_output(&o);
    }
    w.ceiling_stops = a.ceiling_stops;
    w
}

#[test]
fn a_bot_crouches_through_a_crouch_high_gap_and_stands_clear_of_it() {
    let w = walk(NavPosture::Crouch, ActionFlags::CROUCH);
    assert!(w.max_x > 10.0, "the bot did not get through: {w:?}");
    assert!(w.inside >= 3, "too few ticks inside the gap: {w:?}");
    assert_eq!(w.inside_flag, w.inside, "not crouched in the gap: {w:?}");
    // the look-ahead: down before it reaches the edge
    assert!(w.before >= 1, "no tick just before the gap: {w:?}");
    assert_eq!(
        w.before_flag, w.before,
        "not crouched just before the gap: {w:?}"
    );
    assert_eq!(w.clear_flag, 0, "crouched well clear of the gap: {w:?}");
}

#[test]
fn a_bot_does_not_sprint_into_a_low_gap() {
    let open = walk(NavPosture::Stand, ActionFlags::CROUCH);
    let low = walk(NavPosture::Crouch, ActionFlags::CROUCH);
    // it sprints on this walk where nothing is low (else the test shows nothing) ...
    assert!(
        open.sprint_near > 0 && open.sprint_clear > 0,
        "no sprint on the open walk: {open:?}"
    );
    // ... and not at or under the low ceiling
    assert_eq!(low.sprint_near, 0, "sprinted into the gap: {low:?}");
    assert!(low.sprint_clear > 0, "{low:?}");
}

/// Review BP4 N1: with stance kinematics (a crouch takes 0.25 s) a sprinter must be down before its shoulder
/// reaches the gap: the look-ahead grows with the speed. At 0.8 m alone a 7 m/s sprinter met the ceiling standing.
#[test]
fn a_sprinter_is_crouched_before_it_reaches_the_ceiling() {
    let open = walk_with(NavPosture::Stand, ActionFlags::CROUCH, true, None);
    assert!(
        open.sprint_clear > 0,
        "no sprint on the open walk: {open:?}"
    );
    let w = walk_with(NavPosture::Crouch, ActionFlags::CROUCH, true, None);
    assert!(w.max_x > 10.0, "the bot did not get through: {w:?}");
    assert_eq!(w.ceiling_stops, 0, "stood at the ceiling's edge: {w:?}");
}

/// Review BP4 N2: a ledge jump under a crouch-high place is not cancelled by the crouch (the jump goes up; the
/// posture waits until it is done).
#[test]
fn a_jump_under_a_low_ceiling_is_not_crouched() {
    let w = walk_with(NavPosture::Crouch, ActionFlags::CROUCH, false, Some(0.5));
    assert!(w.jump > 0, "no jump on the route: {w:?}");
    assert_eq!(w.jump_crouch, 0, "crouched on a jump: {w:?}");
}

#[test]
fn a_bot_goes_prone_through_a_prone_high_gap() {
    let w = walk(NavPosture::Prone, ActionFlags::PRONE);
    assert!(w.max_x > 10.0, "the bot did not get through: {w:?}");
    assert!(w.inside >= 3, "too few ticks inside the gap: {w:?}");
    assert_eq!(w.inside_flag, w.inside, "not prone in the gap: {w:?}");
    assert_eq!(
        w.before_flag, w.before,
        "not prone just before the gap: {w:?}"
    );
}

#[test]
fn a_standing_height_world_leaves_the_bot_standing() {
    let w = walk(NavPosture::Stand, ActionFlags::CROUCH);
    assert!(w.inside >= 3, "too few ticks inside the gap: {w:?}");
    assert_eq!(
        w.inside_flag + w.before_flag + w.clear_flag,
        0,
        "crouched with nothing low over it: {w:?}"
    );
}
