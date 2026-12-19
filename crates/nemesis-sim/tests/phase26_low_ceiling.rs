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
        nemesis_nav::BackendWorld::new(self.graph.clone()).plan(req, cost)
    }

    fn posture_at(&self, point: Vec3, _domain: LocomotionDomain) -> NavPosture {
        if point.x >= self.x0 && point.x <= self.x1 {
            self.need
        } else {
            NavPosture::Stand
        }
    }
}

/// One bot walks from x = -15 to x = 15 through the gap: (ticks it was inside the gap, of those with `flag` in its
/// command, ticks well clear of the gap with `flag`, the furthest x it reached).
fn walk(need: NavPosture, flag: ActionFlags) -> (u32, u32, u32, f32) {
    let bounds = Aabb::new(Vec3::new(-50.0, -50.0, 0.0), Vec3::new(50.0, 50.0, 5.0));
    let mut a = SimArena::new(bounds, 1.0 / 30.0);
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
    m.set_nav_world(Box::new(GapWorld::new(0.0, 1.0, need)));
    m.set_objective(bot.index(), Vec3::new(15.0, 0.0, GROUND_Z));
    let (mut inside, mut inside_flag, mut clear_flag, mut max_x) = (0, 0, 0, f32::MIN);
    for t in 1..=900 {
        let input = a.build_step_input(Tick(t));
        let o = rt.step(&input, &mut m);
        let x = a.entity(bot).expect("bot").transform.position.x;
        max_x = max_x.max(x);
        if let Some(c) = o.commands.iter().find(|c| c.entity_id == bot) {
            let on = c.actions.contains(flag);
            if (0.0..=1.0).contains(&x) {
                inside += 1;
                inside_flag += u32::from(on);
            } else if !(-3.0..=3.0).contains(&x) {
                clear_flag += u32::from(on);
            }
        }
        a.apply_step_output(&o);
    }
    (inside, inside_flag, clear_flag, max_x)
}

#[test]
fn a_bot_crouches_through_a_crouch_high_gap_and_stands_clear_of_it() {
    let (inside, crouched, clear, max_x) = walk(NavPosture::Crouch, ActionFlags::CROUCH);
    assert!(
        max_x > 10.0,
        "the bot did not get through (furthest x {max_x})"
    );
    assert!(inside >= 3, "only {inside} ticks inside the gap");
    assert_eq!(
        crouched, inside,
        "{crouched} of {inside} ticks in the gap crouched"
    );
    assert_eq!(clear, 0, "{clear} ticks crouched well clear of the gap");
}

#[test]
fn a_bot_goes_prone_through_a_prone_high_gap() {
    let (inside, prone, _, max_x) = walk(NavPosture::Prone, ActionFlags::PRONE);
    assert!(
        max_x > 10.0,
        "the bot did not get through (furthest x {max_x})"
    );
    assert!(inside >= 3, "only {inside} ticks inside the gap");
    assert_eq!(prone, inside, "{prone} of {inside} ticks in the gap prone");
}

#[test]
fn a_standing_height_world_leaves_the_bot_standing() {
    let (inside, crouched, clear, _) = walk(NavPosture::Stand, ActionFlags::CROUCH);
    assert!(inside >= 3, "only {inside} ticks inside the gap");
    assert_eq!(
        crouched + clear,
        0,
        "the bot crouched with nothing low over it"
    );
}
