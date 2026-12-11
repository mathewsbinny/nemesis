//! Phase 12 (round CW12) integration tests: `TacticalAgentManager` on a `NavWorld`, with navigation events
//! carried by the replay stream (`WorldEvent::Nav`, protocol 0.2) so a replay reproduces the navigation world.
//!
//! The world here is a small test backend over two waypoint graphs: a long way round, and a gate that a
//! `LinkState` event opens. Engine adapters (causeway's bridge) run the multimodal scenarios in their own
//! repositories against the same contract.

use nemesis_ai::{SensorConfig, TacticalAgentManager, TelemetryMask};
use nemesis_core::{NemesisRuntime, RuntimeConfig, WorkBudget};
use nemesis_nav::{
    CostOverlay, NavBackend, NavCaps, NavChange, NavEvent, NavPath, NavWorld, WaypointFlags,
    WaypointGraph, WaypointId,
};
use nemesis_proto::{Aabb, FactionId, LocomotionDomain, ReplayFile, Tick, Vec3, WorldSeed};
use nemesis_sim::{ScheduledTrigger, SimArena, run_scenario, verify_replay};

mod ratchet;

/// A field 40 m wide with a wall at x = 0 from y = -15 to 15; the way round goes by y = 18. A gate in the
/// wall (link 7) opens on a `LinkState` event.
#[derive(Debug, Clone)]
struct GateWorld {
    closed: WaypointGraph,
    open: WaypointGraph,
    gate_open: bool,
    version: u64,
}

impl GateWorld {
    fn new() -> Self {
        let pts = [
            (0, -15.0, 0.0),
            (1, -5.0, 18.0),
            (2, 5.0, 18.0),
            (3, 15.0, 0.0),
            (4, -2.0, 0.0),
            (5, 2.0, 0.0),
        ];
        let mut closed = WaypointGraph::new();
        for (id, x, y) in pts {
            closed.add_node(WaypointId(id), Vec3::new(x, y, 1.0), WaypointFlags::NONE);
        }
        for (a, b) in [(0, 1), (1, 2), (2, 3), (0, 4), (5, 3)] {
            closed.connect_bidirectional(WaypointId(a), WaypointId(b), 1.0, WaypointFlags::NONE);
        }
        let mut open = closed.clone();
        open.connect_bidirectional(WaypointId(4), WaypointId(5), 1.0, WaypointFlags::NONE);
        Self {
            closed,
            open,
            gate_open: false,
            version: 0,
        }
    }

    fn graph(&self) -> &WaypointGraph {
        if self.gate_open {
            &self.open
        } else {
            &self.closed
        }
    }
}

impl NavWorld for GateWorld {
    fn is_traversable(&self, point: Vec3, domain: LocomotionDomain) -> bool {
        self.graph().is_traversable(point, domain)
    }

    fn find_path(
        &self,
        start: Vec3,
        goal: Vec3,
        domain: LocomotionDomain,
        _cost: &dyn CostOverlay,
    ) -> Option<NavPath> {
        self.graph().find_path(start, goal, domain)
    }

    fn capabilities(&self) -> NavCaps {
        NavCaps {
            events: true,
            ..NavCaps::default()
        }
    }

    fn plan(
        &mut self,
        req: &nemesis_nav::NavPlanRequest,
        cost: &dyn CostOverlay,
    ) -> Result<nemesis_nav::NavPlan, nemesis_nav::PlanError> {
        // The single-domain adapter's plan over the current graph.
        let mut inner = nemesis_nav::BackendWorld::new(self.graph().clone());
        inner.plan(req, cost)
    }

    fn apply_event(&mut self, event: &NavEvent) -> NavChange {
        if let NavEvent::LinkState { link: 7, open } = *event
            && open != self.gate_open
        {
            self.gate_open = open;
            self.version += 1;
            return NavChange {
                world_changed: true,
                vehicles_changed: false,
            };
        }
        NavChange::default()
    }

    fn version(&self) -> u64 {
        self.version
    }
}

fn run(open_at: Option<u64>, record: bool) -> (Vec3, Option<ReplayFile>, u64) {
    let bounds = Aabb::new(Vec3::new(-20.0, -20.0, 0.0), Vec3::new(20.0, 20.0, 5.0));
    let mut arena = SimArena::new(bounds, 1.0 / 30.0);
    let ent = arena.spawn_entity(
        FactionId(1),
        LocomotionDomain::Foot,
        Vec3::new(-15.0, 0.0, 1.0),
        100.0,
        true,
    );
    if let Some(t) = open_at {
        arena.add_trigger(ScheduledTrigger {
            tick: Tick(t),
            obstacle_deltas: Vec::new(),
            events: vec![
                NavEvent::LinkState {
                    link: 7,
                    open: true,
                }
                .to_world_event(),
            ],
        });
    }
    let mut runtime = NemesisRuntime::new(RuntimeConfig {
        seed: WorldSeed(1212),
        record_replay: record,
        ..RuntimeConfig::default()
    });
    let mut mgr = manager();
    let res = run_scenario(&mut arena, &mut runtime, &mut mgr, 240, record);
    let Ok(report) = res else {
        panic!("scenario failed: {res:?}");
    };
    let pos = arena
        .entity(ent)
        .map_or(Vec3::ZERO, |e| e.transform.position);
    (pos, report.replay, report.final_state_hash)
}

fn manager() -> TacticalAgentManager {
    let bounds = Aabb::new(Vec3::new(-20.0, -20.0, 0.0), Vec3::new(20.0, 20.0, 5.0));
    let mut mgr = TacticalAgentManager::new(
        bounds,
        1.0,
        0.5,
        1.0,
        SensorConfig::default(),
        TelemetryMask::NONE,
    );
    mgr.set_nav_world(Box::new(GateWorld::new()));
    mgr.set_objective(0, Vec3::new(15.0, 0.0, 1.0));
    mgr
}

#[test]
fn nav_world_drives_movement_and_events_open_a_shortcut() {
    // Closed gate: the long way round (about 54 m) takes the whole run.
    let (closed_pos, _, _) = run(None, false);
    // Opened at tick 30: the agent replans through the gate (30 m) and arrives well inside 240 ticks.
    let (open_pos, _, _) = run(Some(30), false);
    let goal = Vec3::new(15.0, 0.0, 1.0);
    assert!(
        open_pos.distance(goal) < 1.5,
        "did not take the opened gate: {open_pos:?}"
    );
    assert!(
        closed_pos.distance(goal) > open_pos.distance(goal) + 3.0,
        "closed {closed_pos:?} open {open_pos:?}"
    );
}

#[test]
fn replays_carry_nav_events_and_reproduce_the_run() {
    let (_, replay, hash) = run(Some(30), true);
    let Some(replay) = replay else {
        panic!("no replay recorded");
    };
    assert!(
        replay.frames.iter().any(|f| f
            .input
            .events
            .iter()
            .any(|e| matches!(e, nemesis_proto::WorldEvent::Nav(_)))),
        "the nav event is not in the replay"
    );
    // Through the binary format and back, then verified against a fresh manager and world.
    let decoded = ReplayFile::decode(&replay.encode());
    let Ok(decoded) = decoded else {
        panic!("decode failed: {decoded:?}");
    };
    let mut fresh = manager();
    let out = verify_replay(&decoded, WorkBudget::default(), &mut fresh);
    let Ok(out) = out else {
        panic!("replay diverged: {out:?}");
    };
    assert_eq!(out.last().map(|o| o.state_hash), Some(hash));
    ratchet::check("phase12_nav_event_shortcut", &format!("{hash:016x}"));
    // Without the event the replay diverges (the event is what changed the run).
    let mut stripped = decoded.clone();
    for f in &mut stripped.frames {
        f.input
            .events
            .retain(|e| !matches!(e, nemesis_proto::WorldEvent::Nav(_)));
    }
    let mut fresh = manager();
    assert!(verify_replay(&stripped, WorkBudget::default(), &mut fresh).is_err());
}

#[test]
fn nav_events_reach_the_world_on_ticks_without_an_active_agent() {
    // A level reports its destruction state while it loads, before any bot spawns: the event still reaches the
    // navigation world (the command layer runs once per tick, not once per deciding agent).
    let mut runtime = NemesisRuntime::new(RuntimeConfig {
        seed: WorldSeed(1213),
        ..RuntimeConfig::default()
    });
    let mut mgr = manager();
    let mut input = nemesis_proto::WorldStepInput::empty(Tick(1), 1.0 / 30.0);
    input.events.push(
        NavEvent::LinkState {
            link: 7,
            open: true,
        }
        .to_world_event(),
    );
    let out = runtime.step(&input, &mut mgr);
    assert!(out.commands.is_empty(), "no agent is registered");
    assert_eq!(mgr.nav_world().map(NavWorld::version), Some(1));
}

/// The test world keeps the `NavWorld` contract (`nemesis_nav::conformance`, rounds TEST-GAPS1 and BOT-CONTRACT1):
/// with events, its gate's `LinkState` moves the version once and the same event again changes nothing.
#[test]
fn the_gate_world_conforms() {
    let mut site = nemesis_nav::conformance::Site::new(
        LocomotionDomain::Foot,
        vec![(Vec3::new(-15.0, 0.0, 1.0), Vec3::new(15.0, 0.0, 1.0))],
        None,
    );
    site.snap = 1.0;
    site.world_events = vec![NavEvent::LinkState {
        link: 7,
        open: true,
    }];
    let r = nemesis_nav::conformance::check(&GateWorld::new, &site);
    r.assert_ok();
    assert!(
        r.rules().contains(&"NW-EV-6"),
        "the gate's event is checked"
    );
}
