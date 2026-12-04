//! Phase 9 integration tests: human-like Aimer reaction delay & skill tiers, local separation
//! anti-clumping steering, reload-in-cover, and 3D NavMesh funnel smoothing.

use nemesis_ai::{SensorConfig, SkillTier, TacticalAgentManager, TelemetryMask};
use nemesis_core::{NemesisRuntime, RuntimeConfig};
use nemesis_nav::{NavBackend, NavMesh, PolyFlags, PolyId};
use nemesis_proto::{Aabb, ActionFlags, FactionId, LocomotionDomain, Tick, Vec3, WorldSeed};
use nemesis_sim::SimArena;

#[test]
fn recruit_does_not_snap_fire_on_tick_1_and_reloads_when_magazine_empties() {
    let bounds = Aabb::new(Vec3::new(-25.0, -25.0, 0.0), Vec3::new(25.0, 25.0, 5.0));
    let mut arena = SimArena::new(bounds, 1.0 / 30.0);

    // Recruit facing +X sees a high-HP target straight ahead at +X.
    arena.spawn_entity(
        FactionId(1),
        LocomotionDomain::Foot,
        Vec3::new(-8.0, 0.0, 1.0),
        100.0,
        true,
    );
    arena.spawn_entity(
        FactionId(2),
        LocomotionDomain::Stationary,
        Vec3::new(8.0, 0.0, 1.0),
        1000.0, // High HP so Recruit empties its 10-round mag and must reload
        false,
    );

    let mut rt = NemesisRuntime::new(RuntimeConfig {
        seed: WorldSeed(901),
        ..RuntimeConfig::default()
    });
    let mut mgr = TacticalAgentManager::new(
        bounds,
        1.0,
        0.5,
        1.0,
        SensorConfig {
            vision_cos_half_fov: -1.0,
            ..SensorConfig::default()
        },
        TelemetryMask::NONE,
    );
    mgr.set_skill_tier(0, SkillTier::Recruit);

    let mut first_shot_tick = None;
    let mut saw_reload = false;
    for t in 1..=140u64 {
        let input = arena.build_step_input(Tick(t));
        let out = rt.step(&input, &mut mgr);
        if let Some(cmd) = out.commands.first() {
            if (cmd.actions.0 & ActionFlags::FIRE_PRIMARY.0) != 0 && first_shot_tick.is_none() {
                first_shot_tick = Some(t);
            }
            if (cmd.actions.0 & ActionFlags::RELOAD.0) != 0 {
                saw_reload = true;
            }
        }
        arena.apply_step_output(&out);
    }

    assert!(
        first_shot_tick.is_some_and(|t| t >= 12),
        "Recruit should respect reaction delay (>=12 ticks); first_shot_tick={first_shot_tick:?}"
    );
    assert!(
        saw_reload,
        "expected agent to emit ActionFlags::RELOAD after emptying magazine"
    );
}

#[test]
fn local_separation_spreads_clumped_allies_apart() {
    let bounds = Aabb::new(Vec3::new(-20.0, -20.0, 0.0), Vec3::new(20.0, 20.0, 5.0));
    let mut arena = SimArena::new(bounds, 1.0 / 30.0);

    // Two allies spawned almost on top of each other (0.3m apart).
    let a = arena.spawn_entity(
        FactionId(1),
        LocomotionDomain::Foot,
        Vec3::new(0.0, 0.0, 1.0),
        100.0,
        true,
    );
    let b = arena.spawn_entity(
        FactionId(1),
        LocomotionDomain::Foot,
        Vec3::new(0.3, 0.0, 1.0),
        100.0,
        true,
    );

    let mut rt = NemesisRuntime::new(RuntimeConfig {
        seed: WorldSeed(902),
        ..RuntimeConfig::default()
    });
    let mut mgr = TacticalAgentManager::new(
        bounds,
        1.0,
        0.5,
        1.0,
        SensorConfig::default(),
        TelemetryMask::NONE,
    );

    for t in 1..=30u64 {
        let input = arena.build_step_input(Tick(t));
        let out = rt.step(&input, &mut mgr);
        arena.apply_step_output(&out);
    }

    let pa = arena.entity(a).map_or(Vec3::ZERO, |e| e.transform.position);
    let pb = arena.entity(b).map_or(Vec3::ZERO, |e| e.transform.position);
    assert!(
        pa.distance(pb) >= 1.5,
        "expected local separation to spread allies apart; dist={}",
        pa.distance(pb)
    );
}

#[test]
fn navmesh_funnel_pulls_straight_path_across_wide_corridor() {
    let mut mesh = NavMesh::new(1.5);
    // Three wide adjacent polygons; start and goal have a straight line through all portals.
    mesh.add_polygon(
        PolyId(1),
        vec![
            Vec3::new(0.0, -10.0, 0.0),
            Vec3::new(10.0, -10.0, 0.0),
            Vec3::new(10.0, 10.0, 0.0),
            Vec3::new(0.0, 10.0, 0.0),
        ],
        PolyFlags::WALKABLE,
    );
    mesh.add_polygon(
        PolyId(2),
        vec![
            Vec3::new(10.0, -10.0, 0.0),
            Vec3::new(20.0, -10.0, 0.0),
            Vec3::new(20.0, 10.0, 0.0),
            Vec3::new(10.0, 10.0, 0.0),
        ],
        PolyFlags::WALKABLE,
    );
    mesh.add_polygon(
        PolyId(3),
        vec![
            Vec3::new(20.0, -10.0, 0.0),
            Vec3::new(30.0, -10.0, 0.0),
            Vec3::new(30.0, 10.0, 0.0),
            Vec3::new(20.0, 10.0, 0.0),
        ],
        PolyFlags::WALKABLE,
    );
    mesh.connect_portal_edge(
        PolyId(1),
        PolyId(2),
        Vec3::new(10.0, 10.0, 0.0),
        Vec3::new(10.0, -10.0, 0.0),
        1.0,
    );
    mesh.connect_portal_edge(
        PolyId(2),
        PolyId(3),
        Vec3::new(20.0, 10.0, 0.0),
        Vec3::new(20.0, -10.0, 0.0),
        1.0,
    );

    // Start at y = 8, goal at y = 8 -> funnel should collapse intermediate portal midpoints (y=0)
    // into a direct straight-line waypoint straight to goal!
    let path = mesh.find_path(
        Vec3::new(2.0, 8.0, 0.0),
        Vec3::new(28.0, 8.0, 0.0),
        LocomotionDomain::Foot,
    );
    assert!(path.is_some());
    if let Some(p) = path {
        assert_eq!(
            p.waypoints.len(),
            1,
            "expected funnel string-pulling to collapse straight corridor into 1 goal waypoint; got {:?}",
            p.waypoints
        );
    }
}
