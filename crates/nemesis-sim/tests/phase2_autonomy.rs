//! Phase 2 integration tests: autonomous obstacle navigation, non-omniscient perception,
//! auditory investigation, 1v1 tactical combat with cover & telemetry, and replay parity.

use nemesis_ai::{AgentTraceEvent, SensorConfig, TacticalAgentManager, TelemetryMask};
use nemesis_core::{NemesisRuntime, RuntimeConfig, WorkBudget};
use nemesis_proto::{
    Aabb, AgentId, EntityStateFlags, FactionId, HostCapabilities, LocomotionDomain, ObstacleId,
    ReplayFile, Tick, Vec3, WorldEvent, WorldSeed,
};
use nemesis_sim::{ScheduledTrigger, SimArena, run_scenario, verify_replay};

mod ratchet;

#[test]
fn agent_navigates_around_wall_to_reach_objective() {
    let bounds = Aabb::new(Vec3::new(-20.0, -20.0, 0.0), Vec3::new(20.0, 20.0, 5.0));
    let mut arena = SimArena::new(bounds, 1.0 / 30.0);
    let agent_ent = arena.spawn_entity(
        FactionId(1),
        LocomotionDomain::Foot,
        Vec3::new(-12.0, 0.0, 1.0),
        100.0,
        true,
    );
    // Central wall forcing a detour around y = +/-7.
    arena.add_obstacle(
        ObstacleId(1),
        Aabb::new(Vec3::new(-1.0, -7.0, 0.0), Vec3::new(1.0, 7.0, 3.0)),
        true,
        true,
    );

    let mut runtime = NemesisRuntime::new(RuntimeConfig {
        seed: WorldSeed(101),
        ..RuntimeConfig::default()
    });
    let mut manager = TacticalAgentManager::new(
        bounds,
        1.0,
        0.5,
        1.0,
        SensorConfig::default(),
        TelemetryMask::NONE,
    );
    let goal = Vec3::new(12.0, 0.0, 1.0);
    manager.set_objective(0, goal);

    let res = run_scenario(&mut arena, &mut runtime, &mut manager, 300, false);
    assert!(res.is_ok());

    let final_pos = arena
        .entity(agent_ent)
        .map_or(Vec3::ZERO, |e| e.transform.position);
    assert!(
        final_pos.distance(goal) < 1.5,
        "agent failed to navigate around wall to goal; final_pos={final_pos:?}"
    );
}

#[test]
fn non_omniscient_agent_investigates_auditory_contact_behind_wall() {
    let bounds = Aabb::new(Vec3::new(-20.0, -20.0, 0.0), Vec3::new(20.0, 20.0, 5.0));
    let mut arena = SimArena::new(bounds, 1.0 / 30.0);
    let listener = arena.spawn_entity(
        FactionId(1),
        LocomotionDomain::Foot,
        Vec3::new(-8.0, 0.0, 1.0),
        100.0,
        true,
    );
    let hidden_enemy = arena.spawn_entity(
        FactionId(2),
        LocomotionDomain::Foot,
        Vec3::new(8.0, 0.0, 1.0),
        100.0,
        false,
    );
    arena.add_obstacle(
        ObstacleId(10),
        Aabb::new(Vec3::new(-1.0, -6.0, 0.0), Vec3::new(1.0, 6.0, 3.0)),
        true,
        true,
    );
    // At tick 15, hidden enemy emits a loud sound from behind the wall.
    arena.add_trigger(ScheduledTrigger {
        tick: Tick(15),
        obstacle_deltas: Vec::new(),
        events: vec![WorldEvent::SoundEmitted {
            source: Some(hidden_enemy),
            position: Vec3::new(8.0, 0.0, 1.0),
            loudness: 1.0,
        }],
    });

    let mut runtime = NemesisRuntime::new(RuntimeConfig {
        seed: WorldSeed(202),
        ..RuntimeConfig::default()
    });
    let mut manager = TacticalAgentManager::new(
        bounds,
        1.0,
        0.5,
        1.0,
        SensorConfig::default(),
        TelemetryMask::DECISION,
    );

    // Run 10 ticks before the sound: agent must NOT know about hidden enemy.
    let pre = run_scenario(&mut arena, &mut runtime, &mut manager, 10, false);
    assert!(pre.is_ok());
    let belief_pre = manager.belief_for(AgentId::new(0, 0));
    assert!(belief_pre.is_some_and(|b| b.contact_count() == 0));

    // Continue through tick 120: agent hears sound at tick 15 and moves around wall to investigate.
    for tick_idx in 11..=120u64 {
        let input = arena.build_step_input(Tick(tick_idx));
        let output = runtime.step(&input, &mut manager);
        arena.apply_step_output(&output);
    }

    let investigated = manager.telemetry().events().iter().any(|ev| {
        matches!(
            ev,
            AgentTraceEvent::UtilityDecision {
                chosen: "InvestigateContact",
                ..
            }
        )
    });
    assert!(
        investigated,
        "expected agent to choose InvestigateContact after sound"
    );

    let pos = arena
        .entity(listener)
        .map_or(Vec3::ZERO, |e| e.transform.position);
    assert!(
        pos.x > -7.0 || pos.y.abs() > 1.0,
        "expected agent to move from start to investigate; pos={pos:?}"
    );
}

#[test]
fn tactical_1v1_duel_takes_cover_emits_telemetry_and_replays_bit_identically() {
    let bounds = Aabb::new(Vec3::new(-25.0, -25.0, 0.0), Vec3::new(25.0, 25.0, 5.0));
    let mut arena = SimArena::new(bounds, 1.0 / 30.0);
    let blue = arena.spawn_entity(
        FactionId(1),
        LocomotionDomain::Foot,
        Vec3::new(-10.0, 0.0, 1.0),
        100.0,
        true,
    );
    let red = arena.spawn_entity(
        FactionId(2),
        LocomotionDomain::Foot,
        Vec3::new(10.0, 0.0, 1.0),
        100.0,
        true,
    );
    // Cover pillars offset from the center line so agents start with LOS and can duck into cover.
    arena.add_obstacle(
        ObstacleId(1),
        Aabb::new(Vec3::new(-6.0, 3.0, 0.0), Vec3::new(-4.0, 6.0, 3.0)),
        true,
        true,
    );
    arena.add_obstacle(
        ObstacleId(2),
        Aabb::new(Vec3::new(4.0, -6.0, 0.0), Vec3::new(6.0, -3.0, 3.0)),
        true,
        true,
    );

    let budget = WorkBudget {
        max_items_per_tick: 2,
    };
    let mut runtime = NemesisRuntime::new(RuntimeConfig {
        seed: WorldSeed(9001),
        capabilities: HostCapabilities::default(),
        replan_budget: budget,
        record_replay: true,
    });
    let mut manager = TacticalAgentManager::new(
        bounds,
        1.0,
        0.5,
        1.0,
        SensorConfig {
            vision_cos_half_fov: -1.0, // 360-deg awareness for symmetric duel start
            ..SensorConfig::default()
        },
        TelemetryMask::ALL,
    );

    let report = run_scenario(&mut arena, &mut runtime, &mut manager, 150, true);
    assert!(report.is_ok());
    let Ok(report) = report else {
        return;
    };

    // At least one agent should have taken damage and triggered TakeCover or EngageThreat.
    let blue_hp = arena.entity(blue).map_or(100.0, |e| e.health);
    let red_hp = arena.entity(red).map_or(100.0, |e| e.health);
    assert!(
        blue_hp < 100.0 || red_hp < 100.0,
        "expected active engagement in 1v1 duel (blue={blue_hp}, red={red_hp})"
    );
    assert!(
        !arena
            .entity(blue)
            .is_some_and(|e| e.flags.contains(EntityStateFlags::ALIVE) && blue_hp <= 0.0)
    );

    let took_cover = manager.telemetry().events().iter().any(|ev| {
        matches!(
            ev,
            AgentTraceEvent::UtilityDecision {
                chosen: "TakeCover",
                ..
            }
        )
    });
    assert!(took_cover, "expected injured agent to arbitrate TakeCover");

    // Verify full .nemreplay binary roundtrip reproduces every tick bit-identically without SimArena.
    let Some(replay) = report.replay else {
        panic!("expected replay");
    };
    let bytes = replay.encode();
    let decoded = ReplayFile::decode(&bytes);
    assert!(decoded.is_ok());
    if let Ok(decoded) = decoded {
        let mut replay_manager = TacticalAgentManager::new(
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
        let verified = verify_replay(&decoded, budget, &mut replay_manager);
        assert!(verified.is_ok());
        if let Ok(outputs) = verified {
            let hashes: Vec<u64> = outputs.iter().map(|o| o.state_hash).collect();
            assert_eq!(hashes, report.tick_hashes);
        }
    }
    ratchet::check(
        "phase2_duel",
        &format!("{:016x}", report.tick_hashes.last().copied().unwrap_or(0)),
    );
}

#[test]
fn empty_vehicle_of_no_faction_is_not_a_threat() {
    // A parked, empty vehicle has no side (`FactionId::NONE`): the agent walks past it to its objective instead of
    // stopping to engage it (round BOT-MOVE1: the live bots stood still facing parked vehicles).
    let bounds = Aabb::new(Vec3::new(-20.0, -20.0, 0.0), Vec3::new(20.0, 20.0, 5.0));
    let mut arena = SimArena::new(bounds, 1.0 / 30.0);
    let agent_ent = arena.spawn_entity(
        FactionId(1),
        LocomotionDomain::Foot,
        Vec3::new(-12.0, 0.0, 1.0),
        100.0,
        true,
    );
    let _parked = arena.spawn_entity(
        FactionId::NONE,
        LocomotionDomain::Wheeled,
        Vec3::new(0.0, 4.0, 1.0),
        100.0,
        false,
    );
    let mut runtime = NemesisRuntime::new(RuntimeConfig {
        seed: WorldSeed(107),
        ..RuntimeConfig::default()
    });
    let mut manager = TacticalAgentManager::new(
        bounds,
        1.0,
        0.5,
        1.0,
        SensorConfig::default(),
        TelemetryMask::NONE,
    );
    let goal = Vec3::new(12.0, 0.0, 1.0);
    manager.set_objective(0, goal);
    let res = run_scenario(&mut arena, &mut runtime, &mut manager, 300, false);
    assert!(res.is_ok());
    let final_pos = arena
        .entity(agent_ent)
        .map_or(Vec3::ZERO, |e| e.transform.position);
    assert!(
        final_pos.distance(goal) < 1.5,
        "agent stopped short of its objective near the empty vehicle; final_pos={final_pos:?}"
    );
}
