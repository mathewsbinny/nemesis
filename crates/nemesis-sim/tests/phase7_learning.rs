//! Phase 7 integration tests: online kill-zone learning, cross-match TacticalMemory persistence,
//! cost-aware A* detouring, TacticalBandit adaptation, and OpponentModel tracking.

use nemesis_ai::{OpponentModel, SensorConfig, TacticalAgentManager, TacticalPlay, TelemetryMask};
use nemesis_core::{NemesisRuntime, RuntimeConfig};
use nemesis_proto::{Aabb, FactionId, LocomotionDomain, Tick, Vec3, WorldEvent, WorldSeed, ZoneId};
use nemesis_sim::{ScheduledTrigger, SimArena, run_scenario};

#[test]
fn cross_match_kill_zone_memory_makes_agents_detour_around_learned_ambush() {
    let bounds = Aabb::new(Vec3::new(-20.0, -20.0, 0.0), Vec3::new(20.0, 20.0, 5.0));

    // Match 1: Blue agent walks through (0, 0) and suffers repeated ambush damage there.
    let mut arena1 = SimArena::new(bounds, 1.0 / 30.0);
    let victim = arena1.spawn_entity(
        FactionId(1),
        LocomotionDomain::Foot,
        Vec3::new(0.0, 0.0, 1.0),
        200.0,
        true,
    );
    for t in [2u64, 4, 6] {
        arena1.add_trigger(ScheduledTrigger {
            tick: Tick(t),
            obstacle_deltas: Vec::new(),
            events: vec![WorldEvent::DamageTaken {
                victim,
                attacker: None,
                amount: 60.0,
                impact_pos: Vec3::new(0.0, 0.0, 1.0),
            }],
        });
    }
    let mut rt1 = NemesisRuntime::new(RuntimeConfig {
        seed: WorldSeed(701),
        ..RuntimeConfig::default()
    });
    let mut mgr1 = TacticalAgentManager::new(
        bounds,
        1.0,
        0.5,
        1.0,
        SensorConfig::default(),
        TelemetryMask::NONE,
    );
    assert!(run_scenario(&mut arena1, &mut rt1, &mut mgr1, 10, false).is_ok());

    // Persist Match 1's learned kill-zone memory to binary bytes.
    let memory_bytes = mgr1.export_tactical_memory(FactionId(1));
    assert!(memory_bytes.is_some());
    let Some(memory_bytes) = memory_bytes else {
        return;
    };

    // Match 2: Fresh runtime & manager load Match 1's memory. Agent must detour around (0, 0)
    // when navigating from (-10, 0) to (10, 0) even with zero physical walls!
    let mut arena2 = SimArena::new(bounds, 1.0 / 30.0);
    let runner = arena2.spawn_entity(
        FactionId(1),
        LocomotionDomain::Foot,
        Vec3::new(-10.0, 0.0, 1.0),
        100.0,
        true,
    );
    let mut rt2 = NemesisRuntime::new(RuntimeConfig {
        seed: WorldSeed(702),
        ..RuntimeConfig::default()
    });
    let mut mgr2 = TacticalAgentManager::new(
        bounds,
        1.0,
        0.5,
        1.0,
        SensorConfig::default(),
        TelemetryMask::NONE,
    );
    assert!(
        mgr2.import_tactical_memory(FactionId(1), &memory_bytes)
            .is_ok()
    );
    mgr2.set_objective(0, Vec3::new(10.0, 0.0, 1.0));

    let mut max_abs_y: f32 = 0.0;
    for t in 1..=200u64 {
        let input = arena2.build_step_input(Tick(t));
        let out = rt2.step(&input, &mut mgr2);
        arena2.apply_step_output(&out);
        if let Some(e) = arena2.entity(runner) {
            max_abs_y = max_abs_y.max(e.transform.position.y.abs());
        }
    }

    // Without learned kill-zone memory, the agent walks straight along y == 0.
    // With Match 1's memory imported, A* detours laterally around the (0, 0) ambush zone!
    assert!(
        max_abs_y >= 2.5,
        "expected agent to detour laterally around learned kill-zone at (0,0); max_abs_y={max_abs_y}"
    );
    let final_pos = arena2
        .entity(runner)
        .map_or(Vec3::ZERO, |e| e.transform.position);
    assert!(
        final_pos.distance(Vec3::new(10.0, 0.0, 1.0)) < 1.5,
        "expected agent to still reach objective after detour; final_pos={final_pos:?}"
    );
}

#[test]
fn opponent_model_and_tactical_bandit_adapt_to_enemy_patterns() {
    let mut opp = OpponentModel::new();
    for _ in 0..4 {
        opp.record_enemy_activity(ZoneId(2), 1.5);
        opp.record_enemy_activity(ZoneId(1), 0.2);
    }
    assert_eq!(opp.most_targeted_zone(), Some(ZoneId(2)));
    assert!(opp.expected_pressure(ZoneId(2)) > opp.expected_pressure(ZoneId(1)));

    let bounds = Aabb::new(Vec3::new(-20.0, -20.0, 0.0), Vec3::new(20.0, 20.0, 5.0));
    let mut mgr = TacticalAgentManager::new(
        bounds,
        1.0,
        0.5,
        1.0,
        SensorConfig::default(),
        TelemetryMask::NONE,
    );
    let bandit = mgr.tactical_bandit_mut(FactionId(1));
    for _ in 0..6 {
        bandit.record_outcome(TacticalPlay::FlankLeft, 0.1);
        bandit.record_outcome(TacticalPlay::FlankRight, 0.9);
    }
    assert_eq!(bandit.select_play(), TacticalPlay::FlankRight);
}
