//! Phase 3 integration tests: non-omniscient squad intel sharing, fix-and-flank orders,
//! cover-slot deconfliction, automatic leader succession, and squad replay parity.

use nemesis_ai::{
    AgentTraceEvent, ContactSource, CoverQuery, CoverReservationTable, SensorConfig,
    TacticalAgentManager, TelemetryMask,
};
use nemesis_core::{NemesisRuntime, RuntimeConfig, SpatialProxy, WorkBudget};
use nemesis_nav::NavGrid2D;
use nemesis_proto::{
    Aabb, AgentId, EntityId, FactionId, HostCapabilities, LocomotionDomain, ObstacleDelta,
    ObstacleId, ReplayFile, Tick, Vec3, WorldEvent, WorldSeed,
};
use nemesis_sim::{ScheduledTrigger, SimArena, run_scenario, verify_replay};

mod ratchet;

#[test]
fn squad_shares_intel_non_omnisciently_via_command_node() {
    let bounds = Aabb::new(Vec3::new(-25.0, -25.0, 0.0), Vec3::new(25.0, 25.0, 5.0));
    let mut arena = SimArena::new(bounds, 1.0 / 30.0);

    // Agent 0 (Spotter) has clear LOS to enemy; Agent 1 (Flanker) is behind a wall with NO LOS.
    arena.spawn_entity(
        FactionId(1),
        LocomotionDomain::Foot,
        Vec3::new(-10.0, 8.0, 1.0),
        100.0,
        true,
    );
    arena.spawn_entity(
        FactionId(1),
        LocomotionDomain::Foot,
        Vec3::new(-10.0, -4.0, 1.0),
        100.0,
        true,
    );
    arena.spawn_entity(
        FactionId(2),
        LocomotionDomain::Foot,
        Vec3::new(10.0, 2.0, 1.0),
        100.0,
        false,
    );
    // Wall blocks Agent 1 (-10, -4) -> Enemy (10, 2), but NOT Agent 0 (-10, 8) -> Enemy (10, 2).
    arena.add_obstacle(
        ObstacleId(1),
        Aabb::new(Vec3::new(-2.0, -8.0, 0.0), Vec3::new(2.0, 2.0, 3.0)),
        true,
        true,
    );

    let mut runtime = NemesisRuntime::new(RuntimeConfig {
        seed: WorldSeed(301),
        ..RuntimeConfig::default()
    });
    let mut manager = TacticalAgentManager::new(
        bounds,
        1.0,
        0.5,
        1.0,
        SensorConfig {
            vision_cos_half_fov: -1.0,
            ..SensorConfig::default()
        },
        TelemetryMask::COMMAND,
    );
    let squad_id = manager.create_squad(FactionId(1));
    manager.assign_agent_to_squad(0, squad_id);
    manager.assign_agent_to_squad(1, squad_id);

    let res = run_scenario(&mut arena, &mut runtime, &mut manager, 15, false);
    assert!(res.is_ok());

    // Agent 1 (behind wall) must have received the enemy contact via squad Report!
    let flanker_belief = manager.belief_for(AgentId::new(1, 0));
    assert!(flanker_belief.is_some());
    if let Some(b) = flanker_belief {
        assert!(
            b.contact_count() >= 1,
            "expected occluded squadmate to receive squad contact report"
        );
        let has_report = b.contacts().any(|c| c.source == ContactSource::Report);
        assert!(
            has_report,
            "expected contact source to be ContactSource::Report"
        );
    }
}

#[test]
fn squad_executes_fix_and_flank_orders_and_replays_bit_identically() {
    let bounds = Aabb::new(Vec3::new(-30.0, -30.0, 0.0), Vec3::new(30.0, 30.0, 5.0));
    let mut arena = SimArena::new(bounds, 1.0 / 30.0);

    // 4-agent Blue squad vs 2 Red defenders behind central cover.
    for i in 0..4 {
        arena.spawn_entity(
            FactionId(1),
            LocomotionDomain::Foot,
            Vec3::new(-15.0, (i as f32 - 1.5) * 3.0, 1.0),
            100.0,
            true,
        );
    }
    for i in 0..2 {
        arena.spawn_entity(
            FactionId(2),
            LocomotionDomain::Foot,
            Vec3::new(12.0, (i as f32 - 0.5) * 4.0, 1.0),
            100.0,
            true,
        );
    }
    arena.add_obstacle(
        ObstacleId(10),
        Aabb::new(Vec3::new(4.0, -2.0, 0.0), Vec3::new(6.0, 2.0, 3.0)),
        true,
        true,
    );

    let budget = WorkBudget {
        max_items_per_tick: 6,
    };
    let mut runtime = NemesisRuntime::new(RuntimeConfig {
        seed: WorldSeed(302),
        capabilities: HostCapabilities::default(),
        replan_budget: budget,
        record_replay: true,
    });
    let build_manager = |mask: TelemetryMask| {
        let mut m = TacticalAgentManager::new(
            bounds,
            1.0,
            0.5,
            1.0,
            SensorConfig {
                vision_cos_half_fov: -1.0,
                ..SensorConfig::default()
            },
            mask,
        );
        let blue_sq = m.create_squad(FactionId(1));
        for idx in 0..4 {
            m.assign_agent_to_squad(idx, blue_sq);
        }
        let red_sq = m.create_squad(FactionId(2));
        for idx in 4..6 {
            m.assign_agent_to_squad(idx, red_sq);
        }
        m
    };

    let mut manager = build_manager(TelemetryMask::COMMAND);
    let report = run_scenario(&mut arena, &mut runtime, &mut manager, 60, true);
    assert!(report.is_ok());
    let Ok(report) = report else {
        return;
    };

    let issued_suppress = manager.telemetry().events().iter().any(|e| {
        matches!(
            e,
            AgentTraceEvent::CommandOrder {
                mission_label: "SuppressArea",
                ..
            }
        )
    });
    let issued_flank = manager.telemetry().events().iter().any(|e| {
        matches!(
            e,
            AgentTraceEvent::CommandOrder {
                mission_label: "FlankTarget",
                ..
            }
        )
    });
    assert!(
        issued_suppress,
        "expected squad to issue SuppressArea order"
    );
    assert!(issued_flank, "expected squad to issue FlankTarget order");

    // Verify full squad scenario replays bit-identically without SimArena.
    let Some(replay) = report.replay else {
        panic!("expected replay");
    };
    let decoded = ReplayFile::decode(&replay.encode());
    assert!(decoded.is_ok());
    if let Ok(decoded) = decoded {
        let mut replay_mgr = build_manager(TelemetryMask::NONE);
        let verified = verify_replay(&decoded, budget, &mut replay_mgr);
        assert!(verified.is_ok());
        if let Ok(outputs) = verified {
            let hashes: Vec<u64> = outputs.iter().map(|o| o.state_hash).collect();
            assert_eq!(hashes, report.tick_hashes);
        }
    }
    ratchet::check(
        "phase3_fix_and_flank",
        &format!("{:016x}", report.tick_hashes.last().copied().unwrap_or(0)),
    );
}

#[test]
fn cover_reservation_table_prevents_squadmate_stacking() {
    let bounds = Aabb::new(Vec3::new(-20.0, -20.0, 0.0), Vec3::new(20.0, 20.0, 5.0));
    let mut spatial = SpatialProxy::new();
    spatial.apply_delta(&ObstacleDelta::Upsert {
        id: ObstacleId(1),
        bounds: Aabb::new(Vec3::new(-2.0, -6.0, 0.0), Vec3::new(0.0, -2.0, 3.0)),
        blocks_sight: true,
        blocks_movement: true,
    });
    spatial.apply_delta(&ObstacleDelta::Upsert {
        id: ObstacleId(2),
        bounds: Aabb::new(Vec3::new(-2.0, 2.0, 0.0), Vec3::new(0.0, 6.0, 3.0)),
        blocks_sight: true,
        blocks_movement: true,
    });
    let nav = NavGrid2D::from_spatial(bounds, 1.0, 0.4, 1.0, &spatial);

    let mut table = CoverReservationTable::new(2.0);
    let threat = Vec3::new(12.0, 0.0, 1.0);
    let origin = Vec3::new(-6.0, 0.0, 1.0);

    let c0 = table.claim_cover(
        CoverQuery {
            agent: AgentId::new(0, 0),
            agent_pos: origin,
            threat_pos: threat,
            domain: LocomotionDomain::Foot,
            search_radius: 20.0,
        },
        &spatial,
        &nav,
    );
    let c1 = table.claim_cover(
        CoverQuery {
            agent: AgentId::new(1, 0),
            agent_pos: origin,
            threat_pos: threat,
            domain: LocomotionDomain::Foot,
            search_radius: 20.0,
        },
        &spatial,
        &nav,
    );

    assert!(c0.is_some());
    assert!(c1.is_some());
    if let (Some(p0), Some(p1)) = (c0, c1) {
        assert!(
            p0.distance(p1) >= 2.0,
            "squadmates stacked too close on cover: p0={p0:?}, p1={p1:?}"
        );
    }
}

#[test]
fn leader_incapacitation_triggers_automatic_succession() {
    let bounds = Aabb::new(Vec3::new(-20.0, -20.0, 0.0), Vec3::new(20.0, 20.0, 5.0));
    let mut arena = SimArena::new(bounds, 1.0 / 30.0);

    // Agent 0 (Leader, low HP) and Agent 1 (Subordinate, healthy) with an enemy behind them.
    let leader_ent = arena.spawn_entity(
        FactionId(1),
        LocomotionDomain::Foot,
        Vec3::new(6.0, 0.0, 1.0),
        20.0, // Dies on first hit
        true,
    );
    arena.spawn_entity(
        FactionId(1),
        LocomotionDomain::Foot,
        Vec3::new(12.0, 4.0, 1.0),
        100.0,
        true,
    );
    // The enemy faces the squad's backs (agents start aiming along +x). Since BOT-17 sight is a detection meter:
    // a target behind an agent's back takes 0.3 s to notice, so the side that faces the other wins the duel.
    arena.spawn_entity(
        FactionId(2),
        LocomotionDomain::Foot,
        Vec3::new(-6.0, 0.0, 1.0),
        100.0,
        true,
    );
    // Ensure leader takes fatal damage by tick 5 via trigger if needed.
    arena.add_trigger(ScheduledTrigger {
        tick: Tick(5),
        obstacle_deltas: Vec::new(),
        events: vec![WorldEvent::DamageTaken {
            victim: leader_ent,
            attacker: Some(EntityId::new(2, 0)),
            amount: 20.0,
            impact_pos: Vec3::new(6.0, 0.0, 1.0),
        }],
    });

    let mut runtime = NemesisRuntime::new(RuntimeConfig {
        seed: WorldSeed(303),
        ..RuntimeConfig::default()
    });
    let mut manager = TacticalAgentManager::new(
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
    let squad_id = manager.create_squad(FactionId(1));
    manager.assign_agent_to_squad(0, squad_id);
    manager.assign_agent_to_squad(1, squad_id);

    // Run until leader dies in combat and verify succession promotes Agent 1.
    let res = run_scenario(&mut arena, &mut runtime, &mut manager, 40, false);
    assert!(res.is_ok());

    let leader_hp = arena.entity(leader_ent).map_or(0.0, |e| e.health);
    assert!(
        leader_hp <= 0.0,
        "expected low-HP leader to be incapacitated in duel (hp={leader_hp})"
    );
    let new_leader = manager
        .command_graph()
        .node(squad_id)
        .and_then(|n| n.leader_agent);
    assert_eq!(
        new_leader,
        Some(AgentId::new(1, 0)),
        "expected automatic succession to promote Agent 1"
    );
}
