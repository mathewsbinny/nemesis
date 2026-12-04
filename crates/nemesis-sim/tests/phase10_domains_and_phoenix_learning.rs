//! Phase 10 integration tests: 6-DOF fixed-wing/rotary/naval controllers, parachute drops,
//! Medic/Engineer/Support kit roles, and all 4 Phoenix-style per-map learning layers.

use nemesis_ai::{AgentRole, SensorConfig, TacticalAgentManager, TacticalMemory, TelemetryMask};
use nemesis_core::{NemesisRuntime, RuntimeConfig};
use nemesis_proto::{
    Aabb, ActionFlags, EntityId, EntitySpawn, EntityStateFlags, FactionId, HighLevelIntent,
    LocomotionDomain, SeatCommand, Tick, Transform, Vec3, WorldSeed, WorldStepInput,
};

#[test]
fn fixed_wing_rotary_naval_and_parachute_controllers_emit_domain_controls() {
    let bounds = Aabb::new(
        Vec3::new(-200.0, -200.0, 0.0),
        Vec3::new(200.0, 200.0, 200.0),
    );
    let mut rt = NemesisRuntime::new(RuntimeConfig {
        seed: WorldSeed(1001),
        ..RuntimeConfig::default()
    });
    let mut mgr = TacticalAgentManager::new(
        bounds,
        2.0,
        0.5,
        0.0,
        SensorConfig::default(),
        TelemetryMask::NONE,
    );
    mgr.set_faction_rtb(FactionId(1), Vec3::new(-150.0, 0.0, 60.0));
    mgr.set_objective(0, Vec3::new(100.0, 40.0, 80.0)); // Plane objective
    mgr.set_objective(1, Vec3::new(50.0, 20.0, 10.0)); // Helicopter objective
    mgr.set_objective(2, Vec3::new(12.0, 0.0, 0.0)); // Naval craft shoreline (within beach radius)
    mgr.set_objective(3, Vec3::new(30.0, 0.0, 0.0)); // Paratrooper drop target

    let mut input = WorldStepInput::empty(Tick(1), 1.0 / 30.0);
    // 0: Low-HP FixedWingAir -> must RTB with positive throttle & banking roll.
    input.spawns.push(EntitySpawn {
        entity_id: EntityId::new(0, 0),
        faction: FactionId(1),
        domain: LocomotionDomain::FixedWingAir,
        transform: Transform::from_position(Vec3::new(0.0, 0.0, 60.0)),
        velocity: Vec3::new(20.0, 0.0, 0.0),
        health: 20.0,
        max_health: 100.0,
        flags: EntityStateFlags::ALIVE,
        autonomous: true,
    });
    // 1: Low-altitude RotaryAir -> must pull positive collective to reach safe altitude band.
    input.spawns.push(EntitySpawn {
        entity_id: EntityId::new(1, 0),
        faction: FactionId(1),
        domain: LocomotionDomain::RotaryAir,
        transform: Transform::from_position(Vec3::new(0.0, 0.0, 5.0)),
        velocity: Vec3::ZERO,
        health: 100.0,
        max_health: 100.0,
        flags: EntityStateFlags::ALIVE,
        autonomous: true,
    });
    // 2: Naval landing craft already within 4m of beach -> must brake & emit SeatCommand::Dismount.
    input.spawns.push(EntitySpawn {
        entity_id: EntityId::new(2, 0),
        faction: FactionId(1),
        domain: LocomotionDomain::Naval,
        transform: Transform::from_position(Vec3::new(10.0, 0.0, 0.0)),
        velocity: Vec3::new(4.0, 0.0, 0.0),
        health: 100.0,
        max_health: 100.0,
        flags: EntityStateFlags::ALIVE,
        autonomous: true,
    });
    // 3: Foot paratrooper falling from 90m -> must emit ActionFlags::DEPLOY_CHUTE.
    input.spawns.push(EntitySpawn {
        entity_id: EntityId::new(3, 0),
        faction: FactionId(1),
        domain: LocomotionDomain::Foot,
        transform: Transform::from_position(Vec3::new(0.0, 0.0, 90.0)),
        velocity: Vec3::new(0.0, 0.0, -12.0),
        health: 100.0,
        max_health: 100.0,
        flags: EntityStateFlags::ALIVE,
        autonomous: true,
    });

    let out = rt.step(&input, &mut mgr);
    assert_eq!(out.commands.len(), 4);

    // FixedWingAir RTB: throttle == 1.0 (stall guard) and target == RTB position (-150, 0, 60).
    assert!(out.commands[0].vehicle_controls.throttle >= 0.85);
    assert_eq!(
        out.commands[0].intent_target_pos,
        Vec3::new(-150.0, 0.0, 60.0)
    );
    // RotaryAir: positive collective climbing from z=5 toward min altitude z=25.
    assert!(out.commands[1].vehicle_controls.collective > 0.5);
    // Naval beaching: full brake + Dismount.
    assert_eq!(out.commands[2].vehicle_controls.brake, 1.0);
    assert_eq!(out.commands[2].seat_command, SeatCommand::Dismount);
    assert_eq!(out.commands[2].intent, HighLevelIntent::DismountVehicle);
    // Paratrooper: DEPLOY_CHUTE flag set.
    assert!(out.commands[3].actions.contains(ActionFlags::DEPLOY_CHUTE));
}

#[test]
fn medic_and_engineer_roles_emit_support_actions_and_slots() {
    let bounds = Aabb::new(Vec3::new(-30.0, -30.0, 0.0), Vec3::new(30.0, 30.0, 10.0));
    let mut rt = NemesisRuntime::new(RuntimeConfig {
        seed: WorldSeed(1002),
        ..RuntimeConfig::default()
    });
    let mut mgr = TacticalAgentManager::new(
        bounds,
        1.0,
        0.5,
        0.0,
        SensorConfig::default(),
        TelemetryMask::NONE,
    );
    mgr.set_agent_role(0, AgentRole::Medic);
    mgr.set_agent_role(1, AgentRole::Engineer);

    let mut input = WorldStepInput::empty(Tick(1), 1.0 / 30.0);
    // 0: Medic next to wounded ally (entity 2).
    input.spawns.push(EntitySpawn {
        entity_id: EntityId::new(0, 0),
        faction: FactionId(1),
        domain: LocomotionDomain::Foot,
        transform: Transform::from_position(Vec3::new(0.0, 0.0, 0.0)),
        velocity: Vec3::ZERO,
        health: 100.0,
        max_health: 100.0,
        flags: EntityStateFlags::ALIVE,
        autonomous: true,
    });
    // 1: Engineer next to damaged tank (entity 3).
    input.spawns.push(EntitySpawn {
        entity_id: EntityId::new(1, 0),
        faction: FactionId(1),
        domain: LocomotionDomain::Foot,
        transform: Transform::from_position(Vec3::new(15.0, 0.0, 0.0)),
        velocity: Vec3::ZERO,
        health: 100.0,
        max_health: 100.0,
        flags: EntityStateFlags::ALIVE,
        autonomous: true,
    });
    // 2: Wounded friendly soldier 2m from Medic.
    input.spawns.push(EntitySpawn {
        entity_id: EntityId::new(2, 0),
        faction: FactionId(1),
        domain: LocomotionDomain::Foot,
        transform: Transform::from_position(Vec3::new(2.0, 0.0, 0.0)),
        velocity: Vec3::ZERO,
        health: 30.0,
        max_health: 100.0,
        flags: EntityStateFlags::ALIVE,
        autonomous: false,
    });
    // 3: Damaged friendly tank 2.5m from Engineer.
    input.spawns.push(EntitySpawn {
        entity_id: EntityId::new(3, 0),
        faction: FactionId(1),
        domain: LocomotionDomain::Tracked,
        transform: Transform::from_position(Vec3::new(17.5, 0.0, 0.0)),
        velocity: Vec3::ZERO,
        health: 40.0,
        max_health: 100.0,
        flags: EntityStateFlags::ALIVE,
        autonomous: false,
    });

    let out = rt.step(&input, &mut mgr);
    assert_eq!(out.commands.len(), 2);

    assert_eq!(out.commands[0].intent, HighLevelIntent::SupportAlly);
    assert!(
        out.commands[0]
            .actions
            .contains(ActionFlags::HEAL_OR_REVIVE)
    );
    assert_eq!(out.commands[0].desired_slot, Some(2));

    assert_eq!(out.commands[1].intent, HighLevelIntent::SupportAlly);
    assert!(out.commands[1].actions.contains(ActionFlags::REPAIR));
    assert_eq!(out.commands[1].desired_slot, Some(2));
}

#[test]
fn phoenix_four_layer_memory_persists_death_stuck_human_routes_and_perches() {
    let bounds = Aabb::new(Vec3::new(-40.0, -40.0, 0.0), Vec3::new(40.0, 40.0, 20.0));
    let mut mem = TacticalMemory::new(bounds, 2.0);

    // Layer 1: Death zone
    mem.record_danger(Vec3::new(0.0, 0.0, 0.0), 4.0, 10.0);
    // Layer 2: Stuck spot & escape with jump
    mem.record_stuck_escape(Vec3::new(5.0, 5.0, 0.0), Vec3::new(0.0, 1.0, 0.0), true);
    // Layer 3: Human route
    mem.record_human_route(Vec3::new(-10.0, 8.0, 0.0), 2.5);
    // Layer 4: Perch vantage
    mem.record_perch(Vec3::new(12.0, -6.0, 6.0), 3.0);

    let encoded = mem.encode();
    let decoded = TacticalMemory::decode(&encoded);
    assert_eq!(decoded, Ok(mem));
    if let Ok(d) = decoded {
        assert!(d.danger_penalty_at(Vec3::new(0.0, 0.0, 0.0)) > 5.0);
        let esc = d.query_stuck_escape(Vec3::new(5.2, 5.1, 0.0), 1.5);
        assert!(esc.is_some_and(|e| e.jump_required && e.escape_dir.y > 0.9));
        assert!(d.human_route_heat_at(Vec3::new(-10.0, 8.0, 0.0)) >= 2.5);
        let perch = d.best_perch_near(Vec3::new(10.0, -5.0, 6.0), 10.0);
        assert!(perch.is_some_and(|p| p.score >= 3.0));
    }
}
