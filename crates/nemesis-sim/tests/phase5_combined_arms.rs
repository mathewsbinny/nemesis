//! Phase 5 integration tests: Strategic Commander theatre prioritization, Platoon tactical
//! reserve deployment, combined-arms target matching, multi-crew vehicle holons, and AI LOD.

use nemesis_ai::{
    ArmorClass, CapabilityProfile, CommandGraph, ContactRecord, ContactSource, CrewSeatRole,
    InfluenceMap2D, MissionType, OrderRequest, PlatoonPolicy, Report, ReportKind,
    RulesOfEngagement, StrategicCommanderPolicy, VehicleCrewHolon, ZoneObjective,
    select_best_combined_arms_target,
};
use nemesis_core::{AiLodTier, NemesisRuntime, RuntimeConfig};
use nemesis_proto::{Aabb, AgentId, EntityId, FactionId, Tick, Vec3, WorldSeed, ZoneId};

#[test]
fn strategic_commander_and_platoon_deploy_reserve_to_hotspot() {
    let bounds = Aabb::new(
        Vec3::new(-100.0, -100.0, 0.0),
        Vec3::new(100.0, 100.0, 20.0),
    );
    let mut influence = InfluenceMap2D::new(bounds, 5.0);
    let mut graph = CommandGraph::new();

    // Theatre Commander -> Platoon 1 -> (Squad A, Squad B [Reserve])
    //                   -> Platoon 2 -> (Squad C)
    let commander = graph.create_unit(FactionId(1), None);
    let platoon1 = graph.create_unit(FactionId(1), Some(commander));
    let platoon2 = graph.create_unit(FactionId(1), Some(commander));
    let sq_a = graph.create_unit(FactionId(1), Some(platoon1));
    let sq_b_reserve = graph.create_unit(FactionId(1), Some(platoon1));
    let _sq_c = graph.create_unit(FactionId(1), Some(platoon2));

    let objectives = [
        ZoneObjective {
            zone_id: ZoneId(1),
            position: Vec3::new(-40.0, 0.0, 0.0),
            owner: Some(FactionId(1)),
            strategic_value: 1.0,
            contested: true, // Friendly zone under attack -> highest priority to defend!
        },
        ZoneObjective {
            zone_id: ZoneId(2),
            position: Vec3::new(0.0, 20.0, 0.0),
            owner: None,
            strategic_value: 1.0,
            contested: false,
        },
        ZoneObjective {
            zone_id: ZoneId(3),
            position: Vec3::new(50.0, 0.0, 0.0),
            owner: Some(FactionId(2)),
            strategic_value: 0.6,
            contested: false,
        },
    ];
    influence.stamp(Vec3::new(-40.0, 0.0, 0.0), 15.0, 1.0, true);

    let strat = StrategicCommanderPolicy {
        replan_interval_ticks: 10,
        comms_latency_ticks: 1,
        ..StrategicCommanderPolicy::default()
    };
    let issued_strat =
        strat.evaluate_theatre(commander, Tick(10), &objectives, &influence, &mut graph);
    assert_eq!(issued_strat.len(), 2);
    graph.pump_messages(Tick(11));

    // Platoon 1 gets highest priority: HoldPosition on contested friendly Zone 1.
    assert_eq!(
        graph
            .node(platoon1)
            .and_then(|n| n.active_order)
            .map(|o| o.mission),
        Some(MissionType::HoldPosition(Vec3::new(-40.0, 0.0, 0.0)))
    );
    // Platoon 2 gets second priority: AssaultObjective on neutral Zone 2.
    assert_eq!(
        graph
            .node(platoon2)
            .and_then(|n| n.active_order)
            .map(|o| o.mission),
        Some(MissionType::AssaultObjective(Vec3::new(0.0, 20.0, 0.0)))
    );

    // Squad A spots an enemy breakthrough at (-35, 5, 0) -> Platoon 1 commits Reserve Squad B!
    let hotspot = Vec3::new(-35.0, 5.0, 0.0);
    graph.send_report(Report {
        sender: sq_a,
        recipient: sq_a,
        delivery_tick: Tick(15),
        kind: ReportKind::ContactSighted(ContactRecord {
            entity_id: EntityId::new(99, 0),
            faction: Some(FactionId(2)),
            last_known_pos: hotspot,
            last_known_vel: Vec3::ZERO,
            last_sensed_tick: Tick(15),
            confidence: 1.0,
            currently_visible: true,
            source: ContactSource::Visual,
            threat_score: 1.2,
        }),
    });
    graph.pump_messages(Tick(15));

    let platoon_policy = PlatoonPolicy {
        replan_interval_ticks: 5,
        comms_latency_ticks: 1,
    };
    let issued_plt = platoon_policy.evaluate_platoon(platoon1, Tick(20), &mut graph);
    assert_eq!(issued_plt.len(), 2);
    graph.pump_messages(Tick(21));

    // Reserve Squad B must be committed to AssaultObjective(hotspot).
    assert_eq!(
        graph
            .node(sq_b_reserve)
            .and_then(|n| n.active_order)
            .map(|o| o.mission),
        Some(MissionType::AssaultObjective(hotspot))
    );
}

#[test]
fn combined_arms_capability_matching_prioritizes_appropriate_targets() {
    let tank = CapabilityProfile::anti_armor_tank();
    let aa = CapabilityProfile::anti_air_platform();

    let infantry_id = EntityId::new(1, 0);
    let heavy_tank_id = EntityId::new(2, 0);
    let heli_id = EntityId::new(3, 0);

    let targets = [
        (infantry_id, ArmorClass::Unarmored, 30.0),
        (heavy_tank_id, ArmorClass::HeavyArmor, 40.0),
        (heli_id, ArmorClass::Aircraft, 60.0),
    ];

    // Tank prioritizes HeavyArmor over closer infantry.
    assert_eq!(
        select_best_combined_arms_target(&tank, &targets),
        Some(heavy_tank_id)
    );
    // Anti-air prioritizes Aircraft over ground targets.
    assert_eq!(
        select_best_combined_arms_target(&aa, &targets),
        Some(heli_id)
    );
}

#[test]
fn multi_crew_vehicle_holon_coordinates_driver_and_gunner() {
    let mut graph = CommandGraph::new();
    let platoon = graph.create_unit(FactionId(1), None);
    let tank_node = graph.create_unit(FactionId(1), Some(platoon));

    let driver = AgentId::new(10, 0);
    let gunner = AgentId::new(11, 0);
    let driver_node = graph.attach_agent(driver, FactionId(1), Some(tank_node));
    let gunner_node = graph.attach_agent(gunner, FactionId(1), Some(tank_node));

    let mut crew = VehicleCrewHolon::new(tank_node, CapabilityProfile::anti_armor_tank());
    crew.assign_seat(CrewSeatRole::Driver, driver);
    crew.assign_seat(CrewSeatRole::Gunner, gunner);

    // Platoon orders the tank to assault an objective while tank spots an enemy vehicle.
    graph.issue_order(OrderRequest {
        issuer: platoon,
        recipient: tank_node,
        delivery_tick: Tick(1),
        mission: MissionType::AssaultObjective(Vec3::new(40.0, 0.0, 0.0)),
        priority: 0.9,
        acceptable_risk: 0.5,
        roe: RulesOfEngagement::WeaponsFree,
    });
    graph.send_report(Report {
        sender: gunner_node,
        recipient: tank_node,
        delivery_tick: Tick(1),
        kind: ReportKind::ContactSighted(ContactRecord {
            entity_id: EntityId::new(50, 0),
            faction: Some(FactionId(2)),
            last_known_pos: Vec3::new(35.0, 5.0, 0.0),
            last_known_vel: Vec3::ZERO,
            last_sensed_tick: Tick(1),
            confidence: 1.0,
            currently_visible: true,
            source: ContactSource::Visual,
            threat_score: 1.4,
        }),
    });
    graph.pump_messages(Tick(1));

    let orders = crew.coordinate_crew(Tick(1), &mut graph);
    assert_eq!(orders.len(), 2);
    graph.pump_messages(Tick(1));

    // Driver gets AssaultObjective with HoldFire; Gunner gets SuppressArea with WeaponsFree.
    let d_ord = graph.node(driver_node).and_then(|n| n.active_order);
    let g_ord = graph.node(gunner_node).and_then(|n| n.active_order);
    assert_eq!(d_ord.map(|o| o.roe), Some(RulesOfEngagement::HoldFire));
    assert_eq!(g_ord.map(|o| o.roe), Some(RulesOfEngagement::WeaponsFree));
    assert!(matches!(
        g_ord.map(|o| o.mission),
        Some(MissionType::SuppressArea { .. })
    ));
}

#[test]
fn ai_lod_tiers_default_and_assign_cleanly() {
    let rt = NemesisRuntime::new(RuntimeConfig {
        seed: WorldSeed(505),
        ..RuntimeConfig::default()
    });
    assert_eq!(rt.agents().len(), 0);
    assert_eq!(AiLodTier::default(), AiLodTier::FullTactical);
    assert_ne!(AiLodTier::Simplified, AiLodTier::StrategicOnly);
}
