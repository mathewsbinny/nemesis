//! Phase 27 (round BOT-TARGET-DOMAIN-2): the rest of BFBC2's weapon-against-target rules.
//!
//! - The Assault kit's 40 mm grenade launcher (DICE `AI/Weapons` `DE33A1A1`: LightArmour 4, HeavyArmour 1, 12 - 75 m)
//!   goes at a car in its range, never at a tank.
//! - A seated soldier fires the gun of use (DICE `WeaponComponentData.AIData`): a tank's coaxial gun at infantry,
//!   its main gun at a tank; a Humvee's HMG holds fire at a tank.
//! - An engineer with AT mines lays them on the route his team saw an enemy vehicle drive at mine speed.

use nemesis_ai::{
    AgentRole, Arm, ArmProfile, SLOT_AT_MINE, SLOT_LAUNCHER, SeatArms, SensorConfig, Strengths,
    TacticalAgentManager, TargetClass, TelemetryMask,
};
use nemesis_core::{NemesisRuntime, RuntimeConfig};
use nemesis_proto::{
    Aabb, ActionFlags, AgentId, EntityId, EntityStateFlags, FactionId, LocomotionDomain, Tick,
    Vec3, WorldSeed, WorldStepOutput,
};
use nemesis_sim::SimArena;

const GROUND_Z: f32 = 1.0;
const BOT: AgentId = AgentId::new(0, 0);

fn bounds() -> Aabb {
    Aabb::new(Vec3::new(-100.0, -100.0, 0.0), Vec3::new(100.0, 100.0, 5.0))
}

struct World {
    arena: SimArena,
    runtime: NemesisRuntime,
    manager: TacticalAgentManager,
    tick: u64,
    bot: EntityId,
}

fn world(
    role: AgentRole,
    bot_domain: LocomotionDomain,
    enemies: &[(Vec3, LocomotionDomain)],
) -> (World, Vec<EntityId>) {
    let mut arena = SimArena::new(bounds(), 1.0 / 30.0);
    let bot = arena.spawn_entity(FactionId(1), bot_domain, at(0.0, 0.0), 100.0, true);
    let ids = enemies
        .iter()
        .map(|&(p, d)| arena.spawn_entity(FactionId(2), d, p, 10_000.0, false))
        .collect();
    let runtime = NemesisRuntime::new(RuntimeConfig {
        seed: WorldSeed(2712),
        ..RuntimeConfig::default()
    });
    let mut manager = TacticalAgentManager::new(
        bounds(),
        1.0,
        0.5,
        GROUND_Z,
        SensorConfig::default(),
        TelemetryMask::NONE,
    );
    manager.set_agent_role(0, role);
    (
        World {
            arena,
            runtime,
            manager,
            tick: 0,
            bot,
        },
        ids,
    )
}

fn at(x: f32, y: f32) -> Vec3 {
    Vec3::new(x, y, GROUND_Z)
}

impl World {
    fn step(&mut self) -> WorldStepOutput {
        self.tick += 1;
        let input = self.arena.build_step_input(Tick(self.tick));
        let o = self.runtime.step(&input, &mut self.manager);
        self.arena.apply_step_output(&o);
        o
    }

    /// Seats the bot (the host's reading: in a vehicle, alive).
    fn seat(&mut self) {
        self.arena.set_flags(
            self.bot,
            EntityStateFlags(EntityStateFlags::ALIVE.0 | EntityStateFlags::IN_VEHICLE.0),
        );
    }
}

/// What the bot's command did: (fire primary, fire secondary, its desired slot).
fn act(o: &WorldStepOutput) -> (bool, bool, Option<u8>) {
    o.commands
        .iter()
        .find(|c| c.agent_id == BOT)
        .map_or((false, false, None), |c| {
            (
                c.actions.contains(ActionFlags::FIRE_PRIMARY),
                c.actions.contains(ActionFlags::FIRE_SECONDARY),
                c.desired_slot,
            )
        })
}

fn profile(s: [f32; 4], max: f32) -> Option<ArmProfile> {
    ArmProfile::from_dice(
        Strengths {
            infantry: s[0],
            light_armour: s[1],
            heavy_armour: s[2],
            air: s[3],
        },
        0.0,
        max,
    )
}

/// M1A2's driver seat (DICE `AI/Weapons`): main gun `B4404685` on `EiaFire`, coaxial `443AD95E` on `EiaAltFire`.
fn tank_seat() -> SeatArms {
    SeatArms {
        primary: profile([3.0, 10.0, 10.0, 5.0], 1000.0),
        secondary: profile([10.0, 5.0, 1.0, 1.0], 250.0),
    }
}

#[test]
fn an_assault_fires_his_40mm_at_a_car_in_range_and_not_his_rifle() {
    let (mut w, ids) = world(
        AgentRole::Rifleman,
        LocomotionDomain::Foot,
        &[(at(40.0, 0.0), LocomotionDomain::Wheeled)],
    );
    let (mut grenades, mut rifle, mut asked) = (0, 0, false);
    for _ in 0..180 {
        let (fired, _, slot) = act(&w.step());
        let launcher = slot == Some(SLOT_LAUNCHER);
        asked |= launcher;
        match (fired, launcher) {
            (true, true) => grenades += 1,
            (true, false) => rifle += 1,
            _ => {}
        }
    }
    let Some(c) = w.manager.target_choice(BOT) else {
        panic!("the car is known");
    };
    assert_eq!(c.target, ids[0]);
    assert_eq!(c.class, TargetClass::LightArmour);
    assert_eq!(
        c.arm,
        Some(Arm::Launcher),
        "DICE: 40 mm 4 against light armour, rifle 1.5"
    );
    assert!(asked, "the 40 mm is asked for");
    assert!((1..=2).contains(&grenades), "grenades in 6 s: {grenades}");
    assert_eq!(
        rifle, 0,
        "no rifle fire while the 40 mm is the weapon of use"
    );
}

#[test]
fn an_assault_keeps_his_40mm_off_a_tank() {
    let (mut w, _) = world(
        AgentRole::Rifleman,
        LocomotionDomain::Foot,
        &[(at(40.0, 0.0), LocomotionDomain::Tracked)],
    );
    for _ in 0..150 {
        let (fired, _, slot) = act(&w.step());
        assert!(!fired, "no fire at a tank (40 mm: DICE 1)");
        assert_ne!(slot, Some(SLOT_LAUNCHER));
    }
    assert_eq!(w.manager.target_choice(BOT).map(|c| c.arm), Some(None));
}

#[test]
fn a_tank_crew_fires_the_coaxial_at_infantry_and_the_main_gun_at_a_tank() {
    for (enemy, want_primary) in [
        (LocomotionDomain::Foot, false),
        (LocomotionDomain::Tracked, true),
    ] {
        let (mut w, ids) = world(
            AgentRole::Rifleman,
            LocomotionDomain::Tracked,
            &[(at(60.0, 0.0), enemy)],
        );
        w.seat();
        w.manager.set_seat_arms(0, Some(tank_seat()));
        let (mut p, mut s) = (0, 0);
        for _ in 0..180 {
            let (fp, fs, _) = act(&w.step());
            p += u32::from(fp);
            s += u32::from(fs);
        }
        let Some(c) = w.manager.target_choice(BOT) else {
            panic!("a target");
        };
        assert_eq!(c.target, ids[0]);
        if want_primary {
            assert_eq!(c.arm, Some(Arm::Primary), "main gun at a tank");
            assert!(p > 0 && s == 0, "main gun {p}, coaxial {s}");
        } else {
            assert_eq!(c.arm, Some(Arm::Secondary), "coaxial at infantry");
            assert!(s > 0 && p == 0, "main gun {p}, coaxial {s}");
        }
    }
}

#[test]
fn a_humvee_gunner_holds_fire_at_a_tank_and_shoots_its_open_gunner() {
    let hmg = SeatArms {
        primary: profile([10.0, 5.0, 1.0, 1.0], 250.0),
        secondary: None,
    };
    let (mut w, ids) = world(
        AgentRole::Rifleman,
        LocomotionDomain::Wheeled,
        &[(at(60.0, 0.0), LocomotionDomain::Tracked)],
    );
    w.seat();
    w.manager.set_seat_arms(0, Some(hmg));
    for _ in 0..150 {
        let (fp, fs, _) = act(&w.step());
        assert!(!fp && !fs, "an HMG (DICE 1) does not fire at a tank");
    }
    assert_eq!(w.manager.target_choice(BOT).map(|c| c.arm), Some(None));
    // The tank's soldier sits in an open seat (IsShielded false): a soldier to the HMG.
    w.manager
        .set_seat_class(ids[0], Some(TargetClass::Infantry));
    let mut shots = 0;
    for _ in 0..120 {
        shots += u32::from(act(&w.step()).0);
    }
    assert!(shots > 0, "the exposed soldier is shot at");
}

#[test]
fn an_engineer_lays_mines_where_his_team_saw_enemy_vehicles_drive() {
    // Two enemy jeeps seen crossing the same place at 10 m/s, 20 m away.
    let (mut w, ids) = world(
        AgentRole::Engineer,
        LocomotionDomain::Foot,
        &[
            (at(20.0, 0.0), LocomotionDomain::Wheeled),
            (at(20.5, 1.0), LocomotionDomain::Wheeled),
        ],
    );
    for &id in &ids {
        w.arena.set_velocity(id, Vec3::new(0.0, 10.0, 0.0));
    }
    w.manager.set_mine_rounds(0, Some(3));
    // The engineer's launcher is empty: nothing to fight the jeeps with but his SMG (DICE 2 >= 1.5).
    w.manager.set_launcher_rounds(0, Some(0));
    for _ in 0..30 {
        w.step();
    }
    assert_eq!(w.manager.route_cells(FactionId(1)), 1, "a road");
    // The jeeps drive off (gone from the level).
    for &id in &ids {
        w.arena.set_flags(id, EntityStateFlags::NONE);
    }
    let mut throws = 0;
    let mut first_ask = None;
    for t in 0..900u32 {
        let (fired, _, slot) = act(&w.step());
        if slot == Some(SLOT_AT_MINE) {
            first_ask.get_or_insert(t);
            throws += u32::from(fired);
        }
    }
    assert!(first_ask.is_some(), "the mines are taken out");
    assert_eq!(
        throws,
        3,
        "a stack of three on the road (first ask {first_ask:?}, laid {})",
        w.manager.mines_laid(BOT)
    );
    assert_eq!(w.manager.mines_laid(BOT), 3);
    // Out of mines: nothing more.
    w.manager.set_mine_rounds(0, Some(0));
    for _ in 0..60 {
        assert_ne!(act(&w.step()).2, Some(SLOT_AT_MINE));
    }
}

#[test]
fn a_slow_vehicle_is_no_mine_traffic() {
    let (mut w, ids) = world(
        AgentRole::Engineer,
        LocomotionDomain::Foot,
        &[
            (at(20.0, 0.0), LocomotionDomain::Wheeled),
            (at(20.5, 1.0), LocomotionDomain::Tracked),
        ],
    );
    for &id in &ids {
        // DICE: MinSpeedForMineActivation 5 m/s.
        w.arena.set_velocity(id, Vec3::new(0.0, 4.0, 0.0));
    }
    for _ in 0..30 {
        w.step();
    }
    assert_eq!(w.manager.route_cells(FactionId(1)), 0);
}
