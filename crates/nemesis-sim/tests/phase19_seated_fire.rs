//! Phase 19 (round BOT-45b): a seated bot keeps firing at what it sees.
//!
//! MP_005 live (BOT-45 pass 1): a tank's driver had targets in sight for minutes and was never told to fire. The host
//! reads the weapon in a bot's hands (round BOT-40); in a seat without a gun of its own it reads none, and the bot's
//! weapon tracker kept the rifle's last reading. The shots it counted in the seat emptied that magazine, and a game
//! magazine is refilled only by a new reading, so it never fired again. The tracker now drops a reading the host
//! no longer gives (`WeaponTracker::forget_game`).

use nemesis_ai::{SensorConfig, TacticalAgentManager, TelemetryMask, WeaponReading};
use nemesis_core::{NemesisRuntime, RuntimeConfig};
use nemesis_proto::{
    Aabb, ActionFlags, EntityStateFlags, FactionId, LocomotionDomain, Tick, Vec3, WorldSeed,
};
use nemesis_sim::SimArena;

/// Shots commanded over `ticks` by a seated bot with an enemy 30 m away, its rifle read (one round left) for the
/// first 30 ticks; after that the host gives `later` (none: a seat without a gun of its own).
fn shots(later: Option<WeaponReading>, ticks: u64) -> u32 {
    let bounds = Aabb::new(Vec3::new(-100.0, -100.0, 0.0), Vec3::new(100.0, 100.0, 5.0));
    let mut a = SimArena::new(bounds, 1.0 / 30.0);
    let me = a.spawn_entity(
        FactionId(1),
        LocomotionDomain::Foot,
        Vec3::new(0.0, 0.0, 0.5),
        100.0,
        true,
    );
    a.set_flags(
        me,
        EntityStateFlags(EntityStateFlags::ALIVE.0 | EntityStateFlags::IN_VEHICLE.0),
    );
    let target = a.spawn_entity(
        FactionId(2),
        LocomotionDomain::Foot,
        Vec3::new(30.0, 0.0, 0.0),
        1.0e6,
        false,
    );
    a.set_flags(target, EntityStateFlags::ALIVE);
    let mut runtime = NemesisRuntime::new(RuntimeConfig {
        seed: WorldSeed(4519),
        ..RuntimeConfig::default()
    });
    let mut m = TacticalAgentManager::new(
        bounds,
        1.0,
        0.5,
        1.0,
        SensorConfig::default(),
        TelemetryMask::NONE,
    );
    let rifle = WeaponReading {
        in_mag: 1,
        capacity: 30,
        reserve: 90,
        magazines: 4,
        infinite: false,
    };
    let mut n = 0;
    for t in 1..=ticks {
        m.set_weapon_reading(0, if t <= 30 { Some(rifle) } else { later });
        let input = a.build_step_input(Tick(t));
        let o = runtime.step(&input, &mut m);
        a.apply_step_output(&o);
        if t > 30
            && o.commands
                .iter()
                .any(|c| c.entity_id == me && c.actions.contains(ActionFlags::FIRE_PRIMARY))
        {
            n += 1;
        }
    }
    n
}

#[test]
fn a_seated_bot_without_a_gun_reading_keeps_firing() {
    let n = shots(None, 600);
    assert!(n >= 10, "{n} shots in 19 s");
}

#[test]
fn a_seat_gun_reading_paces_the_fire_by_its_magazine() {
    // A tank's main gun: one round, reloaded by the game. Read empty, it is not fired (a reload is asked for).
    let empty = WeaponReading {
        in_mag: 0,
        capacity: 1,
        reserve: 0,
        magazines: 0,
        infinite: true,
    };
    assert_eq!(shots(Some(empty), 600), 0);
    let loaded = WeaponReading { in_mag: 1, ..empty };
    assert!(shots(Some(loaded), 600) >= 1);
}
