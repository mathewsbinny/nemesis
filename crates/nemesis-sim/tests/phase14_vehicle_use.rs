//! Phase 14 (round BOT-LIVE1): stationary guns in a headless scenario. A scripted host stands in for the game: it
//! reports one gun with its occupant each tick, seats the bot when it asks to mount within reach (the host's
//! reach rule), and counts the shots fired from the gun.
//!
//! Assertions follow the live cell "a stationary gun": a bot with a threat in range walks to the free gun,
//! mounts it, fires from it, and leaves after the idle time once the threat is gone; a gun the game forbids to
//! bots is never mounted; the run replays identically.

#![allow(clippy::expect_used)]

use nemesis_ai::{Emplacement, SensorConfig, TacticalAgentManager, TelemetryMask};
use nemesis_core::{NemesisRuntime, RuntimeConfig};
use nemesis_nav::{BackendWorld, WaypointFlags, WaypointGraph, WaypointId};
use nemesis_proto::{
    Aabb, ActionFlags, EntityId, EntityStateFlags, FactionId, LocomotionDomain, SeatCommand, Tick,
    Vec3, WorldSeed,
};
use nemesis_sim::SimArena;

mod ratchet;

const GUN: EntityId = EntityId::new(0x1_0000, 0);

#[derive(Debug, Default, PartialEq)]
struct Outcome {
    seated_at: Option<u64>,
    shots_seated: u32,
    left_at: Option<u64>,
    final_pos: [i32; 2],
}

fn run(usable: bool, enemy_dies_at: u64, ticks: u64) -> Outcome {
    let bounds = Aabb::new(Vec3::new(-40.0, -40.0, 0.0), Vec3::new(100.0, 40.0, 5.0));
    let mut arena = SimArena::new(bounds, 1.0 / 30.0);
    let bot = arena.spawn_entity(
        FactionId(1),
        LocomotionDomain::Foot,
        Vec3::new(-12.0, 0.0, 1.0),
        100.0,
        true,
    );
    let enemy = arena.spawn_entity(
        FactionId(2),
        LocomotionDomain::Foot,
        Vec3::new(40.0, 0.0, 1.0),
        1.0e6,
        false,
    );
    let gun_pos = Vec3::new(0.0, 0.0, 1.0);
    let mut runtime = NemesisRuntime::new(RuntimeConfig {
        seed: WorldSeed(1414),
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
    mgr.set_nav_world(Box::new(BackendWorld::new(line_graph())));
    mgr.set_objective(0, Vec3::new(25.0, 0.0, 1.0));
    let mut out = Outcome::default();
    let mut seated = false;
    for t in 1..=ticks {
        if t == enemy_dies_at {
            arena.set_flags(enemy, EntityStateFlags::NONE);
        }
        mgr.set_emplacements(&[Emplacement {
            entity: GUN,
            position: gun_pos,
            faction: Some(FactionId(1)),
            occupant: seated.then_some(bot),
            usable,
        }]);
        let input = arena.build_step_input(Tick(t));
        let output = runtime.step(&input, &mut mgr);
        arena.apply_step_output(&output);
        let Some(cmd) = output.commands.iter().find(|c| c.entity_id == bot) else {
            continue;
        };
        let pos = arena
            .entity(bot)
            .map_or(Vec3::ZERO, |e| e.transform.position);
        match cmd.seat_command {
            SeatCommand::Mount {
                vehicle_entity,
                preferred_seat: 0,
            } if vehicle_entity == GUN && !seated && pos.distance(gun_pos) <= 3.0 => {
                seated = true;
                out.seated_at.get_or_insert(t);
                arena.set_flags(
                    bot,
                    EntityStateFlags(EntityStateFlags::ALIVE.0 | EntityStateFlags::IN_VEHICLE.0),
                );
            }
            SeatCommand::Dismount if seated => {
                seated = false;
                out.left_at.get_or_insert(t);
                arena.set_flags(bot, EntityStateFlags::ALIVE);
            }
            _ => {}
        }
        if seated && cmd.actions.contains(ActionFlags::FIRE_PRIMARY) {
            out.shots_seated += 1;
        }
    }
    let p = arena
        .entity(bot)
        .map_or(Vec3::ZERO, |e| e.transform.position);
    out.final_pos = [(p.x * 10.0) as i32, (p.y * 10.0) as i32];
    out
}

/// A straight corridor along y = 0, a node every 5 m from x = -40 to 100.
fn line_graph() -> WaypointGraph {
    let mut g = WaypointGraph::new();
    for i in 0..=28u32 {
        g.add_node(
            WaypointId(i),
            Vec3::new(-40.0 + 5.0 * i as f32, 0.0, 1.0),
            WaypointFlags::NONE,
        );
        if i > 0 {
            g.connect_bidirectional(WaypointId(i - 1), WaypointId(i), 1.0, WaypointFlags::NONE);
        }
    }
    g
}

#[test]
fn a_bot_with_a_threat_mans_the_free_gun_fires_and_leaves_after_the_idle_time() {
    let o = run(true, 400, 1300);
    let seated = o.seated_at.expect("the bot never mounted the gun");
    assert!(seated < 300, "mounted late: tick {seated}");
    assert!(o.shots_seated >= 1, "no shot from the gun: {o:?}");
    let left = o.left_at.expect("the bot never left the gun");
    // Idle release: 20 s (600 ticks) after the last contact (the kill at tick 400 ends the contact).
    assert!(
        (400 + 600..400 + 700).contains(&left),
        "left at tick {left}"
    );
}

#[test]
fn a_gun_the_game_forbids_to_bots_is_never_mounted() {
    let o = run(false, u64::MAX, 600);
    assert_eq!(o.seated_at, None);
}

#[test]
fn gun_runs_replay_identically() {
    let a = run(true, 400, 900);
    assert_eq!(a, run(true, 400, 900));
    // No state hash comes out of this scenario: its measured outcome is the recorded value.
    ratchet::check("phase14_gun", &format!("{a:?}"));
}
