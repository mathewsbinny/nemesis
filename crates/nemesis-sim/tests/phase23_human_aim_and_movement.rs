//! Phase 23 (rounds BOT-20 / BOT-22, ROADMAP 11.5): human-like aim and moving like a player, in the arena.
//!
//! A bot fights a still enemy: it strafes both ways and stops to shoot, its move direction turns like a stick, its aim
//! never turns faster than the human cap, and its first shot comes no sooner than the reaction after the enemy is
//! fully seen. Far out it crouches when it stops to shoot. A long walk with nothing in sight is sprinted; a contact
//! ends the sprint. Runs replay identically.

#![allow(clippy::expect_used)]

use nemesis_ai::{
    HUMAN_MAX_TURN_RATE_RAD_PER_SEC, HUMAN_MIN_REACTION_TICKS, SensorConfig, TacticalAgentManager,
    TelemetryMask,
};
use nemesis_core::{NemesisRuntime, RuntimeConfig};
use nemesis_proto::fmath::DetMath;
use nemesis_proto::{
    Aabb, ActionFlags, AgentCommand, AgentId, EntityStateFlags, FactionId, LocomotionDomain, Tick,
    Vec3, WorldSeed,
};
use nemesis_sim::SimArena;

const Z: f32 = 1.0;
const ME: AgentId = AgentId::new(0, 0);
const DT: f32 = 1.0 / 30.0;

fn bounds() -> Aabb {
    Aabb::new(Vec3::new(-100.0, -100.0, 0.0), Vec3::new(100.0, 100.0, 5.0))
}

fn manager() -> TacticalAgentManager {
    TacticalAgentManager::new(
        bounds(),
        1.0,
        0.5,
        Z,
        SensorConfig::default(),
        TelemetryMask::NONE,
    )
}

/// The bot (agent 0) at the origin; an enemy (no agent, cannot die) at `enemy` if any.
fn arena(enemy: Option<Vec3>) -> SimArena {
    let mut a = SimArena::new(bounds(), DT);
    a.spawn_entity(
        FactionId(1),
        LocomotionDomain::Foot,
        Vec3::new(0.0, 0.0, Z),
        1.0e6,
        true,
    );
    if let Some(at) = enemy {
        let t = a.spawn_entity(FactionId(2), LocomotionDomain::Foot, at, 1.0e9, false);
        a.set_flags(t, EntityStateFlags::ALIVE);
    }
    a
}

/// Per tick: the bot's command and its position after the step.
fn run(
    mut a: SimArena,
    m: &mut TacticalAgentManager,
    seed: u64,
    ticks: u64,
) -> Vec<(AgentCommand, Vec3)> {
    let mut runtime = NemesisRuntime::new(RuntimeConfig {
        seed: WorldSeed(seed),
        ..RuntimeConfig::default()
    });
    let mut out = Vec::new();
    for t in 1..=ticks {
        let input = a.build_step_input(Tick(t));
        let o = runtime.step(&input, m);
        a.apply_step_output(&o);
        let cmd = o
            .commands
            .iter()
            .find(|c| c.agent_id == ME)
            .copied()
            .expect("the bot decides every tick");
        let pos = a
            .entity(cmd.entity_id)
            .map_or(Vec3::ZERO, |e| e.transform.position);
        out.push((cmd, pos));
    }
    out
}

fn angle(a: Vec3, b: Vec3) -> f32 {
    let (a, b) = (a.normalize_or_zero(), b.normalize_or_zero());
    a.dot(b).clamp(-1.0, 1.0).det_acos()
}

#[test]
fn a_fight_strafes_both_ways_stops_to_shoot_and_never_snaps() {
    let trace = run(
        arena(Some(Vec3::new(14.0, 0.0, Z))),
        &mut manager(),
        2301,
        360,
    );
    let (mut left, mut right, mut still_fire, mut fired) = (0, 0, 0, 0);
    for (c, _) in &trace[60..] {
        let moving = c.desired_speed > 0.1 && c.move_dir.length_sq() > 1e-6;
        let fire = c.actions.contains(ActionFlags::FIRE_PRIMARY);
        fired += usize::from(fire);
        if moving && c.move_dir.y > 0.5 {
            left += 1;
        } else if moving && c.move_dir.y < -0.5 {
            right += 1;
        } else if !moving && fire {
            still_fire += 1;
        }
    }
    assert!(left > 15 && right > 15, "strafes both ways: {left} {right}");
    assert!(still_fire > 0, "stops to shoot");
    assert!(fired > 10, "{fired}");
    let ys: Vec<f32> = trace.iter().map(|(_, p)| p.y).collect();
    let span =
        ys.iter().copied().fold(f32::MIN, f32::max) - ys.iter().copied().fold(f32::MAX, f32::min);
    assert!(span > 1.0, "it moves across the line of fire: {span}");
    // The move direction turns like a stick; the aim no faster than the human cap.
    let heading_cap = nemesis_ai::MoveTuning::default().heading_rate * DT + 1e-3;
    let aim_cap = HUMAN_MAX_TURN_RATE_RAD_PER_SEC * DT * 2.0f32.sqrt() + 1e-3;
    for w in trace.windows(2) {
        let (a, b) = (&w[0].0, &w[1].0);
        let moving = |c: &AgentCommand| c.desired_speed > 0.1 && c.move_dir.length_sq() > 1e-6;
        if moving(a) && moving(b) {
            let d = angle(a.move_dir, b.move_dir);
            assert!(d <= heading_cap, "move snap {d}");
        }
        let d = angle(a.aim_dir, b.aim_dir);
        assert!(d <= aim_cap, "aim snap {d}");
    }
}

#[test]
fn the_first_shot_comes_after_the_reaction() {
    let trace = run(
        arena(Some(Vec3::new(20.0, 0.0, Z))),
        &mut manager(),
        2302,
        90,
    );
    let first = trace
        .iter()
        .position(|(c, _)| c.actions.contains(ActionFlags::FIRE_PRIMARY))
        .expect("fires");
    // The meter needs at least 0.1 s (3 ticks) before the reaction starts.
    assert!(first as u64 >= 3 + HUMAN_MIN_REACTION_TICKS, "{first}");
}

#[test]
fn a_far_fight_crouches_when_it_stops_to_shoot() {
    let trace = run(
        arena(Some(Vec3::new(32.0, 0.0, Z))),
        &mut manager(),
        2303,
        360,
    );
    let crouched_still = trace[60..]
        .iter()
        .filter(|(c, _)| {
            c.actions.contains(ActionFlags::CROUCH)
                && (c.desired_speed <= 0.1 || c.move_dir.length_sq() < 1e-6)
        })
        .count();
    assert!(crouched_still > 10, "{crouched_still}");
    // No bobbing: the posture changes at most every stance hold.
    let changes = trace
        .windows(2)
        .filter(|w| {
            w[0].0.actions.contains(ActionFlags::CROUCH)
                != w[1].0.actions.contains(ActionFlags::CROUCH)
        })
        .count();
    let hold_ticks = nemesis_ai::MoveTuning::default().stance_hold_s / DT;
    assert!((changes as f32) <= 360.0 / hold_ticks + 1.0, "{changes}");
}

#[test]
fn a_long_walk_is_sprinted_and_a_contact_ends_it() {
    let mut m = manager();
    m.set_objective(0, Vec3::new(80.0, 0.0, Z));
    let trace = run(arena(None), &mut m, 2304, 120);
    let sprints = trace
        .iter()
        .filter(|(c, _)| c.actions.contains(ActionFlags::SPRINT))
        .count();
    assert!(sprints > 60, "{sprints}");
    // With an enemy in sight on the way: no sprinting while it is seen.
    let mut m = manager();
    m.set_objective(0, Vec3::new(80.0, 0.0, Z));
    let trace = run(arena(Some(Vec3::new(25.0, 3.0, Z))), &mut m, 2304, 120);
    let visible_sprints = trace[30..]
        .iter()
        .filter(|(c, _)| c.actions.contains(ActionFlags::SPRINT))
        .count();
    assert_eq!(visible_sprints, 0);
}

/// FIX-T5-BOTS (LIVE-TRAIN-5: 216 snaps on MP_005, 196 on MP_004, 32 on Wake with no fight at all): a bot that walks
/// south to its objective and stands there with nothing in sight keeps looking where it looked; before, a tick that
/// set no aim sent the channel's default (+x), a 90 degree snap and another one back.
#[test]
fn a_bot_that_stops_with_nothing_in_sight_keeps_its_aim() {
    let mut m = manager();
    m.set_objective(0, Vec3::new(0.0, -12.0, Z));
    let trace = run(arena(None), &mut m, 2306, 600);
    let stood = trace
        .iter()
        .filter(|(c, _)| c.desired_speed <= 0.1 || c.move_dir.length_sq() < 1e-6)
        .count();
    assert!(stood > 30, "it stops at the objective: {stood}");
    let aim_cap = HUMAN_MAX_TURN_RATE_RAD_PER_SEC * DT * 2.0f32.sqrt() + 1e-3;
    for (i, w) in trace.windows(2).enumerate() {
        let d = angle(w[0].0.aim_dir, w[1].0.aim_dir);
        assert!(d <= aim_cap, "aim snap {d} at tick {}", i + 1);
    }
}

#[test]
fn aim_and_movement_replay_identically() {
    let a = run(
        arena(Some(Vec3::new(14.0, 0.0, Z))),
        &mut manager(),
        2305,
        240,
    );
    let b = run(
        arena(Some(Vec3::new(14.0, 0.0, Z))),
        &mut manager(),
        2305,
        240,
    );
    assert_eq!(a, b);
}
