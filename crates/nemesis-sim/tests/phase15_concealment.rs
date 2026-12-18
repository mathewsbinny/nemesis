//! Phase 15 (round BOT-17): grass hides soldiers from bots as it does from the human.
//!
//! A bot looks down a field of 0.75 m grass (a ground-cover grid like causeway's `CONC` layer). A prone enemy in
//! the grass at mid range stays unseen; the same enemy is seen once it fires, sprints or is spotted by the bot's
//! team, when it lies beyond the grass draw distance, and when the human's grass setting (Low) does not draw grass
//! that far. A detected target that drops out of sight keeps its last-known position, but is never fired at
//! there (ROADMAP 11.4, round BOT-17-18; before: 3 s of suppressive fire). Runs replay identically.

use nemesis_ai::{
    ConcealmentGrid, GrassView, GroundCover, SensorConfig, TacticalAgentManager, TelemetryMask,
};
use nemesis_core::{NemesisRuntime, RuntimeConfig, WorkBudget};
use nemesis_proto::{
    Aabb, AgentId, EntityId, EntityStateFlags, FactionId, LocomotionDomain, ObstacleDelta,
    ObstacleId, Tick, Vec3, WorldEvent, WorldSeed,
};
use nemesis_sim::{ScheduledTrigger, SimArena, run_scenario, verify_replay};

mod ratchet;

const GROUND_Z: f32 = 1.0;

fn field() -> ConcealmentGrid {
    let mut g = ConcealmentGrid::new([-100.0, -100.0], 1.0);
    g.fill_rect(
        12.0,
        -15.0,
        70.0,
        15.0,
        GroundCover {
            ground_z: GROUND_Z,
            height: 0.75,
            density: 1.0,
            view_distance: 55.0,
        },
    );
    g
}

#[derive(Clone, Copy, Default)]
struct Setup {
    target_x: f32,
    target_flags: u32,
    target_vel: Option<Vec3>,
    fires_at: Option<u64>,
    grass: Option<GrassView>,
    no_grid: bool,
}

#[derive(Debug, PartialEq)]
struct Outcome {
    /// First tick the bot had the target as a visible contact.
    seen_at: Option<u64>,
    /// Per tick: (meter, detected, visible), for replay comparisons.
    trace: Vec<(u32, bool, bool)>,
    hashes: Vec<u64>,
}

fn manager(s: &Setup, bounds: Aabb) -> TacticalAgentManager {
    let mut m = TacticalAgentManager::new(
        bounds,
        1.0,
        0.5,
        GROUND_Z,
        SensorConfig::default(),
        TelemetryMask::NONE,
    );
    if !s.no_grid {
        m.set_concealment(Some(field()));
    }
    if let Some(v) = s.grass {
        m.set_grass_view(v);
    }
    m
}

fn arena(s: &Setup, bounds: Aabb) -> (SimArena, EntityId) {
    let mut a = SimArena::new(bounds, 1.0 / 30.0);
    // The observer (agent 0) stands at the field's edge looking down it (+x).
    a.spawn_entity(
        FactionId(1),
        LocomotionDomain::Foot,
        Vec3::new(0.0, 0.0, GROUND_Z),
        100.0,
        true,
    );
    // The target: scripted (not a Nemesis agent), lying in the grass.
    let t = a.spawn_entity(
        FactionId(2),
        LocomotionDomain::Foot,
        Vec3::new(s.target_x, 0.0, GROUND_Z),
        10_000.0,
        false,
    );
    a.set_flags(
        t,
        EntityStateFlags(EntityStateFlags::ALIVE.0 | s.target_flags),
    );
    if let Some(v) = s.target_vel {
        a.set_velocity(t, v);
    }
    if let Some(at) = s.fires_at {
        a.add_trigger(ScheduledTrigger {
            tick: Tick(at),
            obstacle_deltas: Vec::new(),
            events: vec![WorldEvent::SoundEmitted {
                source: Some(t),
                position: Vec3::new(s.target_x, 0.0, GROUND_Z),
                loudness: 1.0,
            }],
        });
    }
    (a, t)
}

fn bounds() -> Aabb {
    Aabb::new(Vec3::new(-100.0, -100.0, 0.0), Vec3::new(100.0, 100.0, 5.0))
}

fn run(s: Setup, ticks: u64) -> Outcome {
    let b = bounds();
    let (mut a, target) = arena(&s, b);
    let mut runtime = NemesisRuntime::new(RuntimeConfig {
        seed: WorldSeed(1517),
        ..RuntimeConfig::default()
    });
    let mut m = manager(&s, b);
    let mut out = Outcome {
        seen_at: None,
        trace: Vec::new(),
        hashes: Vec::new(),
    };
    for t in 1..=ticks {
        let input = a.build_step_input(Tick(t));
        let o = runtime.step(&input, &mut m);
        a.apply_step_output(&o);
        out.hashes.push(o.state_hash);
        let belief = m.belief_for(AgentId::new(0, 0));
        let visible = belief
            .and_then(|b| b.contacts().find(|c| c.entity_id == target).copied())
            .is_some_and(|c| c.currently_visible);
        let det = belief.and_then(|b| b.detection(target)).unwrap_or_default();
        out.trace.push((det.meter.to_bits(), det.detected, visible));
        if visible && out.seen_at.is_none() {
            out.seen_at = Some(t);
        }
    }
    out
}

fn prone() -> u32 {
    EntityStateFlags::PRONE.0
}

#[test]
fn prone_in_tall_grass_at_mid_range_stays_unseen() {
    let o = run(
        Setup {
            target_x: 30.0,
            target_flags: prone(),
            ..Setup::default()
        },
        300,
    );
    assert_eq!(
        o.seen_at, None,
        "a prone soldier in 0.75 m grass at 30 m was seen"
    );
    assert!(
        o.trace.iter().all(|t| t.0 == 0.0f32.to_bits()),
        "the meter must not fill"
    );
}

#[test]
fn without_grass_the_same_target_is_seen_within_a_fraction_of_a_second() {
    let o = run(
        Setup {
            target_x: 30.0,
            target_flags: prone(),
            no_grid: true,
            ..Setup::default()
        },
        60,
    );
    // Open ground at 30 m, view centre: 0.1 s x 1.5 = 0.15 s, over the prone rate 0.6 = 0.25 s (ROADMAP 11.3).
    assert!(o.seen_at.is_some_and(|t| t <= 9), "seen at {:?}", o.seen_at);
}

#[test]
fn a_standing_target_in_the_same_grass_is_seen() {
    let o = run(
        Setup {
            target_x: 30.0,
            ..Setup::default()
        },
        60,
    );
    assert!(
        o.seen_at.is_some_and(|t| t <= 15),
        "seen at {:?}",
        o.seen_at
    );
}

#[test]
fn firing_reveals_the_prone_target() {
    let o = run(
        Setup {
            target_x: 30.0,
            target_flags: prone(),
            fires_at: Some(60),
            ..Setup::default()
        },
        120,
    );
    assert!(
        o.seen_at.is_some_and(|t| (60..=75).contains(&t)),
        "the shooter must be seen soon after its shot: {:?}",
        o.seen_at
    );
}

#[test]
fn sprinting_reveals_the_target() {
    let o = run(
        Setup {
            target_x: 30.0,
            target_flags: prone(),
            target_vel: Some(Vec3::new(0.0, 6.3, 0.0)),
            ..Setup::default()
        },
        60,
    );
    assert!(o.seen_at.is_some(), "a sprinting target must be seen");
    let host_flag = run(
        Setup {
            target_x: 30.0,
            target_flags: prone() | EntityStateFlags::SPRINTING.0,
            ..Setup::default()
        },
        60,
    );
    assert!(
        host_flag.seen_at.is_some(),
        "the host's SPRINTING flag must count"
    );
}

#[test]
fn a_team_spot_reveals_the_target() {
    let o = run(
        Setup {
            target_x: 30.0,
            target_flags: prone() | EntityStateFlags::SPOTTED.0,
            ..Setup::default()
        },
        60,
    );
    assert!(o.seen_at.is_some(), "a spotted target must be seen");
}

#[test]
fn beyond_the_grass_draw_distance_the_target_is_seen() {
    // Medium / High: ViewDistance 55 draws grass to 48 m.
    let o = run(
        Setup {
            target_x: 52.0,
            target_flags: prone(),
            ..Setup::default()
        },
        60,
    );
    assert!(
        o.seen_at.is_some(),
        "a prone target beyond 48 m must be seen"
    );
    // Low undergrowth draws it to 16 m: the 30 m target is in the open for the human, so for the bot too.
    let low = run(
        Setup {
            target_x: 30.0,
            target_flags: prone(),
            grass: Some(GrassView::dice_quality(0)),
            ..Setup::default()
        },
        60,
    );
    assert!(low.seen_at.is_some(), "Low grass at 30 m must not hide");
    // An Enhanced setting (twice the distance) hides the 52 m target again.
    let enhanced = run(
        Setup {
            target_x: 52.0,
            target_flags: prone(),
            grass: Some(GrassView {
                view_distance_scale: 2.0,
                ..GrassView::default()
            }),
            ..Setup::default()
        },
        120,
    );
    assert_eq!(enhanced.seen_at, None, "Enhanced grass at 52 m must hide");
}

#[test]
fn a_lost_contact_keeps_its_last_known_position_and_is_not_fired_at() {
    let b = bounds();
    let s = Setup {
        target_x: 20.0,
        ..Setup::default()
    };
    let (mut a, target) = arena(&s, b);
    let mut runtime = NemesisRuntime::new(RuntimeConfig {
        seed: WorldSeed(1518),
        ..RuntimeConfig::default()
    });
    let mut m = manager(&s, b);
    // A wall drops between them at tick 40.
    a.add_trigger(ScheduledTrigger {
        tick: Tick(40),
        obstacle_deltas: vec![ObstacleDelta::Upsert {
            id: ObstacleId(7),
            bounds: Aabb::new(Vec3::new(9.0, -5.0, 0.0), Vec3::new(10.0, 5.0, 4.0)),
            blocks_sight: true,
            blocks_movement: true,
        }],
        events: Vec::new(),
    });
    let mut fired_after_loss = 0;
    for t in 1..=70u64 {
        let input = a.build_step_input(Tick(t));
        let o = runtime.step(&input, &mut m);
        a.apply_step_output(&o);
        if t > 41 {
            let kept = m
                .belief_for(AgentId::new(0, 0))
                .and_then(|b| b.contacts().find(|c| c.entity_id == target).copied());
            assert!(kept.is_some(), "the lost contact is kept (tick {t})");
            let Some(c) = kept else { return };
            assert!(!c.currently_visible);
            assert_eq!(c.last_known_pos, Vec3::new(20.0, 0.0, GROUND_Z));
            if o.commands.iter().any(|c| {
                c.agent_id == AgentId::new(0, 0)
                    && c.actions.contains(nemesis_proto::ActionFlags::FIRE_PRIMARY)
            }) {
                fired_after_loss += 1;
            }
        }
    }
    assert_eq!(
        fired_after_loss, 0,
        "fired at a memory-only contact's last-known position"
    );
}

#[test]
fn concealment_runs_replay_identically() {
    let s = Setup {
        target_x: 30.0,
        target_flags: prone(),
        fires_at: Some(45),
        ..Setup::default()
    };
    let first = run(s, 150);
    assert_eq!(first, run(s, 150));
    ratchet::check(
        "phase15_concealment",
        &format!("{:016x}", first.hashes.last().copied().unwrap_or(0)),
    );

    // And the recorded replay re-simulates to the same hashes.
    let b = bounds();
    let (mut a, _) = arena(&s, b);
    let mut runtime = NemesisRuntime::new(RuntimeConfig {
        seed: WorldSeed(1519),
        record_replay: true,
        ..RuntimeConfig::default()
    });
    let mut m = manager(&s, b);
    let rep = run_scenario(&mut a, &mut runtime, &mut m, 150, true);
    let replay = rep.ok().and_then(|r| r.replay);
    assert!(replay.is_some(), "the scenario records a replay");
    let Some(replay) = replay else { return };
    let mut m2 = manager(&s, b);
    let outs = verify_replay(&replay, WorkBudget::default(), &mut m2);
    assert_eq!(outs.map(|o| o.len()).ok(), Some(150), "the replay verifies");
}
