//! Phase 22 (rounds BOT-17 / BOT-18, ROADMAP 11.3 / 11.4): continuous awareness and the anti-wallhack caps.
//!
//! A bot looks along +x. Awareness fills slower for a crouched or prone target and faster for a moving one; it
//! decays continuously once the target is out of sight. A shooter behind a wall is heard and hits the bot, but the
//! bot's contact stays at or below the hearing cap, sits at a rough (never the exact) place and is never fired at. A
//! contact that drops behind a wall is remembered and never fired at. Runs replay identically.

use nemesis_ai::{
    CALLOUT_AWARENESS_CAP, ContactSource, HEAR_AWARENESS_CAP, SensorConfig, TacticalAgentManager,
    TelemetryMask,
};
use nemesis_core::{NemesisRuntime, RuntimeConfig};
use nemesis_proto::{
    Aabb, ActionFlags, AgentId, EntityId, EntityStateFlags, FactionId, LocomotionDomain,
    ObstacleDelta, ObstacleId, Tick, Vec3, WorldEvent, WorldSeed,
};
use nemesis_sim::{ScheduledTrigger, SimArena};

const Z: f32 = 1.0;
const ME: AgentId = AgentId::new(0, 0);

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

/// The observer (agent 0) at the origin facing +x, and a scripted enemy at `at` with extra `flags`.
fn arena(at: Vec3, flags: u32, vel: Option<Vec3>) -> (SimArena, EntityId, EntityId) {
    let mut a = SimArena::new(bounds(), 1.0 / 30.0);
    let me = a.spawn_entity(
        FactionId(1),
        LocomotionDomain::Foot,
        Vec3::new(0.0, 0.0, Z),
        1.0e6,
        true,
    );
    let t = a.spawn_entity(FactionId(2), LocomotionDomain::Foot, at, 1.0e6, false);
    a.set_flags(t, EntityStateFlags(EntityStateFlags::ALIVE.0 | flags));
    if let Some(v) = vel {
        a.set_velocity(t, v);
    }
    (a, me, t)
}

/// Per tick: (visible, awareness, last-known position, source, fired).
type Trace = Vec<(bool, f32, Option<Vec3>, Option<ContactSource>, bool)>;

fn run(mut a: SimArena, target: EntityId, seed: u64, ticks: u64) -> Trace {
    let mut runtime = NemesisRuntime::new(RuntimeConfig {
        seed: WorldSeed(seed),
        ..RuntimeConfig::default()
    });
    let mut m = manager();
    let mut out = Vec::new();
    for t in 1..=ticks {
        let input = a.build_step_input(Tick(t));
        let o = runtime.step(&input, &mut m);
        a.apply_step_output(&o);
        let c = m
            .belief_for(ME)
            .and_then(|b| b.contacts().find(|c| c.entity_id == target).copied());
        let fired = o
            .commands
            .iter()
            .any(|c| c.agent_id == ME && c.actions.contains(ActionFlags::FIRE_PRIMARY));
        out.push((
            c.is_some_and(|c| c.currently_visible),
            c.map_or(0.0, |c| c.awareness()),
            c.map(|c| c.last_known_pos),
            c.map(|c| c.source),
            fired,
        ));
    }
    out
}

fn seen_at(trace: &Trace) -> Option<usize> {
    trace.iter().position(|t| t.0).map(|i| i + 1)
}

/// A wall between the observer and anything past x = 10, too wide to walk round in the test's time.
fn wall(a: &mut SimArena) {
    a.add_obstacle(
        ObstacleId(9),
        Aabb::new(Vec3::new(9.0, -95.0, 0.0), Vec3::new(10.0, 95.0, 5.0)),
        true,
        true,
    );
}

#[test]
fn prone_and_crouched_fill_slower_than_standing_in_the_open() {
    let at = Vec3::new(50.0, 0.0, Z);
    let stand = seen_at(&run(arena(at, 0, None).0, EntityId::new(1, 0), 2201, 60));
    let crouch = seen_at(&run(
        arena(at, EntityStateFlags::CROUCHED.0, None).0,
        EntityId::new(1, 0),
        2201,
        60,
    ));
    let prone = seen_at(&run(
        arena(at, EntityStateFlags::PRONE.0, None).0,
        EntityId::new(1, 0),
        2201,
        60,
    ));
    // 50 m at the view centre: 0.1 s x (1 + 2 x 0.69) = 0.24 s standing; / 0.8 crouched; / 0.6 prone.
    let (Some(s), Some(c), Some(p)) = (stand, crouch, prone) else {
        panic!("all three must be seen: {stand:?} {crouch:?} {prone:?}");
    };
    assert!(s < c && c < p, "standing {s} < crouched {c} < prone {p}");
    assert!(
        p <= 14,
        "a prone target in the open is still seen quickly: {p}"
    );
}

#[test]
fn a_moving_target_fills_faster_than_a_still_one() {
    let at = Vec3::new(55.0, 0.0, Z);
    let still = seen_at(&run(
        arena(at, EntityStateFlags::PRONE.0, None).0,
        EntityId::new(1, 0),
        2202,
        60,
    ));
    let moving = seen_at(&run(
        arena(
            at,
            EntityStateFlags::CROUCHED.0,
            Some(Vec3::new(0.0, 2.0, 0.0)),
        )
        .0,
        EntityId::new(1, 0),
        2202,
        60,
    ));
    let (Some(s), Some(m)) = (still, moving) else {
        panic!("both must be seen: {still:?} {moving:?}");
    };
    assert!(m < s, "moving crouched {m} must beat still prone {s}");
}

#[test]
fn an_occluded_shooter_is_heard_and_felt_but_never_fired_at() {
    let at = Vec3::new(30.0, 0.0, Z);
    let (mut a, me, t) = arena(at, 0, None);
    wall(&mut a);
    for k in 0..30u64 {
        a.add_trigger(ScheduledTrigger {
            tick: Tick(5 + k * 10),
            obstacle_deltas: Vec::new(),
            events: vec![
                WorldEvent::SoundEmitted {
                    source: Some(t),
                    position: at,
                    loudness: 1.0,
                },
                WorldEvent::DamageTaken {
                    victim: me,
                    attacker: Some(t),
                    amount: 1.0,
                    impact_pos: Vec3::new(0.0, 0.0, Z),
                },
            ],
        });
    }
    let trace = run(a, t, 2203, 300);
    assert!(trace.iter().all(|x| !x.0), "seen through the wall");
    assert!(trace.iter().all(|x| !x.4), "fired at an occluded shooter");
    let known: Vec<_> = trace.iter().filter(|x| x.2.is_some()).collect();
    assert!(!known.is_empty(), "the shooter must be heard");
    assert!(
        known.iter().all(|x| x.1 <= HEAR_AWARENESS_CAP + 1e-6),
        "heard / hit-by awareness above the cap"
    );
    assert!(
        known
            .iter()
            .all(|x| x.2.is_some_and(|p| p.distance(at) > 0.5)),
        "a heard contact must never sit at the exact place"
    );
    assert!(
        known
            .iter()
            .all(|x| x.2.is_some_and(|p| p.distance(at) <= 25.0 + 1e-3)),
        "the positional error is bounded"
    );
    assert!(
        known
            .iter()
            .all(|x| matches!(x.3, Some(ContactSource::Auditory | ContactSource::Damage))),
        "only heard or felt"
    );
}

#[test]
fn a_contact_lost_behind_a_wall_decays_and_is_never_fired_at() {
    let (mut a, _, t) = arena(Vec3::new(20.0, 0.0, Z), 0, None);
    a.add_trigger(ScheduledTrigger {
        tick: Tick(40),
        obstacle_deltas: vec![ObstacleDelta::Upsert {
            id: ObstacleId(7),
            bounds: Aabb::new(Vec3::new(9.0, -95.0, 0.0), Vec3::new(10.0, 95.0, 4.0)),
            blocks_sight: true,
            blocks_movement: true,
        }],
        events: Vec::new(),
    });
    let trace = run(a, t, 2204, 120);
    assert!(trace[..39].iter().any(|x| x.0), "seen before the wall");
    let after = &trace[41..];
    assert!(after.iter().all(|x| !x.0), "seen through the wall");
    assert!(after.iter().all(|x| !x.4), "fired at a remembered contact");
    // Awareness falls continuously while it is remembered, until forgotten.
    let aw: Vec<f32> = after
        .iter()
        .filter(|x| x.2.is_some())
        .map(|x| x.1)
        .collect();
    assert!(aw.len() >= 10, "the lost contact is remembered for a while");
    assert!(
        aw.windows(2).all(|w| w[1] < w[0]),
        "awareness must decay every tick: {aw:?}"
    );
    assert!(aw[0] < 1.0);
}

#[test]
fn awareness_runs_replay_identically() {
    let at = Vec3::new(30.0, 0.0, Z);
    let make = || {
        let (mut a, me, t) = arena(at, EntityStateFlags::CROUCHED.0, None);
        wall(&mut a);
        a.add_trigger(ScheduledTrigger {
            tick: Tick(12),
            obstacle_deltas: Vec::new(),
            events: vec![WorldEvent::DamageTaken {
                victim: me,
                attacker: Some(t),
                amount: 1.0,
                impact_pos: Vec3::new(0.0, 0.0, Z),
            }],
        });
        (a, t)
    };
    let (a1, t1) = make();
    let (a2, t2) = make();
    let r1 = run(a1, t1, 2205, 90);
    let r2 = run(a2, t2, 2205, 90);
    let bits = |r: &Trace| -> Vec<(bool, u32, Option<[u32; 3]>, bool)> {
        r.iter()
            .map(|x| {
                (
                    x.0,
                    x.1.to_bits(),
                    x.2.map(|p| [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()]),
                    x.4,
                )
            })
            .collect()
    };
    assert_eq!(bits(&r1), bits(&r2));
}

#[test]
fn the_caps_are_the_roadmap_numbers() {
    assert!((HEAR_AWARENESS_CAP - 0.75).abs() < 1e-6);
    assert!((CALLOUT_AWARENESS_CAP - 0.60).abs() < 1e-6);
}
