//! Phase 18 (round BOT-40): how a bot handles its weapon in a fight, the defects found live where bots fired
//! without killing. Past close range it aims down the sights and fires only once they are up; it aims from its eye
//! at the target's body by posture (not along the feet-to-feet line, which put every shot at head height over a
//! standing target's feet and over a crouched one); the game's own magazine drives reloads (empty: reload; dry:
//! hold fire; quiet: top up). Nothing here makes a bot more accurate than a human: spread, reaction and turn rate
//! keep their human floors (motor.rs).

#![allow(clippy::expect_used)]

use nemesis_ai::{
    SensorConfig, TacticalAgentManager, TelemetryMask, WeaponReading, ZOOM_MIN_M, ZOOM_SETTLE_S,
};
use nemesis_core::{NemesisRuntime, RuntimeConfig};
use nemesis_proto::{
    Aabb, ActionFlags, AgentCommand, EntityStateFlags, FactionId, LocomotionDomain, Tick, Vec3,
    WorldSeed,
};
use nemesis_sim::SimArena;

const DT: f32 = 1.0 / 30.0;
const GROUND_Z: f32 = 1.0;

#[derive(Clone, Copy)]
struct Setup {
    /// The enemy's distance along +x; `None`: no enemy.
    target_x: Option<f32>,
    target_flags: u32,
    reading: Option<WeaponReading>,
}

/// One bot (agent 0) at the origin and, optionally, a scripted standing enemy down +x that cannot be killed.
fn run(s: Setup, ticks: u64) -> Vec<(AgentCommand, Vec3)> {
    let bounds = Aabb::new(Vec3::new(-150.0, -150.0, 0.0), Vec3::new(150.0, 150.0, 5.0));
    let mut a = SimArena::new(bounds, DT);
    let me = a.spawn_entity(
        FactionId(1),
        LocomotionDomain::Foot,
        Vec3::new(0.0, 0.0, GROUND_Z),
        100.0,
        true,
    );
    if let Some(x) = s.target_x {
        let t = a.spawn_entity(
            FactionId(2),
            LocomotionDomain::Foot,
            Vec3::new(x, 0.0, GROUND_Z),
            1.0e9,
            false,
        );
        a.set_flags(
            t,
            EntityStateFlags(EntityStateFlags::ALIVE.0 | s.target_flags),
        );
    }
    let mut rt = NemesisRuntime::new(RuntimeConfig {
        seed: WorldSeed(1840),
        ..RuntimeConfig::default()
    });
    let mut m = TacticalAgentManager::new(
        bounds,
        1.0,
        0.5,
        GROUND_Z,
        // the host's sight range (BOT-38)
        SensorConfig {
            vision_range: 120.0,
            ..SensorConfig::default()
        },
        TelemetryMask::NONE,
    );
    m.set_weapon_reading(0, s.reading);
    // Round BOT-20: the aim now sways (a slow random walk, never zero); an Elite bot's sway is the smallest, so the
    // posture's height shows through it.
    m.set_skill_tier(0, nemesis_ai::SkillTier::Elite);
    let mut out = Vec::new();
    for t in 1..=ticks {
        let input = a.build_step_input(Tick(t));
        let o = rt.step(&input, &mut m);
        a.apply_step_output(&o);
        let pos = a.entity(me).map_or(Vec3::ZERO, |e| e.transform.position);
        if let Some(c) = o.commands.iter().find(|c| c.entity_id == me) {
            out.push((*c, pos));
        }
    }
    out
}

fn has(c: &AgentCommand, f: ActionFlags) -> bool {
    c.actions.contains(f)
}

fn full() -> WeaponReading {
    WeaponReading {
        in_mag: 30,
        capacity: 30,
        reserve: 90,
        magazines: 4,
        infinite: false,
    }
}

/// The aim's height drop per metre (`z / horizontal`) over every shot (round BOT-20: the sway averages out over more
/// shots than the first ten).
fn mean_slope(cmds: &[(AgentCommand, Vec3)]) -> f32 {
    let shots: Vec<f32> = cmds
        .iter()
        .filter(|(c, _)| has(c, ActionFlags::FIRE_PRIMARY))
        .map(|(c, _)| {
            let d = c.aim_dir;
            d.z / (d.x * d.x + d.y * d.y).sqrt().max(1e-6)
        })
        .collect();
    assert!(!shots.is_empty(), "the bot never fired");
    shots.iter().sum::<f32>() / shots.len() as f32
}

#[test]
fn past_close_range_the_bot_fires_only_through_raised_sights() {
    let cmds = run(
        Setup {
            target_x: Some(45.0),
            target_flags: 0,
            reading: Some(full()),
        },
        240,
    );
    let first_zoom = cmds
        .iter()
        .position(|(c, _)| has(c, ActionFlags::ZOOM))
        .expect("the bot raised its sights at 45 m");
    let first_shot = cmds
        .iter()
        .position(|(c, _)| has(c, ActionFlags::FIRE_PRIMARY))
        .expect("the bot fired at 45 m");
    assert!(
        (first_shot - first_zoom) as f32 * DT >= ZOOM_SETTLE_S - 1e-3,
        "fired {first_shot} before the sights were up (zoom at {first_zoom})"
    );
    let shots: Vec<_> = cmds
        .iter()
        .filter(|(c, _)| has(c, ActionFlags::FIRE_PRIMARY))
        .collect();
    assert!(
        shots.iter().all(|(c, _)| has(c, ActionFlags::ZOOM)),
        "every shot at 45 m is aimed down the sights"
    );
}

#[test]
fn at_close_range_the_bot_fires_from_the_hip() {
    let cmds = run(
        Setup {
            target_x: Some(ZOOM_MIN_M * 0.5),
            target_flags: 0,
            reading: Some(full()),
        },
        120,
    );
    let shots: Vec<_> = cmds
        .iter()
        .filter(|(c, _)| has(c, ActionFlags::FIRE_PRIMARY))
        .collect();
    assert!(!shots.is_empty(), "the bot fired at close range");
    assert!(shots.iter().all(|(c, _)| !has(c, ActionFlags::ZOOM)));
}

#[test]
fn the_bot_aims_at_the_body_by_the_target_posture() {
    let slope = |flags: u32| {
        mean_slope(&run(
            Setup {
                target_x: Some(30.0),
                target_flags: flags,
                reading: Some(full()),
            },
            240,
        ))
    };
    let standing = slope(0);
    let crouched = slope(EntityStateFlags::CROUCHED.0);
    let prone = slope(EntityStateFlags::PRONE.0);
    // From a standing eye (1.6 m) at about 30 m: the chest (1.2 m) is below the eye, a crouched body lower, a prone
    // one lower still; the old feet-to-feet aim was level (0) for all three.
    assert!(standing < -0.005 && standing > -0.03, "standing {standing}");
    assert!(
        crouched < standing - 0.005,
        "crouched {crouched} vs {standing}"
    );
    assert!(prone < crouched - 0.005, "prone {prone} vs {crouched}");
}

#[test]
fn an_empty_game_magazine_is_reloaded_and_a_dry_weapon_holds_fire() {
    let empty = run(
        Setup {
            target_x: Some(20.0),
            target_flags: 0,
            reading: Some(WeaponReading {
                in_mag: 0,
                ..full()
            }),
        },
        120,
    );
    assert!(empty.iter().any(|(c, _)| has(c, ActionFlags::RELOAD)));
    assert!(
        empty
            .iter()
            .all(|(c, _)| !has(c, ActionFlags::FIRE_PRIMARY)),
        "nothing fires from an empty magazine"
    );

    let dry = run(
        Setup {
            target_x: Some(20.0),
            target_flags: 0,
            reading: Some(WeaponReading {
                in_mag: 0,
                reserve: 0,
                ..full()
            }),
        },
        120,
    );
    assert!(
        dry.iter()
            .all(|(c, _)| !has(c, ActionFlags::RELOAD) && !has(c, ActionFlags::FIRE_PRIMARY)),
        "a dry weapon neither reloads nor fires"
    );
}

#[test]
fn a_part_empty_magazine_is_topped_up_when_no_enemy_is_in_sight() {
    let low = run(
        Setup {
            target_x: None,
            target_flags: 0,
            reading: Some(WeaponReading {
                in_mag: 5,
                ..full()
            }),
        },
        150,
    );
    let first = low
        .iter()
        .position(|(c, _)| has(c, ActionFlags::RELOAD))
        .expect("a five-round magazine is topped up");
    assert!(
        first <= 3,
        "topped up at once when nobody was ever seen ({first})"
    );
    let topped = run(
        Setup {
            target_x: None,
            target_flags: 0,
            reading: Some(WeaponReading {
                in_mag: 25,
                ..full()
            }),
        },
        150,
    );
    assert!(topped.iter().all(|(c, _)| !has(c, ActionFlags::RELOAD)));
}

#[test]
fn limited_ammunition_is_not_spent_past_the_range_limit() {
    let far = nemesis_ai::LIMITED_AMMO_FIRE_M + 15.0;
    let limited = run(
        Setup {
            target_x: Some(far),
            target_flags: 0,
            reading: Some(full()),
        },
        150,
    );
    assert!(
        limited
            .iter()
            .all(|(c, p)| !has(c, ActionFlags::FIRE_PRIMARY)
                || (far - p.x) <= nemesis_ai::LIMITED_AMMO_FIRE_M + 0.5),
        "a limited weapon holds fire past {} m",
        nemesis_ai::LIMITED_AMMO_FIRE_M
    );
    let unlimited = run(
        Setup {
            target_x: Some(far),
            target_flags: 0,
            reading: Some(WeaponReading {
                infinite: true,
                ..full()
            }),
        },
        300,
    );
    assert!(
        unlimited
            .iter()
            .any(|(c, p)| has(c, ActionFlags::FIRE_PRIMARY)
                && (far - p.x) > nemesis_ai::LIMITED_AMMO_FIRE_M),
        "an unlimited weapon still fires past {} m (first shot {:?})",
        nemesis_ai::LIMITED_AMMO_FIRE_M,
        unlimited
            .iter()
            .enumerate()
            .find(|(_, (c, _))| has(c, ActionFlags::FIRE_PRIMARY))
            .map(|(i, (_, p))| (i, far - p.x))
    );
}
