//! Phase 24 (FIX-T6-BOTS, LIVE-TRAIN-6): cover is claimed only when it is chosen, and being shot at is being under
//! fire.
//!
//! - A bot that needs cover (an empty magazine, a threat in sight) but whose other choices out-score cover claims no
//!   spot. Before, a spot was searched for and claimed ahead of the arbitration and given up as superseded the same
//!   tick (LIVE-TRAIN-6 MP_005: 1,108 of 1,500 claims, 75%). With cover winning, it claims a spot and keeps it.
//! - A bot that enemies fire at from beyond hit range and earshot is suppressed by the rounds alone. Before, a host
//!   reporting hits but no gunfire sounds left suppression to hits, so bots in cover were almost never "under fire"
//!   (LIVE-TRAIN-6 MP_005: 20 s in cover under fire against 486 s in the open).

#![allow(clippy::expect_used)]

use nemesis_ai::{
    CoverEventKind, SensorConfig, TacticalAgentManager, TelemetryMask, WeaponReading,
};
use nemesis_core::{NemesisRuntime, RuntimeConfig};
use nemesis_nav::{CostOverlay, NavCaps, NavCover, NavCoverQuery, NavPath, NavWorld};
use nemesis_proto::{
    Aabb, AgentId, EntityStateFlags, FactionId, LocomotionDomain, Tick, Vec3, WorldSeed,
};
use nemesis_sim::SimArena;

const DT: f32 = 1.0 / 30.0;
const GROUND_Z: f32 = 1.0;
/// The one cover point: half cover 4 m south of the bot, facing the threat down +x.
const COVER: Vec3 = Vec3::new(2.0, -4.0, GROUND_Z);

/// A flat open world with one baked half-cover point (always covering) and clear sight lines.
#[derive(Debug)]
struct CoverWorld;

impl NavWorld for CoverWorld {
    fn is_traversable(&self, _point: Vec3, _domain: LocomotionDomain) -> bool {
        true
    }

    fn find_path(
        &self,
        start: Vec3,
        goal: Vec3,
        _domain: LocomotionDomain,
        _cost: &dyn CostOverlay,
    ) -> Option<NavPath> {
        Some(NavPath {
            waypoints: vec![start, goal],
        })
    }

    fn capabilities(&self) -> NavCaps {
        NavCaps {
            cover: true,
            visibility: true,
            ..NavCaps::default()
        }
    }

    fn visible(&self, _from: Vec3, _to: Vec3) -> Option<bool> {
        Some(true)
    }

    fn cover(&self, q: &NavCoverQuery, out: &mut Vec<NavCover>) {
        let d = Vec3::new(COVER.x - q.center.x, COVER.y - q.center.y, 0.0).length();
        if d <= q.radius {
            out.push(NavCover {
                pos: COVER,
                dir: Vec3::new(1.0, 0.0, 0.0),
                height: 1.1,
                full: false,
                destructible: false,
                exposure: 0,
            });
        }
    }
}

fn manager(bounds: Aabb) -> TacticalAgentManager {
    TacticalAgentManager::new(
        bounds,
        1.0,
        0.5,
        GROUND_Z,
        SensorConfig {
            vision_range: 120.0,
            ..SensorConfig::default()
        },
        TelemetryMask::NONE,
    )
}

/// One bot at the origin with an empty magazine and a scripted enemy 30 m down +x; its cover events over `ticks`:
/// (claims, superseded leaves).
fn cover_run(cover_bias: f32, ticks: u64) -> (u32, u32) {
    let bounds = Aabb::new(Vec3::new(-100.0, -100.0, 0.0), Vec3::new(100.0, 100.0, 5.0));
    let mut a = SimArena::new(bounds, DT);
    a.spawn_entity(
        FactionId(1),
        LocomotionDomain::Foot,
        Vec3::new(0.0, 0.0, GROUND_Z),
        1.0e9,
        true,
    );
    let target = a.spawn_entity(
        FactionId(2),
        LocomotionDomain::Foot,
        Vec3::new(30.0, 0.0, GROUND_Z),
        1.0e9,
        false,
    );
    a.set_flags(target, EntityStateFlags::ALIVE);
    let mut rt = NemesisRuntime::new(RuntimeConfig {
        seed: WorldSeed(2406),
        ..RuntimeConfig::default()
    });
    let mut m = manager(bounds);
    m.set_nav_world(Box::new(CoverWorld));
    m.set_cover_bias(0, cover_bias);
    // Empty: the bot needs cover to reload (the game's magazine drives it and stays empty here).
    m.set_weapon_reading(
        0,
        Some(WeaponReading {
            in_mag: 0,
            capacity: 30,
            reserve: 90,
            magazines: 3,
            infinite: false,
        }),
    );
    let (mut claims, mut superseded) = (0, 0);
    for t in 1..=ticks {
        let input = a.build_step_input(Tick(t));
        let o = rt.step(&input, &mut m);
        a.apply_step_output(&o);
        for e in m.take_cover_events() {
            match e.event.kind {
                CoverEventKind::Claim => claims += 1,
                CoverEventKind::Leave(nemesis_ai::CoverEnd::Superseded) => superseded += 1,
                _ => {}
            }
        }
    }
    (claims, superseded)
}

#[test]
fn a_bot_whose_cover_loses_the_arbitration_claims_no_spot() {
    let (claims, superseded) = cover_run(-3.0, 300);
    assert_eq!(
        (claims, superseded),
        (0, 0),
        "claimed {claims} spots and left {superseded} as superseded while cover could not win"
    );
}

#[test]
fn a_bot_that_chooses_cover_claims_it_and_keeps_it() {
    let (claims, superseded) = cover_run(3.0, 300);
    assert!(claims >= 1, "no spot claimed while cover won");
    assert_eq!(superseded, 0);
}

/// Two bots of opposing teams 80 m apart that close in: the highest suppression either reached while they were still
/// beyond the arena's 45 m hit range (and so the 18 m earshot of a shot) and no round had hit.
fn fire_run(ticks: u64) -> f32 {
    let bounds = Aabb::new(Vec3::new(-150.0, -150.0, 0.0), Vec3::new(150.0, 150.0, 5.0));
    let mut a = SimArena::new(bounds, DT);
    let blue = a.spawn_entity(
        FactionId(1),
        LocomotionDomain::Foot,
        Vec3::new(0.0, 0.0, GROUND_Z),
        1.0e9,
        true,
    );
    let red = a.spawn_entity(
        FactionId(2),
        LocomotionDomain::Foot,
        Vec3::new(80.0, 0.0, GROUND_Z),
        1.0e9,
        true,
    );
    let mut rt = NemesisRuntime::new(RuntimeConfig {
        seed: WorldSeed(2407),
        ..RuntimeConfig::default()
    });
    let mut m = manager(bounds);
    let mut most = 0.0f32;
    for t in 1..=ticks {
        let input = a.build_step_input(Tick(t));
        let hit = input
            .events
            .iter()
            .any(|e| matches!(e, nemesis_proto::WorldEvent::DamageTaken { .. }));
        let pos = |e| a.entity(e).map_or(Vec3::ZERO, |x| x.transform.position);
        if hit || pos(blue).distance(pos(red)) <= 46.0 {
            break;
        }
        let o = rt.step(&input, &mut m);
        a.apply_step_output(&o);
        for i in 0..2 {
            most = most.max(m.suppression(AgentId::new(i, 0)).unwrap_or(0.0));
        }
    }
    most
}

#[test]
fn rounds_fired_at_a_bot_suppress_it_without_a_hit() {
    let most = fire_run(600);
    assert!(
        most >= 0.4,
        "being fired at from beyond hit range never suppressed (highest suppression {most})"
    );
}
