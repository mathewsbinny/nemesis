//! Phase 25 (FIX-T6-BOTS, LIVE-TRAIN-6): with a navigation world, a bot suppressing from its fire position holds it
//! crouched, as it did without one.
//!
//! A squad's fix-and-flank sends half its members to suppress the threat's last known place from where they stand.
//! The route's posture (crouched at a suppress order's fire position, and at a hold) reached the bot only on the
//! simple world's path follower; the navigation world's leg executor never took it, so every suppressing bot stood
//! (LIVE-TRAIN-6 MP_005: crouch share 0.014 against a bar of 0.02; half the Suppress samples barely moved in 10 s).

#![allow(clippy::expect_used)]

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

use nemesis_ai::{SensorConfig, TacticalAgentManager, TelemetryMask};
use nemesis_core::{NemesisRuntime, RuntimeConfig};
use nemesis_nav::{CostOverlay, NavCaps, NavPath, NavWorld};
use nemesis_proto::{
    Aabb, ActionFlags, EntityStateFlags, FactionId, HighLevelIntent, LocomotionDomain, Tick, Vec3,
    WorldSeed,
};
use nemesis_sim::SimArena;

const GROUND_Z: f32 = 1.0;

/// A flat open world whose sight lines are clear until `blocked` is set (the threat ducks behind a ridge).
#[derive(Debug)]
struct RidgeWorld {
    blocked: Arc<AtomicBool>,
}

impl NavWorld for RidgeWorld {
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
            visibility: true,
            ..NavCaps::default()
        }
    }

    fn visible(&self, _from: Vec3, _to: Vec3) -> Option<bool> {
        Some(!self.blocked.load(Ordering::Relaxed))
    }
}

/// A squad of four on foot and a scripted enemy 40 m away, seen for 2 s and then hidden: over the rest of the run,
/// (ticks a member suppressed, of those crouched).
fn suppress_run(ticks: u64) -> (u32, u32) {
    let bounds = Aabb::new(Vec3::new(-100.0, -100.0, 0.0), Vec3::new(100.0, 100.0, 5.0));
    let mut a = SimArena::new(bounds, 1.0 / 30.0);
    for i in 0..4 {
        a.spawn_entity(
            FactionId(1),
            LocomotionDomain::Foot,
            Vec3::new(-20.0, (i as f32 - 1.5) * 4.0, GROUND_Z),
            1.0e9,
            true,
        );
    }
    let enemy = a.spawn_entity(
        FactionId(2),
        LocomotionDomain::Foot,
        Vec3::new(20.0, 0.0, GROUND_Z),
        1.0e9,
        false,
    );
    a.set_flags(enemy, EntityStateFlags::ALIVE);
    let mut rt = NemesisRuntime::new(RuntimeConfig {
        seed: WorldSeed(2501),
        ..RuntimeConfig::default()
    });
    let mut m = TacticalAgentManager::new(
        bounds,
        1.0,
        0.5,
        GROUND_Z,
        SensorConfig {
            vision_cos_half_fov: -1.0,
            ..SensorConfig::default()
        },
        TelemetryMask::NONE,
    );
    let blocked = Arc::new(AtomicBool::new(false));
    m.set_nav_world(Box::new(RidgeWorld {
        blocked: Arc::clone(&blocked),
    }));
    let sq = m.create_squad(FactionId(1));
    for i in 0..4 {
        m.assign_agent_to_squad(i, sq);
    }
    let (mut suppressing, mut crouched) = (0, 0);
    for t in 1..=ticks {
        blocked.store(t > 60, Ordering::Relaxed);
        let input = a.build_step_input(Tick(t));
        let o = rt.step(&input, &mut m);
        a.apply_step_output(&o);
        if t <= 120 {
            continue;
        }
        for c in o
            .commands
            .iter()
            .filter(|c| c.intent == HighLevelIntent::Suppress)
        {
            suppressing += 1;
            if c.actions.contains(ActionFlags::CROUCH) {
                crouched += 1;
            }
        }
    }
    (suppressing, crouched)
}

#[test]
fn a_bot_suppressing_from_its_position_holds_it_crouched() {
    let (suppressing, crouched) = suppress_run(450);
    assert!(suppressing >= 100, "only {suppressing} suppressing ticks");
    assert!(
        crouched * 2 >= suppressing,
        "{crouched} of {suppressing} suppressing ticks crouched"
    );
}
