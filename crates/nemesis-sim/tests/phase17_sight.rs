//! Phase 17 (round BOT-38): a navigation world's sight lines hide what terrain and walls hide.
//!
//! A bot looks along +x at an exposed enemy 40 m away. With a navigation world that reports the line blocked (a
//! ridge between them) the enemy stays unseen; with one that reports it clear, or one without sight data, the enemy
//! is seen within a fraction of a second, as before.

use nemesis_ai::{SensorConfig, TacticalAgentManager, TelemetryMask};
use nemesis_core::{NemesisRuntime, RuntimeConfig};
use nemesis_nav::{CostOverlay, NavPath, NavWorld};
use nemesis_proto::{
    Aabb, AgentId, EntityStateFlags, FactionId, LocomotionDomain, Tick, Vec3, WorldSeed,
};
use nemesis_sim::SimArena;

/// A flat world whose sight lines are `sight` everywhere (`None`: no sight data).
#[derive(Debug)]
struct SightWorld {
    sight: Option<bool>,
}

impl NavWorld for SightWorld {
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

    fn visible(&self, _from: Vec3, _to: Vec3) -> Option<bool> {
        self.sight
    }
}

/// The first tick the bot had the target as a visible contact.
fn seen_at(sight: Option<bool>, ticks: u64) -> Option<u64> {
    let bounds = Aabb::new(Vec3::new(-100.0, -100.0, 0.0), Vec3::new(100.0, 100.0, 5.0));
    let mut a = SimArena::new(bounds, 1.0 / 30.0);
    a.spawn_entity(
        FactionId(1),
        LocomotionDomain::Foot,
        Vec3::new(0.0, 0.0, 1.0),
        100.0,
        true,
    );
    let target = a.spawn_entity(
        FactionId(2),
        LocomotionDomain::Foot,
        Vec3::new(40.0, 0.0, 1.0),
        10_000.0,
        false,
    );
    a.set_flags(target, EntityStateFlags::ALIVE);
    let mut runtime = NemesisRuntime::new(RuntimeConfig {
        seed: WorldSeed(1738),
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
    m.set_nav_world(Box::new(SightWorld { sight }));
    for t in 1..=ticks {
        let input = a.build_step_input(Tick(t));
        let o = runtime.step(&input, &mut m);
        a.apply_step_output(&o);
        let visible = m
            .belief_for(AgentId::new(0, 0))
            .and_then(|b| b.contacts().find(|c| c.entity_id == target).copied())
            .is_some_and(|c| c.currently_visible);
        if visible {
            return Some(t);
        }
    }
    None
}

#[test]
fn a_blocked_sight_line_hides_the_enemy() {
    assert_eq!(seen_at(Some(false), 150), None, "seen through the ridge");
}

#[test]
fn a_clear_sight_line_or_no_sight_data_shows_it() {
    assert!(seen_at(Some(true), 60).is_some_and(|t| t <= 10));
    assert!(seen_at(None, 60).is_some_and(|t| t <= 10));
}
