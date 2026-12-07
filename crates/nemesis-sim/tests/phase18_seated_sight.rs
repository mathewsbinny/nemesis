//! Phase 18 (round BOT-45): a seated bot sees out of its own hull, never through a wall.
//!
//! The level's sight data holds a vehicle's hull (and the gun nest or crushed bushes it sits in), so a seated eye
//! starts inside solid: live on MP_005, seated bots saw a target in 0-2% of samples (13-15% on foot). The ray now
//! starts where it leaves that solid (within `DetectionConfig::hull_clear_m`); solid after open space still blocks.
//! The host's seat eye moves the eye to the gun and turns the view cone with it.

use nemesis_ai::{SeatEye, SensorConfig, TacticalAgentManager, TelemetryMask};
use nemesis_core::{NemesisRuntime, RuntimeConfig};
use nemesis_nav::{CostOverlay, NavPath, NavWorld};
use nemesis_proto::{
    Aabb, AgentId, EntityStateFlags, FactionId, LocomotionDomain, Tick, Vec3, WorldSeed,
};
use nemesis_sim::SimArena;

/// Solid boxes (min, max); sight lines are sampled every 5 cm, ends excluded (as causeway trims them).
#[derive(Debug)]
struct BoxWorld {
    solids: Vec<(Vec3, Vec3)>,
}

impl BoxWorld {
    fn solid(&self, p: Vec3) -> bool {
        self.solids.iter().any(|(a, b)| {
            p.x >= a.x && p.x <= b.x && p.y >= a.y && p.y <= b.y && p.z >= a.z && p.z <= b.z
        })
    }
}

impl NavWorld for BoxWorld {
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

    fn visible(&self, from: Vec3, to: Vec3) -> Option<bool> {
        let d = to - from;
        let len = d.length();
        let n = ((len / 0.05).ceil() as usize).max(1);
        let eps = (0.05 / len.max(1e-3)).min(0.5);
        for k in 0..=n {
            let u = k as f32 / n as f32;
            if u < eps || u > 1.0 - eps {
                continue;
            }
            if self.solid(from + d.scale(u)) {
                return Some(false);
            }
        }
        Some(true)
    }
}

/// The observer's hull: a 4 m box, 3 m tall, around the origin.
fn hull() -> (Vec3, Vec3) {
    (Vec3::new(-2.0, -2.0, 0.0), Vec3::new(2.0, 2.0, 3.0))
}

struct Case {
    solids: Vec<(Vec3, Vec3)>,
    seated: bool,
    eye: Option<SeatEye>,
    hull_clear_m: f32,
    target_x: f32,
}

/// The first tick the seated bot had the enemy 40 m along +x as a visible contact.
fn seen_at(c: Case, ticks: u64) -> Option<u64> {
    run(c, ticks).map(|r| r.0)
}

/// The first tick the bot saw the enemy, and its aim 60 ticks later (or at the end).
fn run(c: Case, ticks: u64) -> Option<(u64, Vec3)> {
    let bounds = Aabb::new(Vec3::new(-100.0, -100.0, 0.0), Vec3::new(100.0, 100.0, 5.0));
    let mut a = SimArena::new(bounds, 1.0 / 30.0);
    let me = a.spawn_entity(
        FactionId(1),
        LocomotionDomain::Foot,
        Vec3::new(0.0, 0.0, 0.5),
        100.0,
        true,
    );
    if c.seated {
        a.set_flags(
            me,
            EntityStateFlags(EntityStateFlags::ALIVE.0 | EntityStateFlags::IN_VEHICLE.0),
        );
    }
    let target = a.spawn_entity(
        FactionId(2),
        LocomotionDomain::Foot,
        Vec3::new(c.target_x, 0.0, 0.0),
        10_000.0,
        false,
    );
    a.set_flags(target, EntityStateFlags::ALIVE);
    let mut runtime = NemesisRuntime::new(RuntimeConfig {
        seed: WorldSeed(1745),
        ..RuntimeConfig::default()
    });
    let mut sensor = SensorConfig::default();
    sensor.detection.hull_clear_m = c.hull_clear_m;
    let mut m = TacticalAgentManager::new(bounds, 1.0, 0.5, 1.0, sensor, TelemetryMask::NONE);
    m.set_nav_world(Box::new(BoxWorld { solids: c.solids }));
    m.set_seat_eye(me, c.eye);
    let (mut seen, mut aim) = (None, Vec3::ZERO);
    for t in 1..=ticks {
        let input = a.build_step_input(Tick(t));
        let o = runtime.step(&input, &mut m);
        a.apply_step_output(&o);
        if let Some(cmd) = o.commands.iter().find(|c| c.entity_id == me) {
            aim = cmd.aim_dir;
        }
        if seen.is_none()
            && m.belief_for(AgentId::new(0, 0))
                .and_then(|b| b.contacts().find(|x| x.entity_id == target).copied())
                .is_some_and(|x| x.currently_visible)
        {
            seen = Some(t);
        }
        if seen.is_some_and(|s| t >= s + 60) {
            break;
        }
    }
    seen.map(|s| (s, aim))
}

fn case(solids: Vec<(Vec3, Vec3)>, seated: bool) -> Case {
    Case {
        solids,
        seated,
        eye: None,
        hull_clear_m: SensorConfig::default().detection.hull_clear_m,
        target_x: 40.0,
    }
}

#[test]
fn a_seated_bot_sees_out_of_its_hull() {
    assert!(seen_at(case(vec![hull()], true), 60).is_some_and(|t| t <= 15));
}

#[test]
fn without_the_hull_clearance_the_hull_blinds_it() {
    let c = Case {
        hull_clear_m: 0.0,
        ..case(vec![hull()], true)
    };
    assert_eq!(seen_at(c, 150), None);
}

#[test]
fn a_soldier_on_foot_in_solid_gets_no_clearance() {
    assert_eq!(seen_at(case(vec![hull()], false), 150), None);
}

#[test]
fn a_wall_beyond_the_hull_still_blocks() {
    let wall = (Vec3::new(20.0, -10.0, 0.0), Vec3::new(20.5, 10.0, 6.0));
    assert_eq!(seen_at(case(vec![hull(), wall], true), 150), None);
}

#[test]
fn a_wall_inside_the_clearance_after_open_space_blocks() {
    // 1 m of hull, 0.75 m of open air, then a wall: the clearance ends where the hull ends.
    let small = (Vec3::new(-1.0, -1.0, 0.0), Vec3::new(1.0, 1.0, 3.0));
    let wall = (Vec3::new(1.75, -10.0, 0.0), Vec3::new(2.25, 10.0, 6.0));
    assert_eq!(seen_at(case(vec![small, wall], true), 150), None);
}

#[test]
fn the_view_cone_turns_with_the_gun() {
    let eye = |yaw| SeatEye {
        eye: Vec3::new(0.0, 0.0, 2.5),
        yaw_rad: Some(yaw),
    };
    let toward = Case {
        eye: Some(eye(0.0)),
        ..case(vec![hull()], true)
    };
    assert!(seen_at(toward, 60).is_some_and(|t| t <= 15));
    let away = Case {
        eye: Some(eye(std::f32::consts::PI)),
        ..case(vec![hull()], true)
    };
    assert_eq!(seen_at(away, 150), None, "seen behind the gun");
}

#[test]
fn a_seated_gun_aims_from_itself() {
    // A gun 6 m up (a tall hull) and an enemy 15 m away: the gun aims down from itself (about -0.3), not along
    // the line from the hull's feet (about -0.06).
    let c = Case {
        eye: Some(SeatEye {
            eye: Vec3::new(0.0, 0.0, 6.0),
            yaw_rad: Some(0.0),
        }),
        target_x: 15.0,
        ..case(vec![hull()], true)
    };
    let aim = run(c, 150).map(|r| r.1);
    assert!(aim.is_some_and(|a| a.z < -0.2), "aim {aim:?}");
}
