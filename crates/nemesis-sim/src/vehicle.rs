//! Vehicles in the arena (round NM-AAA-5): a hull with a yaw of its own, driven by the seat's
//! [`VehicleControlAxes`] the way the game drives it, with a footprint that collides with the arena's obstacles,
//! the terrain and other hulls; helicopters and boats through `nemesis_ai::flight_sim`'s craft models; seats that
//! agents mount and leave with [`SeatCommand`](nemesis_proto::SeatCommand)s.
//!
//! Before this round the arena moved a vehicle like a soldier: along `move_dir`, turned to the aim, a point with no
//! size. A tank therefore never stuck, never had to turn, and a pilot never had to lift off: none of the live vehicle
//! bugs could be reproduced offline (VEH-0 `sim_limits`). Vehicles are opt-in ([`crate::SimArena::spawn_vehicle`]):
//! every scenario recorded before keeps its state hashes.
//!
//! Every constant is an estimate [E] of the game's vehicles, close enough for the failure modes (turn rate, size,
//! acceleration), never tuned to make a bot pass.

use nemesis_ai::flight::CraftState;
use nemesis_ai::flight_sim::{BoatSim, HeliSim};
use nemesis_proto::fmath::DetMath;
use nemesis_proto::{EntityId, LocomotionDomain, Vec3, VehicleControlAxes};

/// How a ground hull turns.
#[derive(Copy, Clone, PartialEq, Debug)]
pub enum Steering {
    /// Tracks: turns on the spot at `turn_rate` (full steer), slower the faster it goes.
    Skid,
    /// Wheels: a bicycle model, the yaw rate `v / wheelbase * steer * max_steer`; no turn standing still.
    Ackermann {
        wheelbase_m: f32,
        max_steer_rad: f32,
    },
}

/// A ground vehicle's body [E].
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct VehicleBody {
    /// Half the hull's length (along its yaw) and width, metres.
    pub half_length_m: f32,
    pub half_width_m: f32,
    pub max_speed: f32,
    pub max_reverse: f32,
    /// m/s per second, speeding up and slowing down.
    pub accel: f32,
    pub brake_decel: f32,
    /// Radians per second at full steer (skid steering).
    pub turn_rate: f32,
    pub steering: Steering,
    /// The tallest step the hull climbs, metres.
    pub max_step_m: f32,
}

impl VehicleBody {
    /// A main battle tank (BFBC2's M1A2 / T-90 class): 7.9 x 3.7 m, 12 m/s, skid steering.
    pub const fn tank() -> Self {
        Self {
            half_length_m: 3.95,
            half_width_m: 1.85,
            max_speed: 12.0,
            max_reverse: 5.0,
            accel: 3.0,
            brake_decel: 8.0,
            turn_rate: 0.6,
            steering: Steering::Skid,
            max_step_m: 0.9,
        }
    }

    /// An APC / IFV (BMD-3, BMP class): 6.4 x 3.1 m, 14 m/s, skid steering.
    pub const fn apc() -> Self {
        Self {
            half_length_m: 3.2,
            half_width_m: 1.55,
            max_speed: 14.0,
            max_reverse: 6.0,
            accel: 3.5,
            brake_decel: 8.0,
            turn_rate: 0.7,
            steering: Steering::Skid,
            max_step_m: 0.8,
        }
    }

    /// A jeep (HMMWV / Vodnik / quad class): 4.6 x 2.2 m, 20 m/s, wheels.
    pub const fn jeep() -> Self {
        Self {
            half_length_m: 2.3,
            half_width_m: 1.1,
            max_speed: 20.0,
            max_reverse: 7.0,
            accel: 5.0,
            brake_decel: 10.0,
            turn_rate: 0.9,
            steering: Steering::Ackermann {
                wheelbase_m: 3.3,
                max_steer_rad: 0.6,
            },
            max_step_m: 0.5,
        }
    }

    /// The radius of the circle round the hull (other hulls keep at least this apart).
    pub fn radius(&self) -> f32 {
        (self.half_length_m * self.half_length_m + self.half_width_m * self.half_width_m).sqrt()
    }

    /// Points on the hull's outline at `pos` turned to `yaw`, no more than 0.5 m apart (the footprint the arena tests
    /// against obstacles and the ground).
    pub fn outline(&self, pos: Vec3, yaw: f32) -> Vec<Vec3> {
        let (s, c) = yaw.det_sin_cos();
        let fwd = Vec3::new(c, s, 0.0);
        let left = Vec3::new(-s, c, 0.0);
        let nl = (self.half_length_m / 0.25).ceil().max(1.0) as i32;
        let nw = (self.half_width_m / 0.25).ceil().max(1.0) as i32;
        let mut out = Vec::with_capacity(((nl + nw) * 4) as usize);
        for i in -nl..=nl {
            let a = self.half_length_m * i as f32 / nl as f32;
            for side in [-1.0f32, 1.0] {
                out.push(pos + fwd.scale(a) + left.scale(side * self.half_width_m));
            }
        }
        for j in (-nw + 1)..nw {
            let b = self.half_width_m * j as f32 / nw as f32;
            for end in [-1.0f32, 1.0] {
                out.push(pos + fwd.scale(end * self.half_length_m) + left.scale(b));
            }
        }
        out
    }
}

/// What carries a vehicle.
#[derive(Clone, Debug)]
pub enum VehicleKind {
    /// A ground hull on the terrain (tank, APC, jeep).
    Ground(VehicleBody),
    /// A helicopter (`nemesis_ai::flight_sim::HeliSim`).
    Heli(Box<HeliSim>),
    /// A boat (`nemesis_ai::flight_sim::BoatSim`).
    Boat(Box<BoatSim>),
}

/// A vehicle's seats and the guns on them.
#[derive(Clone, PartialEq, Debug)]
pub struct SeatLayout {
    /// Per seat: whether it has a gun (seat 0 drives or pilots).
    pub armed: Vec<bool>,
    /// How near a soldier must be to get in, metres (BFBC2 takes a soldier at a seat's entry within about 2 m; the
    /// arena measures to the hull's centre, so this includes the half hull).
    pub entry_m: f32,
}

impl SeatLayout {
    pub fn new(armed: &[bool], entry_m: f32) -> Self {
        Self {
            armed: armed.to_vec(),
            entry_m,
        }
    }
}

/// Which heading the arena reports for a seated agent.
#[derive(Copy, Clone, Eq, PartialEq, Default, Debug)]
pub enum YawReport {
    /// The hull's heading (what the game's vehicle entity has).
    #[default]
    Hull,
    /// The seat's aim (what battlefield-opfor's host reported before VEH-1: VEH-0 cause 1).
    Aim,
}

/// A vehicle's own counters (round NM-AAA-5), for the per-round report.
#[derive(Copy, Clone, PartialEq, Default, Debug)]
pub struct VehicleMetrics {
    /// Ticks with a driver / pilot in seat 0.
    pub driven_ticks: u32,
    /// Driven ticks with the throttle (or collective) held past 0.2.
    pub throttle_ticks: u32,
    /// Ticks the footprint refused the move (an obstacle, a step, another hull).
    pub blocked_ticks: u32,
    /// Driven ticks with the throttle held while the hull made less than 0.5 m in the last 3 s: stuck.
    pub stuck_ticks: u32,
    /// The longest stuck stretch, ticks.
    pub stuck_run_max: u32,
    /// Pilot ticks below 3 m over the floor (a helicopter that does not lift off).
    pub grounded_pilot_ticks: u32,
    /// Ticks above 3 m.
    pub airborne_ticks: u32,
    pub distance_m: f32,
    pub mounts: u32,
    pub dismounts: u32,
    pub refused_mounts: u32,
}

/// A vehicle in the arena.
#[derive(Clone, Debug)]
pub struct SimVehicle {
    pub id: EntityId,
    pub kind: VehicleKind,
    pub seats: Vec<Option<EntityId>>,
    pub layout: SeatLayout,
    /// Signed speed along the hull (ground hulls).
    pub speed: f32,
    pub metrics: VehicleMetrics,
    /// Positions of the last 3 s (stuck test), oldest first.
    pub(crate) trail: std::collections::VecDeque<Vec3>,
    pub(crate) stuck_run: u32,
}

impl SimVehicle {
    pub(crate) fn new(id: EntityId, kind: VehicleKind, layout: SeatLayout) -> Self {
        let n = layout.armed.len().max(1);
        Self {
            id,
            kind,
            seats: vec![None; n],
            layout,
            speed: 0.0,
            metrics: VehicleMetrics::default(),
            trail: std::collections::VecDeque::new(),
            stuck_run: 0,
        }
    }

    /// The locomotion domain a seat in it puts an agent in.
    pub fn domain(&self) -> LocomotionDomain {
        match &self.kind {
            VehicleKind::Ground(b) => match b.steering {
                Steering::Skid => LocomotionDomain::Tracked,
                Steering::Ackermann { .. } => LocomotionDomain::Wheeled,
            },
            VehicleKind::Heli(_) => LocomotionDomain::RotaryAir,
            VehicleKind::Boat(_) => LocomotionDomain::Naval,
        }
    }

    /// The craft state the host gives a pilot (`TacticalAgentManager::set_craft`), for craft.
    pub fn craft_state(&self) -> Option<CraftState> {
        let crew = self.seats.iter().filter(|s| s.is_some()).count() as u8;
        let seats = self.seats.len() as u8;
        let mut st = match &self.kind {
            VehicleKind::Heli(h) => h.state(),
            VehicleKind::Boat(b) => b.state(),
            VehicleKind::Ground(_) => return None,
        };
        st.crew = crew;
        st.seats = seats;
        Some(st)
    }

    /// Who sits in `seat`.
    pub fn occupant(&self, seat: u8) -> Option<EntityId> {
        self.seats.get(seat as usize).copied().flatten()
    }

    /// The seat `who` sits in.
    pub fn seat_of(&self, who: EntityId) -> Option<u8> {
        self.seats
            .iter()
            .position(|s| *s == Some(who))
            .map(|i| i as u8)
    }

    /// Whether a seat has a gun.
    pub fn armed(&self, seat: u8) -> bool {
        self.layout
            .armed
            .get(seat as usize)
            .copied()
            .unwrap_or(false)
    }
}

/// One tick of a ground hull: the axes' target speed with acceleration limits, the yaw by its steering, then the
/// move along the hull. Returns the proposed pose (position on the old height, yaw).
pub(crate) fn ground_step(
    body: &VehicleBody,
    speed: &mut f32,
    pos: Vec3,
    yaw: f32,
    axes: &VehicleControlAxes,
    dt: f32,
) -> (Vec3, f32) {
    let throttle = axes.throttle.clamp(-1.0, 1.0);
    let target = if axes.brake > 0.5 {
        0.0
    } else if throttle >= 0.0 {
        throttle * body.max_speed
    } else {
        throttle * body.max_reverse
    };
    let rate = if axes.brake > 0.5 || target.abs() < speed.abs() {
        body.brake_decel
    } else {
        body.accel
    };
    *speed += (target - *speed).clamp(-rate * dt, rate * dt);
    let steer = axes.steer.clamp(-1.0, 1.0);
    // steer > 0 turns right (clockwise): the yaw falls (nemesis_ai::legs::vehicle_axes's frame).
    let yaw_rate = match body.steering {
        Steering::Skid => {
            let slow = 1.0 - 0.5 * (speed.abs() / body.max_speed.max(0.1)).min(1.0);
            -steer * body.turn_rate * slow * if *speed < -0.1 { -1.0 } else { 1.0 }
        }
        Steering::Ackermann {
            wheelbase_m,
            max_steer_rad,
        } => -(*speed) / wheelbase_m.max(0.1) * (steer * max_steer_rad).det_tan(),
    };
    let new_yaw = wrap_pi(yaw + yaw_rate * dt);
    let (s, c) = new_yaw.det_sin_cos();
    let next = pos + Vec3::new(c, s, 0.0).scale(*speed * dt);
    (next, new_yaw)
}

/// One tick of a craft.
pub(crate) fn craft_step(kind: &mut VehicleKind, axes: &VehicleControlAxes, dt: f32) {
    match kind {
        VehicleKind::Heli(h) => h.step(axes, dt),
        VehicleKind::Boat(b) => b.step(axes, dt),
        VehicleKind::Ground(_) => {}
    }
}

pub(crate) fn wrap_pi(a: f32) -> f32 {
    (a + core::f32::consts::PI).rem_euclid(core::f32::consts::TAU) - core::f32::consts::PI
}

#[cfg(test)]
#[allow(clippy::expect_used)]
mod tests {
    use super::*;

    #[test]
    fn a_tank_turns_on_the_spot_and_a_jeep_needs_speed_to_turn() {
        let axes = VehicleControlAxes {
            steer: 1.0,
            ..VehicleControlAxes::default()
        };
        let mut v = 0.0;
        let (_, yaw) = ground_step(&VehicleBody::tank(), &mut v, Vec3::ZERO, 0.0, &axes, 1.0);
        assert!(yaw < -0.5, "a tank pivots right: {yaw}");
        let mut v = 0.0;
        let (_, yaw) = ground_step(&VehicleBody::jeep(), &mut v, Vec3::ZERO, 0.0, &axes, 1.0);
        assert!(
            yaw.abs() < 1e-6,
            "a jeep standing still does not turn: {yaw}"
        );
    }

    #[test]
    fn the_outline_spans_the_hull() {
        let b = VehicleBody::tank();
        let pts = b.outline(Vec3::ZERO, 0.0);
        let max_x = pts.iter().map(|p| p.x).fold(f32::MIN, f32::max);
        let max_y = pts.iter().map(|p| p.y).fold(f32::MIN, f32::max);
        assert!((max_x - b.half_length_m).abs() < 1e-4 && (max_y - b.half_width_m).abs() < 1e-4);
        // every point on the hull's edge, none more than 0.25 m from its nearest neighbour
        for (i, p) in pts.iter().enumerate() {
            let on_edge = (p.x.abs() - b.half_length_m).abs() < 1e-4
                || (p.y.abs() - b.half_width_m).abs() < 1e-4;
            assert!(on_edge, "{p:?}");
            let gap = pts
                .iter()
                .enumerate()
                .filter(|&(j, _)| j != i)
                .map(|(_, q)| q.distance(*p))
                .fold(f32::MAX, f32::min);
            assert!(gap <= 0.25 + 1e-4, "{p:?} {gap}");
        }
    }
}
