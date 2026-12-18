//! Simple craft models for headless flight and helm scenarios (round BOT-15): a helicopter, an aeroplane and a
//! boat driven by [`VehicleControlAxes`], with ground contact, crashes and shore lines. They stand in for the game's
//! physics in tests (`flight.rs`, `nemesis-sim` scenarios); every constant is an estimate [E], and the pilots must
//! not rely on them (they read only the measured [`CraftState`]).
//!
//! Frame and axis conventions as [`crate::flight`].

use nemesis_proto::fmath::DetMath;
use nemesis_proto::{Vec3, VehicleControlAxes};

use crate::flight::{CraftKind, CraftState, G};

fn wrap_pi(a: f32) -> f32 {
    (a + core::f32::consts::PI).rem_euclid(core::f32::consts::TAU) - core::f32::consts::PI
}

fn flat_floor(_x: f32, _y: f32) -> Option<f32> {
    Some(0.0)
}

/// A helicopter: pitch / roll / yaw axes are rates, the collective adds thrust along the rotor axis; ground contact
/// with a crash when it comes down hard, tilted or fast.
#[derive(Clone, Debug)]
pub struct HeliSim {
    pub st: CraftState,
    /// The ground (and anything on it) under a point.
    pub floor: fn(f32, f32) -> Option<f32>,
    pub pitch_rate: f32,
    pub roll_rate: f32,
    pub yaw_rate: f32,
    pub collective_accel: f32,
    /// The thrust at a neutral collective, as a share of the collective's range (negative: it sinks).
    pub neutral_bias: f32,
    pub drag: f32,
    /// The game's roll axis runs the other way.
    pub invert_roll: bool,
    pub crashed: bool,
    pub flying: bool,
}

impl HeliSim {
    pub fn new(pos: Vec3, yaw: f32) -> Self {
        Self {
            st: CraftState::at_rest(CraftKind::Heli, pos, yaw),
            floor: flat_floor,
            pitch_rate: 1.2,
            roll_rate: 1.5,
            yaw_rate: 1.0,
            collective_accel: 6.0,
            neutral_bias: -0.12,
            drag: 0.15,
            invert_roll: false,
            crashed: false,
            flying: false,
        }
    }

    pub fn state(&self) -> CraftState {
        self.st
    }

    pub fn step(&mut self, a: &VehicleControlAxes, dt: f32) {
        if self.crashed {
            return;
        }
        let s = &mut self.st;
        let roll_in = if self.invert_roll { -a.roll } else { a.roll };
        s.pitch = (s.pitch + a.pitch * self.pitch_rate * dt).clamp(-0.8, 0.8);
        s.roll = (s.roll + roll_in * self.roll_rate * dt).clamp(-0.8, 0.8);
        s.yaw = wrap_pi(s.yaw - a.yaw_rate * self.yaw_rate * dt);
        let thrust = (G + (a.collective + self.neutral_bias) * self.collective_accel).max(0.0);
        let f = Vec3::new(s.yaw.det_cos(), s.yaw.det_sin(), 0.0);
        let r = Vec3::new(s.yaw.det_sin(), -s.yaw.det_cos(), 0.0);
        let a_fwd = -thrust * s.pitch.det_sin();
        let a_right = thrust * s.roll.det_sin() * s.pitch.det_cos();
        let acc =
            f.scale(a_fwd) + r.scale(a_right) - Vec3::new(s.vel.x, s.vel.y, 0.0).scale(self.drag);
        let az = thrust * s.pitch.det_cos() * s.roll.det_cos() - G - self.drag * s.vel.z;
        s.vel = s.vel + Vec3::new(acc.x, acc.y, az).scale(dt);
        s.pos = s.pos + s.vel.scale(dt);
        let ground = (self.floor)(s.pos.x, s.pos.y).unwrap_or(0.0);
        if s.pos.z <= ground {
            let hs = Vec3::new(s.vel.x, s.vel.y, 0.0).length();
            let tilt = s.pitch.abs().max(s.roll.abs());
            if self.flying && (s.vel.z < -4.5 || hs > 8.0 || tilt > 0.5) {
                self.crashed = true;
                return;
            }
            s.pos.z = ground;
            s.vel.z = s.vel.z.max(0.0);
            s.vel.x *= 0.8;
            s.vel.y *= 0.8;
            s.pitch *= 0.8;
            s.roll *= 0.8;
            self.flying = false;
        } else if s.pos.z > ground + 2.0 {
            self.flying = true;
        }
    }
}

/// An aeroplane: a take-off roll on the ground (lift-off above `v_rotate_model` with the nose up), then coordinated
/// turns (`yaw rate = -g tan(roll) / V`), the pitch axis rating the flight path angle, the throttle setting the speed
/// it settles at, a stall below `v_stall_model`; any contact with the floor in flight is a crash.
#[derive(Clone, Debug)]
pub struct PlaneSim {
    pub st: CraftState,
    pub speed: f32,
    pub floor: fn(f32, f32) -> Option<f32>,
    pub v_rotate_model: f32,
    pub v_stall_model: f32,
    pub v_cruise: f32,
    pub v_max: f32,
    pub v_min: f32,
    pub pitch_rate: f32,
    pub roll_rate: f32,
    pub crashed: bool,
    pub flying: bool,
}

impl PlaneSim {
    pub fn new(pos: Vec3, yaw: f32) -> Self {
        Self {
            st: CraftState::at_rest(CraftKind::Plane, pos, yaw),
            speed: 0.0,
            floor: flat_floor,
            v_rotate_model: 30.0,
            v_stall_model: 22.0,
            v_cruise: 60.0,
            v_max: 90.0,
            v_min: 40.0,
            pitch_rate: 0.7,
            roll_rate: 2.0,
            crashed: false,
            flying: false,
        }
    }

    /// In level flight at `speed`.
    pub fn airborne(pos: Vec3, yaw: f32, speed: f32) -> Self {
        let mut s = Self::new(pos, yaw);
        s.speed = speed;
        s.flying = true;
        s.st.vel = Vec3::new(yaw.det_cos(), yaw.det_sin(), 0.0).scale(speed);
        s
    }

    pub fn state(&self) -> CraftState {
        self.st
    }

    pub fn step(&mut self, a: &VehicleControlAxes, dt: f32) {
        if self.crashed {
            return;
        }
        let s = &mut self.st;
        if !self.flying {
            // Rolling: throttle accelerates, the rudder steers, the nose comes up only near flying speed.
            self.speed =
                (self.speed + (6.0 * a.throttle.max(0.0) - 0.02 * self.speed) * dt).max(0.0);
            s.yaw = wrap_pi(s.yaw - a.yaw_rate * 0.4 * dt);
            let nose_free = self.speed > self.v_rotate_model * 0.8;
            s.pitch = if nose_free {
                (s.pitch + a.pitch * self.pitch_rate * dt).clamp(0.0, 0.25)
            } else {
                0.0
            };
            s.roll = 0.0;
            let h = Vec3::new(s.yaw.det_cos(), s.yaw.det_sin(), 0.0);
            s.vel = h.scale(self.speed);
            s.pos = s.pos + s.vel.scale(dt);
            let g2 = (self.floor)(s.pos.x, s.pos.y).unwrap_or(0.0);
            if self.speed > self.v_rotate_model && s.pitch > 0.05 {
                self.flying = true;
            } else if s.pos.z > g2 + 0.5 {
                // Off the end of the deck.
                self.flying = true;
                s.pitch = s.pitch.min(0.0);
            } else {
                s.pos.z = g2;
            }
            return;
        }
        s.roll = (s.roll + a.roll * self.roll_rate * dt).clamp(-1.3, 1.3);
        s.pitch = (s.pitch + a.pitch * self.pitch_rate * dt).clamp(-0.8, 0.7);
        let thr = a.throttle;
        let v_tgt = if thr >= 0.0 {
            self.v_cruise + thr * (self.v_max - self.v_cruise)
        } else {
            self.v_cruise + thr * (self.v_cruise - self.v_min)
        };
        self.speed =
            (self.speed + ((v_tgt - self.speed) / 3.0 - G * s.pitch.det_sin() * 0.5) * dt).max(5.0);
        if self.speed < self.v_stall_model {
            // Stalled: the nose drops.
            s.pitch = (s.pitch - 0.6 * dt).max(-0.8);
        }
        s.yaw = wrap_pi(s.yaw - G * s.roll.det_tan() / self.speed.max(10.0) * dt);
        let h = Vec3::new(s.yaw.det_cos(), s.yaw.det_sin(), 0.0);
        let (cg, sg) = (s.pitch.det_cos(), s.pitch.det_sin());
        s.vel = Vec3::new(
            h.x * cg * self.speed,
            h.y * cg * self.speed,
            sg * self.speed,
        );
        s.pos = s.pos + s.vel.scale(dt);
        let g2 = (self.floor)(s.pos.x, s.pos.y).unwrap_or(0.0);
        if s.pos.z <= g2 {
            self.crashed = true;
        }
    }
}

/// Where the water ends.
#[derive(Copy, Clone, Debug, PartialEq)]
pub enum Shore {
    /// Open water everywhere.
    None,
    /// A beach: land for `x` above this; a hull running on grounds within a few metres.
    BeachAtX(f32),
    /// A rock: a circle the hull cannot enter.
    RockAt(Vec3, f32),
}

/// A boat: throttle accelerates against drag, the rudder turns with speed, a beach grounds it, a rock stops it.
#[derive(Clone, Debug)]
pub struct BoatSim {
    pub st: CraftState,
    pub speed: f32,
    pub shore: Shore,
}

impl BoatSim {
    pub fn new(pos: Vec3, yaw: f32) -> Self {
        Self {
            st: CraftState::at_rest(CraftKind::Boat, pos, yaw),
            speed: 0.0,
            shore: Shore::None,
        }
    }

    pub fn state(&self) -> CraftState {
        self.st
    }

    pub fn step(&mut self, a: &VehicleControlAxes, dt: f32) {
        let s = &mut self.st;
        self.speed += (3.0 * a.throttle - 0.25 * self.speed) * dt;
        self.speed *= 1.0 - 0.5 * a.brake.clamp(0.0, 1.0) * dt;
        self.speed = self.speed.clamp(-4.0, 16.0);
        let turn = (self.speed.abs() / 5.0).min(1.0) * self.speed.signum();
        s.yaw = wrap_pi(s.yaw - a.steer * 0.6 * turn * dt);
        let h = Vec3::new(s.yaw.det_cos(), s.yaw.det_sin(), 0.0);
        let mut next = s.pos + h.scale(self.speed * dt);
        match self.shore {
            Shore::None => {}
            Shore::BeachAtX(x0) => {
                if next.x > x0 {
                    self.speed *= 0.85;
                    next.x = next.x.min(x0 + 8.0);
                }
            }
            Shore::RockAt(c, r) => {
                let d = Vec3::new(next.x - c.x, next.y - c.y, 0.0);
                if d.length() < r {
                    let out = d.normalize_or_zero();
                    next = Vec3::new(c.x + out.x * r, c.y + out.y * r, next.z);
                    if self.speed > 0.0 {
                        self.speed = 0.0;
                    }
                }
            }
        }
        s.vel = (next - s.pos).scale(1.0 / dt.max(1e-4));
        s.pos = next;
    }
}
