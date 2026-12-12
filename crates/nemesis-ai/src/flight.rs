//! Pilots and helmsmen (round BOT-15): helicopter, aeroplane and boat control for a bot in a driver's seat.
//!
//! The leg executor ([`crate::legs`]) decides *where* a craft goes (the navigation world's heli / plane / boat legs,
//! a landing point, a beach); a [`Pilot`] turns that into the stick, pedals, collective, throttle and rudder a
//! player would use, from the craft's measured state ([`CraftState`], given by the host every tick). Nothing here
//! writes to a vehicle: the output is [`VehicleControlAxes`] plus a few buttons, which the host feeds through the
//! seat's own input (the occupant input path), as a player's pad does.
//!
//! **Helicopters** (cascade): position -> desired velocity -> desired acceleration -> tilt (`pitch = -atan(a_fwd /
//! g)`, `roll = atan(a_right / g)`) -> cyclic; height -> climb rate -> collective with a learnt trim (the game's
//! neutral collective is not known to be a hover); heading from the direction of travel, or the target when
//! attacking. Tasks: take off, transit at a clearance over the flight floor looked up ahead, hover, orbit (a gun
//! platform for the door gunners), attack runs for an armed pilot (set up at a stand-off, run in nose on, fire,
//! break off, come round again), and landing (approach, descent, touchdown).
//!
//! **Aeroplanes**: take-off roll (full throttle, runway heading held, rotate at speed, climb out wings level, gear up
//! once clear), then bank-to-turn guidance to the route's points at a clearance, loiter at the end, attack runs on
//! ground targets (dive, guns in the cone, a bomb released at the computed drop distance, pull out, extend, come
//! round), lead pursuit of air targets, floor and stall protection, and bail-out when the aircraft is about to be
//! lost. Landing an aeroplane is not attempted (a pilot whose route ends on the ground loiters there).
//!
//! **Boats**: pure pursuit of the route's points, slowing for turns and the end; a beach run (drive on until the hull
//! grounds, hold the bow there while the riders get out); backing off after being stuck; a transport craft waits
//! for riders before leaving (a landing craft on its cradle longest).
//!
//! **Hands, not autopilots** (BEHAVIOUR_SPEC §1 rules 2 and 5): every pilot has a reaction lag (130-300 ms), a
//! limited stick speed, its own gains, a slow wander in its hands (a hover drifts a few metres), a clearance it
//! likes to keep, and a cone it accepts as "on target" before pressing the trigger, all drawn per agent from a seed
//! and a skill. Targets come only from the agent's own contacts ([`PilotTarget`], from its belief state): a pilot
//! attacks what it has seen. The sign of each attitude axis is checked in flight against the craft's response
//! ([`AxisSigns`]), as a player notices an inverted stick, because the game's conventions are estimates until
//! measured live.
//!
//! Deterministic: no clocks; the per-agent draws come from the seed. Frame: Z up, yaw counter-clockwise from +X,
//! pitch positive nose up, roll positive right wing down; axes positive = nose up / roll right / turn right / climb.

use nemesis_proto::fmath::DetMath;
use nemesis_proto::{Vec3, VehicleControlAxes};

/// Gravity, m/s^2.
pub const G: f32 = 9.81;

/// What kind of craft a pilot flies or steers.
#[derive(Copy, Clone, Eq, PartialEq, Hash, Debug)]
pub enum CraftKind {
    Heli,
    Plane,
    Boat,
}

impl CraftKind {
    /// Whether it flies.
    pub const fn flies(self) -> bool {
        matches!(self, Self::Heli | Self::Plane)
    }
}

/// The craft's measured state this tick (from the host: the vehicle's transform, velocity and seats).
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct CraftState {
    pub kind: CraftKind,
    pub pos: Vec3,
    pub vel: Vec3,
    /// Heading, radians counter-clockwise from +X.
    pub yaw: f32,
    /// Nose up, radians.
    pub pitch: f32,
    /// Right wing down, radians.
    pub roll: f32,
    /// Health, 0..1, when the host reads it.
    pub health: Option<f32>,
    /// Occupied seats, the agent's own included.
    pub crew: u8,
    /// Seats the craft has.
    pub seats: u8,
    /// A landing craft on a cradle (BF1943's LCVP): it waits longest for riders before it leaves.
    pub landing_craft: bool,
}

impl CraftState {
    /// A craft at rest at `pos`, heading `yaw`.
    pub fn at_rest(kind: CraftKind, pos: Vec3, yaw: f32) -> Self {
        Self {
            kind,
            pos,
            vel: Vec3::ZERO,
            yaw,
            pitch: 0.0,
            roll: 0.0,
            health: None,
            crew: 1,
            seats: 1,
            landing_craft: false,
        }
    }

    fn fwd(&self) -> Vec3 {
        Vec3::new(self.yaw.det_cos(), self.yaw.det_sin(), 0.0)
    }

    fn right(&self) -> Vec3 {
        Vec3::new(self.yaw.det_sin(), -self.yaw.det_cos(), 0.0)
    }

    fn hspeed(&self) -> f32 {
        Vec3::new(self.vel.x, self.vel.y, 0.0).length()
    }
}

/// An enemy the agent knows about (from its own belief: last known position and, while seen, its velocity).
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct PilotTarget {
    pub pos: Vec3,
    pub vel: Vec3,
    /// Seen this tick.
    pub visible: bool,
    /// The target flies (an aircraft): pursued in the air instead of attacked on the ground.
    pub air: bool,
}

/// What the leg executor wants the craft to do.
#[derive(Copy, Clone, PartialEq, Debug)]
pub enum PilotTask {
    /// Fly / sail towards `wp` (then `next`), the route's end `end`; `last`: `wp` is the end of the leg.
    Follow {
        wp: Vec3,
        next: Option<Vec3>,
        end: Vec3,
        last: bool,
        /// Planned speed of the leg, m/s.
        speed: f32,
    },
    /// Hold over a point (helicopters; aeroplanes loiter, boats hold).
    Hover { at: Vec3 },
    /// Circle a point (a gun platform for the crew, or an aeroplane with nowhere to go).
    Loiter { around: Vec3 },
    /// Put down at a point (helicopters); an aeroplane loiters there, a boat beaches.
    Land { at: Vec3 },
    /// Run a boat onto the shore at a point.
    Beach { at: Vec3 },
    /// Stop (boats), hold (helicopters), loiter (aeroplanes) where the craft is.
    Hold,
}

/// What a pilot did this tick.
#[derive(Copy, Clone, PartialEq, Debug, Default)]
pub struct PilotOutput {
    pub axes: VehicleControlAxes,
    /// The craft's own gun points at the target well enough to fire (the decision layer still decides whether).
    pub aligned: bool,
    /// Release a bomb (`EiaFireCountermeasure` in BFBC2 / BF1943 aircraft).
    pub release: bool,
    /// Landing gear up (aeroplanes).
    pub gear_up: bool,
    /// Get out now (the aircraft is going down and there is height for a parachute).
    pub bail: bool,
    /// On the ground (a helicopter that touched down, a beached boat, an aeroplane not yet airborne).
    pub on_ground: bool,
    /// Waiting for riders before leaving.
    pub waiting: bool,
    /// Height above the flight floor, metres, when known.
    pub height: Option<f32>,
    pub phase: PilotPhase,
}

/// The pilot's current manoeuvre (telemetry).
#[derive(Copy, Clone, Eq, PartialEq, Hash, Debug, Default)]
pub enum PilotPhase {
    #[default]
    Idle,
    Waiting,
    TakeOff,
    Transit,
    Hover,
    Orbit,
    AttackSetup,
    AttackRun,
    BreakOff,
    Landing,
    Landed,
    GroundRoll,
    Climb,
    Pursuit,
    Bail,
    Helm,
    Beaching,
    Beached,
    Backing,
}

impl PilotPhase {
    /// A short name for log lines.
    pub const fn name(self) -> &'static str {
        match self {
            Self::Idle => "idle",
            Self::Waiting => "waiting",
            Self::TakeOff => "takeoff",
            Self::Transit => "transit",
            Self::Hover => "hover",
            Self::Orbit => "orbit",
            Self::AttackSetup => "attack_setup",
            Self::AttackRun => "attack_run",
            Self::BreakOff => "break_off",
            Self::Landing => "landing",
            Self::Landed => "landed",
            Self::GroundRoll => "ground_roll",
            Self::Climb => "climb",
            Self::Pursuit => "pursuit",
            Self::Bail => "bail",
            Self::Helm => "helm",
            Self::Beaching => "beaching",
            Self::Beached => "beached",
            Self::Backing => "backing",
        }
    }
}

/// Counters for tests and telemetry.
#[derive(Copy, Clone, Eq, PartialEq, Default, Debug)]
pub struct PilotStats {
    pub ticks: u32,
    pub airborne_ticks: u32,
    pub takeoffs: u32,
    pub landings: u32,
    pub attack_runs: u32,
    pub releases: u32,
    pub sign_flips: u32,
    pub beachings: u32,
}

// ---------------------------------------------------------------------------------------------------------------
// Hands
// ---------------------------------------------------------------------------------------------------------------

/// A tiny deterministic generator (SplitMix64) for the per-agent draws.
#[derive(Copy, Clone, Debug)]
struct Draw(u64);

impl Draw {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    /// Uniform in `[0, 1)`.
    fn unit(&mut self) -> f32 {
        (self.next() >> 40) as f32 / (1u64 << 24) as f32
    }

    fn range(&mut self, lo: f32, hi: f32) -> f32 {
        lo + (hi - lo) * self.unit()
    }
}

const LAG_MAX: usize = 12;

/// A pilot's hands: the human limits on what reaches the controls (see the module documentation).
#[derive(Clone, Debug)]
pub struct PilotHands {
    /// Ticks between deciding and the stick moving.
    pub lag_ticks: usize,
    /// Fastest stick movement, full deflections per second.
    pub slew_per_s: f32,
    /// The pilot's gain on its own corrections (under / over-controlling).
    pub gain: f32,
    /// Amplitude of the slow wander in the stick.
    pub wander: f32,
    /// Clearance kept over the flight floor in transit, metres.
    pub clearance_m: f32,
    /// Accepted as on target, radians.
    pub cone_rad: f32,
    /// Cruise as a share of the craft's planned speed.
    pub pace: f32,
    /// Stand-off distance for attack runs, metres.
    pub standoff_m: f32,
    phases: [f32; 4],
    buf: [VehicleControlAxes; LAG_MAX],
    head: usize,
    last: VehicleControlAxes,
    t: f32,
}

impl PilotHands {
    /// Hands drawn from `seed` at `skill` (0 = novice, 1 = the best human; clamped).
    pub fn new(seed: u64, skill: f32) -> Self {
        let s = if skill.is_finite() {
            skill.clamp(0.0, 1.0)
        } else {
            0.5
        };
        let mut d = Draw(seed ^ 0xB015_F11E_0000_0015);
        let lag_ticks = (4.0 + 5.0 * (1.0 - s) + d.range(-0.5, 1.5)).round() as usize;
        Self {
            lag_ticks: lag_ticks.clamp(3, LAG_MAX - 1),
            slew_per_s: 3.0 + 3.0 * s + d.range(-0.5, 0.5),
            gain: d.range(0.85, 1.15),
            wander: 0.03 + 0.07 * (1.0 - s),
            clearance_m: 28.0 + 18.0 * (1.0 - s) + d.range(0.0, 10.0),
            cone_rad: 0.05 + 0.08 * (1.0 - s) + d.range(0.0, 0.02),
            pace: d.range(0.8, 1.0),
            standoff_m: d.range(220.0, 320.0),
            phases: [
                d.range(0.0, core::f32::consts::TAU),
                d.range(0.0, core::f32::consts::TAU),
                d.range(0.0, core::f32::consts::TAU),
                d.range(0.0, core::f32::consts::TAU),
            ],
            buf: [VehicleControlAxes::default(); LAG_MAX],
            head: 0,
            last: VehicleControlAxes::default(),
            t: 0.0,
        }
    }

    fn wander_at(&self, k: usize) -> f32 {
        let p = self.phases[k % 4];
        let t = self.t;
        self.wander
            * (0.6 * (0.35 * t + p).det_sin()
                + 0.3 * (0.9 * t + 1.7 * p).det_sin()
                + 0.1 * (1.7 * t + 2.3 * p).det_sin())
    }

    /// The controls the craft gets this tick for what the pilot decided now: wander, then the stick's speed limit,
    /// then the reaction lag.
    fn apply(&mut self, want: VehicleControlAxes, dt: f32) -> VehicleControlAxes {
        self.t += dt;
        let mut w = want;
        w.pitch = (w.pitch + self.wander_at(0)).clamp(-1.0, 1.0);
        w.roll = (w.roll + self.wander_at(1)).clamp(-1.0, 1.0);
        w.yaw_rate = (w.yaw_rate + 0.5 * self.wander_at(2)).clamp(-1.0, 1.0);
        w.collective = (w.collective + 0.5 * self.wander_at(3)).clamp(-1.0, 1.0);
        let step = self.slew_per_s * dt.max(1e-3);
        let slew = |from: f32, to: f32| from + (to - from).clamp(-step, step);
        let l = self.last;
        let moved = VehicleControlAxes {
            throttle: slew(l.throttle, w.throttle),
            steer: slew(l.steer, w.steer),
            brake: w.brake,
            pitch: slew(l.pitch, w.pitch),
            roll: slew(l.roll, w.roll),
            yaw_rate: slew(l.yaw_rate, w.yaw_rate),
            collective: slew(l.collective, w.collective),
        };
        self.last = moved;
        // The lag line: what was decided `lag_ticks` ago comes out now.
        self.buf[self.head] = moved;
        self.head = (self.head + 1) % LAG_MAX;
        let idx = (self.head + LAG_MAX - 1 - self.lag_ticks.min(LAG_MAX - 1)) % LAG_MAX;
        self.buf[idx]
    }
}

/// In-flight checks of each attitude axis's sign: pitch, roll and yaw. A sample counts when the axis is pushed
/// hard and the craft turns at a noticeable rate; many more disagreeing samples than agreeing ones flip the axis.
#[derive(Clone, Debug)]
pub struct AxisSigns {
    /// Signs applied to pitch, roll, yaw.
    pub sign: [f32; 3],
    agree: [u32; 3],
    disagree: [u32; 3],
    hold: [u32; 3],
}

impl Default for AxisSigns {
    fn default() -> Self {
        Self {
            sign: [1.0; 3],
            agree: [0; 3],
            disagree: [0; 3],
            hold: [0; 3],
        }
    }
}

impl AxisSigns {
    /// `cmd`: the axes the craft got (after the sign); `rate`: the measured pitch, roll and turn-right rates.
    /// Returns whether an axis flipped.
    fn observe(&mut self, cmd: [f32; 3], rate: [f32; 3]) -> bool {
        let mut flipped = false;
        for k in 0..3 {
            if self.hold[k] > 0 {
                self.hold[k] -= 1;
                continue;
            }
            if cmd[k].abs() < 0.5 || rate[k].abs() < 0.12 {
                continue;
            }
            if cmd[k] * rate[k] > 0.0 {
                self.agree[k] += 1;
            } else {
                self.disagree[k] += 1;
            }
            // Old evidence fades.
            if self.agree[k] + self.disagree[k] > 90 {
                self.agree[k] /= 2;
                self.disagree[k] /= 2;
            }
            if self.disagree[k] >= 10 && self.disagree[k] >= 4 * self.agree[k].max(1) {
                self.sign[k] = -self.sign[k];
                self.agree[k] = 0;
                self.disagree[k] = 0;
                self.hold[k] = 45;
                flipped = true;
            }
        }
        flipped
    }
}

fn wrap_pi(a: f32) -> f32 {
    let tau = core::f32::consts::TAU;
    let mut x = (a + core::f32::consts::PI).rem_euclid(tau) - core::f32::consts::PI;
    if x < -core::f32::consts::PI {
        x += tau;
    }
    x
}

fn flat(v: Vec3) -> Vec3 {
    Vec3::new(v.x, v.y, 0.0)
}

fn bearing(from: Vec3, to: Vec3) -> f32 {
    (to.y - from.y).det_atan2(to.x - from.x)
}

// ---------------------------------------------------------------------------------------------------------------
// Craft parameters [E]
// ---------------------------------------------------------------------------------------------------------------

/// A helicopter's flying limits and loop gains [E] (the input model is identified live; see the host's notes).
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct HeliTuning {
    pub cruise: f32,
    pub max_tilt: f32,
    pub max_climb: f32,
    pub max_sink: f32,
    pub pitch_rate: f32,
    pub roll_rate: f32,
    pub yaw_rate: f32,
    pub collective_accel: f32,
    pub drag: f32,
    pub vel_kp: f32,
    pub pos_kp: f32,
    pub att_kp: f32,
    pub z_kp: f32,
    pub vz_kp: f32,
    pub trim_ki: f32,
    pub yaw_kp: f32,
    /// Hover clearance, metres.
    pub hover_m: f32,
    /// Orbit radius around a gun target / loiter point, metres.
    pub orbit_m: f32,
    /// Touchdown: below this height over the floor, metres.
    pub touchdown_m: f32,
}

impl Default for HeliTuning {
    fn default() -> Self {
        Self {
            cruise: 32.0,
            max_tilt: 0.38,
            max_climb: 7.0,
            max_sink: 5.0,
            pitch_rate: 1.2,
            roll_rate: 1.5,
            yaw_rate: 1.0,
            collective_accel: 6.0,
            drag: 0.15,
            vel_kp: 0.55,
            pos_kp: 0.35,
            att_kp: 2.2,
            z_kp: 0.6,
            vz_kp: 1.4,
            trim_ki: 0.12,
            yaw_kp: 1.4,
            hover_m: 22.0,
            orbit_m: 140.0,
            touchdown_m: 1.8,
        }
    }
}

/// An aeroplane's limits and gains [E].
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct PlaneTuning {
    /// Lift-off speed, m/s.
    pub v_rotate: f32,
    /// Below this the aircraft stalls, m/s.
    pub v_stall: f32,
    pub v_cruise: f32,
    pub max_bank: f32,
    pub max_climb: f32,
    pub max_dive: f32,
    pub pitch_rate: f32,
    pub roll_rate: f32,
    pub roll_kp: f32,
    pub pitch_kp: f32,
    pub turn_kp: f32,
    /// Cruise height over the floor, metres (plus the pilot's clearance).
    pub cruise_height: f32,
    /// Pull out of a dive below this height over the floor, metres.
    pub pullout_m: f32,
    /// Guns reach, metres.
    pub gun_range: f32,
    /// Loiter radius, metres.
    pub loiter_m: f32,
    /// Raise the gear above this height, metres.
    pub gear_height: f32,
    /// A bomb run's height over the target, metres.
    pub bomb_height: f32,
}

impl Default for PlaneTuning {
    fn default() -> Self {
        Self {
            v_rotate: 32.0,
            v_stall: 24.0,
            v_cruise: 60.0,
            max_bank: 1.0,
            max_climb: 0.32,
            max_dive: 0.6,
            pitch_rate: 0.7,
            roll_rate: 2.0,
            roll_kp: 3.0,
            pitch_kp: 2.0,
            turn_kp: 1.3,
            cruise_height: 120.0,
            pullout_m: 75.0,
            gun_range: 450.0,
            loiter_m: 350.0,
            gear_height: 18.0,
            bomb_height: 70.0,
        }
    }
}

/// A boat's limits and gains [E].
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct BoatTuning {
    pub cruise: f32,
    pub steer_kp: f32,
    /// Approach speed for a beach run, m/s.
    pub beach_speed: f32,
    /// Grounded: below this speed with the throttle open, m/s ...
    pub grounded_speed: f32,
    /// ... for this many seconds.
    pub grounded_s: f32,
    /// Stuck (no progress with the throttle open) for this long before backing off, seconds.
    pub stuck_s: f32,
    pub back_s: f32,
    /// A transport waits this long for riders, seconds; a landing craft `lcvp_wait_s`.
    pub depart_wait_s: f32,
    pub lcvp_wait_s: f32,
}

impl Default for BoatTuning {
    fn default() -> Self {
        Self {
            cruise: 14.0,
            steer_kp: 1.8,
            beach_speed: 6.0,
            grounded_speed: 1.0,
            grounded_s: 1.5,
            stuck_s: 3.0,
            back_s: 2.5,
            depart_wait_s: 6.0,
            lcvp_wait_s: 20.0,
        }
    }
}

// ---------------------------------------------------------------------------------------------------------------
// The pilot
// ---------------------------------------------------------------------------------------------------------------

#[derive(Copy, Clone, Eq, PartialEq, Debug, Default)]
enum AttackStage {
    #[default]
    Setup,
    Run,
    Break,
}

/// One agent's pilot / helmsman: its hands, its memory of the flight so far, and the craft's tunings.
#[derive(Clone, Debug)]
pub struct Pilot {
    pub kind: CraftKind,
    pub hands: PilotHands,
    pub signs: AxisSigns,
    pub heli: HeliTuning,
    pub plane: PlaneTuning,
    pub boat: BoatTuning,
    pub stats: PilotStats,
    /// Ground height where the craft was first seen at rest (the floor when the world gives none).
    home_z: Option<f32>,
    trim: f32,
    last_att: Option<(f32, f32, f32)>,
    hold_yaw: Option<f32>,
    airborne: bool,
    on_ground_ticks: u32,
    attack: AttackStage,
    attack_ticks: u32,
    break_dir: Vec3,
    released: bool,
    runway_yaw: Option<f32>,
    gear_up: bool,
    wait_ticks: u32,
    departed: bool,
    slow_ticks: u32,
    back_ticks: u32,
    beached: bool,
    last_task_end: Option<Vec3>,
    phase: PilotPhase,
}

impl Pilot {
    /// A pilot for `kind` with hands drawn from `seed` at `skill`.
    pub fn new(kind: CraftKind, seed: u64, skill: f32) -> Self {
        Self {
            kind,
            hands: PilotHands::new(seed, skill),
            signs: AxisSigns::default(),
            heli: HeliTuning::default(),
            plane: PlaneTuning::default(),
            boat: BoatTuning::default(),
            stats: PilotStats::default(),
            home_z: None,
            trim: 0.0,
            last_att: None,
            hold_yaw: None,
            airborne: false,
            on_ground_ticks: 0,
            attack: AttackStage::Setup,
            attack_ticks: 0,
            break_dir: Vec3::ZERO,
            released: false,
            runway_yaw: None,
            gear_up: false,
            wait_ticks: 0,
            departed: false,
            slow_ticks: 0,
            back_ticks: 0,
            beached: false,
            last_task_end: None,
            phase: PilotPhase::Idle,
        }
    }

    /// Whether the craft has been in the air since the pilot took it (aircraft) or left its start (boats).
    pub const fn departed(&self) -> bool {
        self.departed
    }

    /// One tick. `floor(x, y)`: the flight floor (ground, roofs, trees) at a point when the navigation world knows
    /// it; `armed`: the pilot's seat has a gun of its own; `target`: the agent's primary contact, if any.
    pub fn tick(
        &mut self,
        st: &CraftState,
        task: PilotTask,
        target: Option<PilotTarget>,
        armed: bool,
        floor: &dyn Fn(f32, f32) -> Option<f32>,
        dt: f32,
    ) -> PilotOutput {
        let dt = if dt.is_finite() && dt > 1e-4 {
            dt.min(0.25)
        } else {
            1.0 / 30.0
        };
        self.stats.ticks += 1;
        let mut out = match self.kind {
            CraftKind::Heli => self.fly_heli(st, task, target, armed, floor, dt),
            CraftKind::Plane => self.fly_plane(st, task, target, armed, floor, dt),
            CraftKind::Boat => self.helm(st, task, dt),
        };
        // Attitude rates for the sign checks (turn-right rate = -yaw rate).
        let rates = match self.last_att {
            Some((p, r, y)) => [
                (st.pitch - p) / dt,
                (st.roll - r) / dt,
                -wrap_pi(st.yaw - y) / dt,
            ],
            None => [0.0; 3],
        };
        self.last_att = Some((st.pitch, st.roll, st.yaw));
        let mut want = out.axes;
        if self.kind.flies() {
            want.pitch *= self.signs.sign[0];
            want.roll *= self.signs.sign[1];
            want.yaw_rate *= self.signs.sign[2];
        }
        let given = self.hands.apply(want, dt);
        if self.kind.flies() && self.airborne {
            // What the craft got, in the pilot's own sense (undo the sign) against how it turned.
            let cmd = [
                given.pitch * self.signs.sign[0],
                given.roll * self.signs.sign[1],
                given.yaw_rate * self.signs.sign[2],
            ];
            if self.signs.observe(cmd, rates) {
                self.stats.sign_flips += 1;
            }
        }
        out.axes = given;
        out.phase = self.phase;
        if self.airborne {
            self.stats.airborne_ticks += 1;
        }
        out
    }

    fn ground_under(
        &mut self,
        st: &CraftState,
        floor: &dyn Fn(f32, f32) -> Option<f32>,
    ) -> Option<f32> {
        let f = floor(st.pos.x, st.pos.y).filter(|z| z.is_finite());
        if self.home_z.is_none() && st.hspeed() < 1.0 && st.vel.z.abs() < 0.5 {
            self.home_z = Some(f.unwrap_or(st.pos.z - 1.0));
        }
        f.or(self.home_z)
    }

    /// The highest floor along the next `secs` seconds of travel and towards `toward` (up to `reach` metres).
    fn floor_ahead(
        &self,
        st: &CraftState,
        toward: Option<Vec3>,
        secs: f32,
        reach: f32,
        floor: &dyn Fn(f32, f32) -> Option<f32>,
    ) -> Option<f32> {
        let mut best: Option<f32> = None;
        let mut take = |x: f32, y: f32| {
            if let Some(z) = floor(x, y).filter(|z| z.is_finite()) {
                best = Some(best.map_or(z, |b: f32| b.max(z)));
            }
        };
        take(st.pos.x, st.pos.y);
        let v = flat(st.vel);
        for k in 1..=6 {
            let t = secs * k as f32 / 6.0;
            take(st.pos.x + v.x * t, st.pos.y + v.y * t);
        }
        if let Some(to) = toward {
            let d = flat(to - st.pos);
            let len = d.length();
            if len > 1.0 {
                let u = d.scale(1.0 / len);
                let n = (len.min(reach) / 20.0).ceil() as usize;
                for k in 1..=n.max(1) {
                    let s = (20.0 * k as f32).min(len.min(reach));
                    take(st.pos.x + u.x * s, st.pos.y + u.y * s);
                }
            }
        }
        best.or(self.home_z)
    }

    // ---- Helicopter --------------------------------------------------------------------------------------

    #[allow(clippy::too_many_lines)]
    fn fly_heli(
        &mut self,
        st: &CraftState,
        task: PilotTask,
        target: Option<PilotTarget>,
        armed: bool,
        floor: &dyn Fn(f32, f32) -> Option<f32>,
        dt: f32,
    ) -> PilotOutput {
        let t = self.heli;
        let ground = self.ground_under(st, floor);
        let height = ground.map(|g| st.pos.z - g);
        let mut out = PilotOutput {
            height,
            ..PilotOutput::default()
        };
        let low = height.is_some_and(|h| h < t.touchdown_m + 0.7);
        // Stopped low, not passing low: a 1 m/s descent through the band is not a touchdown (it got its riders out
        // 2 m up before).
        if low && st.hspeed() < 2.0 && st.vel.z.abs() < 0.3 {
            self.on_ground_ticks += 1;
        } else {
            self.on_ground_ticks = 0;
        }
        let grounded = self.on_ground_ticks >= 10;
        if self.airborne && grounded {
            self.airborne = false;
            self.stats.landings += 1;
        }
        if !self.airborne && height.is_some_and(|h| h > 6.0) {
            self.airborne = true;
            self.departed = true;
            self.stats.takeoffs += 1;
        }

        // Riders first: a transport with empty seats waits a little on the ground before lifting.
        if !self.departed && grounded && matches!(task, PilotTask::Follow { .. }) {
            let want_crew = if st.seats > 1 { 2.min(st.seats) } else { 1 };
            let limit = (self.boat.depart_wait_s / dt) as u32 + (4.0 / dt) as u32;
            if st.crew < want_crew && self.wait_ticks < limit {
                self.wait_ticks += 1;
                self.phase = PilotPhase::Waiting;
                out.waiting = true;
                out.on_ground = true;
                out.axes.collective = -0.4;
                return out;
            }
        }

        // What to do: the leg's task, unless a fight takes over.
        let fight = target.filter(|tg| {
            !tg.air && tg.visible && st.pos.distance(tg.pos) < 700.0 && (armed || st.crew > 1)
        });
        let ahead_secs = 5.0;
        // Desired horizontal velocity, height and heading.
        let (v_des, z_des, yaw_des, phase): (Vec3, f32, Option<f32>, PilotPhase) =
            match (fight, task) {
                (
                    Some(tg),
                    PilotTask::Follow { .. }
                    | PilotTask::Hover { .. }
                    | PilotTask::Loiter { .. }
                    | PilotTask::Hold,
                ) if self.departed || height.is_some_and(|h| h > 4.0) => {
                    if armed {
                        self.attack_ticks += 1;
                        self.heli_attack(st, tg, ground, floor, &mut out)
                    } else {
                        // A gun platform: circle the target so the door guns bear.
                        let (v, z) = self.heli_orbit(st, tg.pos, t.orbit_m, ground, floor);
                        (
                            v,
                            z,
                            Some(bearing(st.pos, tg.pos) + core::f32::consts::FRAC_PI_2),
                            PilotPhase::Orbit,
                        )
                    }
                }
                (
                    _,
                    PilotTask::Follow {
                        wp,
                        next,
                        end,
                        last,
                        speed,
                    },
                ) => {
                    self.attack = AttackStage::Setup;
                    let to = flat(wp - st.pos);
                    let d = to.length();
                    let fa = self.floor_ahead(st, Some(wp), ahead_secs, 160.0, floor);
                    let clear = self.hands.clearance_m;
                    let z = wp.z.max(fa.map_or(wp.z, |f| f + clear));
                    let cruise = (speed.max(10.0) * 1.25).min(t.cruise) * self.hands.pace;
                    let a_brake = G * t.max_tilt.det_tan() * 0.35;
                    // Slow into the leg's end; through a waypoint, only for a sharp turn after it.
                    let v = if last {
                        cruise.min((2.0 * a_brake * d).sqrt())
                    } else {
                        let turn = next.map_or(0.0, |n| {
                            let a = flat(wp - st.pos).normalize_or_zero();
                            let b = flat(n - wp).normalize_or_zero();
                            1.0 - a.dot(b)
                        });
                        cruise
                            .min((2.0 * a_brake * d).sqrt() + cruise * (1.0 - 0.5 * turn.min(1.0)))
                    };
                    let _ = end;
                    let dir = if d > 1e-3 {
                        to.scale(1.0 / d)
                    } else {
                        Vec3::ZERO
                    };
                    let y = (d > 25.0).then(|| bearing(st.pos, wp));
                    let ph = if self.airborne {
                        PilotPhase::Transit
                    } else {
                        PilotPhase::TakeOff
                    };
                    (dir.scale(v), z, y, ph)
                }
                (_, PilotTask::Hover { at }) => {
                    let fa = self.floor_ahead(st, Some(at), 2.0, 60.0, floor);
                    let z = at.z.max(fa.map_or(at.z, |f| f + t.hover_m));
                    let e = flat(at - st.pos);
                    let v = e.scale(t.pos_kp);
                    let v = if v.length() > 12.0 {
                        v.scale(12.0 / v.length())
                    } else {
                        v
                    };
                    (v, z, None, PilotPhase::Hover)
                }
                (_, PilotTask::Loiter { around }) => {
                    let (v, z) = self.heli_orbit(st, around, t.orbit_m, ground, floor);
                    (v, z, None, PilotPhase::Orbit)
                }
                (_, PilotTask::Hold) => {
                    let at = *self.last_task_end.get_or_insert(st.pos);
                    let z =
                        ground.map_or(st.pos.z, |g| (g + t.hover_m).max(st.pos.z.min(g + 60.0)));
                    let e = flat(at - st.pos);
                    (e.scale(t.pos_kp), z, None, PilotPhase::Hover)
                }
                (_, PilotTask::Land { at } | PilotTask::Beach { at }) => {
                    return self.heli_land(st, at, ground, height, floor, dt, out);
                }
            };
        if !matches!(task, PilotTask::Hold) {
            self.last_task_end = None;
        }
        self.phase = phase;

        // Take-off: lift straight up before tilting.
        let lifting = !self.airborne && height.is_none_or(|h| h < 6.0);
        let (v_des, z_des) = if lifting {
            self.phase = PilotPhase::TakeOff;
            (Vec3::ZERO, z_des.max(st.pos.z + 10.0))
        } else {
            (v_des, z_des)
        };
        // Floor guard: too low for what is ahead, climb first and slow down.
        let guard = self
            .floor_ahead(st, None, 4.0, 0.0, floor)
            .is_some_and(|f| st.pos.z - f < 12.0)
            && self.airborne;
        let v_des = if guard { v_des.scale(0.3) } else { v_des };
        let vz_des = if guard {
            t.max_climb
        } else {
            (t.z_kp * (z_des - st.pos.z)).clamp(-t.max_sink, t.max_climb)
        };
        self.heli_inner(st, v_des, vz_des, yaw_des, dt, &mut out);
        out
    }

    /// Velocity and height that circle `around` at `radius` (counter-clockwise), at a gun-platform height.
    fn heli_orbit(
        &mut self,
        st: &CraftState,
        around: Vec3,
        radius: f32,
        ground: Option<f32>,
        floor: &dyn Fn(f32, f32) -> Option<f32>,
    ) -> (Vec3, f32) {
        let r = flat(st.pos - around);
        let d = r.length().max(1.0);
        let out = r.scale(1.0 / d);
        let tangent = Vec3::new(-out.y, out.x, 0.0);
        let radial = out.scale((radius - d) * 0.25);
        let v = tangent.scale(12.0) + radial;
        let v = if v.length() > 20.0 {
            v.scale(20.0 / v.length())
        } else {
            v
        };
        let fa = self.floor_ahead(st, None, 4.0, 0.0, floor).or(ground);
        let z = (around.z + 40.0).max(fa.map_or(around.z + 40.0, |f| f + self.heli.hover_m + 15.0));
        (v, z)
    }

    /// An armed pilot's attack run on a ground target: set up at the stand-off, run in nose on (firing when the nose
    /// is in the pilot's cone), break off at close range, come round.
    fn heli_attack(
        &mut self,
        st: &CraftState,
        tg: PilotTarget,
        ground: Option<f32>,
        floor: &dyn Fn(f32, f32) -> Option<f32>,
        out: &mut PilotOutput,
    ) -> (Vec3, f32, Option<f32>, PilotPhase) {
        let to = flat(tg.pos - st.pos);
        let d = to.length().max(1.0);
        let dir = to.scale(1.0 / d);
        let fa = self
            .floor_ahead(st, Some(tg.pos), 3.0, 120.0, floor)
            .or(ground);
        let run_z = (tg.pos.z + 35.0).max(fa.map_or(tg.pos.z + 35.0, |f| f + 20.0));
        let face = bearing(st.pos, tg.pos);
        match self.attack {
            AttackStage::Setup => {
                if d > self.hands.standoff_m * 0.85 && d < self.hands.standoff_m * 1.4 {
                    self.attack = AttackStage::Run;
                    self.stats.attack_runs += 1;
                }
                // Go to the stand-off ring along the line, facing the target.
                let want = self.hands.standoff_m;
                let v = dir.scale(((d - want) * 0.3).clamp(-18.0, 25.0));
                (v, run_z + 10.0, Some(face), PilotPhase::AttackSetup)
            }
            AttackStage::Run => {
                // Nose on: the gun is fixed forward, so the nose aims (yaw at the target, a shallow dive).
                let yaw_err = wrap_pi(face - st.yaw).abs();
                let los_pitch = (tg.pos.z - st.pos.z).det_atan2(d);
                let pitch_err = (los_pitch - st.pitch).abs();
                out.aligned = tg.visible
                    && yaw_err < self.hands.cone_rad
                    && pitch_err < 3.0 * self.hands.cone_rad;
                if d < 110.0 {
                    self.attack = AttackStage::Break;
                    let side = if self.attack_ticks.is_multiple_of(2) {
                        1.0
                    } else {
                        -1.0
                    };
                    self.break_dir =
                        Vec3::new(-dir.y * side, dir.x * side, 0.0).scale(0.8) - dir.scale(0.6);
                }
                (dir.scale(14.0), run_z, Some(face), PilotPhase::AttackRun)
            }
            AttackStage::Break => {
                if d > self.hands.standoff_m {
                    self.attack = AttackStage::Setup;
                }
                let v = self.break_dir.normalize_or_zero().scale(24.0);
                (v, run_z + 20.0, None, PilotPhase::BreakOff)
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn heli_land(
        &mut self,
        st: &CraftState,
        at: Vec3,
        ground: Option<f32>,
        height: Option<f32>,
        floor: &dyn Fn(f32, f32) -> Option<f32>,
        dt: f32,
        mut out: PilotOutput,
    ) -> PilotOutput {
        let t = self.heli;
        let grounded = self.on_ground_ticks >= 10;
        let e = flat(at - st.pos);
        let d = e.length();
        if grounded {
            // Down: collective low, level, keep still.
            self.phase = PilotPhase::Landed;
            out.on_ground = true;
            out.axes.collective = -0.6;
            out.axes.pitch = (-t.att_kp * st.pitch / t.pitch_rate).clamp(-1.0, 1.0);
            out.axes.roll = (-t.att_kp * st.roll / t.roll_rate).clamp(-1.0, 1.0);
            return out;
        }
        self.phase = PilotPhase::Landing;
        let g_at = floor(at.x, at.y).filter(|z| z.is_finite()).or(ground);
        let (v_des, vz_des) = if d > 18.0 {
            // Approach at 20 m over the spot, slowing.
            let fa = self.floor_ahead(st, Some(at), 3.0, 100.0, floor);
            let z = (g_at.map_or(at.z, |g| g + 20.0)).max(fa.map_or(at.z, |f| f + 15.0));
            let v = (0.4 * d).min(18.0);
            (
                e.scale(v / d.max(1e-3)),
                (t.z_kp * (z - st.pos.z)).clamp(-t.max_sink, t.max_climb),
            )
        } else {
            let h = height.unwrap_or(f32::MAX);
            let sink = if h > 6.0 { -2.5 } else { -1.0 };
            let v = e.scale(0.3);
            // Unknown floor: descend gently; touchdown shows as the descent stopping.
            (v, sink)
        };
        if height.is_none() {
            // No floor: a commanded descent that stops for a moment is the ground.
            if vz_des < 0.0 && st.vel.z.abs() < 0.3 && d <= 18.0 {
                self.on_ground_ticks += 1;
            }
        }
        self.heli_inner(st, v_des, vz_des, None, dt, &mut out);
        out
    }

    fn heli_inner(
        &mut self,
        st: &CraftState,
        v_des: Vec3,
        vz_des: f32,
        yaw_des: Option<f32>,
        dt: f32,
        out: &mut PilotOutput,
    ) {
        let t = self.heli;
        let g = self.hands.gain;
        let a_max = G * t.max_tilt.det_tan();
        let vh = flat(st.vel);
        let mut a = (v_des - vh).scale(t.vel_kp * g) + v_des.scale(t.drag);
        if a.length() > a_max {
            a = a.scale(a_max / a.length());
        }
        let (fwd, right) = (st.fwd(), st.right());
        let pitch_des = (-(a.dot(fwd) / G).det_atan()).clamp(-t.max_tilt, t.max_tilt);
        let roll_des = (a.dot(right) / G).det_atan().clamp(-t.max_tilt, t.max_tilt);
        out.axes.pitch = (t.att_kp * g * (pitch_des - st.pitch) / t.pitch_rate).clamp(-1.0, 1.0);
        out.axes.roll = (t.att_kp * g * (roll_des - st.roll) / t.roll_rate).clamp(-1.0, 1.0);
        // Height: climb-rate loop, the thrust for it at the current tilt, plus the learnt trim.
        let ez = vz_des - st.vel.z;
        self.trim = (self.trim + t.trim_ki * ez * dt).clamp(-0.5, 0.5);
        let az = t.vz_kp * g * ez + t.drag * vz_des;
        let tilt = (st.pitch.det_cos() * st.roll.det_cos()).max(0.5);
        let thrust = (G + az) / tilt;
        out.axes.collective = ((thrust - G) / t.collective_accel + self.trim).clamp(-1.0, 1.0);
        // Heading: given, else the direction of travel, else held.
        let y = match yaw_des {
            Some(y) => {
                self.hold_yaw = Some(y);
                y
            }
            None if v_des.length() > 4.0 => {
                let y = v_des.y.det_atan2(v_des.x);
                self.hold_yaw = Some(y);
                y
            }
            None => *self.hold_yaw.get_or_insert(st.yaw),
        };
        out.axes.yaw_rate = (-t.yaw_kp * wrap_pi(y - st.yaw) / t.yaw_rate).clamp(-1.0, 1.0);
        out.axes.throttle = 0.0;
    }

    // ---- Aeroplane ---------------------------------------------------------------------------------------

    #[allow(clippy::too_many_lines)]
    fn fly_plane(
        &mut self,
        st: &CraftState,
        task: PilotTask,
        target: Option<PilotTarget>,
        armed: bool,
        floor: &dyn Fn(f32, f32) -> Option<f32>,
        dt: f32,
    ) -> PilotOutput {
        let t = self.plane;
        let ground = self.ground_under(st, floor);
        let height = ground.map(|g| st.pos.z - g);
        let mut out = PilotOutput {
            height,
            ..PilotOutput::default()
        };
        let speed = st.vel.length();
        if !self.airborne && height.is_some_and(|h| h > 8.0) && speed > t.v_stall {
            self.airborne = true;
            self.departed = true;
            self.stats.takeoffs += 1;
        }
        if self.airborne && height.is_some_and(|h| h < 1.5) && speed < t.v_stall {
            self.airborne = false;
            self.stats.landings += 1;
        }
        // Bail-out: going down with height for a parachute.
        if self.airborne && st.health.is_some_and(|h| h < 0.2) && height.is_some_and(|h| h > 45.0) {
            self.phase = PilotPhase::Bail;
            out.bail = true;
            out.gear_up = self.gear_up;
            return out;
        }

        // Take-off roll and climb-out.
        let climb_out = height.is_some_and(|h| h < 45.0) && !self.airborne_long(height);
        if !self.airborne || climb_out {
            if !self.airborne {
                out.on_ground = height.is_none_or(|h| h < 3.0);
                let ry = *self.runway_yaw.get_or_insert(st.yaw);
                self.phase = PilotPhase::GroundRoll;
                out.axes.throttle = 1.0;
                out.axes.yaw_rate = (-2.0 * wrap_pi(ry - st.yaw)).clamp(-1.0, 1.0);
                out.axes.roll = (-t.roll_kp * st.roll / t.roll_rate).clamp(-1.0, 1.0);
                let rotate = speed >= t.v_rotate * self.hands.pace.max(0.9);
                let pitch_des = if rotate { 0.2 } else { 0.0 };
                out.axes.pitch =
                    (t.pitch_kp * (pitch_des - st.pitch) / t.pitch_rate).clamp(-1.0, 1.0);
                return out;
            }
            self.phase = PilotPhase::Climb;
            out.axes.throttle = 1.0;
            out.axes.roll = (-t.roll_kp * st.roll / t.roll_rate).clamp(-1.0, 1.0);
            out.axes.pitch =
                (t.pitch_kp * (t.max_climb * 0.8 - st.pitch) / t.pitch_rate).clamp(-1.0, 1.0);
            if height.is_some_and(|h| h > t.gear_height) && speed > t.v_rotate {
                self.gear_up = true;
            }
            out.gear_up = self.gear_up;
            return out;
        }
        if height.is_none_or(|h| h > t.gear_height) && speed > t.v_rotate {
            self.gear_up = true;
        }
        out.gear_up = self.gear_up;
        self.runway_yaw = None;

        let cruise_clear = t.cruise_height + self.hands.clearance_m;
        // The aim point and height.
        let mut v_want = t.v_cruise;
        let (aim, z_aim, phase) = match target.filter(|tg| tg.visible && armed) {
            Some(tg) if tg.air => {
                let range = st.pos.distance(tg.pos);
                let lead = tg.pos + tg.vel.scale(range / 400.0);
                let los = (lead - st.pos).normalize_or_zero();
                let nose = Vec3::new(
                    st.yaw.det_cos() * st.pitch.det_cos(),
                    st.yaw.det_sin() * st.pitch.det_cos(),
                    st.pitch.det_sin(),
                );
                out.aligned =
                    range < t.gun_range * 0.8 && nose.dot(los) > self.hands.cone_rad.det_cos();
                v_want = t.v_cruise * 1.1;
                (lead, lead.z, PilotPhase::Pursuit)
            }
            Some(tg) => self.plane_attack(st, tg, ground, floor, &mut out),
            None => {
                self.attack = AttackStage::Setup;
                match task {
                    PilotTask::Follow { wp, .. } => {
                        let fa = self.floor_ahead(st, Some(wp), 6.0, 600.0, floor);
                        let z = wp.z.max(fa.map_or(wp.z, |f| f + cruise_clear));
                        (wp, z, PilotPhase::Transit)
                    }
                    PilotTask::Hover { at }
                    | PilotTask::Loiter { around: at }
                    | PilotTask::Land { at }
                    | PilotTask::Beach { at } => self.plane_loiter_aim(st, at, cruise_clear, floor),
                    PilotTask::Hold => {
                        let at = *self.last_task_end.get_or_insert(st.pos);
                        self.plane_loiter_aim(st, at, cruise_clear, floor)
                    }
                }
            }
        };
        if !matches!(task, PilotTask::Hold) {
            self.last_task_end = None;
        }
        self.phase = phase;

        // Lateral: bank towards the aim point.
        let eta = wrap_pi(bearing(st.pos, aim) - st.yaw);
        let mut bank_des = (-t.turn_kp * eta).clamp(-t.max_bank, t.max_bank);
        // Vertical: flight path to the aim height.
        let dh = flat(aim - st.pos).length().max(250.0);
        let mut gamma_des = ((z_aim - st.pos.z) / dh)
            .det_atan()
            .clamp(-t.max_dive, t.max_climb);
        let mut throttle = (0.6 + 0.05 * (v_want - speed)).clamp(-1.0, 1.0);
        // Floor guard: what the floor will be ahead against where the aircraft will be (shorter and lower on an
        // attack run, which ends in its own pull-out).
        let (horizon, margin) = if phase == PilotPhase::AttackRun {
            (2.0, 25.0)
        } else {
            (4.0, 40.0)
        };
        let fa = self.floor_ahead(st, None, horizon + 1.0, 0.0, floor);
        let z_in = st.pos.z + st.vel.z * horizon;
        if fa.is_some_and(|f| z_in - f < margin || st.pos.z - f < margin - 5.0) {
            bank_des = 0.0;
            gamma_des = t.max_climb;
            throttle = 1.0;
            out.aligned = false;
        }
        // Stall guard.
        if speed < t.v_stall * 1.15 {
            gamma_des = gamma_des.min(-0.05);
            throttle = 1.0;
        }
        let g = self.hands.gain;
        out.axes.roll = (t.roll_kp * g * (bank_des - st.roll) / t.roll_rate).clamp(-1.0, 1.0);
        // Hold the nose up in a bank (the lift turns the aircraft).
        let bank_pull = 0.6 * (1.0 / st.roll.det_cos().abs().max(0.4) - 1.0);
        out.axes.pitch =
            (t.pitch_kp * g * (gamma_des - st.pitch) / t.pitch_rate + bank_pull).clamp(-1.0, 1.0);
        out.axes.yaw_rate = (-0.4 * eta).clamp(-0.4, 0.4);
        out.axes.throttle = throttle;
        let _ = dt;
        out
    }

    /// Whether the aeroplane has been flying long enough to leave its climb-out (above 45 m, or 6 s airborne).
    fn airborne_long(&self, height: Option<f32>) -> bool {
        self.stats.airborne_ticks > 180 || height.is_some_and(|h| h >= 45.0)
    }

    fn plane_loiter_aim(
        &mut self,
        st: &CraftState,
        at: Vec3,
        clear: f32,
        floor: &dyn Fn(f32, f32) -> Option<f32>,
    ) -> (Vec3, f32, PilotPhase) {
        let r = flat(st.pos - at);
        let d = r.length().max(1.0);
        let out = r.scale(1.0 / d);
        // A point on the circle a quarter turn ahead (counter-clockwise), pulled to the radius.
        let tangent = Vec3::new(-out.y, out.x, 0.0);
        let rad = self.plane.loiter_m;
        let aim = Vec3::new(at.x, at.y, st.pos.z) + out.scale(rad) + tangent.scale(rad * 0.8);
        let fa = self.floor_ahead(st, Some(aim), 6.0, 400.0, floor);
        let z = fa
            .map_or(at.z + clear, |f| f + clear)
            .max(at.z + clear * 0.5);
        (aim, z, PilotPhase::Orbit)
    }

    /// A ground attack: line up from the stand-off, dive with the guns in the cone, a bomb at the drop distance,
    /// pull out, extend, come round.
    fn plane_attack(
        &mut self,
        st: &CraftState,
        tg: PilotTarget,
        ground: Option<f32>,
        floor: &dyn Fn(f32, f32) -> Option<f32>,
        out: &mut PilotOutput,
    ) -> (Vec3, f32, PilotPhase) {
        let t = self.plane;
        let to = flat(tg.pos - st.pos);
        let d = to.length().max(1.0);
        let eta = wrap_pi(bearing(st.pos, tg.pos) - st.yaw);
        let h_floor = ground.map_or(f32::MAX, |g| st.pos.z - g);
        let clear = t.cruise_height + self.hands.clearance_m;
        match self.attack {
            AttackStage::Setup => {
                self.released = false;
                if d > 700.0 && d < 1600.0 && eta.abs() < 0.25 {
                    self.attack = AttackStage::Run;
                    self.stats.attack_runs += 1;
                }
                if d <= 700.0 {
                    // Too close to line up: fly out and come back.
                    self.attack = AttackStage::Break;
                    self.break_dir = to.scale(-1.0 / d);
                }
                let fa = self.floor_ahead(st, Some(tg.pos), 6.0, 600.0, floor);
                let z = fa
                    .map_or(tg.pos.z + clear, |f| f + clear)
                    .max(tg.pos.z + clear);
                (tg.pos, z, PilotPhase::AttackSetup)
            }
            AttackStage::Run => {
                let speed = flat(st.vel).length().max(1.0);
                let h_rel = (st.pos.z - tg.pos.z).max(1.0);
                // Bomb: falls for sqrt(2h/g), carried forward by the aircraft's speed.
                let throw = speed * (2.0 * h_rel / G).sqrt();
                if !self.released && eta.abs() < 0.08 && (d - throw).abs() < 25.0 {
                    out.release = true;
                    self.released = true;
                    self.stats.releases += 1;
                }
                let range = st.pos.distance(tg.pos);
                let los = (tg.pos - st.pos).normalize_or_zero();
                let nose = Vec3::new(
                    st.yaw.det_cos() * st.pitch.det_cos(),
                    st.yaw.det_sin() * st.pitch.det_cos(),
                    st.pitch.det_sin(),
                );
                out.aligned = range < t.gun_range && nose.dot(los) > self.hands.cone_rad.det_cos();
                // Runs alternate: a low level bomb run (bomb height over the target, the bomb at its throw
                // distance), then a strafing dive (guns, pull out at `pullout_m`).
                let bomb_run = self.stats.attack_runs % 2 == 1;
                let pull = if bomb_run {
                    t.pullout_m * 0.6
                } else {
                    t.pullout_m
                };
                if h_floor < pull || d < 120.0 {
                    self.attack = AttackStage::Break;
                    self.break_dir = to.scale(1.0 / d);
                }
                let z = if bomb_run {
                    tg.pos.z + t.bomb_height
                } else if d < t.gun_range * 1.6 {
                    tg.pos.z
                } else {
                    st.pos.z
                };
                (tg.pos, z, PilotPhase::AttackRun)
            }
            AttackStage::Break => {
                if d > 1300.0 {
                    self.attack = AttackStage::Setup;
                }
                let aim = st.pos + self.break_dir.scale(800.0);
                let fa = self.floor_ahead(st, Some(aim), 6.0, 600.0, floor);
                let z = fa.map_or(st.pos.z + 100.0, |f| f + clear);
                (aim, z, PilotPhase::BreakOff)
            }
        }
    }

    // ---- Boat --------------------------------------------------------------------------------------------

    fn helm(&mut self, st: &CraftState, task: PilotTask, dt: f32) -> PilotOutput {
        let t = self.boat;
        let mut out = PilotOutput::default();
        let speed = st.hspeed();
        let ticks = |s: f32| (s / dt).round() as u32;
        // Riders first.
        if !self.departed && matches!(task, PilotTask::Follow { .. }) {
            let (want, limit) = if st.landing_craft {
                (st.seats.clamp(1, 4), t.lcvp_wait_s)
            } else {
                (st.seats.clamp(1, 2), t.depart_wait_s)
            };
            if st.crew < want && self.wait_ticks < ticks(limit) && speed < 1.0 {
                self.wait_ticks += 1;
                self.phase = PilotPhase::Waiting;
                out.waiting = true;
                out.axes.brake = 1.0;
                return out;
            }
            if speed > 1.5 {
                self.departed = true;
            }
        }
        // Backing off after being stuck.
        if self.back_ticks > 0 {
            self.back_ticks -= 1;
            self.phase = PilotPhase::Backing;
            out.axes.throttle = -0.8;
            out.axes.steer = 0.6;
            out.axes.yaw_rate = out.axes.steer;
            return out;
        }
        let (aim, v_want, beach) = match task {
            PilotTask::Follow {
                wp,
                end,
                last,
                speed: s,
                ..
            } => {
                self.beached = false;
                let d_end = flat(end - st.pos).length();
                let cruise = (s.max(6.0) * 1.2).min(t.cruise) * self.hands.pace;
                let v = if last {
                    cruise.min(1.0 + 0.4 * d_end)
                } else {
                    cruise
                };
                (wp, v, false)
            }
            PilotTask::Beach { at } | PilotTask::Land { at } => (at, t.beach_speed, true),
            PilotTask::Hover { .. } | PilotTask::Loiter { .. } | PilotTask::Hold => {
                self.phase = PilotPhase::Helm;
                out.axes.brake = 1.0;
                out.on_ground = self.beached;
                return out;
            }
        };
        let eta = wrap_pi(bearing(st.pos, aim) - st.yaw);
        let steer = (-t.steer_kp * eta).clamp(-1.0, 1.0);
        let turn_slow = if eta.abs() > 1.2 {
            0.35
        } else {
            1.0 - 0.4 * eta.abs() / 1.2
        };
        let throttle = ((0.35 + 0.08 * (v_want - speed)) * turn_slow).clamp(0.15, 1.0);
        out.axes.steer = steer;
        out.axes.yaw_rate = steer;
        out.axes.throttle = throttle;
        self.phase = PilotPhase::Helm;
        if beach {
            self.phase = PilotPhase::Beaching;
            let d = flat(aim - st.pos).length();
            if speed < t.grounded_speed && (d < 25.0 || self.departed) {
                self.slow_ticks += 1;
            } else {
                self.slow_ticks = 0;
            }
            if self.beached || d < 4.0 || self.slow_ticks >= ticks(t.grounded_s) {
                if !self.beached {
                    self.stats.beachings += 1;
                }
                self.beached = true;
                self.phase = PilotPhase::Beached;
                out.on_ground = true;
                // Hold the bow on the sand while the riders get out.
                out.axes.throttle = 0.25;
                out.axes.steer = 0.0;
                out.axes.yaw_rate = 0.0;
            }
            return out;
        }
        // Stuck: open throttle, no speed.
        if throttle > 0.3 && speed < 0.6 && self.departed {
            self.slow_ticks += 1;
            if self.slow_ticks >= ticks(t.stuck_s) {
                self.slow_ticks = 0;
                self.back_ticks = ticks(t.back_s);
            }
        } else {
            self.slow_ticks = 0;
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::flight_sim::{BoatSim, HeliSim, PlaneSim, Shore};

    fn hill(x: f32, y: f32) -> Option<f32> {
        // Flat ground at 0 with a 60 m hill around (400, 0) and a 25 m town block at (800, 50).
        let d = ((x - 400.0).powi(2) + y * y).sqrt();
        let h = (60.0 - d * 0.4).max(0.0);
        let block = if (x - 800.0).abs() < 40.0 && (y - 50.0).abs() < 40.0 {
            25.0
        } else {
            0.0
        };
        Some(h.max(block))
    }

    fn follow(wp: Vec3, end: Vec3, last: bool) -> PilotTask {
        PilotTask::Follow {
            wp,
            next: None,
            end,
            last,
            speed: 25.0,
        }
    }

    #[test]
    fn hands_differ_by_seed_and_stay_human() {
        let a = PilotHands::new(1, 0.5);
        let b = PilotHands::new(2, 0.5);
        assert!(a.lag_ticks != b.lag_ticks || (a.gain - b.gain).abs() > 1e-3);
        for s in 0..50 {
            for skill in [0.0, 0.5, 1.0] {
                let h = PilotHands::new(s, skill);
                assert!((3..LAG_MAX).contains(&h.lag_ticks), "lag {}", h.lag_ticks);
                assert!(h.cone_rad >= 0.05 && h.clearance_m >= 28.0 && h.wander >= 0.03);
            }
        }
    }

    #[test]
    fn hands_lag_and_slew_the_stick() {
        let mut h = PilotHands::new(7, 1.0);
        h.wander = 0.0;
        let want = VehicleControlAxes {
            pitch: 1.0,
            ..VehicleControlAxes::default()
        };
        let mut first = None;
        for k in 0..40 {
            let g = h.apply(want, 1.0 / 30.0);
            if g.pitch > 0.0 && first.is_none() {
                first = Some(k);
            }
            assert!(g.pitch <= 1.0);
        }
        assert!(first.is_some_and(|k| k >= h.lag_ticks), "{first:?}");
    }

    /// A helicopter on a pad flies a route over a hill and a town block to a landing point and puts down: never
    /// below the floor, airborne more than 60 s of a 100 s flight, lands within 15 m.
    #[test]
    fn helicopter_takes_off_transits_and_lands() {
        for seed in 0..6u64 {
            let mut sim = HeliSim::new(Vec3::new(0.0, 0.0, 0.0), 0.0);
            sim.floor = hill;
            let mut p = Pilot::new(CraftKind::Heli, seed, 0.3 + 0.1 * seed as f32);
            let route = [
                Vec3::new(400.0, 0.0, 40.0),
                Vec3::new(800.0, 50.0, 40.0),
                Vec3::new(1300.0, 100.0, 30.0),
            ];
            let land = Vec3::new(1500.0, 100.0, 0.0);
            let mut i = 0;
            let mut landed_at = None;
            for k in 0..(30 * 160) {
                let st = sim.state();
                let task = if i < route.len() {
                    if flat(st.pos - route[i]).length() < 30.0 {
                        i += 1;
                    }
                    route
                        .get(i)
                        .map_or(PilotTask::Land { at: land }, |w| follow(*w, land, false))
                } else {
                    PilotTask::Land { at: land }
                };
                let o = p.tick(&st, task, None, false, &hill, 1.0 / 30.0);
                sim.step(&o.axes, 1.0 / 30.0);
                assert!(
                    !sim.crashed,
                    "seed {seed}: crashed at tick {k} pos {:?}",
                    sim.st.pos
                );
                if o.on_ground && i >= route.len() {
                    landed_at = Some(sim.st.pos);
                    break;
                }
            }
            let at = landed_at
                .unwrap_or_else(|| panic!("seed {seed}: never landed; at {:?}", sim.st.pos));
            assert!(
                flat(at - land).length() < 15.0,
                "seed {seed}: landed at {at:?}"
            );
            assert!(
                p.stats.airborne_ticks > 30 * 30,
                "seed {seed}: airborne {}",
                p.stats.airborne_ticks
            );
            assert_eq!(p.stats.takeoffs, 1);
        }
    }

    /// Hovering is a human's hover: it holds within a few metres but is never perfectly still.
    #[test]
    fn helicopter_hover_drifts_a_little() {
        let mut sim = HeliSim::new(Vec3::new(0.0, 0.0, 0.0), 0.0);
        let mut p = Pilot::new(CraftKind::Heli, 11, 0.5);
        let at = Vec3::new(50.0, 0.0, 0.0);
        let mut max_err: f32 = 0.0;
        let mut min_err = f32::MAX;
        for k in 0..(30 * 90) {
            let o = p.tick(
                &sim.state(),
                PilotTask::Hover { at },
                None,
                false,
                &|_, _| Some(0.0),
                1.0 / 30.0,
            );
            sim.step(&o.axes, 1.0 / 30.0);
            assert!(!sim.crashed);
            if k > 30 * 40 {
                let e = flat(sim.st.pos - at).length();
                max_err = max_err.max(e);
                min_err = min_err.min(e);
            }
        }
        assert!(max_err < 12.0, "max {max_err}");
        assert!(
            max_err - min_err > 0.05,
            "a perfectly still hover: {min_err}..{max_err}"
        );
        assert!((sim.st.pos.z - 22.0).abs() < 6.0, "height {}", sim.st.pos.z);
    }

    /// An inverted roll axis is noticed in flight and corrected.
    #[test]
    fn an_inverted_roll_axis_is_found_and_flipped() {
        let mut sim = HeliSim::new(Vec3::new(0.0, 0.0, 0.0), 0.0);
        sim.invert_roll = true;
        let mut p = Pilot::new(CraftKind::Heli, 3, 0.6);
        let route = [
            Vec3::new(0.0, 300.0, 40.0),
            Vec3::new(300.0, 300.0, 40.0),
            Vec3::new(300.0, 0.0, 40.0),
        ];
        let mut i = 0;
        for _ in 0..(30 * 90) {
            let st = sim.state();
            if i < 3 && flat(st.pos - route[i]).length() < 30.0 {
                i += 1;
            }
            let task = route.get(i).map_or(PilotTask::Hover { at: route[2] }, |w| {
                follow(*w, route[2], i == 2)
            });
            let o = p.tick(&st, task, None, false, &|_, _| Some(0.0), 1.0 / 30.0);
            sim.step(&o.axes, 1.0 / 30.0);
            assert!(!sim.crashed, "crashed at {:?}", sim.st.pos);
        }
        assert_eq!(p.signs.sign[1], -1.0, "roll sign not learnt");
        assert!(i >= 2, "route not flown: {i}");
    }

    /// An armed helicopter attacks a seen ground target in runs: the nose comes on target (shots possible) and it
    /// breaks off before overflying it; it never hits the ground.
    #[test]
    fn armed_helicopter_makes_attack_runs() {
        let mut sim = HeliSim::new(Vec3::new(0.0, 0.0, 0.0), 0.0);
        let mut p = Pilot::new(CraftKind::Heli, 5, 0.6);
        let target = PilotTarget {
            pos: Vec3::new(600.0, 100.0, 0.0),
            vel: Vec3::ZERO,
            visible: true,
            air: false,
        };
        let mut aligned = 0;
        let mut closest = f32::MAX;
        for k in 0..(30 * 120) {
            let st = sim.state();
            let tg = (k > 30 * 15).then_some(target);
            let o = p.tick(
                &st,
                follow(target.pos, target.pos, true),
                tg,
                true,
                &|_, _| Some(0.0),
                1.0 / 30.0,
            );
            sim.step(&o.axes, 1.0 / 30.0);
            assert!(!sim.crashed, "crashed at {:?}", sim.st.pos);
            if o.aligned {
                aligned += 1;
            }
            if k > 30 * 15 {
                closest = closest.min(flat(sim.st.pos - target.pos).length());
            }
        }
        assert!(p.stats.attack_runs >= 2, "runs {}", p.stats.attack_runs);
        assert!(aligned > 30, "aligned ticks {aligned}");
        assert!(closest > 50.0, "overflew the target: {closest}");
    }

    /// A transport helicopter with gunners circles a seen target instead of hovering over it.
    #[test]
    fn transport_helicopter_with_gunners_orbits_a_target() {
        let mut sim = HeliSim::new(Vec3::new(0.0, 0.0, 0.0), 0.0);
        let mut p = Pilot::new(CraftKind::Heli, 9, 0.5);
        let target = PilotTarget {
            pos: Vec3::new(300.0, 0.0, 0.0),
            vel: Vec3::ZERO,
            visible: true,
            air: false,
        };
        let mut far = 0;
        for k in 0..(30 * 90) {
            let mut st = sim.state();
            st.crew = 3;
            st.seats = 4;
            let tg = (k > 30 * 10).then_some(target);
            let o = p.tick(
                &st,
                PilotTask::Hover {
                    at: Vec3::new(0.0, 0.0, 0.0),
                },
                tg,
                false,
                &|_, _| Some(0.0),
                1.0 / 30.0,
            );
            sim.step(&o.axes, 1.0 / 30.0);
            assert!(!sim.crashed);
            if k > 30 * 60 {
                let d = flat(sim.st.pos - target.pos).length();
                if (60.0..260.0).contains(&d) {
                    far += 1;
                }
            }
        }
        assert!(far > 30 * 25, "not orbiting: {far}");
    }

    /// An aeroplane takes off from a runway, climbs out, raises its gear and flies its route over a hill.
    #[test]
    fn plane_takes_off_and_flies_a_route() {
        for seed in 0..4u64 {
            let mut sim = PlaneSim::new(Vec3::new(0.0, 0.0, 0.0), 0.0);
            sim.floor = hill;
            let mut p = Pilot::new(CraftKind::Plane, seed, 0.5);
            let route = [
                Vec3::new(1500.0, 0.0, 120.0),
                Vec3::new(1500.0, 1500.0, 120.0),
                Vec3::new(0.0, 1500.0, 120.0),
            ];
            let mut i = 0;
            let mut gear = false;
            for k in 0..(30 * 150) {
                let st = sim.state();
                if i < 3 && flat(st.pos - route[i]).length() < 120.0 {
                    i += 1;
                }
                let task = route
                    .get(i)
                    .map_or(PilotTask::Loiter { around: route[2] }, |w| {
                        follow(*w, route[2], i == 2)
                    });
                let o = p.tick(&st, task, None, false, &hill, 1.0 / 30.0);
                sim.step(&o.axes, 1.0 / 30.0);
                gear |= o.gear_up;
                assert!(
                    !sim.crashed,
                    "seed {seed}: crashed at tick {k} {:?} speed {}",
                    sim.st.pos, sim.speed
                );
            }
            assert_eq!(p.stats.takeoffs, 1, "seed {seed}");
            assert!(gear, "seed {seed}: gear never raised");
            assert!(
                i >= 3,
                "seed {seed}: route not flown ({i}), at {:?}",
                sim.st.pos
            );
        }
    }

    /// Take-off from a carrier: a short deck 18 m over the sea; the aircraft leaves the bow and climbs, never
    /// touching the water.
    #[test]
    fn plane_takes_off_from_a_carrier() {
        let deck = |x: f32, y: f32| -> Option<f32> {
            Some(if (-20.0..240.0).contains(&x) && y.abs() < 15.0 {
                18.0
            } else {
                0.0
            })
        };
        let mut sim = PlaneSim::new(Vec3::new(0.0, 0.0, 18.0), 0.0);
        sim.floor = deck;
        sim.v_rotate_model = 28.0;
        let mut p = Pilot::new(CraftKind::Plane, 21, 0.4);
        let wp = Vec3::new(3000.0, 0.0, 150.0);
        let mut min_after_deck = f32::MAX;
        for _ in 0..(30 * 60) {
            let o = p.tick(
                &sim.state(),
                follow(wp, wp, true),
                None,
                false,
                &deck,
                1.0 / 30.0,
            );
            sim.step(&o.axes, 1.0 / 30.0);
            assert!(
                !sim.crashed,
                "crashed at {:?} speed {}",
                sim.st.pos, sim.speed
            );
            if sim.st.pos.x > 260.0 {
                min_after_deck = min_after_deck.min(sim.st.pos.z);
            }
        }
        assert_eq!(p.stats.takeoffs, 1);
        assert!(min_after_deck > 3.0, "touched the sea: {min_after_deck}");
    }

    /// An armed aeroplane attacks a seen ground target: it dives, its guns come on, it releases a bomb on a run,
    /// and it pulls out above the floor.
    #[test]
    fn plane_attack_run_fires_and_bombs() {
        let mut sim = PlaneSim::airborne(Vec3::new(-2000.0, 0.0, 200.0), 0.0, 60.0);
        let mut p = Pilot::new(CraftKind::Plane, 8, 0.6);
        let target = PilotTarget {
            pos: Vec3::new(1000.0, 200.0, 0.0),
            vel: Vec3::ZERO,
            visible: true,
            air: false,
        };
        let mut aligned = 0;
        let mut lowest = f32::MAX;
        for _ in 0..(30 * 150) {
            let o = p.tick(
                &sim.state(),
                PilotTask::Loiter { around: target.pos },
                Some(target),
                true,
                &|_, _| Some(0.0),
                1.0 / 30.0,
            );
            sim.step(&o.axes, 1.0 / 30.0);
            assert!(!sim.crashed, "crashed at {:?}", sim.st.pos);
            if o.aligned {
                aligned += 1;
            }
            lowest = lowest.min(sim.st.pos.z);
        }
        assert!(p.stats.attack_runs >= 2, "runs {}", p.stats.attack_runs);
        assert!(p.stats.releases >= 1, "no bomb released");
        assert!(aligned > 15, "guns never on: {aligned}");
        assert!(lowest > 20.0, "too low: {lowest}");
    }

    /// A boat follows a route round an island and runs onto a beach, where it holds while riders get out; a
    /// landing craft waits for riders first.
    #[test]
    fn boat_sails_a_route_and_beaches() {
        let mut sim = BoatSim::new(Vec3::new(0.0, 0.0, 0.0), 0.0);
        sim.shore = Shore::BeachAtX(600.0);
        let mut p = Pilot::new(CraftKind::Boat, 4, 0.5);
        let route = [Vec3::new(200.0, 80.0, 0.0), Vec3::new(400.0, -60.0, 0.0)];
        let beach = Vec3::new(610.0, 0.0, 0.0);
        let mut i = 0;
        let mut waited = 0;
        let mut beached_at = None;
        for k in 0..(30 * 150) {
            let mut st = sim.state();
            st.landing_craft = true;
            st.seats = 5;
            st.crew = if k < 30 * 8 { 1 } else { 5 };
            if i < 2 && flat(st.pos - route[i]).length() < 12.0 {
                i += 1;
            }
            let task = route
                .get(i)
                .map_or(PilotTask::Beach { at: beach }, |w| follow(*w, beach, false));
            let o = p.tick(&st, task, None, false, &|_, _| None, 1.0 / 30.0);
            if o.waiting {
                waited += 1;
            }
            sim.step(&o.axes, 1.0 / 30.0);
            if o.on_ground {
                beached_at = Some(sim.st.pos);
                break;
            }
        }
        assert!(waited >= 30 * 7, "did not wait for riders: {waited}");
        let at = beached_at.unwrap_or_else(|| panic!("never beached"));
        assert!(at.x > 590.0, "beached short: {at:?}");
        assert_eq!(p.stats.beachings, 1);
    }

    /// A boat jammed against a rock backs off and goes round.
    #[test]
    fn a_stuck_boat_backs_off() {
        let mut sim = BoatSim::new(Vec3::new(0.0, 0.0, 0.0), 0.0);
        sim.shore = Shore::RockAt(Vec3::new(100.0, 0.0, 0.0), 20.0);
        let mut p = Pilot::new(CraftKind::Boat, 2, 0.5);
        let goal = Vec3::new(300.0, 0.0, 0.0);
        let mut reached = false;
        for _ in 0..(30 * 120) {
            let st = sim.state();
            let wp = if st.pos.x < 100.0 && st.pos.y.abs() < 40.0 && p.stats.ticks > 30 * 10 {
                Vec3::new(100.0, 60.0, 0.0)
            } else {
                goal
            };
            let o = p.tick(
                &st,
                follow(wp, goal, true),
                None,
                false,
                &|_, _| None,
                1.0 / 30.0,
            );
            sim.step(&o.axes, 1.0 / 30.0);
            if flat(sim.st.pos - goal).length() < 15.0 {
                reached = true;
                break;
            }
        }
        assert!(reached, "stuck at {:?}", sim.st.pos);
    }

    #[test]
    fn a_dying_aircraft_bails_out_with_height() {
        let mut sim = PlaneSim::airborne(Vec3::new(0.0, 0.0, 150.0), 0.0, 60.0);
        let mut p = Pilot::new(CraftKind::Plane, 1, 0.5);
        let mut st = sim.state();
        let o = p.tick(
            &st,
            PilotTask::Hold,
            None,
            false,
            &|_, _| Some(0.0),
            1.0 / 30.0,
        );
        sim.step(&o.axes, 1.0 / 30.0);
        st = sim.state();
        st.health = Some(0.1);
        let o = p.tick(
            &st,
            PilotTask::Hold,
            None,
            false,
            &|_, _| Some(0.0),
            1.0 / 30.0,
        );
        assert!(o.bail);
        st.pos.z = 20.0;
        let o = p.tick(
            &st,
            PilotTask::Hold,
            None,
            false,
            &|_, _| Some(0.0),
            1.0 / 30.0,
        );
        assert!(!o.bail, "no height for a parachute");
    }

    #[test]
    fn wrap_pi_stays_in_range() {
        for k in -20..20 {
            let a = k as f32 * 0.9;
            let w = wrap_pi(a);
            assert!((-core::f32::consts::PI..=core::f32::consts::PI).contains(&w));
            assert!(
                ((a - w) / core::f32::consts::TAU).round() * core::f32::consts::TAU - (a - w)
                    < 1e-3
            );
        }
    }
}
