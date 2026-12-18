//! Human-like motor/aiming (`Aimer`, `SkillProfile`, `AgentPerformanceProfile`) and
//! weapon/reload/burst/suppression tracking with strict anti-aimbot human-fairness caps.

use nemesis_core::{DeterministicRng, RngDomain};
use nemesis_proto::fmath::DetMath;
use nemesis_proto::{EntityId, Tick, Vec3, WorldSeed};

// ---------------------------------------------------------------------------
// Mandatory Human-Fairness Guardrails (Anti-Aimbot Floors & Ceilings)
// ---------------------------------------------------------------------------

/// Lower clamp on `effective_skill`.
pub const MIN_EFFECTIVE_SKILL: f32 = 0.10;
/// Hard upper ceiling on `effective_skill` — never `1.0` perfection even at peak form.
pub const MAX_EFFECTIVE_SKILL: f32 = 0.92;
/// Hard minimum human reaction delay (`6 ticks` = `200 ms` at 30 Hz).
pub const HUMAN_MIN_REACTION_TICKS: u64 = 6;
/// Hard minimum angular aim spread (`0.025 rad` ≈ `1.43°`).
pub const HUMAN_MIN_AIM_SPREAD_RAD: f32 = 0.025;
/// Hard maximum angular turn rate (`6.5 rad/s` ≈ `372°/s`; prevents instant 180° snaps).
pub const HUMAN_MAX_TURN_RATE_RAD_PER_SEC: f32 = 6.5;
/// Maximum absolute per-match randomized form swing (`[-0.20, +0.20]`).
pub const MAX_MATCH_FORM_ABS: f32 = 0.20;
/// Maximum absolute bounded in-match momentum swing (`[-0.05, +0.05]`).
pub const MAX_MOMENTUM_ABS: f32 = 0.05;

/// Continuous, deterministic per-agent performance profile separating mechanical aim skill,
/// tactical combat readiness, per-match randomized form, and bounded in-match momentum.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct AgentPerformanceProfile {
    /// Baseline mechanical skill in `[0.0, 1.0]` (aim tracking, accuracy, burst discipline, lead).
    pub base_skill: f32,
    /// Baseline tactical discipline & alertness in `[0.0, 1.0]` (cover, flank response, spotting).
    pub combat_readiness: f32,
    /// Per-match randomized form in `[-0.20, +0.20]` (approximate bell curve).
    pub match_form: f32,
    /// Bounded in-match momentum in `[-0.05, +0.05]` for streaks vs. rough stretches.
    pub momentum: f32,
}

impl Default for AgentPerformanceProfile {
    fn default() -> Self {
        Self {
            base_skill: 0.50,
            combat_readiness: 0.50,
            match_form: 0.0,
            momentum: 0.0,
        }
    }
}

impl AgentPerformanceProfile {
    /// Creates a clamped profile with zero initial momentum.
    pub fn new(base_skill: f32, combat_readiness: f32, match_form: f32) -> Self {
        Self {
            base_skill: base_skill.clamp(0.0, 1.0),
            combat_readiness: combat_readiness.clamp(0.0, 1.0),
            match_form: match_form.clamp(-MAX_MATCH_FORM_ABS, MAX_MATCH_FORM_ABS),
            momentum: 0.0,
        }
    }

    /// Deterministically rolls per-match form in `[-0.20, +0.20]` using an approximate bell curve
    /// (average of 3 uniform RNG draws) seeded from `(world_seed, match_id, agent_id)`.
    pub fn roll_match_form(world_seed: WorldSeed, match_id: u64, agent_id: u64) -> f32 {
        let stream_id = match_id.wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ agent_id.rotate_left(17);
        let mut rng = DeterministicRng::from_stream(world_seed, RngDomain::Agent, stream_id);
        let avg = (rng.next_f32() + rng.next_f32() + rng.next_f32()) / 3.0; // [0, 1], bell-shaped
        ((avg * 2.0 - 1.0) * MAX_MATCH_FORM_ABS).clamp(-MAX_MATCH_FORM_ABS, MAX_MATCH_FORM_ABS)
    }

    /// Adjusts bounded in-match momentum (`[-0.05, +0.05]`).
    pub fn add_momentum(&mut self, delta: f32) {
        self.momentum = (self.momentum + delta).clamp(-MAX_MOMENTUM_ABS, MAX_MOMENTUM_ABS);
    }

    /// Returns effective mechanical skill strictly clamped to `[0.10, 0.92]`.
    #[inline]
    pub fn effective_skill(&self) -> f32 {
        (self.base_skill + self.match_form + self.momentum)
            .clamp(MIN_EFFECTIVE_SKILL, MAX_EFFECTIVE_SKILL)
    }

    /// Returns effective tactical readiness strictly clamped to `[0.10, 0.95]`.
    #[inline]
    pub fn effective_readiness(&self) -> f32 {
        (self.combat_readiness + self.match_form * 0.5 + self.momentum * 0.5).clamp(0.10, 0.95)
    }

    /// Derives a strictly human-fair `SkillProfile` obeying all anti-aimbot floors & ceilings.
    pub fn to_skill_profile(&self) -> SkillProfile {
        let s = self.effective_skill();
        let r = self.effective_readiness();
        // Normalized [0, 1] across the allowed effective range [0.10, 0.92].
        let t = ((s - MIN_EFFECTIVE_SKILL) / (MAX_EFFECTIVE_SKILL - MIN_EFFECTIVE_SKILL))
            .clamp(0.0, 1.0);
        let rt = ((r - 0.10) / 0.85).clamp(0.0, 1.0);
        // Reaction delay: 14 ticks (~467 ms) at low readiness/skill -> 6 ticks (200 ms) at peak.
        let reaction_f = 14.0 - (0.5 * t + 0.5 * rt) * 8.0;
        let reaction_delay_ticks = (reaction_f.round() as u64).max(HUMAN_MIN_REACTION_TICKS);
        let max_turn_rate_rad_per_sec = (3.2 + t * (HUMAN_MAX_TURN_RATE_RAD_PER_SEC - 3.2))
            .min(HUMAN_MAX_TURN_RATE_RAD_PER_SEC);
        let aim_spread_rad =
            (0.095 - t * (0.095 - HUMAN_MIN_AIM_SPREAD_RAD)).max(HUMAN_MIN_AIM_SPREAD_RAD);
        // The speed the bot leads with (round BOT-40): infantry bullets fly 300 - 600 m/s; a weaker bot assumes a
        // slower one and over-leads a moving target (the old 115 - 200 m/s led two to four times too far).
        let projectile_speed_mps = 320.0 + t * 160.0;
        let fire_cone_cos = 0.93 + t * 0.045;

        SkillProfile {
            reaction_delay_ticks,
            max_turn_rate_rad_per_sec,
            aim_spread_rad,
            projectile_speed_mps,
            fire_cone_cos,
        }
        .clamped_human_fair()
    }
}

/// Preset AI difficulty / skill tiers governing reaction time, turn rate, and accuracy.
#[derive(Copy, Clone, Eq, PartialEq, Hash, Default, Debug)]
#[repr(u8)]
pub enum SkillTier {
    Recruit = 0,
    #[default]
    Regular = 1,
    Veteran = 2,
    Elite = 3,
}

impl SkillTier {
    pub const fn from_u8(v: u8) -> Option<Self> {
        match v {
            0 => Some(Self::Recruit),
            1 => Some(Self::Regular),
            2 => Some(Self::Veteran),
            3 => Some(Self::Elite),
            _ => None,
        }
    }

    pub const fn to_performance_profile(self) -> AgentPerformanceProfile {
        match self {
            Self::Recruit => AgentPerformanceProfile {
                base_skill: 0.22,
                combat_readiness: 0.25,
                match_form: 0.0,
                momentum: 0.0,
            },
            Self::Regular => AgentPerformanceProfile {
                base_skill: 0.48,
                combat_readiness: 0.50,
                match_form: 0.0,
                momentum: 0.0,
            },
            Self::Veteran => AgentPerformanceProfile {
                base_skill: 0.72,
                combat_readiness: 0.75,
                match_form: 0.0,
                momentum: 0.0,
            },
            Self::Elite => AgentPerformanceProfile {
                base_skill: 0.88,
                combat_readiness: 0.90,
                match_form: 0.0,
                momentum: 0.0,
            },
        }
    }

    pub const fn profile(self) -> SkillProfile {
        match self {
            Self::Recruit => SkillProfile {
                reaction_delay_ticks: 12,       // 400 ms at 30 Hz
                max_turn_rate_rad_per_sec: 3.5, // ~200 deg/s
                aim_spread_rad: 0.08,
                projectile_speed_mps: 320.0,
                fire_cone_cos: 0.94,
            },
            Self::Regular => SkillProfile {
                reaction_delay_ticks: 9,        // 300 ms at 30 Hz
                max_turn_rate_rad_per_sec: 4.8, // ~275 deg/s
                aim_spread_rad: 0.055,
                projectile_speed_mps: 380.0,
                fire_cone_cos: 0.955,
            },
            Self::Veteran => SkillProfile {
                reaction_delay_ticks: 7,        // 233 ms at 30 Hz
                max_turn_rate_rad_per_sec: 5.8, // ~332 deg/s
                aim_spread_rad: 0.036,
                projectile_speed_mps: 430.0,
                fire_cone_cos: 0.968,
            },
            Self::Elite => SkillProfile {
                reaction_delay_ticks: HUMAN_MIN_REACTION_TICKS, // 200 ms hard floor
                max_turn_rate_rad_per_sec: HUMAN_MAX_TURN_RATE_RAD_PER_SEC, // ~372 deg/s hard cap
                aim_spread_rad: HUMAN_MIN_AIM_SPREAD_RAD,       // ~1.43 deg hard floor
                projectile_speed_mps: 480.0,
                fire_cone_cos: 0.975,
            },
        }
    }
}

/// Tunable human-like aiming and reaction parameters.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct SkillProfile {
    pub reaction_delay_ticks: u64,
    pub max_turn_rate_rad_per_sec: f32,
    pub aim_spread_rad: f32,
    pub projectile_speed_mps: f32,
    pub fire_cone_cos: f32,
}

impl SkillProfile {
    /// Enforces all hard anti-aimbot human floors & ceilings regardless of how the profile was constructed.
    #[must_use]
    pub fn clamped_human_fair(self) -> Self {
        Self {
            reaction_delay_ticks: self.reaction_delay_ticks.max(HUMAN_MIN_REACTION_TICKS),
            max_turn_rate_rad_per_sec: self
                .max_turn_rate_rad_per_sec
                .clamp(1.0, HUMAN_MAX_TURN_RATE_RAD_PER_SEC),
            aim_spread_rad: self.aim_spread_rad.max(HUMAN_MIN_AIM_SPREAD_RAD),
            projectile_speed_mps: self.projectile_speed_mps.max(20.0),
            fire_cone_cos: self.fire_cone_cos.clamp(0.5, 0.985),
        }
    }
}

impl Default for SkillProfile {
    fn default() -> Self {
        SkillTier::Regular.profile()
    }
}

// ---------------------------------------------------------------------------
// Human-like aim (round BOT-20, ROADMAP 11.5). Every number in this block is Nemesis tuning, not DICE data: DICE's
// own AI aimed by its own rules, which the bots no longer use.
// ---------------------------------------------------------------------------

/// A flick's error never settles faster than this time constant (seconds).
pub const HUMAN_MIN_SETTLE_S: f32 = 0.18;
/// The aim follows a moving target's angle with at least this time constant (seconds): no laser tracking.
pub const HUMAN_MIN_TRACK_LAG_S: f32 = 0.08;
/// A flick misses by at least this share of the turn it makes.
pub const HUMAN_MIN_SWING: f32 = 0.06;
/// At most this share of each recoil kick is taken out: the rest stays in the aim until it recovers.
pub const HUMAN_MAX_RECOIL_COMP: f32 = 0.85;
/// The lead a bot gives a moving target is off by at least this share (standard deviation of the lead factor).
pub const HUMAN_MIN_LEAD_ERR: f32 = 0.10;
/// The aim's steady sway never drops under this (radians, standard deviation; the old uniform floor's spread).
pub const HUMAN_MIN_WOBBLE_RAD: f32 = HUMAN_MIN_AIM_SPREAD_RAD * 0.577;
/// Each acquisition's reaction varies by up to this many ticks either way (never under the floor).
pub const REACTION_JITTER_TICKS: u64 = 2;
/// First-shot fairness: the opening shots of an engagement sway this many times wider, fading over
/// [`OPENING_FADE_S`]; first shots at a target tend to miss.
pub const OPENING_ERROR_MULT: f32 = 1.8;
/// Seconds over which the opening sway fades back to the steady sway.
pub const OPENING_FADE_S: f32 = 0.5;
/// Time constant of the sway's random walk (seconds): the aim drifts, it does not shake.
pub const WOBBLE_TAU_S: f32 = 0.35;
/// Recoil left in the aim recovers with this time constant (seconds).
pub const RECOIL_RECOVER_S: f32 = 0.3;
/// A target out of engagement for longer than this (ticks) needs a new reaction before the next shot.
pub const ENGAGE_GAP_TICKS: u64 = 15;
/// Being hit throws the aim off by about this much (radians), settling as a flick does.
pub const FLINCH_RAD: f32 = 0.06;

/// One bot's aim, drawn from its skill and its own seed (round BOT-20): two bots of one difficulty do not aim alike.
/// [`AimTraits::clamped`] holds every trait to the human caps above, whatever the skill or match form.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct AimTraits {
    /// Ticks from noticing a target to the first move of the aim, and from full awareness to the first shot.
    pub reaction_ticks: u64,
    /// The flick's error as a share of the turn.
    pub swing: f32,
    /// Seconds for the flick's error to fall to 1/e.
    pub settle_s: f32,
    /// Seconds of lag in following a moving target's angle.
    pub track_lag_s: f32,
    /// Share of each recoil kick taken out.
    pub recoil_comp: f32,
    /// Standard deviation of the lead factor (1.0 = the right lead).
    pub lead_err: f32,
    /// Steady sway, radians (standard deviation).
    pub wobble_rad: f32,
}

/// Skill in `[0, 1]` read from a profile's aim spread (the one axis every profile, tier or continuous, sets by skill).
#[must_use]
pub fn aim_skill(p: &SkillProfile) -> f32 {
    ((0.095 - p.aim_spread_rad) / (0.095 - HUMAN_MIN_AIM_SPREAD_RAD)).clamp(0.0, 1.0)
}

impl AimTraits {
    /// The traits of the bot with `seed` at `profile`'s skill: the skill sets the band's centre, the seed the bot's
    /// place in it (about +-20-25 %).
    #[must_use]
    pub fn derive(profile: &SkillProfile, seed: u64) -> Self {
        let p = profile.clamped_human_fair();
        let t = aim_skill(&p);
        let mut r = DeterministicRng::from_stream(WorldSeed(0xB020), RngDomain::Agent, seed);
        let v_react = 1.0 + r.range_f32(-0.2, 0.2);
        let v_swing = 1.0 + r.range_f32(-0.25, 0.25);
        let v_settle = 1.0 + r.range_f32(-0.25, 0.25);
        let v_lag = 1.0 + r.range_f32(-0.25, 0.25);
        let d_comp = r.range_f32(-0.08, 0.08);
        let v_lead = 1.0 + r.range_f32(-0.2, 0.2);
        let v_wobble = 1.0 + r.range_f32(-0.2, 0.2);
        Self {
            reaction_ticks: (p.reaction_delay_ticks as f32 * v_react).round() as u64,
            swing: (0.30 - 0.18 * t) * v_swing,
            settle_s: (0.55 - 0.30 * t) * v_settle,
            track_lag_s: (0.22 - 0.12 * t) * v_lag,
            recoil_comp: 0.35 + 0.45 * t + d_comp,
            lead_err: (0.35 - 0.20 * t) * v_lead,
            wobble_rad: p.aim_spread_rad * 0.577 * v_wobble,
        }
        .clamped()
    }

    /// Every trait inside the human caps.
    #[must_use]
    pub fn clamped(self) -> Self {
        Self {
            reaction_ticks: self.reaction_ticks.max(HUMAN_MIN_REACTION_TICKS),
            swing: self.swing.max(HUMAN_MIN_SWING),
            settle_s: self.settle_s.max(HUMAN_MIN_SETTLE_S),
            track_lag_s: self.track_lag_s.max(HUMAN_MIN_TRACK_LAG_S),
            recoil_comp: self.recoil_comp.clamp(0.0, HUMAN_MAX_RECOIL_COMP),
            lead_err: self.lead_err.max(HUMAN_MIN_LEAD_ERR),
            wobble_rad: self.wobble_rad.max(HUMAN_MIN_WOBBLE_RAD),
        }
    }
}

/// One target being aimed at.
#[derive(Copy, Clone, Debug)]
struct Acquisition {
    target: EntityId,
    noticed: Tick,
    reaction_ticks: u64,
    engaged: Option<Tick>,
    last_engageable: Option<Tick>,
    turn_started: Option<Tick>,
    /// The flick's (yaw, pitch) error when it was set, and since when it settles.
    err0: (f32, f32),
    err_from: Tick,
    /// This acquisition's lead factor.
    lead: f32,
    /// The lagged (yaw, pitch) the aim follows.
    tracked: (f32, f32),
}

/// What the aim does this tick.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct AimInput {
    pub target: EntityId,
    /// Where the bot aims from (its eye or its seat's gun).
    pub eye: Vec3,
    /// Where on the target it aims (the body).
    pub target_pos: Vec3,
    /// The target's velocity as the bot sees it (zero when not seen).
    pub target_vel: Vec3,
    /// The target is in live sight at full awareness (`ContactRecord::engageable`): the shot clock runs only then.
    pub engageable: bool,
    pub tick: Tick,
    pub dt_seconds: f32,
    pub suppression: f32,
}

/// The aim's answer.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct AimOutput {
    pub dir: Vec3,
    /// Reacted, settled for concealment, and on target within the fire cone.
    pub ready: bool,
    /// The angle between the aim and the target's body (no lead), radians.
    pub error_rad: f32,
}

/// The aim's own counters (round BOT-20; telemetry).
#[derive(Copy, Clone, Default, PartialEq, Debug)]
pub struct AimStats {
    pub acquisitions: u32,
    pub flinches: u32,
    pub shots: u32,
    /// The reaction drawn for the current target, ticks.
    pub reaction_ticks: u64,
    /// The last tick's error, radians.
    pub last_error_rad: f32,
}

fn yaw_pitch(d: Vec3) -> (f32, f32) {
    let flat = (d.x * d.x + d.y * d.y).sqrt();
    (d.y.det_atan2(d.x), d.z.det_atan2(flat))
}

fn from_yaw_pitch(yaw: f32, pitch: f32) -> Vec3 {
    let c = pitch.det_cos();
    Vec3::new(yaw.det_cos() * c, yaw.det_sin() * c, pitch.det_sin())
}

fn wrap_pi(mut a: f32) -> f32 {
    while a > core::f32::consts::PI {
        a -= core::f32::consts::TAU;
    }
    while a < -core::f32::consts::PI {
        a += core::f32::consts::TAU;
    }
    a
}

/// The angle between two directions, radians.
#[must_use]
pub fn angle_between(a: Vec3, b: Vec3) -> f32 {
    let (a, b) = (a.normalize_or_zero(), b.normalize_or_zero());
    if a.length_sq() < 1e-9 || b.length_sq() < 1e-9 {
        return 0.0;
    }
    a.dot(b).clamp(-1.0, 1.0).det_acos()
}

/// About normal, mean 0, deviation 1 (three uniform draws).
fn normalish(rng: &mut DeterministicRng) -> f32 {
    rng.range_f32(-1.0, 1.0) + rng.range_f32(-1.0, 1.0) + rng.range_f32(-1.0, 1.0)
}

/// Human-like aim (round BOT-20, ROADMAP 11.5): a reaction before the aim moves and before the first shot, a flick
/// that misses by a share of its turn and settles, a lag in following a moving target, a lead that is off, a sway that
/// drifts and never vanishes, recoil that is only partly taken out, a flinch when hit, and opening shots that scatter
/// wider. The turn rate is capped. Every trait varies per bot and by skill inside the human caps.
#[derive(Clone, Debug)]
pub struct Aimer {
    pub profile: SkillProfile,
    seed: u64,
    traits: (SkillProfile, AimTraits),
    current_aim: Vec3,
    acq: Option<Acquisition>,
    /// The sway's (yaw, pitch) random walk.
    wobble: (f32, f32),
    /// Recoil left in the aim (pitch, radians up).
    recoil: f32,
    /// The tracked target's concealment and its aim cost (round BOT-17): sway x `1 + spread_per * c`, settle
    /// `settle_s_per * c` seconds longer before the first shot.
    concealment: (f32, f32, f32),
    stats: AimStats,
}

impl Aimer {
    pub fn new(profile: SkillProfile) -> Self {
        Self::with_seed(profile, 0)
    }

    /// An aimer whose traits come from `seed` (one per bot) as well as from the profile's skill.
    pub fn with_seed(profile: SkillProfile, seed: u64) -> Self {
        let profile = profile.clamped_human_fair();
        Self {
            profile,
            seed,
            traits: (profile, AimTraits::derive(&profile, seed)),
            current_aim: Vec3::new(1.0, 0.0, 0.0),
            acq: None,
            wobble: (0.0, 0.0),
            recoil: 0.0,
            concealment: (0.0, 0.0, 0.0),
            stats: AimStats::default(),
        }
    }

    pub fn from_performance_profile(perf: AgentPerformanceProfile) -> Self {
        Self::new(perf.to_skill_profile())
    }

    /// This bot's aim traits at its current profile (re-drawn when the profile changes: a new difficulty or
    /// momentum moves the band's centre; the seed keeps the bot's place in it).
    pub fn traits(&mut self) -> AimTraits {
        if self.traits.0 != self.profile {
            self.traits = (self.profile, AimTraits::derive(&self.profile, self.seed));
        }
        self.traits.1
    }

    /// The aim's counters.
    #[must_use]
    pub const fn stats(&self) -> AimStats {
        self.stats
    }

    /// Where the aim points now (what a tick that turns nothing keeps).
    #[must_use]
    pub const fn current(&self) -> Vec3 {
        self.current_aim
    }

    /// The next tracked target's concealment `c` in `[0, 1]`: aim sway grows by `spread_per * c` (as a
    /// multiple), and the settle time before the first shot by `settle_s_per * c` seconds.
    pub fn set_target_concealment(&mut self, c: f32, spread_per: f32, settle_s_per: f32) {
        self.concealment = (
            c.clamp(0.0, 1.0),
            spread_per.max(0.0),
            settle_s_per.max(0.0),
        );
    }

    /// Updates aim smoothly toward a non-combat look direction (e.g., movement heading).
    pub fn look_toward(&mut self, desired_dir: Vec3, dt_seconds: f32) -> Vec3 {
        self.acq = None;
        self.slew_toward(desired_dir, dt_seconds)
    }

    /// Sweeps a level look around (round BOT-16): a seated gunner or passenger with nothing to fight turns its view
    /// at `rate_rad_per_sec`, as a player in a turret scans, instead of staring where it last looked. It sees only
    /// what passes through its view cone, so it is never omniscient.
    pub fn sweep(&mut self, rate_rad_per_sec: f32, dt_seconds: f32) -> Vec3 {
        self.acq = None;
        let yaw = self.current_aim.y.det_atan2(self.current_aim.x)
            + rate_rad_per_sec * dt_seconds.max(0.0);
        self.current_aim = Vec3::new(yaw.det_cos(), yaw.det_sin(), 0.0);
        self.current_aim
    }

    /// A round left the bot's weapon with `kick_rad` of recoil: what its compensation does not take out stays in
    /// the aim (upwards) and recovers over [`RECOIL_RECOVER_S`].
    pub fn note_shot(&mut self, kick_rad: f32) {
        let comp = self.traits().recoil_comp;
        self.recoil = (self.recoil + kick_rad.max(0.0) * (1.0 - comp)).min(0.15);
        self.stats.shots = self.stats.shots.saturating_add(1);
    }

    /// The bot was hit: its aim is thrown off and settles again as after a flick.
    pub fn flinch(&mut self, now: Tick, dt_seconds: f32, rng: &mut DeterministicRng) {
        let tr = self.traits();
        if let Some(a) = self.acq.as_mut()
            && a.turn_started.is_some()
        {
            let el = now.0.saturating_sub(a.err_from.0) as f32 * dt_seconds.max(1e-4);
            let left = (-el / tr.settle_s).det_exp();
            let side = if rng.next_f32() < 0.5 { -1.0 } else { 1.0 };
            a.err0 = (
                a.err0.0 * left + side * rng.range_f32(0.6, 1.0) * FLINCH_RAD,
                a.err0.1 * left + rng.range_f32(-0.3, 0.8) * FLINCH_RAD,
            );
            a.err_from = now;
            self.stats.flinches = self.stats.flinches.saturating_add(1);
        }
    }

    /// Tracks a hostile target (kept for callers without the engagement flag: the target counts as engageable).
    /// Returns `(aim_dir, ready_to_fire)`.
    #[allow(clippy::too_many_arguments)]
    pub fn track_target(
        &mut self,
        target_id: EntityId,
        my_pos: Vec3,
        target_pos: Vec3,
        target_vel: Vec3,
        current_tick: Tick,
        dt_seconds: f32,
        suppression: f32,
        rng: &mut DeterministicRng,
    ) -> (Vec3, bool) {
        let o = self.aim(
            &AimInput {
                target: target_id,
                eye: my_pos,
                target_pos,
                target_vel,
                engageable: true,
                tick: current_tick,
                dt_seconds,
                suppression,
            },
            rng,
        );
        (o.dir, o.ready)
    }

    /// One tick of aim at a target (round BOT-20).
    pub fn aim(&mut self, i: &AimInput, rng: &mut DeterministicRng) -> AimOutput {
        let tr = self.traits();
        let eff = self.profile.clamped_human_fair();
        let dt = i.dt_seconds.max(1e-4);
        let now = i.tick;
        if self.acq.map(|a| a.target) != Some(i.target) {
            let span = 2 * REACTION_JITTER_TICKS + 1;
            let jitter = (rng.next_u64() % span) as i64 - REACTION_JITTER_TICKS as i64;
            let reaction =
                (tr.reaction_ticks as i64 + jitter).max(HUMAN_MIN_REACTION_TICKS as i64) as u64;
            let lead = (1.0 + normalish(rng) * tr.lead_err).clamp(0.0, 2.0);
            self.acq = Some(Acquisition {
                target: i.target,
                noticed: now,
                reaction_ticks: reaction,
                engaged: None,
                last_engageable: None,
                turn_started: None,
                err0: (0.0, 0.0),
                err_from: now,
                lead,
                tracked: yaw_pitch(self.current_aim),
            });
            if self.stats.acquisitions == 0 {
                // The hand sways from the start: the walk begins at a draw from its steady spread, not at zero.
                self.wobble = (normalish(rng), normalish(rng));
            }
            self.stats.acquisitions = self.stats.acquisitions.saturating_add(1);
            self.stats.reaction_ticks = reaction;
        }
        let Some(mut a) = self.acq else {
            return AimOutput {
                dir: self.current_aim,
                ready: false,
                error_rad: 0.0,
            };
        };

        // The shot clock runs from full awareness; a target out of it for a while needs a new reaction.
        let lapsed =
            |t: Option<Tick>| t.is_some_and(|t| now.0.saturating_sub(t.0) > ENGAGE_GAP_TICKS);
        if i.engageable {
            if a.engaged.is_none() || lapsed(a.last_engageable) {
                a.engaged = Some(now);
            }
            a.last_engageable = Some(now);
        } else if lapsed(a.last_engageable) {
            a.engaged = None;
        }

        let body = (i.target_pos - i.eye).normalize_or_zero();
        let dist = i.eye.distance(i.target_pos);
        let tof = (dist / eff.projectile_speed_mps.max(1.0)).min(1.5);
        let predicted = i.target_pos + i.target_vel.scale(tof * a.lead);
        let ideal = (predicted - i.eye).normalize_or_zero();
        let (iy, ip) = yaw_pitch(ideal);

        let (conc, spread_per, settle_per) = self.concealment;
        let settle_ticks = (settle_per * conc / dt).round() as u64;
        let turn_at = a.noticed.0 + a.reaction_ticks;
        let fire_at = a
            .engaged
            .map(|e| (e.0 + a.reaction_ticks + settle_ticks).max(turn_at));

        // Still reacting: the aim has not moved yet.
        if now.0 < turn_at {
            self.acq = Some(a);
            let error_rad = angle_between(self.current_aim, body);
            self.stats.last_error_rad = error_rad;
            return AimOutput {
                dir: self.current_aim,
                ready: false,
                error_rad,
            };
        }
        if a.turn_started.is_none() {
            // The flick: it misses by a share of the turn, overshooting more often than not.
            let turn = angle_between(self.current_aim, ideal);
            let mag = tr.swing * turn + tr.wobble_rad;
            let (cy, _) = yaw_pitch(self.current_aim);
            let dir = match wrap_pi(iy - cy) {
                d if d.abs() < 1e-3 => {
                    if rng.next_f32() < 0.5 {
                        1.0
                    } else {
                        -1.0
                    }
                }
                d => d.signum(),
            };
            let over = if rng.next_f32() < 0.65 { 1.0 } else { -0.6 };
            a.err0 = (dir * over * mag, rng.range_f32(-0.4, 0.4) * mag);
            a.err_from = now;
            a.turn_started = Some(now);
            a.tracked = (iy, ip);
        }

        // Follow the target's angle with a lag.
        let k = 1.0 - (-dt / tr.track_lag_s).det_exp();
        a.tracked = (
            wrap_pi(a.tracked.0 + wrap_pi(iy - a.tracked.0) * k),
            a.tracked.1 + (ip - a.tracked.1) * k,
        );

        // The flick's error settles; the sway drifts; recoil recovers.
        let settle = (-(now.0.saturating_sub(a.err_from.0) as f32 * dt) / tr.settle_s).det_exp();
        let opening = match fire_at {
            Some(f) if now.0 >= f => {
                let since = (now.0 - f) as f32 * dt;
                1.0 + (OPENING_ERROR_MULT - 1.0) * (-since / OPENING_FADE_S).det_exp()
            }
            _ => OPENING_ERROR_MULT,
        };
        let sway = tr.wobble_rad
            * (1.0 + i.suppression.clamp(0.0, 1.0) * 2.0)
            * (1.0 + spread_per * conc)
            * opening;
        let th = 1.0 - (-dt / WOBBLE_TAU_S).det_exp();
        let kick = (2.0 * th - th * th).sqrt();
        self.wobble = (
            self.wobble.0 * (1.0 - th) + kick * normalish(rng),
            self.wobble.1 * (1.0 - th) + kick * normalish(rng),
        );
        self.recoil *= (-dt / RECOIL_RECOVER_S).det_exp();

        let yaw = a.tracked.0 + a.err0.0 * settle + self.wobble.0 * sway;
        let pitch = a.tracked.1 + a.err0.1 * settle + self.wobble.1 * sway * 0.7 + self.recoil;
        let slewed = self.slew_toward(from_yaw_pitch(yaw, pitch), dt);

        let reacted = fire_at.is_some_and(|f| now.0 >= f);
        let aligned = slewed.dot(ideal) >= eff.fire_cone_cos;
        self.acq = Some(a);
        let error_rad = angle_between(slewed, body);
        self.stats.last_error_rad = error_rad;
        AimOutput {
            dir: slewed,
            ready: i.engageable && reacted && aligned,
            error_rad,
        }
    }

    /// Turns the aim toward `desired_dir` no faster than the profile's turn rate, in yaw and in pitch.
    fn slew_toward(&mut self, desired_dir: Vec3, dt_seconds: f32) -> Vec3 {
        let target = desired_dir.normalize_or_zero();
        if target.length_sq() < 1e-6 {
            return self.current_aim;
        }
        let (cy, cp) = yaw_pitch(self.current_aim);
        let (ty, tp) = yaw_pitch(target);
        let max_rate = self
            .profile
            .max_turn_rate_rad_per_sec
            .clamp(1.0, HUMAN_MAX_TURN_RATE_RAD_PER_SEC);
        let max_step = max_rate * dt_seconds.max(1e-4);
        let new_yaw = cy + wrap_pi(ty - cy).clamp(-max_step, max_step);
        let new_pitch = cp + (tp - cp).clamp(-max_step, max_step);
        self.current_aim = from_yaw_pitch(new_yaw, new_pitch).normalize_or_zero();
        self.current_aim
    }
}

/// Rounds a bot fires before it pauses, by range (round BOT-20; Nemesis tuning): longer bursts close in, short
/// ones far out, so recoil that is not taken out recovers between bursts.
#[must_use]
pub fn burst_for_range(dist_m: f32) -> u32 {
    if dist_m <= 15.0 {
        6
    } else if dist_m <= 40.0 {
        4
    } else {
        2
    }
}

// Eye height above the soldier's feet (the host's position) by posture: standing, crouched, prone (round BOT-40).
pub const EYE_HEIGHT_M: [f32; 3] = [1.6, 1.0, 0.35];
/// Where a bot aims on a soldier, above its feet, by posture: the chest when standing, the upper body crouched, the
/// back when prone (round BOT-40). Aiming along the feet-to-feet line put every shot at the shooter's eye height
/// over the target's feet: the head of a standing soldier, above a crouched or prone one.
pub const BODY_AIM_HEIGHT_M: [f32; 3] = [1.2, 0.8, 0.25];

/// Posture index into [`EYE_HEIGHT_M`] / [`BODY_AIM_HEIGHT_M`]: 0 standing, 1 crouched, 2 prone.
#[must_use]
pub const fn posture_index(crouched: bool, prone: bool) -> usize {
    if prone {
        2
    } else if crouched {
        1
    } else {
        0
    }
}

/// The game's own ammunition for a bot's weapon in hand (round BOT-40), read by the host each step.
#[derive(Copy, Clone, PartialEq, Eq, Debug, Default)]
pub struct WeaponReading {
    /// Rounds in the magazine.
    pub in_mag: u32,
    /// Rounds a full magazine holds.
    pub capacity: u32,
    /// Rounds left outside the magazine.
    pub reserve: u32,
    /// Magazines the weapon carries when full (with the one loaded).
    pub magazines: u32,
    /// The weapon never runs out (BF1943's infantry weapons, `NumberOfMagazines` -1).
    pub infinite: bool,
}

impl WeaponReading {
    /// The share of a full load left, `0..=1` (DICE's own low-ammo test, 0x696A60: magazine plus reserve over
    /// capacity times magazines); 1 for a weapon that never runs out.
    #[must_use]
    pub fn ammo_ratio(&self) -> f32 {
        if self.infinite {
            return 1.0;
        }
        let full = self.capacity.saturating_mul(self.magazines);
        if full == 0 {
            return 1.0;
        }
        ((self.in_mag + self.reserve) as f32 / full as f32).clamp(0.0, 1.0)
    }

    /// Nothing to fire and nothing to load.
    #[must_use]
    pub const fn dry(&self) -> bool {
        !self.infinite && self.in_mag == 0 && self.reserve == 0
    }
}

/// A magazine at or below this share of its capacity is reloaded when no enemy is in sight (round BOT-40).
pub const TACTICAL_RELOAD_SHARE: f32 = 0.4;

/// The default climb per round (about 0.7 degrees; round BOT-20, Nemesis tuning).
pub const DEFAULT_RECOIL_KICK_RAD: f32 = 0.012;

/// Tracks per-agent magazine ammo, reload timer, controlled burst/recoil pauses, and suppression.
#[derive(Copy, Clone, Debug)]
pub struct WeaponTracker {
    pub mag_capacity: u32,
    pub ammo_in_mag: u32,
    pub reload_duration_ticks: u32,
    pub reload_ticks_remaining: u32,
    pub fire_interval_ticks: u32,
    pub cooldown_ticks: u32,
    /// Controlled burst size before pausing for recoil recovery.
    pub burst_length: u32,
    pub shots_in_burst: u32,
    /// Pause ticks after completing a burst.
    pub burst_pause_ticks: u32,
    /// Suppression pressure in `[0.0, 1.0]` (increases spread and cover desire).
    pub suppression: f32,
    /// The game's reading of the weapon in hand, when the host supplies one (round BOT-40): the magazine and the
    /// reload follow the game, not the default ten-round model.
    pub game: Option<WeaponReading>,
    /// The aim's climb per round, radians (round BOT-20; Nemesis tuning until a host reads the weapon's own recoil):
    /// the aimer takes out only its share of it ([`Aimer::note_shot`]).
    pub recoil_kick_rad: f32,
}

impl Default for WeaponTracker {
    fn default() -> Self {
        Self {
            mag_capacity: 10,
            ammo_in_mag: 10,
            reload_duration_ticks: 30, // 1 second at 30 Hz
            reload_ticks_remaining: 0,
            fire_interval_ticks: 8,
            cooldown_ticks: 0,
            burst_length: 4,
            shots_in_burst: 0,
            burst_pause_ticks: 6,
            suppression: 0.0,
            game: None,
            recoil_kick_rad: DEFAULT_RECOIL_KICK_RAD,
        }
    }
}

impl WeaponTracker {
    pub fn tick_decay(&mut self) {
        self.cooldown_ticks = self.cooldown_ticks.saturating_sub(1);
        self.suppression = (self.suppression - 0.02).max(0.0);
        if self.reload_ticks_remaining > 0 {
            self.reload_ticks_remaining -= 1;
            if self.reload_ticks_remaining == 0 && self.game.is_none() {
                self.ammo_in_mag = self.mag_capacity;
            }
        }
    }

    pub fn add_suppression(&mut self, amount: f32) {
        self.suppression = (self.suppression + amount.max(0.0)).clamp(0.0, 1.0);
    }

    #[inline]
    pub const fn is_reloading(&self) -> bool {
        self.reload_ticks_remaining > 0
    }

    #[inline]
    pub const fn needs_reload(&self) -> bool {
        self.ammo_in_mag == 0 && self.reload_ticks_remaining == 0 && self.can_load()
    }

    /// Whether there is anything to load (always without a game reading: the default model never runs dry).
    #[inline]
    pub const fn can_load(&self) -> bool {
        match self.game {
            Some(g) => g.infinite || g.reserve > 0,
            None => true,
        }
    }

    /// Takes the game's reading of the weapon in hand (round BOT-40). The magazine is the game's; a reload this
    /// tracker started ends when the game's magazine is full again (or on its timer, which only paces the presses).
    pub fn sync(&mut self, r: WeaponReading) {
        if r.capacity > 0 {
            self.mag_capacity = r.capacity;
            // The game's reload takes 2 - 3 s: press again only after that.
            self.reload_duration_ticks = self.reload_duration_ticks.max(75);
        }
        self.ammo_in_mag = r.in_mag;
        if self.reload_ticks_remaining > 0 && r.in_mag > 0 && r.in_mag >= self.mag_capacity {
            self.reload_ticks_remaining = 0;
        }
        self.game = Some(r);
    }

    /// The host stopped reading a weapon (round BOT-45b): the agent sat down in a vehicle seat without a gun of its
    /// own, or the weapon was dropped. The last reading would otherwise stay: its magazine, emptied by the shots
    /// this tracker counted, never refilled (a reload ends only on a new reading), so a seated bot never fired
    /// again. Back to the default model, loaded, until the next reading.
    pub fn forget_game(&mut self) {
        if self.game.take().is_some() {
            self.ammo_in_mag = self.mag_capacity;
            self.reload_ticks_remaining = 0;
        }
    }

    /// A magazine worth topping up while no enemy is in sight (only with a game reading: the default model has no
    /// partial reload).
    #[must_use]
    pub fn wants_tactical_reload(&self) -> bool {
        self.game.is_some()
            && self.reload_ticks_remaining == 0
            && self.can_load()
            && (self.ammo_in_mag as f32) <= self.mag_capacity as f32 * TACTICAL_RELOAD_SHARE
    }

    pub fn start_reload(&mut self) {
        if self.reload_ticks_remaining == 0
            && self.ammo_in_mag < self.mag_capacity
            && self.can_load()
        {
            self.reload_ticks_remaining = self.reload_duration_ticks;
        }
    }

    /// Consumes a round if ready to fire; returns `true` if a shot was fired.
    pub fn try_fire(&mut self) -> bool {
        if self.reload_ticks_remaining > 0 || self.cooldown_ticks > 0 || self.ammo_in_mag == 0 {
            return false;
        }
        self.ammo_in_mag -= 1;
        self.shots_in_burst += 1;
        if self.burst_length > 0 && self.shots_in_burst >= self.burst_length {
            self.shots_in_burst = 0;
            self.cooldown_ticks = self.fire_interval_ticks + self.burst_pause_ticks;
        } else {
            self.cooldown_ticks = self.fire_interval_ticks;
        }
        true
    }
}

#[cfg(test)]
#[allow(clippy::expect_used)]
mod tests {
    use nemesis_core::RngDomain;
    use nemesis_proto::WorldSeed;

    use super::*;

    /// Round BOT-17: a concealed target costs aim spread and settle time before the first shot.
    #[test]
    fn concealment_widens_spread_and_delays_the_first_shot() {
        let run = |c: f32| {
            let mut rng = DeterministicRng::from_stream(WorldSeed(5), RngDomain::Agent, 0);
            let mut a = Aimer::new(SkillTier::Regular.profile());
            a.set_target_concealment(c, 2.0, 0.6);
            let mut first = None;
            let mut max_off = 0.0f32;
            for t in 1..=90u64 {
                let (dir, ready) = a.track_target(
                    EntityId::new(3, 0),
                    Vec3::ZERO,
                    Vec3::new(30.0, 0.0, 0.0),
                    Vec3::ZERO,
                    Tick(t),
                    1.0 / 30.0,
                    0.0,
                    &mut rng,
                );
                if t > 30 {
                    max_off = max_off.max(dir.y.det_atan2(dir.x).abs());
                }
                if ready && first.is_none() {
                    first = Some(t);
                }
            }
            (first, max_off)
        };
        let (open_t, open_off) = run(0.0);
        let (hid_t, hid_off) = run(0.8);
        let (open_t, hid_t) = (open_t.unwrap_or(u64::MAX), hid_t.unwrap_or(u64::MAX));
        // 0.6 s x 0.8 = 0.48 s = about 14 ticks later; spread x 2.6.
        assert!(
            hid_t >= open_t + 14 && hid_t < u64::MAX,
            "{open_t} -> {hid_t}"
        );
        assert!(hid_off > open_off * 1.5, "{open_off} -> {hid_off}");
    }

    #[test]
    fn aimer_enforces_reaction_delay_and_smooth_turn_rate() {
        let mut rng = DeterministicRng::from_stream(WorldSeed(1), RngDomain::Agent, 0);
        let mut recruit = Aimer::new(SkillTier::Recruit.profile());
        let mut elite = Aimer::new(SkillTier::Elite.profile());

        // Target directly behind the agent (-X) while facing +X.
        let target_id = EntityId::new(9, 0);
        let (_, r_fire_t1) = recruit.track_target(
            target_id,
            Vec3::ZERO,
            Vec3::new(-10.0, 0.0, 0.0),
            Vec3::ZERO,
            Tick(1),
            1.0 / 30.0,
            0.0,
            &mut rng,
        );
        assert!(!r_fire_t1, "recruit must not snap-fire on tick 1");

        // Elite acquires and opens fire faster than recruit. Round BOT-20: the aim no longer turns during the reaction,
        // so a recruit (reaction ~0.4 s, then ~0.9 s for 180 degrees) needs more than the old 35 ticks.
        let mut elite_first_shot = None;
        let mut recruit_first_shot = None;
        for t in 2..=75u64 {
            let (_, ef) = elite.track_target(
                target_id,
                Vec3::ZERO,
                Vec3::new(-10.0, 0.0, 0.0),
                Vec3::ZERO,
                Tick(t),
                1.0 / 30.0,
                0.0,
                &mut rng,
            );
            if ef && elite_first_shot.is_none() {
                elite_first_shot = Some(t);
            }
            let (_, rf) = recruit.track_target(
                target_id,
                Vec3::ZERO,
                Vec3::new(-10.0, 0.0, 0.0),
                Vec3::ZERO,
                Tick(t),
                1.0 / 30.0,
                0.0,
                &mut rng,
            );
            if rf && recruit_first_shot.is_none() {
                recruit_first_shot = Some(t);
            }
        }
        assert!(elite_first_shot.is_some());
        assert!(recruit_first_shot.is_some());
        if let (Some(et), Some(rt)) = (elite_first_shot, recruit_first_shot) {
            assert!(
                et < rt,
                "expected Elite ({et}) to acquire faster than Recruit ({rt})"
            );
        }
    }

    #[test]
    fn peak_skill_plus_peak_form_still_enforces_human_fairness_caps() {
        let mut perf = AgentPerformanceProfile::new(1.0, 1.0, 0.50);
        perf.add_momentum(1.0); // must clamp to +0.05

        assert!(
            perf.effective_skill() <= MAX_EFFECTIVE_SKILL + 1e-6,
            "effective_skill {} exceeded human ceiling {}",
            perf.effective_skill(),
            MAX_EFFECTIVE_SKILL
        );
        assert!(perf.match_form <= MAX_MATCH_FORM_ABS + 1e-6);
        assert!(perf.momentum <= MAX_MOMENTUM_ABS + 1e-6);

        let sp = perf.to_skill_profile();
        assert!(
            sp.reaction_delay_ticks >= HUMAN_MIN_REACTION_TICKS,
            "reaction_delay_ticks {} below human floor {}",
            sp.reaction_delay_ticks,
            HUMAN_MIN_REACTION_TICKS
        );
        assert!(
            sp.aim_spread_rad >= HUMAN_MIN_AIM_SPREAD_RAD - 1e-6,
            "aim_spread_rad {} below human floor {}",
            sp.aim_spread_rad,
            HUMAN_MIN_AIM_SPREAD_RAD
        );
        assert!(
            sp.max_turn_rate_rad_per_sec <= HUMAN_MAX_TURN_RATE_RAD_PER_SEC + 1e-6,
            "max_turn_rate {} exceeded human ceiling {}",
            sp.max_turn_rate_rad_per_sec,
            HUMAN_MAX_TURN_RATE_RAD_PER_SEC
        );

        // Even if someone passes an intentionally superhuman SkillProfile into Aimer::new,
        // Aimer clamps it to human-fair bounds and refuses to snap-180 or fire before reaction delay.
        let superhuman = SkillProfile {
            reaction_delay_ticks: 0,
            max_turn_rate_rad_per_sec: 999.0,
            aim_spread_rad: 0.0,
            projectile_speed_mps: 200.0,
            fire_cone_cos: 0.99,
        };
        let mut aimer = Aimer::new(superhuman);
        let mut rng = DeterministicRng::from_stream(WorldSeed(77), RngDomain::Agent, 1);
        let target = EntityId::new(42, 0);
        // Target directly ahead (+X): still cannot fire during the minimum human reaction window.
        for t in 1..=HUMAN_MIN_REACTION_TICKS {
            let (_, fired) = aimer.track_target(
                target,
                Vec3::ZERO,
                Vec3::new(15.0, 0.0, 0.0),
                Vec3::ZERO,
                Tick(t),
                1.0 / 30.0,
                0.0,
                &mut rng,
            );
            assert!(
                !fired,
                "clamped peak bot must not fire on tick {t} (floor={HUMAN_MIN_REACTION_TICKS})"
            );
        }
        // Target 180° behind (-X): single tick cannot snap behind; must slew at <= HUMAN_MAX_TURN_RATE.
        let mut aimer_back = Aimer::new(superhuman);
        let (dir1, fired1) = aimer_back.track_target(
            EntityId::new(43, 0),
            Vec3::ZERO,
            Vec3::new(-15.0, 0.0, 0.0),
            Vec3::ZERO,
            Tick(1),
            1.0 / 30.0,
            0.0,
            &mut rng,
        );
        assert!(!fired1);
        assert!(
            dir1.x > 0.5,
            "single 1/30s tick must not snap 180 degrees behind (dir1={dir1:?})"
        );
    }

    #[test]
    fn match_form_is_deterministic_and_bell_distributed_across_lobby() {
        let seed = WorldSeed(1337);
        let mut forms = Vec::new();
        for agent_id in 0..64u64 {
            let f1 = AgentPerformanceProfile::roll_match_form(seed, 5, agent_id);
            let f2 = AgentPerformanceProfile::roll_match_form(seed, 5, agent_id);
            assert_eq!(
                f1.to_bits(),
                f2.to_bits(),
                "roll_match_form must be bit-deterministic"
            );
            assert!(
                (-MAX_MATCH_FORM_ABS..=MAX_MATCH_FORM_ABS).contains(&f1),
                "match_form {f1} out of bounds"
            );
            forms.push(f1);
        }
        // Different match_id produces a different lobby roll.
        let next_match_0 = AgentPerformanceProfile::roll_match_form(seed, 6, 0);
        assert_ne!(forms[0].to_bits(), next_match_0.to_bits());

        // Check measurable spread across the lobby: both hot (+) and cold (-) players,
        // and majority clustered near baseline (|form| <= 0.12) due to 3-draw triangular/bell roll.
        let min_f = forms.iter().copied().fold(f32::INFINITY, f32::min);
        let max_f = forms.iter().copied().fold(f32::NEG_INFINITY, f32::max);
        let near_baseline = forms.iter().filter(|f| f.abs() <= 0.12).count();
        assert!(
            min_f < -0.05 && max_f > 0.05,
            "expected real lobby spread, got [{min_f}, {max_f}]"
        );
        assert!(
            near_baseline >= 36,
            "expected bell-shaped clustering near baseline, got {near_baseline}/64"
        );
    }

    #[test]
    fn weapon_tracker_enforces_burst_pauses_and_reload_windows() {
        let mut w = WeaponTracker::default();
        assert!(w.try_fire());
        let normal_cd = w.cooldown_ticks;
        // Finish the rest of the 4-round burst.
        for _ in 1..w.burst_length {
            for _ in 0..normal_cd {
                w.tick_decay();
            }
            assert!(w.try_fire());
        }
        assert!(
            w.cooldown_ticks > normal_cd,
            "end of burst must enforce recoil recovery pause ({} > {})",
            w.cooldown_ticks,
            normal_cd
        );
        // Empty the rest of the magazine and verify reload window blocks firing.
        while w.ammo_in_mag > 0 {
            w.tick_decay();
            let _ = w.try_fire();
        }
        assert!(w.needs_reload());
        w.start_reload();
        assert!(w.is_reloading());
        assert!(!w.try_fire(), "must not fire while reloading");
        for _ in 0..w.reload_duration_ticks {
            w.tick_decay();
        }
        assert!(!w.is_reloading());
        assert_eq!(w.ammo_in_mag, w.mag_capacity);
    }

    fn reading(in_mag: u32, reserve: u32, infinite: bool) -> WeaponReading {
        WeaponReading {
            in_mag,
            capacity: 30,
            reserve,
            magazines: 4,
            infinite,
        }
    }

    /// Round BOT-40: with the game's reading the magazine is the game's, not the ten-round model's: an empty one
    /// is reloaded only while there is something to load, and the model never refills it on its own timer.
    #[test]
    fn the_game_magazine_drives_reloads() {
        let mut w = WeaponTracker::default();
        w.sync(reading(0, 60, false));
        assert_eq!(w.mag_capacity, 30);
        assert!(w.needs_reload());
        w.start_reload();
        for _ in 0..w.reload_duration_ticks {
            w.tick_decay();
        }
        assert_eq!(
            w.ammo_in_mag, 0,
            "the model does not refill a game magazine"
        );
        w.sync(reading(30, 30, false));
        assert!(!w.is_reloading() && w.try_fire());

        // Dry: nothing in the magazine and nothing to load.
        let mut dry = WeaponTracker::default();
        dry.sync(reading(0, 0, false));
        assert!(!dry.needs_reload() && !dry.try_fire());
        dry.start_reload();
        assert!(!dry.is_reloading(), "nothing to load");
        // BF1943's weapons never run dry.
        let mut inf = WeaponTracker::default();
        inf.sync(reading(0, 0, true));
        assert!(inf.needs_reload());
    }

    /// Round BOT-45b: a bot that sits down in a seat without a gun of its own loses its rifle's reading; the
    /// tracker goes back to its own model, loaded. Before, the last reading stayed, its magazine ran down by the
    /// shots counted in the seat and never refilled: MP_005's tank driver saw targets for minutes and never fired.
    #[test]
    fn a_forgotten_reading_reloads_the_default_model() {
        let mut w = WeaponTracker::default();
        w.sync(reading(1, 30, false));
        assert!(w.try_fire());
        w.cooldown_ticks = 0;
        assert!(!w.try_fire(), "empty, waiting for the game's reload");
        w.start_reload();
        for _ in 0..200 {
            w.tick_decay();
        }
        assert!(
            !w.try_fire(),
            "a game magazine is never refilled by the model"
        );
        w.forget_game();
        assert!(w.game.is_none() && !w.is_reloading());
        assert!(w.try_fire(), "the default model fires again");
        // Nothing to forget: the default model is left as it is.
        let mut d = WeaponTracker {
            ammo_in_mag: 3,
            ..WeaponTracker::default()
        };
        d.forget_game();
        assert_eq!(d.ammo_in_mag, 3);
    }

    /// Round BOT-40: a part-empty magazine is worth topping up (only with a game reading); a full one is not.
    #[test]
    fn tactical_reload_only_for_a_part_empty_game_magazine() {
        let mut w = WeaponTracker {
            ammo_in_mag: 2,
            ..WeaponTracker::default()
        };
        assert!(
            !w.wants_tactical_reload(),
            "the default model has no partial reload"
        );
        w.sync(reading(12, 60, false));
        assert!(w.wants_tactical_reload());
        w.sync(reading(13, 60, false));
        assert!(!w.wants_tactical_reload());
        w.sync(reading(12, 0, false));
        assert!(!w.wants_tactical_reload(), "nothing to load");
    }

    /// Round BOT-40: the load share follows DICE's low-ammo test; a weapon that never runs out is always full.
    #[test]
    fn ammo_ratio_is_magazine_plus_reserve_over_the_full_load() {
        assert!((reading(30, 90, false).ammo_ratio() - 1.0).abs() < 1e-6);
        assert!((reading(10, 20, false).ammo_ratio() - 0.25).abs() < 1e-6);
        assert!(reading(0, 0, false).dry());
        assert!((reading(0, 0, true).ammo_ratio() - 1.0).abs() < 1e-6);
        assert!(!reading(0, 0, true).dry());
    }

    /// Round BOT-40: every tier leads with an infantry bullet's speed (300 - 600 m/s), never the old 115 - 200.
    #[test]
    fn lead_speeds_are_bullet_speeds() {
        for t in [
            SkillTier::Recruit,
            SkillTier::Regular,
            SkillTier::Veteran,
            SkillTier::Elite,
        ] {
            let v = t.profile().projectile_speed_mps;
            assert!((300.0..=600.0).contains(&v), "{t:?}: {v}");
        }
        for s in [0.0, 0.5, 1.0] {
            let v = AgentPerformanceProfile::new(s, s, 0.0)
                .to_skill_profile()
                .projectile_speed_mps;
            assert!((300.0..=600.0).contains(&v), "{s}: {v}");
        }
    }

    #[test]
    fn a_seated_sweep_turns_the_view_level_at_its_rate() {
        let mut a = Aimer::new(SkillTier::Regular.profile());
        let mut d = Vec3::ZERO;
        for _ in 0..30 {
            d = a.sweep(0.5, 1.0 / 30.0);
        }
        assert!((d.y.det_atan2(d.x) - 0.5).abs() < 1e-3, "{d:?}");
        assert!(d.z.abs() < 1e-6);
    }

    // --- Round BOT-20: human-like aim -------------------------------------------------------------------------

    const DT: f32 = 1.0 / 30.0;

    /// Per tick: (ready, error_rad, dir).
    fn run_aim(
        a: &mut Aimer,
        rng: &mut DeterministicRng,
        ticks: u64,
        at: impl Fn(u64) -> (Vec3, Vec3, bool),
    ) -> Vec<(bool, f32, Vec3)> {
        run_aim_from(a, rng, 1, ticks, at)
    }

    /// Ticks `from ..= ticks` (the clock must not run backwards between calls).
    fn run_aim_from(
        a: &mut Aimer,
        rng: &mut DeterministicRng,
        from: u64,
        ticks: u64,
        at: impl Fn(u64) -> (Vec3, Vec3, bool),
    ) -> Vec<(bool, f32, Vec3)> {
        (from..=ticks)
            .map(|t| {
                let (pos, vel, engageable) = at(t);
                let o = a.aim(
                    &AimInput {
                        target: EntityId::new(5, 0),
                        eye: Vec3::ZERO,
                        target_pos: pos,
                        target_vel: vel,
                        engageable,
                        tick: Tick(t),
                        dt_seconds: DT,
                        suppression: 0.0,
                    },
                    rng,
                );
                (o.ready, o.error_rad, o.dir)
            })
            .collect()
    }

    fn mean(v: impl Iterator<Item = f32>) -> f32 {
        let (s, n) = v.fold((0.0, 0), |(s, n), x| (s + x, n + 1));
        if n == 0 { 0.0 } else { s / n as f32 }
    }

    fn median_u64(mut v: Vec<u64>) -> u64 {
        v.sort_unstable();
        v[v.len() / 2]
    }

    #[test]
    fn aim_traits_vary_per_bot_and_by_skill_inside_the_caps() {
        let by_tier = |tier: SkillTier| -> Vec<AimTraits> {
            (0..32u64)
                .map(|s| AimTraits::derive(&tier.profile(), s))
                .collect()
        };
        let recruit = by_tier(SkillTier::Recruit);
        let regular = by_tier(SkillTier::Regular);
        let elite = by_tier(SkillTier::Elite);
        let react = |v: &[AimTraits]| median_u64(v.iter().map(|t| t.reaction_ticks).collect());
        assert!(react(&elite) < react(&regular) && react(&regular) < react(&recruit));
        // Two bots of one difficulty do not aim alike.
        let distinct: std::collections::BTreeSet<u64> =
            regular.iter().map(|t| t.reaction_ticks).collect();
        assert!(distinct.len() >= 3, "{distinct:?}");
        let settle: Vec<f32> = regular.iter().map(|t| t.settle_s).collect();
        let spread = settle.iter().copied().fold(0.0f32, f32::max)
            - settle.iter().copied().fold(f32::INFINITY, f32::min);
        assert!(spread > 0.1, "{spread}");
        // Every skill, form and momentum, every seed: inside the caps (adaptive difficulty cannot leave them).
        for s in 0..=10 {
            for form in [-1.0, 0.0, 1.0] {
                let mut p = AgentPerformanceProfile::new(s as f32 / 10.0, 1.0, form);
                p.add_momentum(1.0);
                for seed in 0..16 {
                    let t = AimTraits::derive(&p.to_skill_profile(), seed);
                    assert!(t.reaction_ticks >= HUMAN_MIN_REACTION_TICKS);
                    assert!(t.swing >= HUMAN_MIN_SWING);
                    assert!(t.settle_s >= HUMAN_MIN_SETTLE_S);
                    assert!(t.track_lag_s >= HUMAN_MIN_TRACK_LAG_S);
                    assert!(t.recoil_comp <= HUMAN_MAX_RECOIL_COMP);
                    assert!(t.lead_err >= HUMAN_MIN_LEAD_ERR);
                    assert!(t.wobble_rad >= HUMAN_MIN_WOBBLE_RAD);
                }
            }
        }
        // Even a hand-built superhuman profile is held to them.
        let sup = SkillProfile {
            reaction_delay_ticks: 0,
            max_turn_rate_rad_per_sec: 99.0,
            aim_spread_rad: 0.0,
            projectile_speed_mps: 900.0,
            fire_cone_cos: 1.0,
        };
        let t = AimTraits::derive(&sup, 1);
        assert!(
            t.reaction_ticks >= HUMAN_MIN_REACTION_TICKS && t.wobble_rad >= HUMAN_MIN_WOBBLE_RAD
        );
    }

    #[test]
    fn the_first_shot_waits_for_full_awareness_then_the_reaction() {
        let mut rng = DeterministicRng::from_stream(WorldSeed(20), RngDomain::Agent, 0);
        let mut a = Aimer::with_seed(SkillTier::Elite.profile(), 4);
        // Noticed at tick 1 straight ahead, engageable only from tick 30.
        let tr = run_aim(&mut a, &mut rng, 90, |t| {
            (Vec3::new(25.0, 0.0, 0.0), Vec3::ZERO, t >= 30)
        });
        let first = tr
            .iter()
            .position(|x| x.0)
            .map(|i| i as u64 + 1)
            .expect("fires");
        assert!(
            first >= 30 + HUMAN_MIN_REACTION_TICKS,
            "the reaction runs from full awareness: {first}"
        );
        assert!(first <= 30 + 12, "{first}");
    }

    #[test]
    fn a_flick_misses_by_a_share_of_its_turn_and_settles_but_never_to_zero() {
        let (mut early, mut late, mut min_late) = (Vec::new(), Vec::new(), f32::INFINITY);
        for seed in 0..24u64 {
            let mut rng = DeterministicRng::from_stream(WorldSeed(21), RngDomain::Agent, seed);
            let mut a = Aimer::with_seed(SkillTier::Veteran.profile(), seed);
            // 90 degrees to the left.
            let tr = run_aim(&mut a, &mut rng, 150, |_| {
                (Vec3::new(0.0, 30.0, 0.0), Vec3::ZERO, true)
            });
            let first = tr.iter().position(|x| x.0).expect("fires");
            early.push(tr[first].1);
            late.extend(tr[120..].iter().map(|x| x.1));
            min_late = min_late.min(tr[120..].iter().map(|x| x.1).fold(f32::INFINITY, f32::min));
        }
        let (e, l) = (mean(early.into_iter()), mean(late.into_iter()));
        assert!(e > l * 1.5, "the flick's error settles: {e} -> {l}");
        assert!(l > HUMAN_MIN_WOBBLE_RAD * 0.3, "never a laser: {l}");
        assert!(min_late > 0.0);
    }

    #[test]
    fn a_strafing_target_is_tracked_with_lag() {
        let run = |speed: f32| {
            let mut errs = Vec::new();
            for seed in 0..16u64 {
                let mut rng = DeterministicRng::from_stream(WorldSeed(22), RngDomain::Agent, seed);
                let mut a = Aimer::with_seed(SkillTier::Regular.profile(), seed);
                let tr = run_aim(&mut a, &mut rng, 150, |t| {
                    // side to side every 1.5 s, 15 m out
                    let phase = (t / 45) % 2 == 0;
                    let v = Vec3::new(0.0, if phase { speed } else { -speed }, 0.0);
                    let y = if phase {
                        (t % 45) as f32
                    } else {
                        45.0 - (t % 45) as f32
                    } * speed
                        * DT;
                    (Vec3::new(15.0, y, 0.0), v, true)
                });
                errs.extend(tr[60..].iter().map(|x| x.1));
            }
            mean(errs.into_iter())
        };
        let (still, strafing) = (run(0.0), run(6.0));
        assert!(strafing > still * 1.15, "{still} -> {strafing}");
    }

    #[test]
    fn the_turn_rate_is_capped_every_tick() {
        let mut rng = DeterministicRng::from_stream(WorldSeed(23), RngDomain::Agent, 0);
        let mut a = Aimer::with_seed(SkillTier::Elite.profile(), 1);
        let tr = run_aim(&mut a, &mut rng, 240, |t| {
            // the target jumps round the bot every second
            let ang = (t / 30) as f32 * 2.3;
            (
                Vec3::new(ang.det_cos() * 15.0, ang.det_sin() * 15.0, 2.0),
                Vec3::ZERO,
                true,
            )
        });
        let cap = HUMAN_MAX_TURN_RATE_RAD_PER_SEC * DT * 2.0f32.sqrt() + 1e-3;
        for w in tr.windows(2) {
            let step = angle_between(w[0].2, w[1].2);
            assert!(step <= cap, "{step} > {cap}");
        }
    }

    #[test]
    fn recoil_is_only_partly_taken_out_and_recovers() {
        let mut rng = DeterministicRng::from_stream(WorldSeed(24), RngDomain::Agent, 0);
        let mut a = Aimer::with_seed(SkillTier::Elite.profile(), 2);
        let at = |_| (Vec3::new(30.0, 0.0, 0.0), Vec3::ZERO, true);
        let before = run_aim(&mut a, &mut rng, 60, at);
        let pitch0 = mean(before[40..].iter().map(|x| x.2.z));
        for _ in 0..8 {
            a.note_shot(0.05);
        }
        let after = run_aim_from(&mut a, &mut rng, 61, 61, at);
        assert!(
            after[0].2.z > pitch0 + 0.03,
            "the climb stays in the aim: {pitch0} -> {}",
            after[0].2.z
        );
        let rec = run_aim_from(&mut a, &mut rng, 62, 121, at);
        assert!(rec[59].2.z < after[0].2.z - 0.01, "and recovers");
    }

    #[test]
    fn opening_shots_scatter_wider_than_settled_ones() {
        let (mut first, mut later) = (Vec::new(), Vec::new());
        for seed in 0..48u64 {
            let mut rng = DeterministicRng::from_stream(WorldSeed(25), RngDomain::Agent, seed);
            let mut a = Aimer::with_seed(SkillTier::Regular.profile(), seed);
            // already looking at it: no flick, only the opening sway
            let tr = run_aim(&mut a, &mut rng, 120, |_| {
                (Vec3::new(30.0, 0.0, 0.0), Vec3::ZERO, true)
            });
            let f = tr.iter().position(|x| x.0).expect("fires");
            first.push(tr[f].1);
            later.extend(tr[f + 45..].iter().map(|x| x.1));
        }
        let (f, l) = (mean(first.into_iter()), mean(later.into_iter()));
        assert!(f > l * 1.2, "first-shot fairness: {f} vs {l}");
    }

    #[test]
    fn a_hit_makes_the_bot_flinch() {
        let mut rng = DeterministicRng::from_stream(WorldSeed(26), RngDomain::Agent, 0);
        let mut a = Aimer::with_seed(SkillTier::Elite.profile(), 3);
        let at = |_| (Vec3::new(30.0, 0.0, 0.0), Vec3::ZERO, true);
        let tr = run_aim(&mut a, &mut rng, 90, at);
        let settled = mean(tr[60..].iter().map(|x| x.1));
        a.flinch(Tick(91), DT, &mut rng);
        assert_eq!(a.stats().flinches, 1);
        let mut rng2 = rng.clone();
        let o = a.aim(
            &AimInput {
                target: EntityId::new(5, 0),
                eye: Vec3::ZERO,
                target_pos: Vec3::new(30.0, 0.0, 0.0),
                target_vel: Vec3::ZERO,
                engageable: true,
                tick: Tick(93),
                dt_seconds: DT,
                suppression: 0.0,
            },
            &mut rng2,
        );
        assert!(o.error_rad > settled, "{settled} -> {}", o.error_rad);
    }

    #[test]
    fn bursts_shorten_with_range() {
        assert!(burst_for_range(8.0) > burst_for_range(30.0));
        assert!(burst_for_range(30.0) > burst_for_range(80.0));
        assert!(burst_for_range(80.0) >= 1);
    }
}
