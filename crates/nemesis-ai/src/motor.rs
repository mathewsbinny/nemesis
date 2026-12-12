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

/// Human-like aiming controller with reaction delay, angular slew-rate smoothing,
/// velocity-based target leading, and deterministic RNG spread jitter.
#[derive(Clone, Debug)]
pub struct Aimer {
    pub profile: SkillProfile,
    current_aim: Vec3,
    tracked_target: Option<(EntityId, Tick)>,
    /// The tracked target's concealment and its aim cost (round BOT-17): spread x `1 + spread_per * c`, settle
    /// `settle_s_per * c` seconds longer before the first shot.
    concealment: (f32, f32, f32),
}

impl Aimer {
    pub fn new(profile: SkillProfile) -> Self {
        Self {
            profile: profile.clamped_human_fair(),
            current_aim: Vec3::new(1.0, 0.0, 0.0),
            tracked_target: None,
            concealment: (0.0, 0.0, 0.0),
        }
    }

    pub fn from_performance_profile(perf: AgentPerformanceProfile) -> Self {
        Self::new(perf.to_skill_profile())
    }

    /// The next tracked target's concealment `c` in `[0, 1]`: aim spread grows by `spread_per * c` (as a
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
        self.tracked_target = None;
        self.slew_toward(desired_dir, dt_seconds)
    }

    /// Sweeps a level look around (round BOT-16): a seated gunner or passenger with nothing to fight turns its view
    /// at `rate_rad_per_sec`, as a player in a turret scans, instead of staring where it last looked. It sees only
    /// what passes through its view cone, so it is never omniscient.
    pub fn sweep(&mut self, rate_rad_per_sec: f32, dt_seconds: f32) -> Vec3 {
        self.tracked_target = None;
        let yaw = self.current_aim.y.det_atan2(self.current_aim.x)
            + rate_rad_per_sec * dt_seconds.max(0.0);
        self.current_aim = Vec3::new(yaw.det_cos(), yaw.det_sin(), 0.0);
        self.current_aim
    }

    /// Tracks a hostile target with ballistic leading, slew-rate smoothing, reaction delay,
    /// and suppression-scaled RNG jitter. Returns `(smoothed_aim_dir, ready_to_fire)`.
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
        let first_seen = match self.tracked_target {
            Some((id, t)) if id == target_id => t,
            _ => {
                self.tracked_target = Some((target_id, current_tick));
                current_tick
            }
        };

        // Velocity-based ballistic lead prediction.
        let dist = my_pos.distance(target_pos);
        let time_of_flight = (dist / self.profile.projectile_speed_mps.max(1.0)).min(1.5);
        let predicted = target_pos + target_vel.scale(time_of_flight);
        let ideal_dir = (predicted - my_pos).normalize_or_zero();

        let slewed = self.slew_toward(ideal_dir, dt_seconds);

        // Apply deterministic RNG spread scaled by skill + suppression, respecting human floor.
        let eff = self.profile.clamped_human_fair();
        let (conc, spread_per, settle_per) = self.concealment;
        let spread = eff.aim_spread_rad * (1.0 + suppression * 2.0) * (1.0 + spread_per * conc);
        let yaw_jitter = rng.range_f32(-spread, spread);
        let cos_j = yaw_jitter.det_cos();
        let sin_j = yaw_jitter.det_sin();
        let jittered = Vec3::new(
            slewed.x * cos_j - slewed.y * sin_j,
            slewed.x * sin_j + slewed.y * cos_j,
            slewed.z,
        )
        .normalize_or_zero();

        let settle_ticks = (settle_per * conc / dt_seconds.max(1e-4)).round() as u64;
        let reacted =
            current_tick.0.saturating_sub(first_seen.0) >= eff.reaction_delay_ticks + settle_ticks;
        let aligned = slewed.dot(ideal_dir) >= eff.fire_cone_cos;

        (jittered, reacted && aligned)
    }

    fn slew_toward(&mut self, desired_dir: Vec3, dt_seconds: f32) -> Vec3 {
        let target = desired_dir.normalize_or_zero();
        if target.length_sq() < 1e-6 {
            return self.current_aim;
        }
        let cur_yaw = self.current_aim.y.det_atan2(self.current_aim.x);
        let tgt_yaw = target.y.det_atan2(target.x);
        let mut diff = tgt_yaw - cur_yaw;
        while diff > core::f32::consts::PI {
            diff -= core::f32::consts::TAU;
        }
        while diff < -core::f32::consts::PI {
            diff += core::f32::consts::TAU;
        }

        let max_rate = self
            .profile
            .max_turn_rate_rad_per_sec
            .clamp(1.0, HUMAN_MAX_TURN_RATE_RAD_PER_SEC);
        let max_step = max_rate * dt_seconds.max(1e-4);
        let new_yaw = cur_yaw + diff.clamp(-max_step, max_step);
        self.current_aim =
            Vec3::new(new_yaw.det_cos(), new_yaw.det_sin(), target.z).normalize_or_zero();
        self.current_aim
    }
}

/// Eye height above the soldier's feet (the host's position) by posture: standing, crouched, prone (round BOT-40).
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

        // Advance 15 ticks: elite acquires and opens fire faster than recruit.
        let mut elite_first_shot = None;
        let mut recruit_first_shot = None;
        for t in 2..=35u64 {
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
}
