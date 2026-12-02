//! Human-like motor/aiming (`Aimer`, `SkillProfile`) and weapon/reload/suppression tracking.

use nemesis_core::DeterministicRng;
use nemesis_proto::{EntityId, Tick, Vec3};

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

    pub const fn profile(self) -> SkillProfile {
        match self {
            Self::Recruit => SkillProfile {
                reaction_delay_ticks: 12,      // ~400ms at 30 Hz
                max_turn_rate_rad_per_sec: 3.5, // ~200 deg/s
                aim_spread_rad: 0.08,
                projectile_speed_mps: 120.0,
                fire_cone_cos: 0.94,
            },
            Self::Regular => SkillProfile {
                reaction_delay_ticks: 7,       // ~233ms at 30 Hz
                max_turn_rate_rad_per_sec: 6.0, // ~344 deg/s
                aim_spread_rad: 0.04,
                projectile_speed_mps: 150.0,
                fire_cone_cos: 0.96,
            },
            Self::Veteran => SkillProfile {
                reaction_delay_ticks: 4,       // ~133ms at 30 Hz
                max_turn_rate_rad_per_sec: 9.0, // ~515 deg/s
                aim_spread_rad: 0.02,
                projectile_speed_mps: 180.0,
                fire_cone_cos: 0.97,
            },
            Self::Elite => SkillProfile {
                reaction_delay_ticks: 2,        // ~66ms at 30 Hz
                max_turn_rate_rad_per_sec: 14.0, // ~800 deg/s
                aim_spread_rad: 0.008,
                projectile_speed_mps: 220.0,
                fire_cone_cos: 0.98,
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
}

impl Aimer {
    pub fn new(profile: SkillProfile) -> Self {
        Self {
            profile,
            current_aim: Vec3::new(1.0, 0.0, 0.0),
            tracked_target: None,
        }
    }

    /// Updates aim smoothly toward a non-combat look direction (e.g., movement heading).
    pub fn look_toward(&mut self, desired_dir: Vec3, dt_seconds: f32) -> Vec3 {
        self.tracked_target = None;
        self.slew_toward(desired_dir, dt_seconds)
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

        // Apply deterministic RNG spread scaled by skill + suppression.
        let spread = self.profile.aim_spread_rad * (1.0 + suppression * 2.0);
        let yaw_jitter = rng.range_f32(-spread, spread);
        let cos_j = yaw_jitter.cos();
        let sin_j = yaw_jitter.sin();
        let jittered = Vec3::new(
            slewed.x * cos_j - slewed.y * sin_j,
            slewed.x * sin_j + slewed.y * cos_j,
            slewed.z,
        )
        .normalize_or_zero();

        let reacted =
            current_tick.0.saturating_sub(first_seen.0) >= self.profile.reaction_delay_ticks;
        let aligned = slewed.dot(ideal_dir) >= self.profile.fire_cone_cos;

        (jittered, reacted && aligned)
    }

    fn slew_toward(&mut self, desired_dir: Vec3, dt_seconds: f32) -> Vec3 {
        let target = desired_dir.normalize_or_zero();
        if target.length_sq() < 1e-6 {
            return self.current_aim;
        }
        let cur_yaw = self.current_aim.y.atan2(self.current_aim.x);
        let tgt_yaw = target.y.atan2(target.x);
        let mut diff = tgt_yaw - cur_yaw;
        while diff > core::f32::consts::PI {
            diff -= core::f32::consts::TAU;
        }
        while diff < -core::f32::consts::PI {
            diff += core::f32::consts::TAU;
        }

        let max_step = self.profile.max_turn_rate_rad_per_sec * dt_seconds.max(1e-4);
        let new_yaw = cur_yaw + diff.clamp(-max_step, max_step);
        self.current_aim = Vec3::new(new_yaw.cos(), new_yaw.sin(), target.z).normalize_or_zero();
        self.current_aim
    }
}

/// Tracks per-agent magazine ammo, reload timer, and incoming fire suppression.
#[derive(Copy, Clone, Debug)]
pub struct WeaponTracker {
    pub mag_capacity: u32,
    pub ammo_in_mag: u32,
    pub reload_duration_ticks: u32,
    pub reload_ticks_remaining: u32,
    pub fire_interval_ticks: u32,
    pub cooldown_ticks: u32,
    /// Suppression pressure in `[0.0, 1.0]` (increases spread and cover desire).
    pub suppression: f32,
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
            suppression: 0.0,
        }
    }
}

impl WeaponTracker {
    pub fn tick_decay(&mut self) {
        self.cooldown_ticks = self.cooldown_ticks.saturating_sub(1);
        self.suppression = (self.suppression - 0.02).max(0.0);
        if self.reload_ticks_remaining > 0 {
            self.reload_ticks_remaining -= 1;
            if self.reload_ticks_remaining == 0 {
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
        self.ammo_in_mag == 0 && self.reload_ticks_remaining == 0
    }

    pub fn start_reload(&mut self) {
        if self.reload_ticks_remaining == 0 && self.ammo_in_mag < self.mag_capacity {
            self.reload_ticks_remaining = self.reload_duration_ticks;
        }
    }

    /// Consumes a round if ready to fire; returns `true` if a shot was fired.
    pub fn try_fire(&mut self) -> bool {
        if self.reload_ticks_remaining > 0 || self.cooldown_ticks > 0 || self.ammo_in_mag == 0 {
            return false;
        }
        self.ammo_in_mag -= 1;
        self.cooldown_ticks = self.fire_interval_ticks;
        true
    }
}

#[cfg(test)]
mod tests {
    use nemesis_core::RngDomain;
    use nemesis_proto::WorldSeed;

    use super::*;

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
            assert!(et < rt, "expected Elite ({et}) to acquire faster than Recruit ({rt})");
        }
    }
}
