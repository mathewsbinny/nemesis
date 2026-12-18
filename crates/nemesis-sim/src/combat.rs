//! The arena's combat and body models (round SIM-1).
//!
//! [`CombatModel::Fixed`] is the model every scenario before SIM-1 was recorded with: 45 m hitscan inside an 18 degree
//! cone, 20 damage a hit, one round every 8 ticks, no magazine. It stays the default, so those scenarios and their
//! recorded hashes do not change.
//!
//! [`CombatModel::Ballistic`] is the opt-in model for scenarios that measure combat:
//! - each entity carries a [`WeaponSpec`] (damage with range falloff, rate of fire, magazine, reload, spread);
//! - each round leaves along the shooter's aim, thrown off by the weapon's spread: hip or aimed (the `ZOOM` input),
//!   wider while moving, tighter crouched or prone, and growing with sustained fire;
//! - it hits a soldier only if it passes through the soldier's body as its stance shows it (a standing soldier is a
//!   taller target than a crouched or prone one), with a clear line from the muzzle (obstacles and the terrain's
//!   cover); so the chance to hit falls with range, aim error, stance and cover instead of being certain in a cone;
//! - a round that misses cracks past the soldier it was fired at (a sound at the closest point of its path), which
//!   suppresses the soldiers near it as a near miss does in the game.
//!
//! Its random numbers come from a seeded hash of the seed, the tick, the shooter and its round count: deterministic on
//! every platform, independent of the order the arena visits entities.
//!
//! [`BodyTuning`] (opt-in) turns stance and sprint into kinematics: the arena follows the agents' `CROUCH`, `PRONE`
//! and `SPRINT` inputs after the stance's transition time and reports the stance it reached in the entity flags (not
//! the one asked for), caps speed by stance, and sets `FIRING` for a moment after a round.

use nemesis_proto::Vec3;

/// The rifle used when an entity has no weapon of its own (an assault rifle's numbers, metres and seconds).
pub const DEFAULT_RIFLE: WeaponSpec = WeaponSpec {
    damage_near: 25.0,
    damage_far: 14.3,
    falloff_start_m: 15.0,
    falloff_end_m: 50.0,
    max_range_m: 150.0,
    rounds_per_min: 600.0,
    magazine: 30,
    magazines: 4,
    reload_s: 2.6,
    hip_spread_deg: 3.0,
    zoom_spread_deg: 0.6,
    move_spread_deg: 1.0,
    bloom_per_round_deg: 0.25,
    bloom_max_deg: 2.0,
    bloom_decay_deg_per_s: 4.0,
};

/// One weapon's numbers.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct WeaponSpec {
    /// Damage at and inside `falloff_start_m`.
    pub damage_near: f32,
    /// Damage at and past `falloff_end_m` (linear between).
    pub damage_far: f32,
    pub falloff_start_m: f32,
    pub falloff_end_m: f32,
    /// Rounds go no farther.
    pub max_range_m: f32,
    pub rounds_per_min: f32,
    /// Rounds a magazine holds (0: no magazine, never reloads).
    pub magazine: u32,
    /// Magazines carried when full, the loaded one included.
    pub magazines: u32,
    pub reload_s: f32,
    /// Spread cone half-angle from the hip, degrees.
    pub hip_spread_deg: f32,
    /// Spread aimed down the sights (`ZOOM` held), degrees.
    pub zoom_spread_deg: f32,
    /// Added while the shooter moves faster than a slow walk, degrees.
    pub move_spread_deg: f32,
    /// Added by each round fired (up to `bloom_max_deg`), decaying at `bloom_decay_deg_per_s`.
    pub bloom_per_round_deg: f32,
    pub bloom_max_deg: f32,
    pub bloom_decay_deg_per_s: f32,
}

impl WeaponSpec {
    /// The damage of one round at `dist` metres.
    pub fn damage_at(&self, dist: f32) -> f32 {
        if dist <= self.falloff_start_m {
            return self.damage_near;
        }
        if dist >= self.falloff_end_m || self.falloff_end_m <= self.falloff_start_m {
            return self.damage_far;
        }
        let t = (dist - self.falloff_start_m) / (self.falloff_end_m - self.falloff_start_m);
        self.damage_near + (self.damage_far - self.damage_near) * t
    }

    /// Seconds between rounds.
    pub fn interval_s(&self) -> f32 {
        if self.rounds_per_min > 0.0 {
            60.0 / self.rounds_per_min
        } else {
            f32::MAX
        }
    }
}

/// The ballistic model's settings.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct CombatTuning {
    /// The random stream's seed (each scenario picks its own).
    pub seed: u64,
    /// The weapon of an entity without one of its own.
    pub default_weapon: WeaponSpec,
    /// Spread multiplier crouched and prone.
    pub crouch_spread_scale: f32,
    pub prone_spread_scale: f32,
    /// Above this speed (m/s) the shooter counts as moving.
    pub moving_speed: f32,
    /// A round that misses cracks past a soldier it passes within this many metres of (and suppresses there).
    pub crack_m: f32,
    /// The crack's loudness: agents within 18 m x loudness of it are suppressed.
    pub crack_loudness: f32,
    /// The shot's own report: loudness of the sound at the muzzle.
    pub report_loudness: f32,
}

impl Default for CombatTuning {
    fn default() -> Self {
        Self {
            seed: 0x51A1_0001,
            default_weapon: DEFAULT_RIFLE,
            crouch_spread_scale: 0.8,
            prone_spread_scale: 0.6,
            moving_speed: 1.5,
            crack_m: 4.0,
            crack_loudness: 0.5,
            report_loudness: 1.0,
        }
    }
}

/// How the arena resolves fire.
#[derive(Copy, Clone, PartialEq, Debug, Default)]
pub enum CombatModel {
    /// The original model: 45 m hitscan in an 18 degree cone, 20 damage, a round every 8 ticks.
    #[default]
    Fixed,
    /// Rounds with spread, falloff, magazines and body sizes ([`CombatTuning`]).
    Ballistic(CombatTuning),
}

/// A soldier's body by stance (index 0 standing, 1 crouched, 2 prone), metres above its feet.
pub const BODY_HEIGHT_M: [f32; 3] = [1.8, 1.2, 0.45];
/// A soldier's body width (prone: seen head-on or from the side alike, a simplification).
pub const BODY_HALF_WIDTH_M: f32 = 0.25;
/// The muzzle above the feet by stance: the eye height the agents aim from.
pub const MUZZLE_HEIGHT_M: [f32; 3] = [1.6, 1.0, 0.35];

/// Stance and sprint kinematics ([`BodyTuning`] in the arena).
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct BodyTuning {
    /// Seconds to reach a crouch from standing (and back).
    pub crouch_s: f32,
    /// Seconds to go prone from standing or crouched.
    pub prone_s: f32,
    /// Seconds to get up from prone.
    pub unprone_s: f32,
    /// Seconds from the sprint input to sprinting (standing, moving).
    pub sprint_start_s: f32,
    /// Speed caps (m/s): walking, sprinting, crouched, prone.
    pub walk_speed: f32,
    pub sprint_speed: f32,
    pub crouch_speed: f32,
    pub prone_speed: f32,
    /// `FIRING` stays set this long after a round.
    pub firing_flag_s: f32,
}

impl Default for BodyTuning {
    fn default() -> Self {
        Self {
            crouch_s: 0.25,
            prone_s: 1.0,
            unprone_s: 0.9,
            sprint_start_s: 0.2,
            walk_speed: 4.5,
            sprint_speed: 7.0,
            crouch_speed: 2.5,
            prone_speed: 1.0,
            firing_flag_s: 0.5,
        }
    }
}

/// A stance (index into [`BODY_HEIGHT_M`]).
#[derive(Copy, Clone, Eq, PartialEq, Debug, Default)]
pub enum Stance {
    #[default]
    Stand,
    Crouch,
    Prone,
}

impl Stance {
    pub const fn index(self) -> usize {
        match self {
            Self::Stand => 0,
            Self::Crouch => 1,
            Self::Prone => 2,
        }
    }

    /// Seconds to change from `self` to `to`.
    pub fn transition_s(self, to: Self, t: &BodyTuning) -> f32 {
        match (self, to) {
            (a, b) if a == b => 0.0,
            (Self::Prone, _) => t.unprone_s,
            (_, Self::Prone) => t.prone_s,
            _ => t.crouch_s,
        }
    }
}

/// One entity's weapon in the ballistic model.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct WeaponState {
    pub spec: WeaponSpec,
    pub in_mag: u32,
    pub reserve: u32,
    /// Seconds until the next round may leave.
    pub cooldown_s: f32,
    /// Seconds of reload left (0: not reloading).
    pub reload_left_s: f32,
    pub bloom_deg: f32,
    /// Rounds fired so far (part of the random stream's key).
    pub fired: u64,
}

impl WeaponState {
    /// A full weapon.
    pub fn new(spec: WeaponSpec) -> Self {
        Self {
            spec,
            in_mag: spec.magazine,
            reserve: spec
                .magazine
                .saturating_mul(spec.magazines.saturating_sub(1)),
            cooldown_s: 0.0,
            reload_left_s: 0.0,
            bloom_deg: 0.0,
            fired: 0,
        }
    }

    /// The weapon as the agents' reading shows it (the game's magazine counter).
    pub fn reading(&self) -> nemesis_ai::WeaponReading {
        nemesis_ai::WeaponReading {
            in_mag: self.in_mag,
            capacity: self.spec.magazine,
            reserve: self.reserve,
            magazines: self.spec.magazines,
            infinite: self.spec.magazine == 0,
        }
    }

    /// Starts a reload when there is something to load and room for it.
    pub fn start_reload(&mut self) {
        if self.reload_left_s <= 0.0
            && self.spec.magazine > 0
            && self.in_mag < self.spec.magazine
            && self.reserve > 0
        {
            self.reload_left_s = self.spec.reload_s;
        }
    }

    /// Advances timers by `dt`; finishes a reload.
    pub fn tick(&mut self, dt: f32) {
        self.cooldown_s = (self.cooldown_s - dt).max(0.0);
        self.bloom_deg = (self.bloom_deg - self.spec.bloom_decay_deg_per_s * dt).max(0.0);
        if self.reload_left_s > 0.0 {
            self.reload_left_s -= dt;
            if self.reload_left_s <= 0.0 {
                self.reload_left_s = 0.0;
                let take = (self.spec.magazine - self.in_mag).min(self.reserve);
                self.in_mag += take;
                self.reserve -= take;
            }
        }
    }

    /// Whether a round can leave now.
    pub fn ready(&self) -> bool {
        self.cooldown_s <= 0.0
            && self.reload_left_s <= 0.0
            && (self.spec.magazine == 0 || self.in_mag > 0)
    }

    /// Spends one round; reloads at once when the magazine runs dry.
    pub fn spend(&mut self) {
        self.cooldown_s += self.spec.interval_s();
        self.bloom_deg =
            (self.bloom_deg + self.spec.bloom_per_round_deg).min(self.spec.bloom_max_deg);
        self.fired += 1;
        if self.spec.magazine > 0 {
            self.in_mag = self.in_mag.saturating_sub(1);
            if self.in_mag == 0 {
                self.start_reload();
            }
        }
    }
}

/// SplitMix64: the ballistic model's deterministic random stream.
pub(crate) const fn mix64(mut z: u64) -> u64 {
    z = z.wrapping_add(0x9E37_79B9_7F4A_7C15);
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}

/// A uniform number in `[0, 1)` from a 64-bit hash.
pub(crate) fn unit_f32(h: u64) -> f32 {
    (h >> 40) as f32 / (1u64 << 24) as f32
}

/// Where a round with direction `dir` from `muzzle` crosses the target's body plane (the vertical plane through the
/// target's feet facing the shooter): `(lateral offset, height above the feet, distance along the round)`, or `None`
/// when the round goes away from the target.
pub(crate) fn body_plane_crossing(muzzle: Vec3, dir: Vec3, feet: Vec3) -> Option<(f32, f32, f32)> {
    let flat = Vec3::new(feet.x - muzzle.x, feet.y - muzzle.y, 0.0);
    let flat_len = flat.length();
    if flat_len < 0.05 {
        return None;
    }
    let n = flat.scale(1.0 / flat_len);
    let along = dir.dot(n);
    if along <= 1e-4 {
        return None;
    }
    let t = flat_len / along;
    let p = muzzle + dir.scale(t);
    // Lateral axis: the flat normal turned a quarter left.
    let side = Vec3::new(-n.y, n.x, 0.0);
    let lateral = (p - feet).dot(side);
    Some((lateral, p.z - feet.z, t))
}

/// `dir` thrown off by small angles (radians): `dev_yaw` along its right axis, `dev_pitch` along its up axis.
pub(crate) fn deviate(dir: Vec3, dev_yaw: f32, dev_pitch: f32) -> Vec3 {
    let d = dir.normalize_or_zero();
    let flat = Vec3::new(d.x, d.y, 0.0);
    let right = if flat.length_sq() > 1e-8 {
        let f = flat.normalize_or_zero();
        Vec3::new(f.y, -f.x, 0.0)
    } else {
        Vec3::new(0.0, -1.0, 0.0)
    };
    // up = right x d
    let up = Vec3::new(
        right.y * d.z - right.z * d.y,
        right.z * d.x - right.x * d.z,
        right.x * d.y - right.y * d.x,
    );
    (d + right.scale(dev_yaw) + up.scale(dev_pitch)).normalize_or_zero()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn falloff_is_linear_between_its_ranges() {
        let w = DEFAULT_RIFLE;
        assert_eq!(w.damage_at(5.0), 25.0);
        assert_eq!(w.damage_at(80.0), 14.3);
        let mid = w.damage_at(32.5);
        assert!((mid - 19.65).abs() < 1e-4, "{mid}");
    }

    #[test]
    fn a_magazine_empties_and_reloads_from_the_reserve() {
        let mut w = WeaponState::new(WeaponSpec {
            magazine: 3,
            magazines: 2,
            reload_s: 1.0,
            ..DEFAULT_RIFLE
        });
        assert_eq!((w.in_mag, w.reserve), (3, 3));
        for _ in 0..3 {
            assert!(w.ready());
            w.spend();
            w.tick(0.1);
        }
        assert_eq!(w.in_mag, 0);
        assert!(!w.ready(), "reloading");
        for _ in 0..10 {
            w.tick(0.1);
        }
        assert_eq!((w.in_mag, w.reserve), (3, 0));
        assert!(w.ready());
        let r = w.reading();
        assert_eq!((r.in_mag, r.capacity, r.reserve, r.magazines), (3, 3, 0, 2));
    }

    #[test]
    fn a_straight_round_crosses_the_body_plane_at_chest_height() {
        let muzzle = Vec3::new(0.0, 0.0, 1.6);
        let feet = Vec3::new(20.0, 0.0, 0.0);
        let chest = Vec3::new(20.0, 0.0, 1.2);
        let dir = (chest - muzzle).normalize_or_zero();
        let (lat, h, t) = body_plane_crossing(muzzle, dir, feet).unwrap_or((9.0, 9.0, 0.0));
        assert!(lat.abs() < 1e-4 && (h - 1.2).abs() < 1e-4 && (t - 20.0).abs() < 0.01);
        // 1 degree to the right at 20 m: about 0.35 m to the side.
        let off = deviate(dir, 0.017_453, 0.0);
        let (lat, _, _) = body_plane_crossing(muzzle, off, feet).unwrap_or((0.0, 0.0, 0.0));
        assert!((lat.abs() - 0.349).abs() < 0.01, "{lat}");
    }

    #[test]
    fn stance_transitions_take_their_time() {
        let t = BodyTuning::default();
        assert_eq!(Stance::Stand.transition_s(Stance::Crouch, &t), 0.25);
        assert_eq!(Stance::Crouch.transition_s(Stance::Prone, &t), 1.0);
        assert_eq!(Stance::Prone.transition_s(Stance::Stand, &t), 0.9);
        assert_eq!(Stance::Crouch.transition_s(Stance::Crouch, &t), 0.0);
    }
}
