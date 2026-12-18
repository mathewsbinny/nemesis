//! Non-omniscient per-agent perception and decaying belief state.
//!
//! Sight is gradual (round BOT-17): a target that passes range, field of view and line of sight fills a detection
//! meter per observer-target pair; it becomes a visible contact when the meter is full. The fill rate falls with
//! distance, with the angle off the view centre and with concealment (grass and foliage, [`crate::concealment`]);
//! movement, sprinting, firing, a team spot and having just shot this observer cut the concealment. A detected
//! target stays tracked through brief breaks and is lost after [`DetectionConfig::lose_s`] unseen; its contact keeps
//! the last-known position (looking, searching, flanking; never direct fire).
//!
//! Awareness (ROADMAP Phase 11.3 / 11.4, rounds BOT-17 / BOT-18): a contact's `confidence` is its awareness,
//! `0.0 -> 1.0`. Only sight reaches [`ENGAGE_AWARENESS`]: the meter fills by distance, the angle off the view centre,
//! the target's stance (crouched / prone fill slower) and its movement, sprinting and firing (faster), and drains
//! continuously out of sight. A target half-noticed (meter at [`DetectionConfig::notice_meter`] or more) is a contact
//! below 1.0 the bot may turn to. Hearing is capped at [`HEAR_AWARENESS_CAP`] with positional noise that grows with
//! distance, being hit the same, and a teammate's callout at [`CALLOUT_AWARENESS_CAP`]: such contacts drive turning,
//! investigating and flanking only. [`ContactRecord::engageable`] is the one gate for direct fire: live sight and
//! awareness 1.0.

use nemesis_proto::fmath::DetMath;
use std::collections::BTreeMap;

use nemesis_core::WorldView;
use nemesis_proto::{
    EntityId, EntityStateFlags, FactionId, LocomotionDomain, Tick, Vec3, WorldEvent,
};

use crate::concealment::{ConcealmentGrid, GrassView, SightLine, concealment};

/// Awareness a contact needs, with live sight, before direct fire (ROADMAP 11.3).
pub const ENGAGE_AWARENESS: f32 = 1.0;
/// Highest awareness hearing alone gives (ROADMAP 11.4): enough to turn and investigate, never to shoot. Being hit
/// (a damage direction, not a sight) is capped the same.
pub const HEAR_AWARENESS_CAP: f32 = 0.75;
/// Highest awareness a teammate's callout gives (ROADMAP 11.4): enough to orient and flank, never to blind-fire.
pub const CALLOUT_AWARENESS_CAP: f32 = 0.60;
/// Awareness a heard sound gives (below [`HEAR_AWARENESS_CAP`]; a remembered sighting heard again drops to the cap).
const HEARD_AWARENESS: f32 = 0.65;

/// Sensory capabilities of an individual agent.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct SensorConfig {
    /// Maximum visual detection range in meters.
    pub vision_range: f32,
    /// Cosine of the half-FOV angle (e.g., `0.0` = 180 deg FOV, `-1.0` = 360 deg).
    pub vision_cos_half_fov: f32,
    /// Maximum auditory detection range in meters (scaled by sound loudness).
    pub hearing_range: f32,
    /// Number of ticks before an unobserved contact decays to zero confidence.
    pub memory_decay_ticks: u64,
    /// Gradual detection and concealment (round BOT-17).
    pub detection: DetectionConfig,
}

impl Default for SensorConfig {
    fn default() -> Self {
        Self {
            vision_range: 60.0,
            vision_cos_half_fov: 0.25, // ~151 deg total horizontal FOV
            hearing_range: 45.0,
            memory_decay_ticks: 150, // 5 seconds at 30 Hz
            detection: DetectionConfig::default(),
        }
    }
}

/// Body stance (visible height of a target, eye height of an observer).
#[derive(Copy, Clone, Eq, PartialEq, Default, Debug)]
pub enum Stance {
    #[default]
    Standing,
    Crouched,
    Prone,
}

impl Stance {
    /// From the host's entity flags.
    pub fn of_flags(f: EntityStateFlags) -> Self {
        if f.contains(EntityStateFlags::PRONE) {
            Self::Prone
        } else if f.contains(EntityStateFlags::CROUCHED) {
            Self::Crouched
        } else {
            Self::Standing
        }
    }
}

/// Detection meter and concealment settings. Times in seconds, distances in metres.
///
/// DICE sources (BFBC2 PC, campaign AI data): reaction 0.1-0.2 s when ready (`open_detect_s`), a 15 deg central
/// vision cone (`central_cone_deg`), unseen targets lost after 1 s (`lose_s`). The rest is Nemesis's own tuning
/// (DICE's AI had no grass, stance or concealment rules).
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct DetectionConfig {
    /// Time to detect an exposed target near the observer at the view centre.
    pub open_detect_s: f32,
    /// Extra detect time at the vision range, as a multiple of `open_detect_s` (grows with distance squared).
    pub far_time_mult: f32,
    /// Half-angle of the central cone with no angle penalty, degrees.
    pub central_cone_deg: f32,
    /// Extra detect time at the edge of the field of view, as a multiple (linear from the cone).
    pub edge_time_mult: f32,
    /// Below this exposure (`1 - concealment`) an undetected target does not fill the meter at all.
    pub min_exposure: f32,
    /// Below this exposure a detected target is not tracked (it is lost after `lose_s`).
    pub track_min_exposure: f32,
    /// Time unseen before a detected target is lost (the meter drains over this time).
    pub lose_s: f32,
    /// Visible height of a standing / crouched / prone soldier.
    pub body_height: [f32; 3],
    /// Eye height of a standing / crouched / prone observer.
    pub eye_height: [f32; 3],
    /// Grass on the last metres of the sight line counts.
    pub line_m: f32,
    /// Optical density per metre of full-density grass under the ray.
    pub line_k: f32,
    /// Concealment multiplier for a moving target (speed above `move_speed`).
    pub cut_moving: f32,
    /// Concealment multiplier for a sprinting target (speed above `sprint_speed`, or the host's flag).
    pub cut_sprinting: f32,
    /// Concealment multiplier for a target that fired within `fire_window_s`.
    pub cut_firing: f32,
    /// Concealment multiplier for a target the observer's team has spotted within `spot_window_s`.
    pub cut_spotted: f32,
    /// Concealment multiplier for a target that hit this observer within `shot_window_s`.
    pub cut_shot_me: f32,
    /// Moving above this speed, m/s.
    pub move_speed: f32,
    /// Sprinting above this speed, m/s (BFBC2 soldiers sprint at about 6.3 m/s, run at 3.5 m/s).
    pub sprint_speed: f32,
    /// How long a shot counts as "firing".
    pub fire_window_s: f32,
    /// How long a team spot lasts.
    pub spot_window_s: f32,
    /// How long "just shot me" lasts.
    pub shot_window_s: f32,
    /// Aim spread multiplier per unit of concealment (`1 + aim_spread_per_conc * c`).
    pub aim_spread_per_conc: f32,
    /// Extra settle time before firing per unit of concealment.
    pub settle_s_per_conc: f32,
    /// Meter fill rate multiplier for a standing / crouched / prone target (ROADMAP 11.3 posture penalty; applies in
    /// the open too, on top of grass).
    pub stance_rate: [f32; 3],
    /// Meter fill rate multiplier for a moving target (ROADMAP 11.3).
    pub rate_moving: f32,
    /// Meter fill rate multiplier for a sprinting target.
    pub rate_sprinting: f32,
    /// Meter fill rate multiplier for a target that fired within `fire_window_s`.
    pub rate_firing: f32,
    /// A target whose meter reaches this is noticed: a contact below full awareness the bot may turn toward, never
    /// fire at.
    pub notice_meter: f32,
    /// Positional error of a heard contact, as a fraction of its distance (ROADMAP 11.4).
    pub hear_noise_frac: f32,
    /// Positional error of an attacker known only from being hit, as a fraction of its distance.
    pub damage_noise_frac: f32,
    /// Upper bound of either positional error, metres.
    pub noise_max_m: f32,
    /// Eye height of a seated observer over its reported position when the host gives no eye (round BOT-45): a
    /// seat is not a stance, so a crouch or prone flag on a seated agent does not lower its eye.
    pub seated_eye_height: f32,
    /// How far a sight line from (or to) a seat may run inside solid before it counts as blocked, metres (round
    /// BOT-45). The level's sight data holds the vehicle's own hull, the gun nest it sits in and the bushes and
    /// fences it has crushed, so a seated eye often starts inside solid: the ray starts where it first leaves that
    /// solid, within this distance. Solid that starts after open space still blocks (no seeing through walls).
    pub hull_clear_m: f32,
}

impl Default for DetectionConfig {
    fn default() -> Self {
        Self {
            open_detect_s: 0.1,
            far_time_mult: 2.0,
            central_cone_deg: 15.0,
            edge_time_mult: 2.0,
            min_exposure: 0.2,
            track_min_exposure: 0.08,
            lose_s: 1.0,
            body_height: [1.8, 1.15, 0.45],
            eye_height: [1.6, 1.0, 0.35],
            line_m: 8.0,
            line_k: 0.45,
            cut_moving: 0.75,
            cut_sprinting: 0.35,
            cut_firing: 0.1,
            cut_spotted: 0.25,
            cut_shot_me: 0.0,
            move_speed: 0.6,
            sprint_speed: 5.0,
            fire_window_s: 2.0,
            spot_window_s: 7.0,
            shot_window_s: 3.0,
            aim_spread_per_conc: 2.0,
            settle_s_per_conc: 0.6,
            stance_rate: [1.0, 0.8, 0.6],
            rate_moving: 1.25,
            rate_sprinting: 1.5,
            rate_firing: 2.0,
            notice_meter: 0.35,
            hear_noise_frac: 0.15,
            damage_noise_frac: 0.2,
            noise_max_m: 25.0,
            seated_eye_height: 1.8,
            hull_clear_m: 4.0,
        }
    }
}

impl DetectionConfig {
    fn stance_index(s: Stance) -> usize {
        match s {
            Stance::Standing => 0,
            Stance::Crouched => 1,
            Stance::Prone => 2,
        }
    }

    /// Seconds to fill the meter for a fully exposed target at `dist` and `cos_off` (cosine of the angle off the
    /// view centre).
    pub fn open_time_s(&self, sensor: &SensorConfig, dist: f32, cos_off: f32) -> f32 {
        let r = (dist / sensor.vision_range.max(1.0)).clamp(0.0, 1.0);
        let dist_mult = 1.0 + self.far_time_mult.max(0.0) * r * r;
        let off = cos_off.clamp(-1.0, 1.0).det_acos();
        let cone = self.central_cone_deg.to_radians();
        let edge = sensor.vision_cos_half_fov.clamp(-1.0, 1.0).det_acos();
        let angle_mult = if off <= cone || edge <= cone {
            1.0
        } else {
            1.0 + self.edge_time_mult.max(0.0) * ((off - cone) / (edge - cone)).clamp(0.0, 1.0)
        };
        self.open_detect_s.max(1e-3) * dist_mult * angle_mult
    }

    /// Fill-rate multiplier from what the target is doing (ROADMAP 11.3): crouched / prone fill slower; moving,
    /// sprinting and firing faster.
    pub fn cue_rate(&self, acts: &TargetActs) -> f32 {
        let mut r = self.stance_rate[Self::stance_index(acts.stance)].max(0.0);
        if acts.sprinting {
            r *= self.rate_sprinting.max(0.0);
        } else if acts.moving {
            r *= self.rate_moving.max(0.0);
        }
        if acts.firing {
            r *= self.rate_firing.max(0.0);
        }
        r
    }

    /// Seconds to fill the meter for an exposed target: [`Self::open_time_s`] over [`Self::cue_rate`], never below
    /// `open_detect_s` (DICE's reaction: no cue makes a bot notice faster than that).
    pub fn fill_time_s(
        &self,
        sensor: &SensorConfig,
        dist: f32,
        cos_off: f32,
        acts: &TargetActs,
    ) -> f32 {
        let t = self.open_time_s(sensor, dist, cos_off);
        let rate = self.cue_rate(acts);
        if rate <= 1e-6 {
            return f32::INFINITY;
        }
        (t / rate).max(self.open_detect_s.max(1e-3))
    }
}

/// What a target is doing this tick, as the observer can tell (stance, movement, firing, spotted, hit me).
#[derive(Copy, Clone, PartialEq, Eq, Default, Debug)]
pub struct TargetActs {
    pub stance: Stance,
    pub moving: bool,
    pub sprinting: bool,
    pub firing: bool,
    pub spotted: bool,
    pub shot_me: bool,
}

/// What the observer's side knows about a target's actions this tick (own agents' commands).
#[derive(Copy, Clone, PartialEq, Eq, Default, Debug)]
pub struct TargetCue {
    /// Stance (Nemesis's own agents; the host's flags otherwise).
    pub stance: Option<Stance>,
    /// Last tick the target fired.
    pub last_fire: Option<Tick>,
    /// Sprinting.
    pub sprinting: bool,
}

/// The world-level inputs of gradual sight, shared by every observer this tick.
#[derive(Copy, Clone, Debug, Default)]
pub struct PerceptionContext<'a> {
    /// The level's ground cover and foliage (none: no grass anywhere).
    pub concealment: Option<&'a ConcealmentGrid>,
    /// The human's grass settings.
    pub grass: GrassView,
    /// Cues of Nemesis's own agents, by entity.
    pub cues: Option<&'a BTreeMap<EntityId, TargetCue>>,
    /// Targets the observer's team spotted, and when.
    pub spots: Option<&'a BTreeMap<EntityId, Tick>>,
    /// Exact lines of sight from the navigation world (causeway's tactical layer: terrain, walls, cover), when it
    /// has them (round BOT-38): a target it reports hidden from the observer's eye is not seen. `None`, or a world
    /// without sight data: only the spatial proxy's obstacles block sight.
    pub sight: Option<&'a dyn nemesis_nav::NavWorld>,
    /// Seated observers' eyes as the host measures them (round BOT-45): the seat's gun or camera.
    pub seat_eyes: Option<&'a BTreeMap<EntityId, SeatEye>>,
}

/// Where a seated agent looks from (round BOT-45): the host's measurement of the seat's gun or camera, this tick.
/// The view cone turns with the gun, not with the bot's wished aim: a turret still traversing has not looked yet.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct SeatEye {
    /// The eye, world position.
    pub eye: Vec3,
    /// The view centre's yaw (radians, counter-clockwise from +X); `None`: the agent's facing.
    pub yaw_rad: Option<f32>,
}

/// Where a sight line from `from` toward `to` leaves solid (round BOT-45): `from` itself when it starts in the open
/// (or the navigation world has no sight data), else the first point within `max_m` where a short step along the ray
/// is open; `None` when the ray is still in solid after `max_m` (a wall, not a hull).
pub fn leave_solid(
    nav: &dyn nemesis_nav::NavWorld,
    from: Vec3,
    to: Vec3,
    max_m: f32,
) -> Option<Vec3> {
    const STEP_M: f32 = 0.25;
    const PROBE_M: f32 = 0.3;
    let d = to - from;
    let len = d.length();
    if len <= PROBE_M {
        return Some(from);
    }
    let u = d.scale(1.0 / len);
    let mut s = 0.0;
    while s <= max_m.min(len - PROBE_M) {
        let p = from + u.scale(s);
        if nav.visible(p, p + u.scale(PROBE_M)) != Some(false) {
            return Some(p);
        }
        s += STEP_M;
    }
    None
}

/// How a contact was most recently sensed.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub enum ContactSource {
    Visual,
    Auditory,
    Damage,
    Report,
}

/// Single perceived contact stored in an agent's `BeliefState`.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct ContactRecord {
    pub entity_id: EntityId,
    pub faction: Option<FactionId>,
    pub last_known_pos: Vec3,
    pub last_known_vel: Vec3,
    pub last_sensed_tick: Tick,
    pub confidence: f32,
    pub currently_visible: bool,
    pub source: ContactSource,
    pub threat_score: f32,
}

impl ContactRecord {
    /// The contact's awareness, `0..=1` (ROADMAP 11.3: the `confidence` field).
    #[inline]
    pub fn awareness(&self) -> f32 {
        self.confidence
    }

    /// May be engaged with direct fire (ROADMAP 11.3 / 11.4): in live sight now and fully aware. Heard, hit-by,
    /// called-out, noticed-only and remembered contacts never are.
    #[inline]
    pub fn engageable(&self) -> bool {
        self.currently_visible
            && self.source == ContactSource::Visual
            && self.confidence >= ENGAGE_AWARENESS
    }
}

/// Deterministic positional error for a non-visual contact (ROADMAP 11.4): up to `frac` of the distance (bounded
/// by `max_m`), in a direction and size that depend only on the observer, the source and the tick.
fn positional_noise(
    observer: EntityId,
    source: EntityId,
    tick: Tick,
    dist: f32,
    frac: f32,
    max_m: f32,
) -> Vec3 {
    let mut h = observer.to_raw().rotate_left(17)
        ^ source.to_raw()
        ^ tick.0.wrapping_mul(0x9E37_79B9_7F4A_7C15);
    h ^= h >> 33;
    h = h.wrapping_mul(0xFF51_AFD7_ED55_8CCD);
    h ^= h >> 33;
    h = h.wrapping_mul(0xC4CE_B9FE_1A85_EC53);
    h ^= h >> 33;
    let a = (h & 0xFFFF) as f32 / 65_536.0 * std::f32::consts::TAU;
    let r = ((h >> 16) & 0xFFFF) as f32 / 65_535.0;
    // never exact: at least a third of the bound
    let m = (dist * frac.max(0.0)).min(max_m.max(0.0)) * (0.35 + 0.65 * r);
    Vec3::new(a.det_cos() * m, a.det_sin() * m, 0.0)
}

/// One observer's detection state of one target.
#[derive(Copy, Clone, PartialEq, Debug, Default)]
pub struct Detection {
    /// The meter, `0..=1`.
    pub meter: f32,
    /// Detected (the meter filled, and has not drained since).
    pub detected: bool,
    /// The target's concealment the last time it was in sight geometry (after cues).
    pub concealment: f32,
}

/// Per-agent belief state: tracks only sensed or reported contacts, never raw ground truth.
#[derive(Clone, Default, Debug)]
pub struct BeliefState {
    contacts: BTreeMap<EntityId, ContactRecord>,
    detections: BTreeMap<EntityId, Detection>,
    /// Who hit this agent, and when.
    shot_by: BTreeMap<EntityId, Tick>,
    /// Gunfire heard, by shooter, and when.
    heard_fire: BTreeMap<EntityId, Tick>,
    last_damaged_tick: Option<Tick>,
    last_damage_from: Option<Vec3>,
}

fn within(now: Tick, t: Option<Tick>, window_s: f32, dt: f32) -> bool {
    t.is_some_and(|t| (now.0.saturating_sub(t.0) as f32) * dt.max(1e-4) <= window_s)
}

/// Everything about one target that its concealment depends on.
struct TargetView {
    id: EntityId,
    feet: Vec3,
    vel: Vec3,
    flags: EntityStateFlags,
}

impl BeliefState {
    pub fn new() -> Self {
        Self::default()
    }

    /// Updates this agent's belief state from visual, auditory, and damage stimuli (no ground cover).
    pub fn update(
        &mut self,
        self_entity: EntityId,
        self_faction: FactionId,
        sensor: &SensorConfig,
        world: &WorldView<'_>,
    ) {
        self.update_with(
            self_entity,
            self_faction,
            sensor,
            world,
            &PerceptionContext::default(),
        );
    }

    /// Updates this agent's belief state: gradual sight with concealment, hearing, damage.
    pub fn update_with(
        &mut self,
        self_entity: EntityId,
        self_faction: FactionId,
        sensor: &SensorConfig,
        world: &WorldView<'_>,
        ctx: &PerceptionContext<'_>,
    ) {
        let Some(self_tf) = world.components.transforms.get(self_entity) else {
            return;
        };
        let my_pos = self_tf.position;
        let det = &sensor.detection;
        let dt = world.dt_seconds.max(1e-4);
        let now = world.tick;

        // 0. Who shot this agent, whose gunfire it heard (concealment cuts, this tick included).
        for event in world.events {
            match *event {
                WorldEvent::DamageTaken {
                    victim,
                    attacker: Some(att),
                    ..
                } if victim == self_entity => {
                    self.shot_by.insert(att, now);
                }
                WorldEvent::SoundEmitted {
                    source: Some(src),
                    loudness,
                    ..
                } if loudness >= 0.5 && src != self_entity => {
                    self.heard_fire.insert(src, now);
                }
                _ => {}
            }
        }
        self.shot_by
            .retain(|_, t| within(now, Some(*t), det.shot_window_s, dt));
        self.heard_fire
            .retain(|_, t| within(now, Some(*t), det.fire_window_s, dt));

        // 1. Decay existing contacts and reset visibility flags.
        let mut expired = Vec::new();
        for (&id, rec) in &mut self.contacts {
            rec.currently_visible = false;
            let age = now.0.saturating_sub(rec.last_sensed_tick.0);
            if age >= sensor.memory_decay_ticks {
                expired.push(id);
            } else if age > 0 {
                let frac = 1.0 - (age as f32 / sensor.memory_decay_ticks as f32);
                rec.confidence = rec.confidence.min(frac.clamp(0.0, 1.0));
            }
        }
        for id in expired {
            self.contacts.remove(&id);
        }

        let my_flags = world
            .components
            .flags
            .get(self_entity)
            .copied()
            .unwrap_or(EntityStateFlags::NONE);
        let my_stance = ctx
            .cues
            .and_then(|c| c.get(&self_entity))
            .and_then(|c| c.stance)
            .unwrap_or_else(|| Stance::of_flags(my_flags));
        // Round BOT-45: a seated observer looks from its seat (the host's gun or camera when it measures one, else
        // a seated height over its position), along the gun.
        let seated = my_flags.contains(EntityStateFlags::IN_VEHICLE);
        let seat_eye = ctx
            .seat_eyes
            .filter(|_| seated)
            .and_then(|m| m.get(&self_entity))
            .copied();
        let eye = match seat_eye {
            Some(s) => s.eye,
            None if seated => Vec3::new(my_pos.x, my_pos.y, my_pos.z + det.seated_eye_height),
            None => Vec3::new(
                my_pos.x,
                my_pos.y,
                my_pos.z + det.eye_height[DetectionConfig::stance_index(my_stance)],
            ),
        };
        let view_yaw = seat_eye.and_then(|s| s.yaw_rad).unwrap_or(self_tf.yaw_rad);
        let forward = Vec3::new(view_yaw.det_cos(), view_yaw.det_sin(), 0.0);

        // 2. Visual sweep: range + FOV + LOS, then the detection meter.
        let drain = dt / det.lose_s.max(1e-3);
        for (other_id, other_tf) in world.components.transforms.sorted_entries() {
            if other_id == self_entity {
                continue;
            }
            let flags = world
                .components
                .flags
                .get(other_id)
                .copied()
                .unwrap_or(EntityStateFlags::NONE);
            if !flags.contains(EntityStateFlags::ALIVE) {
                self.contacts.remove(&other_id);
                self.detections.remove(&other_id);
                continue;
            }
            let other_faction = world.components.factions.get(other_id).copied();
            // Allies and entities of no side (an empty vehicle, a spectator) are not contacts. A side is live
            // (protocol 0.5, round BOT-PROTO-05): an enemy who changes team stops being a contact, with its meter
            // and every cue this agent kept on it, on the first tick it is on the other side; heard and hit-by
            // contacts of a teammate (friendly fire) go the same way.
            if !self_faction.hostile_to(other_faction) {
                self.forget(other_id);
                continue;
            }

            let delta = other_tf.position - my_pos;
            let dist = delta.length();
            let mut geom = dist <= sensor.vision_range && dist >= 1e-4;
            let mut cos_off = 1.0;
            if geom {
                let dir = delta.scale(1.0 / dist);
                let flat_dir = Vec3::new(dir.x, dir.y, 0.0).normalize_or_zero();
                cos_off = flat_dir.dot(forward);
                geom = cos_off >= sensor.vision_cos_half_fov
                    && world.spatial.has_line_of_sight(my_pos, other_tf.position)
                    && self.sight_clear(
                        other_id,
                        other_tf.position,
                        flags,
                        (eye, seated),
                        world,
                        ctx,
                        det,
                    );
            }

            let vel = world
                .components
                .velocities
                .get(other_id)
                .copied()
                .unwrap_or(Vec3::ZERO);
            let mut d = self.detections.get(&other_id).copied().unwrap_or_default();
            let mut sensed = false;
            if geom {
                let target = TargetView {
                    id: other_id,
                    feet: other_tf.position,
                    vel,
                    flags,
                };
                let acts = self.target_acts(&target, world, ctx, det);
                let c = self.target_concealment(&target, &acts, eye, world, ctx, det);
                d.concealment = c;
                let exposure = 1.0 - c;
                let need = if d.detected {
                    det.track_min_exposure
                } else {
                    det.min_exposure
                };
                if exposure >= need {
                    sensed = true;
                    if d.detected {
                        d.meter = 1.0;
                    } else {
                        let t = det.fill_time_s(sensor, dist, cos_off, &acts);
                        d.meter += dt / t * exposure * exposure;
                        if d.meter >= 1.0 {
                            d.meter = 1.0;
                            d.detected = true;
                        }
                    }
                }
            }
            if !sensed {
                d.meter = (d.meter - drain).max(0.0);
                if d.meter <= 0.0 {
                    d.detected = false;
                }
            }

            if sensed && d.detected {
                let threat = compute_threat_score(dist, 1.0, true, sensor.vision_range);
                self.contacts.insert(
                    other_id,
                    ContactRecord {
                        entity_id: other_id,
                        faction: other_faction,
                        last_known_pos: other_tf.position,
                        last_known_vel: vel,
                        last_sensed_tick: now,
                        confidence: 1.0,
                        currently_visible: true,
                        source: ContactSource::Visual,
                        threat_score: threat,
                    },
                );
            } else if sensed && d.meter >= det.notice_meter {
                // Noticed, not yet recognised (ROADMAP 11.3): a contact below full awareness, so the bot can turn
                // to it; never a visible one, so never fired at. A remembered sighting keeps its own record.
                let entry = self.contacts.entry(other_id).or_insert(ContactRecord {
                    entity_id: other_id,
                    faction: other_faction,
                    last_known_pos: other_tf.position,
                    last_known_vel: Vec3::ZERO,
                    last_sensed_tick: now,
                    confidence: 0.0,
                    currently_visible: false,
                    source: ContactSource::Visual,
                    threat_score: 0.0,
                });
                entry.last_known_pos = other_tf.position;
                entry.last_sensed_tick = now;
                entry.confidence = entry.confidence.max(d.meter).min(ENGAGE_AWARENESS - 1e-3);
                entry.source = ContactSource::Visual;
            }
            if d.meter > 0.0 || d.detected {
                self.detections.insert(other_id, d);
            } else {
                self.detections.remove(&other_id);
            }
        }

        // 3. Auditory and tactile/damage events.
        for event in world.events {
            match *event {
                WorldEvent::SoundEmitted {
                    source,
                    position,
                    loudness,
                } => {
                    let Some(src_id) = source else {
                        continue;
                    };
                    if src_id == self_entity {
                        continue;
                    }
                    if !self_faction.hostile_to(world.components.factions.get(src_id).copied()) {
                        continue;
                    }
                    let dist = my_pos.distance(position);
                    if dist <= sensor.hearing_range * loudness.max(0.1) {
                        // Heard, not seen (ROADMAP 11.4): a rough place, awareness at most the hearing cap.
                        let heard_at = position
                            + positional_noise(
                                self_entity,
                                src_id,
                                now,
                                dist,
                                det.hear_noise_frac,
                                det.noise_max_m,
                            );
                        let heard = HEARD_AWARENESS;
                        let entry = self.contacts.entry(src_id).or_insert(ContactRecord {
                            entity_id: src_id,
                            faction: world.components.factions.get(src_id).copied(),
                            last_known_pos: heard_at,
                            last_known_vel: Vec3::ZERO,
                            last_sensed_tick: now,
                            confidence: heard,
                            currently_visible: false,
                            source: ContactSource::Auditory,
                            threat_score: 0.0,
                        });
                        if !entry.currently_visible {
                            entry.last_known_pos = heard_at;
                            entry.last_sensed_tick = now;
                            entry.confidence = entry.confidence.max(heard).min(HEAR_AWARENESS_CAP);
                            entry.source = ContactSource::Auditory;
                        }
                    }
                }
                WorldEvent::DamageTaken {
                    victim,
                    attacker,
                    impact_pos,
                    ..
                } if victim == self_entity => {
                    self.last_damaged_tick = Some(now);
                    self.last_damage_from = Some(impact_pos);
                    // A teammate's hit (friendly fire) is felt, but the teammate is no contact (its side is live,
                    // round BOT-PROTO-05); an attacker of unknown side still is.
                    let teammate = attacker.is_some_and(|a| {
                        world
                            .components
                            .factions
                            .get(a)
                            .is_some_and(|f| !self_faction.hostile_to(Some(*f)))
                    });
                    if let Some(att_id) = attacker.filter(|_| !teammate) {
                        let att_pos = world
                            .components
                            .transforms
                            .get(att_id)
                            .map_or(impact_pos, |t| t.position);
                        // Hit from a direction (the game's damage indicator), not a sighting (ROADMAP 11.4): a
                        // rough place at most at the hearing cap, unless the attacker is in sight now.
                        let felt_at = att_pos
                            + positional_noise(
                                self_entity,
                                att_id,
                                now,
                                my_pos.distance(att_pos),
                                det.damage_noise_frac,
                                det.noise_max_m,
                            );
                        let entry = self.contacts.entry(att_id).or_insert(ContactRecord {
                            entity_id: att_id,
                            faction: world.components.factions.get(att_id).copied(),
                            last_known_pos: felt_at,
                            last_known_vel: Vec3::ZERO,
                            last_sensed_tick: now,
                            confidence: HEAR_AWARENESS_CAP,
                            currently_visible: false,
                            source: ContactSource::Damage,
                            threat_score: 0.0,
                        });
                        if !entry.currently_visible {
                            entry.last_known_pos = felt_at;
                            entry.last_sensed_tick = now;
                            entry.confidence = HEAR_AWARENESS_CAP;
                            entry.source = ContactSource::Damage;
                        }
                    }
                }
                _ => {}
            }
        }

        // 4. Refresh threat scores for all retained contacts.
        for rec in self.contacts.values_mut() {
            let dist = my_pos.distance(rec.last_known_pos);
            rec.threat_score = compute_threat_score(
                dist,
                rec.confidence,
                rec.currently_visible,
                sensor.vision_range,
            );
        }
    }

    /// Whether the navigation world's sight lines (when it has them) let `eye` see the target's upper body. A seated
    /// observer's ray starts where it leaves its own hull; a ray to a seated target or a vehicle ends where it enters
    /// that target's hull (round BOT-45, [`leave_solid`]).
    #[allow(clippy::too_many_arguments)]
    fn sight_clear(
        &self,
        target: EntityId,
        feet: Vec3,
        flags: EntityStateFlags,
        (eye, seated): (Vec3, bool),
        world: &WorldView<'_>,
        ctx: &PerceptionContext<'_>,
        det: &DetectionConfig,
    ) -> bool {
        let Some(nav) = ctx.sight else {
            return true;
        };
        let target_in_hull = flags.contains(EntityStateFlags::IN_VEHICLE)
            || world
                .components
                .domains
                .get(target)
                .is_some_and(|d| *d != LocomotionDomain::Foot);
        let head = if target_in_hull {
            Vec3::new(feet.x, feet.y, feet.z + det.seated_eye_height)
        } else {
            let stance = ctx
                .cues
                .and_then(|c| c.get(&target))
                .and_then(|c| c.stance)
                .unwrap_or_else(|| Stance::of_flags(flags));
            // the target's eye height: a human sees a head and shoulders, not the feet
            Vec3::new(
                feet.x,
                feet.y,
                feet.z + det.eye_height[DetectionConfig::stance_index(stance)],
            )
        };
        if nav.visible(eye, head) != Some(false) {
            return true;
        }
        if !seated && !target_in_hull {
            return false;
        }
        let from = if seated {
            match leave_solid(nav, eye, head, det.hull_clear_m) {
                Some(p) => p,
                None => return false,
            }
        } else {
            eye
        };
        let to = if target_in_hull {
            match leave_solid(nav, head, from, det.hull_clear_m) {
                Some(p) => p,
                None => return false,
            }
        } else {
            head
        };
        nav.visible(from, to) != Some(false)
    }

    /// What one target is doing this tick, as far as the observer can tell: its stance (standing for anyone not on
    /// foot), movement, sprinting, firing (seen or heard), spotted by the observer's team, and having just hit the
    /// observer.
    fn target_acts(
        &self,
        t: &TargetView,
        world: &WorldView<'_>,
        ctx: &PerceptionContext<'_>,
        det: &DetectionConfig,
    ) -> TargetActs {
        let on_foot = world
            .components
            .domains
            .get(t.id)
            .copied()
            .unwrap_or(LocomotionDomain::Foot)
            == LocomotionDomain::Foot
            && !t.flags.contains(EntityStateFlags::IN_VEHICLE);
        let cue = ctx.cues.and_then(|c| c.get(&t.id)).copied();
        let stance = if on_foot {
            cue.and_then(|c| c.stance)
                .unwrap_or_else(|| Stance::of_flags(t.flags))
        } else {
            Stance::Standing
        };
        let dt = world.dt_seconds;
        let now = world.tick;
        let speed = Vec3::new(t.vel.x, t.vel.y, 0.0).length();
        let sprinting = t.flags.contains(EntityStateFlags::SPRINTING)
            || cue.is_some_and(|c| c.sprinting)
            || speed >= det.sprint_speed;
        TargetActs {
            stance,
            moving: sprinting || speed >= det.move_speed,
            sprinting,
            firing: t.flags.contains(EntityStateFlags::FIRING)
                || within(now, cue.and_then(|c| c.last_fire), det.fire_window_s, dt)
                || within(
                    now,
                    self.heard_fire.get(&t.id).copied(),
                    det.fire_window_s,
                    dt,
                ),
            spotted: t.flags.contains(EntityStateFlags::SPOTTED)
                || within(
                    now,
                    ctx.spots.and_then(|s| s.get(&t.id).copied()),
                    det.spot_window_s,
                    dt,
                ),
            shot_me: within(now, self.shot_by.get(&t.id).copied(), det.shot_window_s, dt),
        }
    }

    /// Concealment of one target from `eye` this tick, after the cues (`0` in the open).
    fn target_concealment(
        &self,
        t: &TargetView,
        acts: &TargetActs,
        eye: Vec3,
        world: &WorldView<'_>,
        ctx: &PerceptionContext<'_>,
        det: &DetectionConfig,
    ) -> f32 {
        let Some(grid) = ctx.concealment else {
            return 0.0;
        };
        // Grass hides soldiers on foot only (a vehicle or a seat stands above it).
        let on_foot = world
            .components
            .domains
            .get(t.id)
            .copied()
            .unwrap_or(LocomotionDomain::Foot)
            == LocomotionDomain::Foot;
        if !on_foot || t.flags.contains(EntityStateFlags::IN_VEHICLE) {
            return 0.0;
        }
        let parts = concealment(
            grid,
            &ctx.grass,
            SightLine {
                eye,
                feet: t.feet,
                body_height: det.body_height[DetectionConfig::stance_index(acts.stance)],
            },
            det.line_m,
            det.line_k,
        );
        if parts.blocked {
            return 1.0;
        }
        let mut c = parts.total;
        if acts.sprinting {
            c *= det.cut_sprinting;
        } else if acts.moving {
            c *= det.cut_moving;
        }
        if acts.firing {
            c *= det.cut_firing;
        }
        if acts.spotted {
            c *= det.cut_spotted;
        }
        if acts.shot_me {
            c *= det.cut_shot_me;
        }
        c.clamp(0.0, 1.0)
    }

    /// Drops everything this agent knows of `target`: its contact, detection meter, and having shot or been heard
    /// by it (a target that is no longer an enemy; round BOT-PROTO-05).
    pub fn forget(&mut self, target: EntityId) {
        self.contacts.remove(&target);
        self.detections.remove(&target);
        self.shot_by.remove(&target);
        self.heard_fire.remove(&target);
    }

    /// Whether this agent keeps any state on `target` (a contact, a meter, a cue).
    pub fn knows(&self, target: EntityId) -> bool {
        self.contacts.contains_key(&target)
            || self.detections.contains_key(&target)
            || self.shot_by.contains_key(&target)
            || self.heard_fire.contains_key(&target)
    }

    /// The detection state of a target (none: never in sight, or forgotten).
    pub fn detection(&self, target: EntityId) -> Option<Detection> {
        self.detections.get(&target).copied()
    }

    /// The target's concealment the last time it was in sight (`0` when unknown).
    pub fn concealment_of(&self, target: EntityId) -> f32 {
        self.detections.get(&target).map_or(0.0, |d| d.concealment)
    }

    /// Ingests a contact shared via squad/echelon radio report without overriding live visuals.
    pub fn ingest_report(&mut self, mut rec: ContactRecord, current_tick: Tick) {
        rec.currently_visible = false;
        rec.source = ContactSource::Report;
        // A teammate's callout (ROADMAP 11.4): orient and flank on it, never fire.
        rec.confidence = (rec.confidence * 0.85).clamp(0.1, CALLOUT_AWARENESS_CAP);
        if rec.last_sensed_tick.0 == 0 {
            rec.last_sensed_tick = current_tick;
        }
        match self.contacts.get_mut(&rec.entity_id) {
            Some(existing) if existing.currently_visible => {}
            Some(existing) => {
                if rec.last_sensed_tick > existing.last_sensed_tick
                    || rec.confidence > existing.confidence
                {
                    *existing = rec;
                }
            }
            None => {
                self.contacts.insert(rec.entity_id, rec);
            }
        }
    }

    /// Returns the highest-threat contact, tie-breaking deterministically by `EntityId`.
    pub fn primary_threat(&self) -> Option<&ContactRecord> {
        let mut best: Option<&ContactRecord> = None;
        for rec in self.contacts.values() {
            let is_better = match best {
                Some(b) => rec.threat_score > b.threat_score,
                None => true,
            };
            if is_better {
                best = Some(rec);
            }
        }
        best
    }

    /// Returns `true` if the agent took damage within the last `window_ticks`.
    pub fn recently_damaged(&self, current_tick: Tick, window_ticks: u64) -> bool {
        self.last_damaged_tick
            .is_some_and(|t| current_tick.0.saturating_sub(t.0) <= window_ticks)
    }

    #[inline]
    pub fn contacts(&self) -> impl Iterator<Item = &ContactRecord> {
        self.contacts.values()
    }

    #[inline]
    pub fn contact_count(&self) -> usize {
        self.contacts.len()
    }
}

fn compute_threat_score(dist: f32, confidence: f32, visible: bool, max_range: f32) -> f32 {
    let proximity = (1.0 - (dist / max_range.max(1.0))).clamp(0.05, 1.0);
    let vis_mult = if visible { 1.5 } else { 0.8 };
    (proximity * confidence * vis_mult).clamp(0.0, 1.5)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn open_times_follow_distance_and_angle() {
        let s = SensorConfig::default();
        let d = s.detection;
        assert!((d.open_time_s(&s, 0.0, 1.0) - 0.1).abs() < 1e-6);
        assert!((d.open_time_s(&s, 60.0, 1.0) - 0.3).abs() < 1e-5);
        // At the FOV edge: 3x.
        assert!((d.open_time_s(&s, 0.0, s.vision_cos_half_fov) - 0.3).abs() < 1e-4);
        // Inside the 15 deg cone: no penalty.
        assert!((d.open_time_s(&s, 0.0, 10f32.to_radians().det_cos()) - 0.1).abs() < 1e-6);
    }

    #[test]
    fn stance_and_actions_scale_the_fill_time_but_never_below_the_reaction() {
        let s = SensorConfig::default();
        let d = s.detection;
        let acts = |stance, moving, sprinting, firing| TargetActs {
            stance,
            moving,
            sprinting,
            firing,
            ..TargetActs::default()
        };
        let t = |a: TargetActs| d.fill_time_s(&s, 40.0, 1.0, &a);
        let stand = t(acts(Stance::Standing, false, false, false));
        let crouch = t(acts(Stance::Crouched, false, false, false));
        let prone = t(acts(Stance::Prone, false, false, false));
        assert!(stand < crouch && crouch < prone);
        assert!((prone / stand - 1.0 / 0.6).abs() < 1e-4);
        let moving = t(acts(Stance::Standing, true, false, false));
        let sprint = t(acts(Stance::Standing, true, true, false));
        let firing = t(acts(Stance::Prone, false, false, true));
        assert!(sprint < moving && moving < stand);
        assert!(firing < prone);
        // Near and centred, a sprinting shooter is still noticed no faster than DICE's 0.1 s.
        let near = d.fill_time_s(&s, 0.0, 1.0, &acts(Stance::Standing, true, true, true));
        assert!((near - d.open_detect_s).abs() < 1e-6);
    }

    fn rec(source: ContactSource, visible: bool, confidence: f32) -> ContactRecord {
        ContactRecord {
            entity_id: EntityId::new(3, 0),
            faction: Some(FactionId(2)),
            last_known_pos: Vec3::new(10.0, 0.0, 0.0),
            last_known_vel: Vec3::ZERO,
            last_sensed_tick: Tick(5),
            confidence,
            currently_visible: visible,
            source,
            threat_score: 0.5,
        }
    }

    #[test]
    fn only_live_full_awareness_sight_is_engageable() {
        assert!(rec(ContactSource::Visual, true, 1.0).engageable());
        assert!(!rec(ContactSource::Visual, true, 0.99).engageable());
        assert!(!rec(ContactSource::Visual, false, 1.0).engageable());
        assert!(!rec(ContactSource::Auditory, true, 1.0).engageable());
        assert!(!rec(ContactSource::Damage, false, 0.75).engageable());
        assert!(!rec(ContactSource::Report, false, 0.6).engageable());
    }

    #[test]
    fn a_callout_is_capped_and_never_engageable() {
        let mut b = BeliefState::new();
        b.ingest_report(rec(ContactSource::Visual, true, 1.0), Tick(6));
        let c = b.contacts().next().copied();
        assert!(c.is_some());
        let Some(c) = c else { return };
        assert!(c.awareness() <= CALLOUT_AWARENESS_CAP + 1e-6);
        assert!(!c.currently_visible && c.source == ContactSource::Report);
        assert!(!c.engageable());
    }

    #[test]
    fn positional_noise_is_bounded_deterministic_and_never_zero() {
        let (a, b) = (EntityId::new(1, 0), EntityId::new(2, 0));
        for tick in 0..200u64 {
            let n = positional_noise(a, b, Tick(tick), 40.0, 0.15, 25.0);
            assert_eq!(n, positional_noise(a, b, Tick(tick), 40.0, 0.15, 25.0));
            let m = n.length();
            assert!((0.35 * 6.0 - 1e-3..=6.0 + 1e-3).contains(&m), "{m}");
            assert!(n.z == 0.0);
        }
        // Bounded by max_m far away.
        let far = positional_noise(a, b, Tick(1), 1000.0, 0.15, 25.0).length();
        assert!(far <= 25.0 + 1e-3);
    }
}
