//! Dynamic cover (round BOT-44): where a soldier under fire hides, and how it fights from there.
//!
//! - **Where** ([`search_cover`]): the navigation world's baked cover first (causeway's CW11 tactical layer: full and
//!   half cover points along the mesh's border, each facing a threat, with its exposure and the destructible part
//!   that makes it); where the bake has no point near the agent, a run-time fallback ([`sample_cover`]) casts rays
//!   along the navigation surface to its border (walls, crates, rubble edges) and keeps the points the threat's eye
//!   cannot see a crouched (half) or standing (full) body at. Spots others hold are skipped (no stacking).
//! - **How** ([`CoverState::tick`]): run to the spot; hidden, crouch behind half cover and stand behind full cover;
//!   peek and fire in short bursts (stand up from half cover, step out sideways from full cover); reload and heal
//!   hidden (never peek while reloading or badly hurt); leave when the fight goes quiet, when held too long (sooner
//!   under objective pressure), or when the spot stops covering: its destructible part broke (the backend's cover
//!   answers leave such points out, and a sampled spot's sight line opens) or the threat moved round it.
//! - **Counters** ([`CoverStats`]) and events ([`CoverEvent`]) for the host's logs and the live proof (cover moves,
//!   time in cover under fire, deaths in the open against deaths in cover).
//!
//! Deterministic: no clocks or randomness; ticks and a per-agent seed. Tunings are estimates (`[E]`) until a live run.

use nemesis_nav::{NavCover, NavCoverQuery, NavWorld};
use nemesis_proto::fmath::DetMath;
use nemesis_proto::{LocomotionDomain, Tick, Vec3};

/// The threat's eye over its feet, metres (causeway's cover check uses the same).
pub const THREAT_EYE_M: f32 = 1.6;
/// A crouched body's top over the floor (hidden behind half cover), metres.
pub const CROUCH_BODY_M: f32 = 1.0;
/// A standing body's top (hidden behind full cover; seen when peeking over half cover), metres.
pub const STAND_BODY_M: f32 = 1.6;

/// Cover tunings [E].
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct CoverTuning {
    /// How far (plan, metres) an agent looks for cover.
    pub search_radius_m: f32,
    /// No baked point closer than this (plan, metres): the run-time fallback samples too.
    pub near_baked_m: f32,
    /// The fallback's rays: how many, and how far (metres).
    pub fallback_rays: u32,
    pub fallback_radius_m: f32,
    /// The fallback steps back from the border it hit by this much (metres): a body's half-width and a margin.
    pub edge_backoff_m: f32,
    /// Cover closer than this to the threat (plan, metres) is no cover.
    pub min_threat_m: f32,
    /// Scoring, in metres of extra run: destructible cover, per observer that sees the spot, half cover when the
    /// agent wants full (hurt or reloading), full cover it cannot peek from when it wants to fight, and per metre the
    /// spot is closer to the threat than the agent is now.
    pub destructible_penalty_m: f32,
    pub exposure_penalty_m: f32,
    pub half_penalty_m: f32,
    pub no_peek_penalty_m: f32,
    pub advance_penalty: f32,
    /// At the spot within this (plan, metres).
    pub arrive_m: f32,
    /// A run to cover that makes no progress for this long is given up (ticks).
    pub move_timeout_ticks: u64,
    /// The held spot is checked again every this many ticks (and at once when the navigation data changes).
    pub recheck_ticks: u64,
    /// After a failed search or a dropped spot, ticks before the next search.
    pub retry_ticks: u64,
    /// Hidden between peeks (ticks, a per-agent spread over the range).
    pub hide_ticks: (u64, u64),
    /// A peek's length (ticks).
    pub peek_ticks: (u64, u64),
    /// How far a peek from full cover steps out sideways (metres; the first that sees the threat).
    pub peek_side_m: [f32; 2],
    /// No peeking under this health (a bot waits for its health to come back first).
    pub peek_health: f32,
    /// Hidden until health is back over this after a hit (BFBC2 health regenerates), and no "quiet" leave before.
    pub resume_health: f32,
    /// The threat unseen and no hit for this long (ticks): the fight moved on, leave.
    pub quiet_leave_ticks: u64,
    /// A spot is held at most this long (ticks); half that under objective pressure.
    pub max_hold_ticks: u64,
    /// The objective within this (plan, metres): objective pressure (cover scores lower, is held shorter).
    pub pressure_radius_m: f32,
    pub pressure_penalty: f32,
    /// Added to the take-cover score while the agent is at its spot, so the fight from cover (peeks) is not
    /// out-scored by engaging in the open.
    pub hold_bonus: f32,
    /// A medic heals itself in cover under this health (its kit's medic bag).
    pub medic_heal_health: f32,
}

impl Default for CoverTuning {
    fn default() -> Self {
        Self {
            search_radius_m: 25.0,
            near_baked_m: 12.0,
            fallback_rays: 16,
            fallback_radius_m: 10.0,
            edge_backoff_m: 0.45,
            min_threat_m: 5.0,
            destructible_penalty_m: 4.0,
            exposure_penalty_m: 0.5,
            half_penalty_m: 3.0,
            no_peek_penalty_m: 3.0,
            advance_penalty: 0.5,
            arrive_m: 1.0,
            move_timeout_ticks: 240,
            recheck_ticks: 15,
            retry_ticks: 45,
            hide_ticks: (30, 75),
            peek_ticks: (30, 60),
            peek_side_m: [0.8, 1.4],
            peek_health: 0.35,
            resume_health: 0.8,
            quiet_leave_ticks: 150,
            max_hold_ticks: 900,
            pressure_radius_m: 30.0,
            pressure_penalty: 0.3,
            hold_bonus: 0.6,
            medic_heal_health: 0.6,
        }
    }
}

/// Where a spot came from.
#[derive(Copy, Clone, Eq, PartialEq, Hash, Debug)]
pub enum CoverSource {
    /// The navigation world's baked cover (causeway's tactical layer).
    Baked,
    /// The run-time fallback (navigation border plus sight tests).
    Sampled,
    /// The simple world's obstacle boxes (hosts without a navigation world's cover or sight).
    Obstacle,
}

impl CoverSource {
    pub const fn name(self) -> &'static str {
        match self {
            Self::Baked => "baked",
            Self::Sampled => "sampled",
            Self::Obstacle => "obstacle",
        }
    }
}

/// A cover spot.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct CoverSpot {
    pub pos: Vec3,
    /// Unit direction (plan) from the spot towards the threat it covers from.
    pub face: Vec3,
    /// Cover height over the floor (metres).
    pub height: f32,
    /// Full cover (a standing body is hidden), else half cover (crouched).
    pub full: bool,
    /// Made by a destructible part (riskier).
    pub destructible: bool,
    /// Observers that see a body there (the bake's count; 0 for sampled spots).
    pub exposure: u16,
    pub source: CoverSource,
    /// Where to peek from (full cover: a step out sideways that sees the threat); `None`: stand up (half cover), or
    /// no peek found (a spot to hide, reload and heal in).
    pub peek: Option<Vec3>,
}

/// What the agent does about cover.
#[derive(Copy, Clone, Eq, PartialEq, Hash, Default, Debug)]
pub enum CoverPhase {
    #[default]
    None,
    /// Running to the spot.
    Moving,
    /// At the spot, hidden.
    Hidden,
    /// At the spot, up or out to fire.
    Peeking,
}

impl CoverPhase {
    pub const fn name(self) -> &'static str {
        match self {
            Self::None => "none",
            Self::Moving => "moving",
            Self::Hidden => "hidden",
            Self::Peeking => "peek",
        }
    }

    /// At the spot (hidden or peeking).
    pub const fn in_cover(self) -> bool {
        matches!(self, Self::Hidden | Self::Peeking)
    }
}

/// Why a spot was given up.
#[derive(Copy, Clone, Eq, PartialEq, Hash, Debug)]
pub enum CoverEnd {
    /// No longer needed (healthy, reloaded, no hits).
    Recovered,
    /// The threat unseen and no hits for `quiet_leave_ticks`.
    Quiet,
    /// Held past the limit.
    HeldTooLong,
    /// Held past the (halved) limit with the objective close.
    Pressure,
    /// Another intent won (an order, kit support, an objective to use).
    Superseded,
    /// The spot stopped covering because the world changed under it: its part broke, its tile was rebuilt away.
    Destroyed,
    /// The spot stopped covering because the threat moved round it.
    Exposed,
    /// The run to the spot made no progress.
    Unreachable,
}

impl CoverEnd {
    pub const fn name(self) -> &'static str {
        match self {
            Self::Recovered => "recovered",
            Self::Quiet => "quiet",
            Self::HeldTooLong => "held_too_long",
            Self::Pressure => "pressure",
            Self::Superseded => "superseded",
            Self::Destroyed => "destroyed",
            Self::Exposed => "exposed",
            Self::Unreachable => "unreachable",
        }
    }
}

/// A cover event.
#[derive(Copy, Clone, PartialEq, Debug)]
pub enum CoverEventKind {
    /// A spot claimed (the run starts).
    Claim,
    /// At the spot.
    Arrive,
    /// Up or out to fire.
    Peek,
    /// The spot given up.
    Leave(CoverEnd),
}

impl CoverEventKind {
    pub const fn name(self) -> &'static str {
        match self {
            Self::Claim => "claim",
            Self::Arrive => "arrive",
            Self::Peek => "peek",
            Self::Leave(_) => "leave",
        }
    }
}

/// A cover event for the host's log.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct CoverEvent {
    pub tick: Tick,
    pub kind: CoverEventKind,
    pub spot: CoverSpot,
}

/// Per-agent counters (cumulative; times in simulated seconds).
#[derive(Copy, Clone, PartialEq, Default, Debug)]
pub struct CoverStats {
    /// Spots claimed (runs to cover), by source.
    pub moves: u32,
    pub baked: u32,
    pub sampled: u32,
    pub obstacle: u32,
    pub arrivals: u32,
    pub peeks: u32,
    /// Seconds at a spot, and of those under fire (hit in the last 1.5 s or suppressed).
    pub in_cover_s: f32,
    pub in_cover_fire_s: f32,
    /// Seconds under fire on foot away from cover.
    pub open_fire_s: f32,
    /// Seconds reloading, and healing, while hidden.
    pub reload_in_cover_s: f32,
    pub heal_in_cover_s: f32,
    /// Spots dropped because the world changed under them / the threat moved round them.
    pub dropped_destroyed: u32,
    pub dropped_exposed: u32,
    /// Searches that found nothing.
    pub searches_empty: u32,
}

/// What the agent's situation is this tick (the decision layer's reading).
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct CoverView {
    pub now: Tick,
    /// The tick's length, seconds.
    pub dt_s: f32,
    pub pos: Vec3,
    /// The primary threat's last known position, and whether it is in sight now.
    pub threat: Option<(Vec3, bool)>,
    pub health: f32,
    /// Hit in the last 1.5 s.
    pub recently_hit: bool,
    /// Under suppression (or hit): under fire.
    pub under_fire: bool,
    pub reloading: bool,
    /// The objective is close (objective pressure).
    pub pressure: bool,
    /// The agent's kit heals (a medic).
    pub medic: bool,
}

/// What to do this tick (when the decision layer chose cover).
#[derive(Copy, Clone, PartialEq, Debug, Default)]
pub struct CoverOrder {
    /// Plan the way to this point (running to the spot).
    pub goal: Option<Vec3>,
    /// At the spot: step straight to this point (back into the spot, or out to the peek point).
    pub steer_to: Option<Vec3>,
    pub crouch: bool,
    /// Firing allowed (moving or peeking; never hidden).
    pub allow_fire: bool,
    /// Heal with the kit (a medic, hidden and hurt).
    pub heal: bool,
}

/// An agent's cover state.
#[derive(Clone, Debug, Default)]
pub struct CoverState {
    pub spot: Option<CoverSpot>,
    pub phase: CoverPhase,
    phase_since: Tick,
    claimed_at: Tick,
    /// Best distance to the spot on the run, and when.
    best: (f32, Tick),
    last_check: Tick,
    /// The navigation data's version when the spot was last checked.
    version: u64,
    /// No search before this tick.
    retry_at: Tick,
    /// The last tick the threat was seen or the agent hit.
    last_contact: Tick,
    /// A per-agent seed for the peek / hide rhythm.
    seed: u64,
    cycle: u64,
    pub stats: CoverStats,
    events: Vec<CoverEvent>,
}

#[inline]
fn plan_dist(a: Vec3, b: Vec3) -> f32 {
    Vec3::new(a.x - b.x, a.y - b.y, 0.0).length()
}

#[inline]
fn flat_dir(from: Vec3, to: Vec3) -> Vec3 {
    Vec3::new(to.x - from.x, to.y - from.y, 0.0).normalize_or_zero()
}

/// The threat's eye.
#[inline]
fn eye_of(threat: Vec3) -> Vec3 {
    threat + Vec3::new(0.0, 0.0, THREAT_EYE_M)
}

/// A point beside a full-cover spot that sees the threat (a step out sideways), if the world answers sight.
pub fn peek_point(
    nw: &dyn NavWorld,
    pos: Vec3,
    face: Vec3,
    threat: Vec3,
    t: &CoverTuning,
) -> Option<Vec3> {
    let side = Vec3::new(-face.y, face.x, 0.0);
    for off in t.peek_side_m {
        for s in [1.0f32, -1.0] {
            let p = pos + side.scale(off * s);
            let p = nw.nearest(p, LocomotionDomain::Foot, 0.6).unwrap_or(p);
            if plan_dist(p, pos) < 0.4 || !nw.is_traversable(p, LocomotionDomain::Foot) {
                continue;
            }
            if nw.visible(eye_of(threat), p + Vec3::new(0.0, 0.0, STAND_BODY_M)) == Some(true) {
                return Some(p);
            }
        }
    }
    None
}

/// The run-time fallback: rays along the navigation surface from `me` to its border; a point backed off the border
/// is cover when the threat's eye cannot see a crouched body there (half), or a standing one (full). Needs the
/// world's raycast and sight; empty without them.
pub fn sample_cover(
    nw: &dyn NavWorld,
    me: Vec3,
    threat: Vec3,
    t: &CoverTuning,
    taken: &dyn Fn(Vec3) -> bool,
    out: &mut Vec<CoverSpot>,
) {
    let eye = eye_of(threat);
    // Without sight answers nothing can be checked.
    if nw
        .visible(eye, me + Vec3::new(0.0, 0.0, CROUCH_BODY_M))
        .is_none()
    {
        return;
    }
    let n = t.fallback_rays.max(4);
    for i in 0..n {
        let a = i as f32 * core::f32::consts::TAU / n as f32;
        let dir = Vec3::new(a.det_cos(), a.det_sin(), 0.0);
        let to = me + dir.scale(t.fallback_radius_m);
        let Some(hit) = nw.raycast(me, to, LocomotionDomain::Foot) else {
            continue;
        };
        let back = plan_dist(hit, me) - t.edge_backoff_m;
        if back < 0.3 {
            continue;
        }
        let cand = me + dir.scale(back);
        let cand = nw
            .nearest(
                Vec3::new(cand.x, cand.y, hit.z),
                LocomotionDomain::Foot,
                1.0,
            )
            .unwrap_or(Vec3::new(cand.x, cand.y, hit.z));
        if plan_dist(cand, threat) < t.min_threat_m
            || taken(cand)
            || out.iter().any(|s| plan_dist(s.pos, cand) < 1.0)
        {
            continue;
        }
        // The border must stand between the spot and the threat (else the spot is hidden by something else, or
        // not at all).
        let face = flat_dir(cand, threat);
        if face.dot(dir) < 0.3 {
            continue;
        }
        if nw.visible(eye, cand + Vec3::new(0.0, 0.0, CROUCH_BODY_M)) != Some(false) {
            continue;
        }
        let full = nw.visible(eye, cand + Vec3::new(0.0, 0.0, STAND_BODY_M)) == Some(false);
        let peek = if full {
            peek_point(nw, cand, face, threat, t)
        } else {
            None
        };
        out.push(CoverSpot {
            pos: cand,
            face,
            height: if full { STAND_BODY_M } else { CROUCH_BODY_M },
            full,
            destructible: false,
            exposure: 0,
            source: CoverSource::Sampled,
            peek,
        });
    }
}

fn baked_spot(nw: &dyn NavWorld, c: &NavCover, threat: Vec3, t: &CoverTuning) -> CoverSpot {
    let face = flat_dir(c.pos, threat);
    let peek = if c.full {
        peek_point(nw, c.pos, face, threat, t)
    } else {
        None
    };
    CoverSpot {
        pos: c.pos,
        face,
        height: c.height,
        full: c.full,
        destructible: c.destructible,
        exposure: c.exposure,
        source: CoverSource::Baked,
        peek,
    }
}

/// A spot's cost (lower is better), in metres of run (see [`CoverTuning`]).
pub fn spot_cost(s: &CoverSpot, me: Vec3, threat: Vec3, prefer_full: bool, t: &CoverTuning) -> f32 {
    let mut c = plan_dist(me, s.pos);
    if s.destructible {
        c += t.destructible_penalty_m;
    }
    c += f32::from(s.exposure) * t.exposure_penalty_m;
    if prefer_full && !s.full {
        c += t.half_penalty_m;
    }
    if !prefer_full && s.full && s.peek.is_none() {
        c += t.no_peek_penalty_m;
    }
    let advance = plan_dist(me, threat) - plan_dist(s.pos, threat);
    if advance > 0.0 {
        c += advance * t.advance_penalty;
    }
    c
}

/// The best cover spot from `me` against `threat` (see the module documentation): baked points first, the
/// run-time fallback where none is within `near_baked_m`. `prefer_full`: the agent wants to hide (hurt, reloading)
/// more than to fight. `taken`: spots other agents hold.
pub fn search_cover(
    nw: &dyn NavWorld,
    me: Vec3,
    threat: Vec3,
    t: &CoverTuning,
    prefer_full: bool,
    taken: &dyn Fn(Vec3) -> bool,
) -> Option<CoverSpot> {
    let mut spots: Vec<CoverSpot> = Vec::new();
    if nw.capabilities().cover {
        let mut found = Vec::new();
        nw.cover(
            &NavCoverQuery {
                center: me,
                radius: t.search_radius_m,
                threat: Some(threat),
                full_only: false,
            },
            &mut found,
        );
        for c in &found {
            if plan_dist(c.pos, threat) < t.min_threat_m || taken(c.pos) {
                continue;
            }
            spots.push(baked_spot(nw, c, threat, t));
        }
    }
    if !spots.iter().any(|s| plan_dist(s.pos, me) <= t.near_baked_m) {
        sample_cover(nw, me, threat, t, taken, &mut spots);
    }
    spots
        .into_iter()
        .map(|s| (spot_cost(&s, me, threat, prefer_full, t), s))
        .min_by(|a, b| {
            a.0.total_cmp(&b.0)
                .then(a.1.pos.x.total_cmp(&b.1.pos.x))
                .then(a.1.pos.y.total_cmp(&b.1.pos.y))
        })
        .map(|(_, s)| s)
}

/// Whether a held spot still covers against `threat`: `Ok(())`, or why not. Baked spots ask the backend again
/// (it leaves out points whose part changed state, and checks the threat's sight line); sampled spots test the sight
/// line. A spot the backend no longer lists at all, or whose sight line opened after the navigation data changed,
/// was destroyed; otherwise the threat moved round it.
pub fn check_spot(
    nw: &dyn NavWorld,
    spot: &CoverSpot,
    threat: Vec3,
    world_changed: bool,
) -> Result<(), CoverEnd> {
    match spot.source {
        CoverSource::Baked => {
            let near = |threat: Option<Vec3>| {
                let mut v = Vec::new();
                nw.cover(
                    &NavCoverQuery {
                        center: spot.pos,
                        radius: 0.75,
                        threat,
                        full_only: spot.full,
                    },
                    &mut v,
                );
                v.iter().any(|c| plan_dist(c.pos, spot.pos) <= 0.75)
            };
            if near(Some(threat)) {
                Ok(())
            } else if near(None) {
                Err(CoverEnd::Exposed)
            } else {
                Err(CoverEnd::Destroyed)
            }
        }
        CoverSource::Sampled => {
            let body = if spot.full {
                STAND_BODY_M
            } else {
                CROUCH_BODY_M
            };
            match nw.visible(eye_of(threat), spot.pos + Vec3::new(0.0, 0.0, body)) {
                Some(false) | None => Ok(()),
                Some(true) if world_changed => Err(CoverEnd::Destroyed),
                Some(true) => Err(CoverEnd::Exposed),
            }
        }
        CoverSource::Obstacle => Ok(()),
    }
}

fn spread(seed: u64, k: u64, range: (u64, u64)) -> u64 {
    let (lo, hi) = (range.0.min(range.1), range.0.max(range.1));
    let mut x = seed ^ k.wrapping_mul(0x9E37_79B9_7F4A_7C15);
    x = (x ^ (x >> 31)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    x ^= x >> 29;
    lo + x % (hi - lo + 1)
}

impl CoverState {
    pub fn new(seed: u64) -> Self {
        Self {
            seed: seed | 1,
            ..Self::default()
        }
    }

    /// Whether a spot is held (running to it, or at it).
    pub fn active(&self) -> bool {
        self.spot.is_some() && self.phase != CoverPhase::None
    }

    /// Drains the events since the last call.
    pub fn take_events(&mut self) -> Vec<CoverEvent> {
        std::mem::take(&mut self.events)
    }

    /// The take-cover score's bonus for a spot the agent already chose: from the tick after the claim, on the run
    /// as well as at the spot, so a run to cover is not given up the moment the fight scores a little higher (the
    /// claim tick itself gets none: the choice of cover is still the arbitration's to make).
    pub fn hold_bonus(&self, now: Tick, t: &CoverTuning) -> f32 {
        if self.active() && now > self.claimed_at {
            t.hold_bonus
        } else {
            0.0
        }
    }

    /// Whether a search may run now.
    pub fn may_search(&self, now: Tick) -> bool {
        now >= self.retry_at
    }

    /// A search found nothing: wait before the next.
    pub fn search_failed(&mut self, now: Tick, t: &CoverTuning) {
        self.stats.searches_empty += 1;
        self.retry_at = Tick(now.0 + t.retry_ticks);
    }

    /// Takes a new spot.
    pub fn claim(&mut self, spot: CoverSpot, now: Tick, nav_version: u64) {
        self.spot = Some(spot);
        self.phase = CoverPhase::Moving;
        self.phase_since = now;
        self.claimed_at = now;
        self.best = (f32::MAX, now);
        self.last_check = now;
        self.version = nav_version;
        self.last_contact = now;
        self.stats.moves += 1;
        match spot.source {
            CoverSource::Baked => self.stats.baked += 1,
            CoverSource::Sampled => self.stats.sampled += 1,
            CoverSource::Obstacle => self.stats.obstacle += 1,
        }
        self.events.push(CoverEvent {
            tick: now,
            kind: CoverEventKind::Claim,
            spot,
        });
    }

    /// Gives the spot up.
    pub fn leave(&mut self, why: CoverEnd, now: Tick, t: &CoverTuning) {
        let Some(spot) = self.spot.take() else {
            self.phase = CoverPhase::None;
            return;
        };
        self.phase = CoverPhase::None;
        self.phase_since = now;
        match why {
            CoverEnd::Destroyed => self.stats.dropped_destroyed += 1,
            CoverEnd::Exposed => self.stats.dropped_exposed += 1,
            _ => {}
        }
        match why {
            CoverEnd::Destroyed | CoverEnd::Exposed | CoverEnd::Unreachable => {
                // Another spot may be searched for after a short pause.
                self.retry_at = Tick(now.0 + t.retry_ticks / 3);
            }
            CoverEnd::Superseded => {
                // Another intent out-scored cover: no new search for the full pause. Without it a spot was claimed
                // and given up again every tick while the fight out-scored cover (LIVE-TRAIN-5 MP_005: 20,399 claims,
                // 20,392 superseded, 3 arrivals).
                self.retry_at = Tick(now.0 + t.retry_ticks);
            }
            _ => {}
        }
        self.events.push(CoverEvent {
            tick: now,
            kind: CoverEventKind::Leave(why),
            spot,
        });
    }

    /// Forgets the spot without an event (the agent died; its counters stay).
    pub fn reset(&mut self) {
        self.spot = None;
        self.phase = CoverPhase::None;
    }

    /// Seeds the peek / hide rhythm once (a per-agent value; 0 keeps the current seed).
    pub fn ensure_seed(&mut self, seed: u64) {
        if self.seed == 0 {
            self.seed = seed | 1;
        }
    }

    /// Checks the held spot every `recheck_ticks`, and at once when the navigation data changed
    /// (`nav_version`); drops it if it no longer covers.
    pub fn validate(
        &mut self,
        nw: &dyn NavWorld,
        threat: Vec3,
        now: Tick,
        nav_version: u64,
        t: &CoverTuning,
    ) -> Option<CoverEnd> {
        let spot = self.spot?;
        let changed = nav_version != self.version;
        if !changed && now.0 < self.last_check.0 + t.recheck_ticks {
            return None;
        }
        self.last_check = now;
        self.version = nav_version;
        match check_spot(nw, &spot, threat, changed) {
            Ok(()) => None,
            Err(why) => {
                self.leave(why, now, t);
                Some(why)
            }
        }
    }

    /// Counts this tick's time (in cover or in the open, under fire or not); call every tick on foot.
    pub fn count(&mut self, v: &CoverView) {
        if self.phase.in_cover() {
            self.stats.in_cover_s += v.dt_s;
            if v.under_fire {
                self.stats.in_cover_fire_s += v.dt_s;
            }
        } else if v.under_fire {
            self.stats.open_fire_s += v.dt_s;
        }
    }

    /// One tick with cover chosen: run, hide, peek; leave when the fight is over or the spot held too long.
    pub fn tick(&mut self, v: &CoverView, t: &CoverTuning) -> CoverOrder {
        let Some(spot) = self.spot else {
            return CoverOrder::default();
        };
        if v.recently_hit || v.threat.is_some_and(|(_, seen)| seen) {
            self.last_contact = v.now;
        }
        let since = v.now.0.saturating_sub(self.phase_since.0);
        let hurt = v.health < t.resume_health;
        let d = plan_dist(v.pos, spot.pos);
        if self.phase == CoverPhase::Moving {
            if d <= t.arrive_m {
                self.phase = CoverPhase::Hidden;
                self.phase_since = v.now;
                self.stats.arrivals += 1;
                self.events.push(CoverEvent {
                    tick: v.now,
                    kind: CoverEventKind::Arrive,
                    spot,
                });
            } else {
                if d + 0.5 < self.best.0 {
                    self.best = (d, v.now);
                } else if v.now.0 >= self.best.1.0 + t.move_timeout_ticks {
                    self.leave(CoverEnd::Unreachable, v.now, t);
                    return CoverOrder::default();
                }
                return CoverOrder {
                    goal: Some(spot.pos),
                    allow_fire: true,
                    ..CoverOrder::default()
                };
            }
        }
        // At the spot: leave when done.
        let held = v.now.0.saturating_sub(self.claimed_at.0);
        let limit = if v.pressure {
            t.max_hold_ticks / 2
        } else {
            t.max_hold_ticks
        };
        if held >= limit && !v.reloading {
            let why = if v.pressure {
                CoverEnd::Pressure
            } else {
                CoverEnd::HeldTooLong
            };
            self.leave(why, v.now, t);
            return CoverOrder::default();
        }
        if !hurt
            && !v.reloading
            && v.now.0.saturating_sub(self.last_contact.0) >= t.quiet_leave_ticks
        {
            self.leave(CoverEnd::Quiet, v.now, t);
            return CoverOrder::default();
        }
        let may_peek = !v.reloading && v.health >= t.peek_health && v.threat.is_some();
        match self.phase {
            CoverPhase::Hidden => {
                if may_peek
                    && !v.recently_hit
                    && since >= spread(self.seed, self.cycle * 2, t.hide_ticks)
                {
                    self.phase = CoverPhase::Peeking;
                    self.phase_since = v.now;
                    self.stats.peeks += 1;
                    self.events.push(CoverEvent {
                        tick: v.now,
                        kind: CoverEventKind::Peek,
                        spot,
                    });
                }
            }
            CoverPhase::Peeking => {
                if !may_peek
                    || v.recently_hit
                    || since >= spread(self.seed, self.cycle * 2 + 1, t.peek_ticks)
                {
                    self.phase = CoverPhase::Hidden;
                    self.phase_since = v.now;
                    self.cycle += 1;
                }
            }
            CoverPhase::None | CoverPhase::Moving => {}
        }
        let hidden = self.phase == CoverPhase::Hidden;
        if hidden && v.reloading {
            self.stats.reload_in_cover_s += v.dt_s;
        }
        if hidden && hurt {
            self.stats.heal_in_cover_s += v.dt_s;
        }
        let at = if hidden {
            spot.pos
        } else {
            spot.peek.unwrap_or(spot.pos)
        };
        CoverOrder {
            goal: None,
            steer_to: (plan_dist(v.pos, at) > 0.3).then_some(at),
            // Half cover hides a crouched body; peeking over it stands up. Full cover hides a standing one.
            crouch: hidden && !spot.full,
            allow_fire: !hidden,
            heal: hidden && v.medic && v.health < t.medic_heal_health,
        }
    }
}

#[cfg(test)]
#[allow(clippy::expect_used)]
mod tests {
    use super::*;
    use nemesis_nav::{CostOverlay, NavCaps, NavPath};

    /// A flat world with one wall along y = 10 from x = -3 to 3 (height `wall_h`), optionally gone; sight is blocked
    /// by the wall below its height; raycasts stop at its south face (y = 9.6).
    #[derive(Debug)]
    struct WallWorld {
        wall_h: f32,
        gone: bool,
        baked: bool,
    }

    impl WallWorld {
        fn blocks(&self, a: Vec3, b: Vec3) -> bool {
            if self.gone || (a.y - 10.0) * (b.y - 10.0) >= 0.0 {
                return false;
            }
            let k = (10.0 - a.y) / (b.y - a.y);
            let x = a.x + (b.x - a.x) * k;
            let z = a.z + (b.z - a.z) * k;
            (-3.0..=3.0).contains(&x) && z < self.wall_h
        }
    }

    impl NavWorld for WallWorld {
        fn is_traversable(&self, _p: Vec3, _d: LocomotionDomain) -> bool {
            true
        }
        fn find_path(
            &self,
            _s: Vec3,
            _g: Vec3,
            _d: LocomotionDomain,
            _c: &dyn CostOverlay,
        ) -> Option<NavPath> {
            None
        }
        fn capabilities(&self) -> NavCaps {
            NavCaps {
                cover: self.baked,
                visibility: true,
                ..NavCaps::default()
            }
        }
        fn raycast(&self, from: Vec3, to: Vec3, _d: LocomotionDomain) -> Option<Vec3> {
            if self.gone || from.y >= 9.6 || to.y < 9.6 {
                return None;
            }
            let k = (9.6 - from.y) / (to.y - from.y);
            let x = from.x + (to.x - from.x) * k;
            (-3.2..=3.2).contains(&x).then(|| Vec3::new(x, 9.6, from.z))
        }
        fn visible(&self, from: Vec3, to: Vec3) -> Option<bool> {
            Some(!self.blocks(from, to))
        }
        fn cover(&self, q: &NavCoverQuery, out: &mut Vec<NavCover>) {
            if self.gone {
                return;
            }
            for x in [-2.0f32, 0.0, 2.0] {
                let pos = Vec3::new(x, 9.5, 0.0);
                if plan_dist(pos, q.center) > q.radius {
                    continue;
                }
                let full = self.wall_h >= 1.6;
                if q.full_only && !full {
                    continue;
                }
                if let Some(th) = q.threat {
                    let body = if full { 1.6 } else { 1.0 };
                    if !self.blocks(eye_of(th), pos + Vec3::new(0.0, 0.0, body)) {
                        continue;
                    }
                }
                out.push(NavCover {
                    pos,
                    dir: Vec3::new(0.0, 1.0, 0.0),
                    height: self.wall_h,
                    full,
                    destructible: x > 1.0,
                    exposure: 0,
                });
            }
        }
    }

    const THREAT: Vec3 = Vec3::new(0.0, 30.0, 0.0);

    #[test]
    fn baked_cover_is_found_facing_the_threat_and_spots_held_are_skipped() {
        let w = WallWorld {
            wall_h: 1.2,
            gone: false,
            baked: true,
        };
        let t = CoverTuning::default();
        let me = Vec3::new(0.5, 2.0, 0.0);
        let s = search_cover(&w, me, THREAT, &t, false, &|_| false).expect("cover");
        assert_eq!(s.source, CoverSource::Baked);
        assert!(!s.full && s.pos.x == 0.0, "{s:?}");
        assert!(s.face.y > 0.9);
        // The middle spot is held: the next best (static, not the destructible one at x 2).
        let taken = |p: Vec3| plan_dist(p, Vec3::new(0.0, 9.5, 0.0)) < 2.0;
        let s = search_cover(&w, me, THREAT, &t, false, &taken).expect("cover");
        assert_eq!(s.pos.x, -2.0, "{s:?}");
    }

    #[test]
    fn the_fallback_samples_cover_where_nothing_is_baked() {
        let t = CoverTuning::default();
        let me = Vec3::new(0.0, 4.0, 0.0);
        let half = WallWorld {
            wall_h: 1.2,
            gone: false,
            baked: false,
        };
        let s = search_cover(&half, me, THREAT, &t, false, &|_| false).expect("sampled cover");
        assert_eq!(s.source, CoverSource::Sampled);
        assert!(!s.full && (s.pos.y - 9.15).abs() < 0.2, "{s:?}");
        let full = WallWorld {
            wall_h: 2.5,
            gone: false,
            baked: false,
        };
        // Hiding: the nearest full cover. Fighting: full cover with a step out past either end of the wall to fire from.
        let s = search_cover(&full, me, THREAT, &t, true, &|_| false).expect("sampled cover");
        assert!(s.full && s.pos.x.abs() < 0.1, "{s:?}");
        let s = search_cover(&full, me, THREAT, &t, false, &|_| false).expect("sampled cover");
        let peek = s.peek.expect("a peek point beside full cover");
        assert!(s.full && peek.x.abs() > 3.0, "{s:?}");
        // No wall, no cover.
        let open = WallWorld {
            wall_h: 1.2,
            gone: true,
            baked: false,
        };
        assert!(search_cover(&open, me, THREAT, &t, false, &|_| false).is_none());
    }

    fn view(now: u64, pos: Vec3) -> CoverView {
        CoverView {
            now: Tick(now),
            dt_s: 1.0 / 30.0,
            pos,
            threat: Some((THREAT, true)),
            health: 1.0,
            recently_hit: false,
            under_fire: true,
            reloading: false,
            pressure: false,
            medic: false,
        }
    }

    #[test]
    fn run_hide_peek_reload_and_leave_when_quiet() {
        let w = WallWorld {
            wall_h: 1.2,
            gone: false,
            baked: true,
        };
        let t = CoverTuning::default();
        let spot = search_cover(&w, Vec3::new(0.0, 2.0, 0.0), THREAT, &t, false, &|_| false)
            .expect("cover");
        let mut c = CoverState::new(7);
        c.claim(spot, Tick(0), 0);
        let o = c.tick(&view(1, Vec3::new(0.0, 2.0, 0.0)), &t);
        assert_eq!(o.goal, Some(spot.pos));
        assert!(o.allow_fire && !o.crouch);
        // Arrived: hidden, crouched behind half cover, holding fire.
        let o = c.tick(&view(2, spot.pos), &t);
        assert_eq!(c.phase, CoverPhase::Hidden);
        assert!(o.crouch && !o.allow_fire && o.goal.is_none());
        // Peeks come and go; never while reloading.
        let mut peeks = 0;
        let mut reload_peek = false;
        for n in 3..400u64 {
            let mut v = view(n, spot.pos);
            v.reloading = (200..260).contains(&n);
            let o = c.tick(&v, &t);
            if c.phase == CoverPhase::Peeking {
                peeks += 1;
                assert!(o.allow_fire && !o.crouch);
                reload_peek |= v.reloading;
            }
        }
        assert!(peeks > 30 && c.stats.peeks >= 3, "{:?}", c.stats);
        assert!(!reload_peek);
        assert!(c.stats.reload_in_cover_s > 0.0);
        // The threat out of sight and no hits: leave after the quiet time.
        let mut left = None;
        for n in 400..700u64 {
            let mut v = view(n, spot.pos);
            v.threat = Some((THREAT, false));
            v.under_fire = false;
            let _ = c.tick(&v, &t);
            if !c.active() {
                left = Some(n);
                break;
            }
        }
        // The last sighting was at tick 399.
        assert_eq!(left, Some(399 + t.quiet_leave_ticks), "{left:?}");
        let ev = c.take_events();
        assert!(matches!(
            ev.last().map(|e| e.kind),
            Some(CoverEventKind::Leave(CoverEnd::Quiet))
        ));
        assert_eq!(ev[0].kind, CoverEventKind::Claim);
        assert_eq!(ev[1].kind, CoverEventKind::Arrive);
    }

    /// FIX-T5-BOTS (LIVE-TRAIN-5 MP_005: 20,399 claims, 20,392 superseded, 3 arrivals): the manager's loop with the
    /// fight out-scoring cover every tick claims a spot, gives it up as superseded, and must not claim again before
    /// the retry pause; a spot the agent chose keeps the hold bonus on the run, not only at the spot.
    #[test]
    fn a_superseded_spot_waits_the_retry_and_a_chosen_run_keeps_the_hold_bonus() {
        let w = WallWorld {
            wall_h: 1.2,
            gone: false,
            baked: true,
        };
        let t = CoverTuning::default();
        let spot = search_cover(&w, Vec3::new(0.0, 4.0, 0.0), THREAT, &t, false, &|_| false)
            .expect("cover");
        // Engage always wins: as combat.rs does, claim when a search may run, then give the spot up.
        let mut c = CoverState::new(7);
        let mut claims = 0;
        for n in 0..300u64 {
            let now = Tick(n);
            if !c.active() && c.may_search(now) {
                c.claim(spot, now, 0);
                claims += 1;
                assert_eq!(c.hold_bonus(now, &t), 0.0, "the claim tick earns no bonus");
            }
            if c.active() {
                c.leave(CoverEnd::Superseded, now, &t);
            }
        }
        let most = 300 / t.retry_ticks + 1;
        assert!(
            claims <= most,
            "{claims} claims in 300 ticks (at most {most})"
        );
        // Chosen: the run keeps the bonus from the next tick, before the spot is reached.
        let mut c = CoverState::new(7);
        c.claim(spot, Tick(10), 0);
        assert_eq!(c.phase, CoverPhase::Moving);
        assert_eq!(c.hold_bonus(Tick(10), &t), 0.0);
        assert_eq!(c.hold_bonus(Tick(11), &t), t.hold_bonus);
        c.leave(CoverEnd::Recovered, Tick(12), &t);
        assert_eq!(c.hold_bonus(Tick(13), &t), 0.0, "no spot, no bonus");
    }

    #[test]
    fn pressure_halves_the_hold_and_full_cover_peeks_sideways() {
        let w = WallWorld {
            wall_h: 2.5,
            gone: false,
            baked: true,
        };
        let t = CoverTuning::default();
        let spot = search_cover(&w, Vec3::new(0.0, 2.0, 0.0), THREAT, &t, false, &|_| false)
            .expect("cover");
        assert!(spot.full && spot.peek.is_some(), "{spot:?}");
        let mut c = CoverState::new(3);
        c.claim(spot, Tick(0), 0);
        let mut stepped_out = false;
        let mut left = None;
        for n in 1..2000u64 {
            let mut v = view(n, spot.pos);
            v.pressure = true;
            let o = c.tick(&v, &t);
            assert!(!o.crouch, "full cover: stand");
            stepped_out |= c.phase == CoverPhase::Peeking && o.steer_to == spot.peek;
            if !c.active() {
                left = Some(n);
                break;
            }
        }
        assert!(stepped_out);
        assert_eq!(left, Some(t.max_hold_ticks / 2));
        assert!(matches!(
            c.take_events().last().map(|e| e.kind),
            Some(CoverEventKind::Leave(CoverEnd::Pressure))
        ));
    }

    #[test]
    fn a_spot_whose_wall_breaks_is_dropped_as_destroyed() {
        let t = CoverTuning::default();
        for baked in [true, false] {
            let mut w = WallWorld {
                wall_h: 1.2,
                gone: false,
                baked,
            };
            let spot = search_cover(&w, Vec3::new(0.0, 4.0, 0.0), THREAT, &t, false, &|_| false)
                .expect("cover");
            let mut c = CoverState::new(1);
            c.claim(spot, Tick(0), 5);
            assert_eq!(c.validate(&w, THREAT, Tick(20), 5, &t), None);
            // The threat walks round the wall's end: exposed.
            let mut c2 = c.clone();
            assert_eq!(
                c2.validate(&w, Vec3::new(12.0, 2.0, 0.0), Tick(40), 5, &t),
                Some(CoverEnd::Exposed)
            );
            // The wall breaks (the backend's version moves): destroyed, checked at once.
            w.gone = true;
            assert_eq!(
                c.validate(&w, THREAT, Tick(21), 6, &t),
                Some(CoverEnd::Destroyed),
                "baked {baked}"
            );
            assert!(!c.active());
            assert_eq!(c.stats.dropped_destroyed, 1);
        }
    }
}
