//! Moving like a player (round BOT-22): strafing in a fight, stopping to shoot, stance by range and by
//! suppression, sprinting between cover and on long walks, backing off when hurt, and a move direction that turns
//! like a stick, not a snap.
//!
//! Every number here is Nemesis tuning, not DICE data. Each bot draws its own share of strafing and the length of
//! its strafe legs from its seed, so a squad does not dance in step. Nothing here reads anything a player could not
//! know: the threat is the bot's own contact, and the only world query is whether the ground beside it is walkable.

use nemesis_core::{DeterministicRng, RngDomain};
use nemesis_proto::fmath::DetMath;
use nemesis_proto::{Vec3, WorldSeed};

/// The posture a bot asks for (`prone` only where the host's game has it: BFBC2, BFBC1 and BF1943 do not).
#[derive(Copy, Clone, Eq, PartialEq, Default, Debug)]
pub enum MovePosture {
    #[default]
    Stand,
    Crouch,
    Prone,
}

/// Tunings (Nemesis's own, round BOT-22).
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct MoveTuning {
    /// A visible threat nearer than this is fought with strafes and stops; farther, the bot advances as before.
    pub strafe_max_m: f32,
    /// Beyond this a strafe leg also closes in (the path's direction blended with the side step).
    pub advance_beyond_m: f32,
    /// Strafe speed (metres per second).
    pub strafe_speed: f32,
    /// Shortest and longest leg of one strafe or stop (seconds).
    pub segment_min_s: f32,
    pub segment_max_s: f32,
    /// How far beside the bot the ground must be walkable before it strafes there (metres).
    pub probe_m: f32,
    /// The move direction turns at most this fast on foot (radians per second): a stick, not a snap.
    pub heading_rate: f32,
    /// A walk at least this long with nothing in sight is sprinted (metres).
    pub sprint_min_m: f32,
    /// A cover spot at least this far away is sprinted to (metres).
    pub sprint_cover_m: f32,
    /// No sprinting below this health share.
    pub sprint_min_health: f32,
    /// Standing still and shooting at least this far, a bot crouches (metres).
    pub crouch_fire_m: f32,
    /// Standing still under at least this suppression, a bot crouches.
    pub crouch_suppression: f32,
    /// A posture the bot chose itself is held at least this long (seconds) before it changes it again.
    pub stance_hold_s: f32,
    /// Below this health share with a threat in sight and no cover taken, a bot backs off.
    pub backoff_health: f32,
    /// The host's game has a prone stance.
    pub allow_prone: bool,
    /// Standing still under at least this suppression, a bot goes prone (only with `allow_prone`).
    pub prone_suppression: f32,
}

impl Default for MoveTuning {
    fn default() -> Self {
        Self {
            strafe_max_m: 45.0,
            advance_beyond_m: 15.0,
            strafe_speed: 2.5,
            segment_min_s: 0.5,
            segment_max_s: 1.6,
            probe_m: 1.5,
            heading_rate: 9.0,
            sprint_min_m: 15.0,
            sprint_cover_m: 5.0,
            sprint_min_health: 0.3,
            crouch_fire_m: 20.0,
            crouch_suppression: 0.45,
            stance_hold_s: 0.6,
            backoff_health: 0.35,
            allow_prone: false,
            prone_suppression: 0.75,
        }
    }
}

/// One leg of fight movement.
#[derive(Copy, Clone, Eq, PartialEq, Default, Debug)]
pub enum MoveSegment {
    #[default]
    Hold,
    Left,
    Right,
}

/// Counters for the host's log (ticks unless named otherwise).
#[derive(Copy, Clone, Default, PartialEq, Eq, Debug)]
pub struct MoveStats {
    pub strafe_ticks: u32,
    pub hold_ticks: u32,
    pub side_changes: u32,
    pub sprint_ticks: u32,
    pub backoff_ticks: u32,
    pub crouch_ticks: u32,
    pub prone_ticks: u32,
    pub stance_changes: u32,
    /// Ticks the move direction was turned less than asked (the heading limit acted).
    pub heading_limited: u32,
}

/// What a fighting bot sees of its fight this tick.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct FightView {
    pub pos: Vec3,
    /// Where the bot believes its threat is.
    pub threat: Vec3,
    /// The direction its route asks for this tick (zero: none).
    pub path_dir: Vec3,
    pub now_s: f32,
    pub health: f32,
}

/// One bot's movement style and state.
#[derive(Clone, Debug)]
pub struct MoveStyle {
    rng: Option<DeterministicRng>,
    /// Share of fight time spent strafing (the rest stopped to shoot), drawn per bot.
    strafe_share: f32,
    segment: MoveSegment,
    side: f32,
    segment_until_s: f32,
    heading: Option<Vec3>,
    posture: MovePosture,
    posture_since_s: f32,
    pub stats: MoveStats,
}

impl Default for MoveStyle {
    fn default() -> Self {
        Self {
            rng: None,
            strafe_share: 0.6,
            segment: MoveSegment::Hold,
            side: 1.0,
            segment_until_s: 0.0,
            heading: None,
            posture: MovePosture::Stand,
            posture_since_s: f32::NEG_INFINITY,
            stats: MoveStats::default(),
        }
    }
}

fn flat(v: Vec3) -> Vec3 {
    Vec3::new(v.x, v.y, 0.0)
}

impl MoveStyle {
    /// Seeds the bot's own stream once (its traits and every later draw).
    pub fn ensure_seed(&mut self, seed: u64) {
        if self.rng.is_none() {
            let mut r = DeterministicRng::from_stream(WorldSeed(0xB022), RngDomain::Agent, seed);
            self.strafe_share = r.range_f32(0.4, 0.8);
            self.side = if r.next_f32() < 0.5 { 1.0 } else { -1.0 };
            self.rng = Some(r);
        }
    }

    /// This bot's share of strafing in a fight.
    #[must_use]
    pub const fn strafe_share(&self) -> f32 {
        self.strafe_share
    }

    /// The current fight segment.
    #[must_use]
    pub const fn segment(&self) -> MoveSegment {
        self.segment
    }

    fn draw(&mut self, lo: f32, hi: f32) -> f32 {
        match self.rng.as_mut() {
            Some(r) => r.range_f32(lo, hi),
            None => 0.5 * (lo + hi),
        }
    }

    /// Fight movement for a visible threat within `strafe_max_m`: the direction and speed to move, or `None` to
    /// leave the route's own movement (threat too far). `walkable` says whether a point beside the bot can be
    /// walked to.
    pub fn fight(
        &mut self,
        v: &FightView,
        t: &MoveTuning,
        walkable: &dyn Fn(Vec3) -> bool,
    ) -> Option<(Vec3, f32)> {
        let to = flat(v.threat - v.pos);
        let dist = to.length();
        if dist > t.strafe_max_m || dist < 1e-3 {
            return None;
        }
        let to = to.scale(1.0 / dist);
        let lateral = Vec3::new(-to.y, to.x, 0.0);
        let path = flat(v.path_dir).normalize_or_zero();
        // Hurt with a threat in sight: back away from it, stepping aside.
        if v.health < t.backoff_health {
            let back = (to.scale(-1.0) + lateral.scale(0.4 * self.side)).normalize_or_zero();
            let dir = if walkable(v.pos + back.scale(t.probe_m)) {
                back
            } else if walkable(v.pos + lateral.scale(t.probe_m * self.side)) {
                lateral.scale(self.side)
            } else {
                Vec3::ZERO
            };
            self.stats.backoff_ticks = self.stats.backoff_ticks.saturating_add(1);
            return Some((dir, if dir.length_sq() > 0.0 { 3.0 } else { 0.0 }));
        }
        if v.now_s >= self.segment_until_s {
            let r = self.draw(0.0, 1.0);
            let next = if r < self.strafe_share {
                // Change sides more often than not, as a player jinks.
                if self.draw(0.0, 1.0) < 0.7 {
                    self.side = -self.side;
                }
                if self.side > 0.0 {
                    MoveSegment::Left
                } else {
                    MoveSegment::Right
                }
            } else {
                MoveSegment::Hold
            };
            if next != self.segment
                && next != MoveSegment::Hold
                && self.segment != MoveSegment::Hold
            {
                self.stats.side_changes = self.stats.side_changes.saturating_add(1);
            }
            self.segment = next;
            self.segment_until_s = v.now_s + self.draw(t.segment_min_s, t.segment_max_s);
        }
        if self.segment == MoveSegment::Hold {
            self.stats.hold_ticks = self.stats.hold_ticks.saturating_add(1);
            return Some((Vec3::ZERO, 0.0));
        }
        let mut side = if self.segment == MoveSegment::Left {
            1.0
        } else {
            -1.0
        };
        if !walkable(v.pos + lateral.scale(t.probe_m * side)) {
            side = -side;
            if !walkable(v.pos + lateral.scale(t.probe_m * side)) {
                self.segment = MoveSegment::Hold;
                self.stats.hold_ticks = self.stats.hold_ticks.saturating_add(1);
                return Some((Vec3::ZERO, 0.0));
            }
            self.segment = if side > 0.0 {
                MoveSegment::Left
            } else {
                MoveSegment::Right
            };
            self.side = side;
        }
        let step = lateral.scale(side);
        let dir = if dist > t.advance_beyond_m && path.length_sq() > 0.0 {
            (path.scale(0.7) + step.scale(0.7)).normalize_or_zero()
        } else {
            step
        };
        self.stats.strafe_ticks = self.stats.strafe_ticks.saturating_add(1);
        Some((dir, t.strafe_speed))
    }

    /// Leaves the fight: the next fight starts with a fresh segment.
    pub fn end_fight(&mut self) {
        self.segment = MoveSegment::Hold;
        self.segment_until_s = 0.0;
    }

    /// The posture to hold this tick. `wanted` is what the situation asks for; `forced` is an order from the cover
    /// state machine or a hold (followed at once). Otherwise a posture the bot picked itself is kept for at least
    /// `stance_hold_s`, so it does not bob.
    pub fn posture(
        &mut self,
        wanted: MovePosture,
        forced: bool,
        now_s: f32,
        t: &MoveTuning,
    ) -> MovePosture {
        let wanted = if wanted == MovePosture::Prone && !t.allow_prone {
            MovePosture::Crouch
        } else {
            wanted
        };
        if wanted != self.posture && (forced || now_s - self.posture_since_s >= t.stance_hold_s) {
            self.posture = wanted;
            self.posture_since_s = now_s;
            self.stats.stance_changes = self.stats.stance_changes.saturating_add(1);
        }
        match self.posture {
            MovePosture::Crouch => {
                self.stats.crouch_ticks = self.stats.crouch_ticks.saturating_add(1)
            }
            MovePosture::Prone => self.stats.prone_ticks = self.stats.prone_ticks.saturating_add(1),
            MovePosture::Stand => {}
        }
        self.posture
    }

    /// The posture held now.
    #[must_use]
    pub const fn current_posture(&self) -> MovePosture {
        self.posture
    }

    /// Turns the move direction toward `dir` at most `heading_rate * dt` (flat; height kept). A zero direction
    /// passes through and forgets the heading; so does a bot that was not moving, which may start any way.
    pub fn smooth(&mut self, dir: Vec3, dt_s: f32, t: &MoveTuning) -> Vec3 {
        let want = flat(dir).normalize_or_zero();
        if want.length_sq() < 1e-6 {
            self.heading = None;
            return dir;
        }
        let Some(h) = self.heading else {
            self.heading = Some(want);
            return dir;
        };
        let (hy, wy) = (h.y.det_atan2(h.x), want.y.det_atan2(want.x));
        let mut d = wy - hy;
        while d > core::f32::consts::PI {
            d -= core::f32::consts::TAU;
        }
        while d < -core::f32::consts::PI {
            d += core::f32::consts::TAU;
        }
        let max = t.heading_rate * dt_s.max(1e-4);
        let out_yaw = if d.abs() > max {
            self.stats.heading_limited = self.stats.heading_limited.saturating_add(1);
            hy + d.signum() * max
        } else {
            wy
        };
        let out = Vec3::new(out_yaw.det_cos(), out_yaw.det_sin(), 0.0);
        self.heading = Some(out);
        let len = flat(dir).length();
        Vec3::new(out.x * len, out.y * len, dir.z)
    }

    /// Forgets the heading (a seat, a stuck escape, an objective use: the next move starts fresh).
    pub fn reset_heading(&mut self) {
        self.heading = None;
    }

    /// Counts a sprinted tick.
    pub fn note_sprint(&mut self) {
        self.stats.sprint_ticks = self.stats.sprint_ticks.saturating_add(1);
    }
}

/// Whether a bot on foot sprints this tick (round BOT-22): to a cover spot at least `sprint_cover_m` away, or on a
/// walk of at least `sprint_min_m` with nothing in sight; never when hurt, reloading, firing or aiming down the
/// sights.
#[allow(clippy::too_many_arguments)]
#[must_use]
pub fn wants_sprint(
    t: &MoveTuning,
    to_cover_m: Option<f32>,
    walk_left_m: Option<f32>,
    threat_in_sight: bool,
    health: f32,
    reloading: bool,
    firing: bool,
    zoom: bool,
) -> bool {
    if health < t.sprint_min_health || reloading || firing || zoom {
        return false;
    }
    if to_cover_m.is_some_and(|d| d >= t.sprint_cover_m) {
        return true;
    }
    !threat_in_sight && walk_left_m.is_some_and(|d| d >= t.sprint_min_m)
}

/// The posture a bot on foot wants (round BOT-22): crouched when standing still and shooting at range or under
/// suppression, prone under heavy suppression where the game has it; standing to move.
#[must_use]
pub fn wanted_posture(
    t: &MoveTuning,
    moving: bool,
    threat_in_sight_m: Option<f32>,
    suppression: f32,
) -> MovePosture {
    if moving {
        return MovePosture::Stand;
    }
    if t.allow_prone && suppression >= t.prone_suppression {
        return MovePosture::Prone;
    }
    if suppression >= t.crouch_suppression
        || threat_in_sight_m.is_some_and(|d| d >= t.crouch_fire_m)
    {
        return MovePosture::Crouch;
    }
    MovePosture::Stand
}

#[cfg(test)]
#[allow(clippy::unwrap_used)]
mod tests {
    use super::*;

    fn view(now_s: f32, health: f32) -> FightView {
        FightView {
            pos: Vec3::ZERO,
            threat: Vec3::new(20.0, 0.0, 0.0),
            path_dir: Vec3::ZERO,
            now_s,
            health,
        }
    }

    #[test]
    fn a_fight_mixes_strafes_and_stops_on_both_sides() {
        let t = MoveTuning::default();
        let mut m = MoveStyle::default();
        m.ensure_seed(7);
        let (mut left, mut right, mut hold) = (0, 0, 0);
        for i in 0..900 {
            let (d, _) = m.fight(&view(i as f32 / 30.0, 1.0), &t, &|_| true).unwrap();
            if d.length_sq() < 1e-6 {
                hold += 1;
            } else {
                assert!(
                    d.x.abs() < 1e-3,
                    "close in, a strafe is square to the threat: {d:?}"
                );
                if d.y > 0.0 { left += 1 } else { right += 1 }
            }
        }
        assert!(
            left > 60 && right > 60 && hold > 60,
            "{left} {right} {hold}"
        );
        assert!(m.stats.side_changes >= 3);
    }

    #[test]
    fn blocked_ground_turns_the_strafe_or_stops_it() {
        let t = MoveTuning::default();
        let mut m = MoveStyle::default();
        m.ensure_seed(3);
        for i in 0..300 {
            if let Some((d, _)) = m.fight(&view(i as f32 / 30.0, 1.0), &t, &|p: Vec3| p.y <= 0.0) {
                assert!(d.y <= 1e-6, "never steps onto unwalkable ground: {d:?}");
            }
        }
        let mut walled = MoveStyle::default();
        walled.ensure_seed(3);
        for i in 0..300 {
            let (d, _) = walled
                .fight(&view(i as f32 / 30.0, 1.0), &t, &|_| false)
                .unwrap();
            assert!(d.length_sq() < 1e-6);
        }
    }

    #[test]
    fn a_hurt_bot_backs_off_and_a_far_threat_is_left_to_the_route() {
        let t = MoveTuning::default();
        let mut m = MoveStyle::default();
        m.ensure_seed(1);
        let (d, s) = m.fight(&view(0.0, 0.2), &t, &|_| true).unwrap();
        assert!(d.x < -0.5 && s > 0.0, "{d:?}");
        let far = FightView {
            threat: Vec3::new(80.0, 0.0, 0.0),
            ..view(0.0, 1.0)
        };
        assert!(m.fight(&far, &t, &|_| true).is_none());
    }

    #[test]
    fn the_heading_turns_like_a_stick() {
        let t = MoveTuning::default();
        let mut m = MoveStyle::default();
        let dt = 1.0 / 30.0;
        assert_eq!(
            m.smooth(Vec3::new(1.0, 0.0, 0.0), dt, &t),
            Vec3::new(1.0, 0.0, 0.0)
        );
        // A reversal is turned through, not snapped.
        let d = m.smooth(Vec3::new(-1.0, 0.0, 0.0), dt, &t);
        let turned = d.y.det_atan2(d.x).abs();
        assert!((turned - t.heading_rate * dt).abs() < 1e-3, "{d:?}");
        let mut n = 1;
        loop {
            let d = m.smooth(Vec3::new(-1.0, 0.0, 0.0), dt, &t);
            n += 1;
            if d.x < -0.999 {
                break;
            }
            assert!(n < 30);
        }
        // pi / (9 rad/s) = 0.35 s = 11 ticks
        assert!((10..=13).contains(&n), "{n}");
        assert!(m.stats.heading_limited >= 9);
    }

    #[test]
    fn postures_hold_and_prone_needs_the_game() {
        let t = MoveTuning::default();
        let mut m = MoveStyle::default();
        assert_eq!(
            m.posture(MovePosture::Crouch, false, 0.0, &t),
            MovePosture::Crouch
        );
        // chosen 0.1 s ago: kept
        assert_eq!(
            m.posture(MovePosture::Stand, false, 0.1, &t),
            MovePosture::Crouch
        );
        // forced (cover): at once
        assert_eq!(
            m.posture(MovePosture::Stand, true, 0.2, &t),
            MovePosture::Stand
        );
        assert_eq!(
            m.posture(MovePosture::Prone, false, 1.0, &t),
            MovePosture::Crouch
        );
        let prone = MoveTuning {
            allow_prone: true,
            ..t
        };
        assert_eq!(
            m.posture(MovePosture::Prone, false, 2.0, &prone),
            MovePosture::Prone
        );
        assert_eq!(
            wanted_posture(&t, true, Some(40.0), 1.0),
            MovePosture::Stand
        );
        assert_eq!(
            wanted_posture(&t, false, Some(40.0), 0.0),
            MovePosture::Crouch
        );
        assert_eq!(
            wanted_posture(&t, false, Some(10.0), 0.0),
            MovePosture::Stand
        );
        assert_eq!(wanted_posture(&t, false, None, 0.5), MovePosture::Crouch);
        assert_eq!(wanted_posture(&prone, false, None, 0.9), MovePosture::Prone);
    }

    #[test]
    fn sprints_only_when_it_is_safe_to() {
        let t = MoveTuning::default();
        assert!(wants_sprint(
            &t,
            None,
            Some(40.0),
            false,
            1.0,
            false,
            false,
            false
        ));
        assert!(!wants_sprint(
            &t,
            None,
            Some(40.0),
            true,
            1.0,
            false,
            false,
            false
        ));
        assert!(wants_sprint(
            &t,
            Some(12.0),
            None,
            true,
            1.0,
            false,
            false,
            false
        ));
        assert!(!wants_sprint(
            &t,
            Some(3.0),
            None,
            true,
            1.0,
            false,
            false,
            false
        ));
        assert!(!wants_sprint(
            &t,
            None,
            Some(40.0),
            false,
            0.2,
            false,
            false,
            false
        ));
        assert!(!wants_sprint(
            &t,
            Some(12.0),
            None,
            true,
            1.0,
            true,
            false,
            false
        ));
        assert!(!wants_sprint(
            &t,
            Some(12.0),
            None,
            true,
            1.0,
            false,
            true,
            false
        ));
    }

    #[test]
    fn bots_differ_in_their_strafing() {
        let shares: Vec<f32> = (0..16)
            .map(|s| {
                let mut m = MoveStyle::default();
                m.ensure_seed(s);
                m.strafe_share()
            })
            .collect();
        let lo = shares.iter().copied().fold(f32::INFINITY, f32::min);
        let hi = shares.iter().copied().fold(f32::NEG_INFINITY, f32::max);
        assert!(hi - lo > 0.2 && lo >= 0.4 && hi <= 0.8, "{lo} {hi}");
    }
}
