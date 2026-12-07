//! Objectives used by holding the interact input (round BOT-08 / BOT-12): Rush's M-COMs and BFBC1's Gold Rush
//! crates are armed by an attacker and defused by a defender who stands next to them, faces them and holds the
//! input for the objective's hold time.
//!
//! The host lists the use points in play ([`UsePoint`]: where, which team may use it, how long to hold), each read
//! from what every player's HUD shows (an M-COM in play is marked for both teams, a planted charge blinks). One bot
//! per point claims it ([`UseBoard`]): the nearest bot of the right team whose squad is sent there (or who is close
//! by), the rest of its squad covers it. A claim lapses when its bot stops asking for it (dead, in a fight, in a
//! vehicle) and is given up after [`UseTuning::claim_timeout_s`] (the bot is barred from that point for a while),
//! so a bot that cannot reach it does not block its team.
//!
//! Deterministic: candidates break ties by agent id and zone id.

use std::collections::BTreeMap;

use nemesis_proto::{AgentId, FactionId, Vec3, ZoneId};

/// What using a point does.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub enum UseKind {
    /// Plant a charge (attackers).
    Arm,
    /// Defuse a planted charge (defenders).
    Defuse,
}

/// One point a bot can use.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct UsePoint {
    /// The objective it belongs to.
    pub zone: ZoneId,
    pub position: Vec3,
    /// The only team whose soldiers can use it.
    pub team: FactionId,
    pub kind: UseKind,
    /// Seconds the input must be held.
    pub hold_s: f32,
}

/// Use settings (metres and seconds).
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct UseTuning {
    /// Within this flat distance the bot stops and holds the input (DICE's use radius is 2 m from the soldier).
    pub use_radius_m: f32,
    /// A bot that has not got within `use_radius_m` but stands within this for `settle_s` uses it from there.
    pub near_m: f32,
    pub settle_s: f32,
    /// A bot whose objective is within this of the point, or that stands this close, may claim it.
    pub link_m: f32,
    /// Bots farther than this never claim.
    pub max_claim_m: f32,
    /// A claim not asked for this long lapses.
    pub lapse_s: f32,
    /// A claim not finished after this long is given up.
    pub claim_timeout_s: f32,
    /// A bot that gave a point up may not claim it again for this long.
    pub barred_s: f32,
    /// A visible enemy closer than this is fought first.
    pub threat_close_m: f32,
}

impl Default for UseTuning {
    fn default() -> Self {
        Self {
            use_radius_m: 1.3,
            near_m: 2.0,
            settle_s: 3.0,
            link_m: 30.0,
            max_claim_m: 90.0,
            lapse_s: 2.0,
            claim_timeout_s: 45.0,
            barred_s: 30.0,
            threat_close_m: 15.0,
        }
    }
}

/// The bot asking.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct UseSeeker {
    pub agent: AgentId,
    pub faction: FactionId,
    pub pos: Vec3,
    /// Where its squad's order (or its own objective) sends it.
    pub objective: Option<Vec3>,
    /// On foot and alive (a seated or dead bot never uses a point).
    pub on_foot: bool,
    /// A visible enemy within [`UseTuning::threat_close_m`].
    pub close_threat: bool,
}

/// What the bot does about its point this tick.
#[derive(Copy, Clone, PartialEq, Debug)]
pub enum UseStep {
    /// Walk to the point.
    Approach(Vec3),
    /// Stand still, face `toward` (a flat direction) and hold the interact input.
    Use { zone: ZoneId, toward: Vec3 },
}

#[derive(Copy, Clone, PartialEq, Debug)]
struct Claim {
    agent: AgentId,
    kind: UseKind,
    since_s: f32,
    last_s: f32,
    near_since: Option<f32>,
    using: bool,
}

/// Counters for logs and tests.
#[derive(Copy, Clone, Default, PartialEq, Eq, Debug)]
pub struct UseStats {
    pub claims: u32,
    pub uses_started: u32,
    pub timeouts: u32,
}

/// The level's use points and who is on each.
#[derive(Clone, Debug, Default)]
pub struct UseBoard {
    points: Vec<UsePoint>,
    claims: BTreeMap<ZoneId, Claim>,
    barred: BTreeMap<(AgentId, ZoneId), f32>,
    pub stats: UseStats,
    pub tuning: UseTuning,
}

fn flat(a: Vec3, b: Vec3) -> f32 {
    Vec3::new(a.x - b.x, a.y - b.y, 0.0).length()
}

impl UseBoard {
    pub fn new() -> Self {
        Self::default()
    }

    /// The points in play now (the host's latest read). A claim on a point that left, or whose use changed (armed
    /// -> defuse), is dropped.
    pub fn set_points(&mut self, points: &[UsePoint]) {
        self.points = points.to_vec();
        self.points.sort_by_key(|p| p.zone);
        let pts = &self.points;
        self.claims
            .retain(|z, c| pts.iter().any(|p| p.zone == *z && p.kind == c.kind));
    }

    pub fn points(&self) -> &[UsePoint] {
        &self.points
    }

    /// The agent holding the claim on `zone`.
    pub fn claimant(&self, zone: ZoneId) -> Option<AgentId> {
        self.claims.get(&zone).map(|c| c.agent)
    }

    fn expire(&mut self, now_s: f32) {
        let t = self.tuning;
        let mut timed_out = Vec::new();
        self.claims.retain(|z, c| {
            if now_s - c.since_s > t.claim_timeout_s {
                timed_out.push((c.agent, *z));
                return false;
            }
            now_s - c.last_s <= t.lapse_s
        });
        for k in timed_out {
            self.stats.timeouts += 1;
            self.barred.insert(k, now_s + t.barred_s);
        }
        self.barred.retain(|_, until| *until > now_s);
    }

    /// One tick for one bot: its step on a point it holds or may claim, else `None` (it plays on as before).
    pub fn step(&mut self, s: &UseSeeker, now_s: f32) -> Option<UseStep> {
        self.expire(now_s);
        if !s.on_foot || s.close_threat {
            return None;
        }
        let t = self.tuning;
        let mine = self
            .claims
            .iter()
            .find(|(_, c)| c.agent == s.agent)
            .map(|(z, _)| *z);
        let zone = match mine {
            Some(z) => z,
            None => {
                let pick = self
                    .points
                    .iter()
                    .filter(|p| p.team == s.faction)
                    .filter(|p| !self.claims.contains_key(&p.zone))
                    .filter(|p| !self.barred.contains_key(&(s.agent, p.zone)))
                    .map(|p| (p, flat(s.pos, p.position)))
                    .filter(|(p, d)| {
                        *d <= t.max_claim_m
                            && (*d <= t.link_m
                                || s.objective.is_some_and(|o| flat(o, p.position) <= t.link_m))
                    })
                    .min_by(|a, b| a.1.total_cmp(&b.1).then_with(|| a.0.zone.cmp(&b.0.zone)))
                    .map(|(p, _)| (p.zone, p.kind))?;
                self.claims.insert(
                    pick.0,
                    Claim {
                        agent: s.agent,
                        kind: pick.1,
                        since_s: now_s,
                        last_s: now_s,
                        near_since: None,
                        using: false,
                    },
                );
                self.stats.claims += 1;
                pick.0
            }
        };
        let point = *self.points.iter().find(|p| p.zone == zone)?;
        let c = self.claims.get_mut(&zone)?;
        c.last_s = now_s;
        let d = flat(s.pos, point.position);
        let near = d <= t.near_m;
        if near {
            c.near_since.get_or_insert(now_s);
        } else {
            c.near_since = None;
        }
        let settled = c.near_since.is_some_and(|n| now_s - n >= t.settle_s);
        if d <= t.use_radius_m || settled {
            if !c.using {
                c.using = true;
                self.stats.uses_started += 1;
            }
            let toward = Vec3::new(point.position.x - s.pos.x, point.position.y - s.pos.y, 0.0);
            return Some(UseStep::Use { zone, toward });
        }
        c.using = false;
        Some(UseStep::Approach(point.position))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn agent(i: u32) -> AgentId {
        AgentId::new(i, 0)
    }

    fn point(zone: u32, x: f32, team: u16, kind: UseKind) -> UsePoint {
        UsePoint {
            zone: ZoneId(zone),
            position: Vec3::new(x, 0.0, 0.0),
            team: FactionId(team),
            kind,
            hold_s: 2.0,
        }
    }

    fn seeker(i: u32, x: f32, team: u16) -> UseSeeker {
        UseSeeker {
            agent: agent(i),
            faction: FactionId(team),
            pos: Vec3::new(x, 0.0, 0.0),
            objective: Some(Vec3::new(100.0, 0.0, 0.0)),
            on_foot: true,
            close_threat: false,
        }
    }

    #[test]
    fn one_attacker_claims_walks_up_and_holds_the_input() {
        let mut b = UseBoard::new();
        b.set_points(&[point(101, 100.0, 1, UseKind::Arm)]);
        assert_eq!(
            b.step(&seeker(1, 60.0, 1), 0.0),
            Some(UseStep::Approach(Vec3::new(100.0, 0.0, 0.0)))
        );
        // A second attacker: the point is taken.
        assert_eq!(b.step(&seeker(2, 70.0, 1), 0.0), None);
        // A defender never uses an arm point.
        assert_eq!(b.step(&seeker(3, 99.0, 2), 0.0), None);
        match b.step(&seeker(1, 99.0, 1), 0.5) {
            Some(UseStep::Use { zone, toward }) => {
                assert_eq!(zone, ZoneId(101));
                assert!(toward.x > 0.0);
            }
            other => panic!("{other:?}"),
        }
        assert_eq!(b.claimant(ZoneId(101)), Some(agent(1)));
    }

    #[test]
    fn a_planted_charge_turns_the_point_over_to_the_defenders() {
        let mut b = UseBoard::new();
        b.set_points(&[point(101, 100.0, 1, UseKind::Arm)]);
        let _ = b.step(&seeker(1, 99.0, 1), 0.0);
        b.set_points(&[point(101, 100.0, 2, UseKind::Defuse)]);
        assert_eq!(
            b.claimant(ZoneId(101)),
            None,
            "the arm claim went with the arm point"
        );
        assert!(matches!(
            b.step(&seeker(4, 80.0, 2), 1.0),
            Some(UseStep::Approach(_))
        ));
    }

    #[test]
    fn claims_lapse_time_out_and_bar_the_bot() {
        let mut b = UseBoard::new();
        b.set_points(&[point(101, 100.0, 1, UseKind::Arm)]);
        let _ = b.step(&seeker(1, 60.0, 1), 0.0);
        // Bot 1 stops asking (a fight): after the lapse another takes over.
        let mut fighting = seeker(1, 60.0, 1);
        fighting.close_threat = true;
        assert_eq!(b.step(&fighting, 1.0), None);
        assert!(matches!(
            b.step(&seeker(2, 50.0, 1), 3.5),
            Some(UseStep::Approach(_))
        ));
        assert_eq!(b.claimant(ZoneId(101)), Some(agent(2)));
        // Bot 2 never gets there: after the timeout it is barred, bot 3 takes over.
        for k in 0..100 {
            let _ = b.step(&seeker(2, 50.0, 1), 3.5 + k as f32 * 0.5);
        }
        assert!(b.stats.timeouts >= 1);
        assert_eq!(b.step(&seeker(2, 50.0, 1), 60.0), None);
        assert!(b.step(&seeker(3, 50.0, 1), 60.0).is_some());
    }

    #[test]
    fn a_bot_blocked_two_metres_off_uses_it_after_settling() {
        let mut b = UseBoard::new();
        b.set_points(&[point(101, 100.0, 1, UseKind::Arm)]);
        assert!(matches!(
            b.step(&seeker(1, 98.2, 1), 0.0),
            Some(UseStep::Approach(_))
        ));
        assert!(matches!(
            b.step(&seeker(1, 98.2, 1), 1.0),
            Some(UseStep::Approach(_))
        ));
        assert!(matches!(
            b.step(&seeker(1, 98.2, 1), 2.0),
            Some(UseStep::Approach(_))
        ));
        assert!(matches!(
            b.step(&seeker(1, 98.2, 1), 3.2),
            Some(UseStep::Use { .. })
        ));
        // Far from its objective and from the point: no claim.
        let mut far = seeker(5, 0.0, 1);
        far.objective = Some(Vec3::new(-200.0, 0.0, 0.0));
        b.set_points(&[point(102, 100.0, 1, UseKind::Arm)]);
        assert_eq!(b.step(&far, 4.0), None);
    }
}
