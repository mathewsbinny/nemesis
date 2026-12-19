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
//! DICE's use test (round BOT-RUSH-2, `ServerInteractionEntity` 0x6A20E0 with 0x6110B0): the soldier must be of the
//! interaction's team, within its `UseWithinRadius` of the interaction's position, and its flat facing (its
//! transform's forward axis, yaw only) within `UseWithinAngle` of the flat direction to the point `UseWithinRadius`
//! ahead of the interaction on the interaction's own forward axis; with `TestIfOccluded` a ray to the interaction
//! must pass. The host sends those values with each point ([`UsePoint::radius_m`], [`UsePoint::angle_deg`],
//! [`UsePoint::facing`]); without them the bot faces the point itself and stops at [`UseTuning::use_radius_m`].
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
    /// Seconds the input must be held (DICE's `HoldToInteractTime`; 0 = a press).
    pub hold_s: f32,
    /// DICE's `UseWithinRadius`, metres: the soldier must stand within it of `position`. `None`: unknown (the bot
    /// stops at [`UseTuning::use_radius_m`]).
    pub radius_m: Option<f32>,
    /// DICE's `UseWithinAngle`, degrees (for logs and tests; the bot faces the aim point exactly).
    pub angle_deg: Option<f32>,
    /// The objective's own forward axis (flat, unit length), from its transform. With it the bot stands behind the
    /// point on that axis and faces the point `radius_m` ahead on it, as DICE's angle test wants; `None`: it faces
    /// the point.
    pub facing: Option<Vec3>,
}

impl UsePoint {
    /// A point without DICE's use values (the defaults of [`UseTuning`]).
    pub fn new(zone: ZoneId, position: Vec3, team: FactionId, kind: UseKind, hold_s: f32) -> Self {
        Self {
            zone,
            position,
            team,
            kind,
            hold_s,
            radius_m: None,
            angle_deg: None,
            facing: None,
        }
    }

    /// The flat facing axis when it is usable (its flat length at least 0.3 before normalising).
    fn flat_facing(&self) -> Option<Vec3> {
        let f = self.facing?;
        let flat = Vec3::new(f.x, f.y, 0.0);
        (flat.length() >= 0.3).then(|| flat.normalize_or_zero())
    }

    /// The point the user faces: `radius_m` ahead on the facing axis (DICE's angle test), else the point itself.
    pub fn aim_point(&self) -> Vec3 {
        match (self.flat_facing(), self.radius_m) {
            (Some(f), Some(r)) if r > 0.0 => Vec3::new(
                self.position.x + f.x * r,
                self.position.y + f.y * r,
                self.position.z,
            ),
            _ => self.position,
        }
    }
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
    /// With DICE's radius known: the bot stops this far inside it.
    pub radius_margin_m: f32,
    /// With the facing axis known: the bot stands this share of the radius behind the point on the axis.
    pub stand_share: f32,
    /// The input is held for the hold time plus this; when the point has not changed by then the bot lets go for
    /// `release_s` and holds again (DICE's hold restarts when the input is let go; a press-only use needs an edge).
    pub hold_extra_s: f32,
    pub release_s: f32,
    /// The look's height over the point (the objective's middle) and the bot's eye height over its feet: the bot
    /// looks at the objective while it uses it (DICE's test reads only the flat facing).
    pub aim_height_m: f32,
    pub eye_height_m: f32,
    /// How far from its goal a walk may end (the leg executor's `foot_arrive_m`): a stand point is taken only when
    /// a bot that stops this far short of it is still near enough to use the point after settling.
    pub arrive_slack_m: f32,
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
            radius_margin_m: 0.35,
            stand_share: 0.5,
            hold_extra_s: 0.5,
            release_s: 0.3,
            aim_height_m: 0.8,
            eye_height_m: 1.6,
            arrive_slack_m: 0.8,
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
    /// Stand still, face `toward` (its flat part is the facing DICE's test reads; its height looks at the
    /// objective) and hold the interact input while `press` (let go briefly between holds).
    Use {
        zone: ZoneId,
        toward: Vec3,
        press: bool,
    },
}

#[derive(Copy, Clone, PartialEq, Debug)]
struct Claim {
    agent: AgentId,
    kind: UseKind,
    since_s: f32,
    last_s: f32,
    near_since: Option<f32>,
    using: bool,
    /// When the current use started (the hold cycle runs from it).
    use_since: Option<f32>,
    /// Where it stands to use the point, chosen once per claim (see [`UseBoard::step_on`]).
    stand: Option<Vec3>,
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

/// The flat distance within which a soldier whose feet are `dz` above the point is inside DICE's radius `r`,
/// less the margin (at least 0.3 m).
fn flat_reach(r: f32, dz: f32, margin: f32) -> f32 {
    ((r * r - dz * dz).max(0.0).sqrt() - margin).max(0.3)
}

/// Where a bot stands to use `point` (facing axis `f`, radius `r`; see [`UseBoard::step_on`]): behind the point on
/// the axis, or the first spot round it whose walkable point is within the use radius and reached on foot from the
/// point's own floor in a straight line. The spots' distance is taken from the point's floor (review BP4 SF1: not
/// from where the claimant happened to be, up to [`UseTuning::max_claim_m`] off and storeys above or below); `feet_z`
/// stands in for that floor only when the surface has none near the point.
fn stand_point(
    point: &UsePoint,
    f: Vec3,
    r: f32,
    t: &UseTuning,
    feet_z: f32,
    ground: &dyn Fn(Vec3) -> Option<Vec3>,
    clear: &dyn Fn(Vec3, Vec3) -> bool,
) -> Vec3 {
    let floor = ground(point.position);
    let floor_z = floor.map_or(feet_z, |g| g.z);
    let d =
        (r * t.stand_share).min(flat_reach(r, floor_z - point.position.z, t.radius_margin_m) * 0.8);
    let behind = Vec3::new(
        point.position.x - f.x * d,
        point.position.y - f.y * d,
        point.position.z,
    );
    // from behind (-f) round to the front, alternating sides, 22.5 degrees apart
    // cos and sin of 0, 22.5, ..., 180 degrees (a table: no platform trigonometry)
    const TURN: [(f32, f32); 9] = [
        (1.0, 0.0),
        (0.923_879_5, 0.382_683_43),
        (0.707_106_77, 0.707_106_77),
        (0.382_683_43, 0.923_879_5),
        (0.0, 1.0),
        (-0.382_683_43, 0.923_879_5),
        (-0.707_106_77, 0.707_106_77),
        (-0.923_879_5, 0.382_683_43),
        (-1.0, 0.0),
    ];
    for k in 0..16usize {
        let (cs, sn) = TURN[k.div_ceil(2)];
        let sn = if k % 2 == 1 { sn } else { -sn };
        let dir = Vec3::new(-f.x * cs + f.y * sn, -f.y * cs - f.x * sn, 0.0);
        let spot = Vec3::new(
            point.position.x + dir.x * d,
            point.position.y + dir.y * d,
            point.position.z,
        );
        // a walk ends up to `arrive_slack_m` short of it: from there the bot must still use the point (the
        // settle rule's distance), or it waits out its claim (a spot whose floor is past a thin wall: MP_012GR's
        // 106 again, 1.3 m off through the wall, 2.2 m where the walk ended). Distance alone does not see the wall
        // (review BP4 SF2: a far-side floor 1.0 m off passes it), so the floor must also be walked to straight from
        // the point's own floor.
        if let Some(g) = ground(spot)
            && flat(g, point.position) + t.arrive_slack_m
                <= t.near_m
                    .min(flat_reach(r, g.z - point.position.z, t.radius_margin_m) + 0.5)
            && floor.is_none_or(|fl| clear(fl, g))
        {
            return g;
        }
    }
    behind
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

    /// Where the claimant of `zone` stands to use it (chosen at its first step on the claim) and whether it is
    /// holding the input now; for logs and tests.
    pub fn claim_state(&self, zone: ZoneId) -> Option<(AgentId, Option<Vec3>, bool)> {
        self.claims.get(&zone).map(|c| (c.agent, c.stand, c.using))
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

    /// One tick for one bot: its step on a point it holds or may claim, else `None` (it plays on as before). Without
    /// a navigation surface: every stand point is taken as it is (see [`Self::step_on`]).
    pub fn step(&mut self, s: &UseSeeker, now_s: f32) -> Option<UseStep> {
        self.step_on(s, now_s, &|p| Some(p), &|_, _| true)
    }

    /// [`Self::step`] on a navigation surface: `ground(p)` is the walkable point nearest `p` (within about a metre
    /// and a half), `None` when there is none; `clear(a, b)` whether a bot walks straight from `a` to `b` on it
    /// (`true` when the surface cannot tell).
    ///
    /// With DICE's radius known the bot stands behind the point on its facing axis; that spot can be inside a wall
    /// or past one (an M-COM against a wall faces away from it: MP_012GR's 106, round BOT-PERF-2, where the claimant
    /// walked to the walkable point nearest the spot, 3.5 m off behind the wall, and waited there until its claim
    /// timed out, claim after claim). So the stand point is chosen once per claim: the first of the spots around
    /// the point, at the same distance, from behind it round to its front (each side in turn, 22.5 degrees apart),
    /// whose walkable point is near enough that a walk ending [`UseTuning::arrive_slack_m`] short of it still
    /// leaves the bot within the distance it uses the point from; the bot walks to that walkable point. With none,
    /// the spot behind it, as before.
    pub fn step_on(
        &mut self,
        s: &UseSeeker,
        now_s: f32,
        ground: &dyn Fn(Vec3) -> Option<Vec3>,
        clear: &dyn Fn(Vec3, Vec3) -> bool,
    ) -> Option<UseStep> {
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
                        use_since: None,
                        stand: None,
                    },
                );
                self.stats.claims += 1;
                pick.0
            }
        };
        let point = *self.points.iter().find(|p| p.zone == zone)?;
        let c = self.claims.get_mut(&zone)?;
        c.last_s = now_s;
        // Where to stand: behind the point on its facing axis when DICE's values are known (or the first spot round
        // it the bot can stand on within the radius), else the point.
        let (stand, reach) = match (point.flat_facing(), point.radius_m) {
            (facing, Some(r)) if r > 0.0 => {
                let reach = flat_reach(r, s.pos.z - point.position.z, t.radius_margin_m);
                let stand = match facing {
                    Some(f) => *c.stand.get_or_insert_with(|| {
                        stand_point(&point, f, r, &t, s.pos.z, ground, clear)
                    }),
                    None => point.position,
                };
                (stand, reach)
            }
            _ => (point.position, t.use_radius_m),
        };
        let d = flat(s.pos, point.position);
        let near = if point.radius_m.is_some() {
            d <= t.near_m.min(reach + 0.5)
        } else {
            d <= t.near_m
        };
        if near {
            c.near_since.get_or_insert(now_s);
        } else {
            c.near_since = None;
        }
        let settled = c.near_since.is_some_and(|n| now_s - n >= t.settle_s);
        let at_stand = point.flat_facing().is_none() || flat(s.pos, stand) <= 0.5;
        if (d <= reach && at_stand) || (settled && d <= reach.max(t.near_m)) {
            if !c.using {
                c.using = true;
                self.stats.uses_started += 1;
            }
            let since = *c.use_since.get_or_insert(now_s);
            let cycle = point.hold_s.max(0.0) + t.hold_extra_s + t.release_s;
            let phase = (now_s - since).rem_euclid(cycle.max(0.1));
            let press = phase < cycle - t.release_s;
            let aim = point.aim_point();
            let dir = Vec3::new(aim.x - s.pos.x, aim.y - s.pos.y, 0.0).normalize_or_zero();
            let horizontal = d.max(0.3);
            let toward = Vec3::new(
                dir.x * horizontal,
                dir.y * horizontal,
                (point.position.z + t.aim_height_m) - (s.pos.z + t.eye_height_m),
            );
            return Some(UseStep::Use {
                zone,
                toward,
                press,
            });
        }
        c.using = false;
        c.use_since = None;
        Some(UseStep::Approach(stand))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn agent(i: u32) -> AgentId {
        AgentId::new(i, 0)
    }

    fn point(zone: u32, x: f32, team: u16, kind: UseKind) -> UsePoint {
        UsePoint::new(
            ZoneId(zone),
            Vec3::new(x, 0.0, 0.0),
            FactionId(team),
            kind,
            2.0,
        )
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
            Some(UseStep::Use {
                zone,
                toward,
                press,
            }) => {
                assert_eq!(zone, ZoneId(101));
                assert!(toward.x > 0.0);
                assert!(press);
                assert!(toward.z < 0.0, "it looks down at the objective");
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

    /// DICE's values (round BOT-RUSH-2): the bot stands behind the point on its facing axis, inside the radius,
    /// and faces the point the radius ahead on the axis (0x6110B0's angle test), whichever side it came from.
    #[test]
    fn with_dice_values_the_bot_stands_on_the_axis_and_faces_along_it() {
        let mut b = UseBoard::new();
        let mut p = UsePoint::new(
            ZoneId(101),
            Vec3::new(100.0, 0.0, 0.0),
            FactionId(1),
            UseKind::Arm,
            2.0,
        );
        p.radius_m = Some(2.0);
        p.angle_deg = Some(30.0);
        // The M-COM's axis points along +y.
        p.facing = Some(Vec3::new(0.0, 2.0, 0.3));
        assert_eq!(p.aim_point(), Vec3::new(100.0, 2.0, 0.0));
        b.set_points(&[p]);
        // Coming from the west: it walks to the stand point 1 m behind the point (-y), not to the point.
        match b.step(&seeker(1, 60.0, 1), 0.0) {
            Some(UseStep::Approach(stand)) => {
                assert!(
                    (stand.x - 100.0).abs() < 1e-4 && (stand.y + 1.0).abs() < 1e-4,
                    "{stand:?}"
                );
            }
            other => panic!("{other:?}"),
        }
        // At the point's side (within the radius but off the axis) it keeps walking to the stand point.
        let mut side = seeker(1, 99.0, 1);
        side.pos = Vec3::new(98.9, 0.0, 0.0);
        assert!(matches!(b.step(&side, 0.5), Some(UseStep::Approach(_))));
        // On the stand point: it uses it, facing +y (the flat direction to the aim point).
        let mut on = seeker(1, 100.0, 1);
        on.pos = Vec3::new(100.0, -1.0, 0.0);
        match b.step(&on, 1.0) {
            Some(UseStep::Use { toward, press, .. }) => {
                assert!(press);
                let flat = Vec3::new(toward.x, toward.y, 0.0).normalize_or_zero();
                assert!(flat.y > 0.999, "{toward:?}");
            }
            other => panic!("{other:?}"),
        }
    }

    /// Round BOT-PERF-2 (MP_012GR's M-COM 106): the spot behind the point is in a thin wall whose far side is the
    /// nearest floor; a walk there ends short of it, out of reach (the sim: 2.2 m off, live 3.5 m), so the bot stands
    /// at the first spot round the point from which it still uses it.
    #[test]
    fn a_point_against_a_wall_is_used_from_a_spot_in_front() {
        let mut b = UseBoard::new();
        let mut p = UsePoint::new(
            ZoneId(106),
            Vec3::new(100.0, 0.0, 0.86),
            FactionId(1),
            UseKind::Arm,
            2.0,
        );
        p.radius_m = Some(2.0);
        p.angle_deg = Some(120.0);
        // faces -x, into the room; a thin wall runs along x = 100.2 .. 100.6 behind it
        p.facing = Some(Vec3::new(-1.0, 0.0, 0.0));
        b.set_points(&[p]);
        // the floor: x < 99.6 (the room, eroded off the wall) and x > 101.2 (past the thin wall, 1.2 m from the point: within the radius, but a walk ending 0.8 m short leaves the bot 2 m off); feet at z 0
        let ground = |q: Vec3| {
            let x = if q.x < 99.6 || q.x > 101.2 {
                q.x
            } else if q.x - 99.6 < 101.2 - q.x {
                99.6
            } else {
                101.2
            };
            Some(Vec3::new(x, q.y, 0.0))
        };
        let mut s = seeker(1, 60.0, 1);
        let clear = |_: Vec3, _: Vec3| true;
        let stand = match b.step_on(&s, 0.0, &ground, &clear) {
            Some(UseStep::Approach(stand)) => stand,
            other => panic!("{other:?}"),
        };
        assert!(stand.x < 99.65, "the stand point is in the room: {stand:?}");
        assert!(
            flat(stand, p.position) <= 1.5,
            "within the use radius: {stand:?}"
        );
        // without the walkable check the bot walked to the spot behind the point (in the wall)
        let mut old = UseBoard::new();
        old.set_points(&[p]);
        assert!(matches!(old.step(&s, 0.0), Some(UseStep::Approach(q)) if q.x > 100.5));
        // on the stand point it uses the point, facing along the axis (the aim point is 2 m ahead, at x 98)
        s.pos = stand;
        match b.step_on(&s, 0.5, &ground, &clear) {
            Some(UseStep::Use { toward, press, .. }) => {
                assert!(press);
                assert!(toward.x < 0.0, "{toward:?}");
            }
            other => panic!("{other:?}"),
        }
        // the stand point is kept for the claim (no new nearest queries)
        let none = |_: Vec3| -> Option<Vec3> { None };
        assert!(matches!(
            b.step_on(&s, 0.6, &none, &clear),
            Some(UseStep::Use { .. })
        ));
    }

    /// Review BP4: a wall 0.2 m thick right behind the point (x 100.2 .. 100.4) and the far-side floor from x 101.0,
    /// 1.0 m off: near enough by distance alone (SF2), so only the straight walk from the point's floor rules it out;
    /// and the same stand point from a claimant on a storey 3 m up (SF1).
    fn wall_case(clear_on: bool, feet_z: f32) -> Vec3 {
        let mut b = UseBoard::new();
        let mut p = UsePoint::new(
            ZoneId(106),
            Vec3::new(100.0, 0.0, 0.86),
            FactionId(1),
            UseKind::Arm,
            2.0,
        );
        p.radius_m = Some(2.0);
        p.angle_deg = Some(120.0);
        p.facing = Some(Vec3::new(-1.0, 0.0, 0.0));
        b.set_points(&[p]);
        let ground = |q: Vec3| {
            let x = if q.x < 99.6 || q.x >= 101.0 {
                q.x
            } else if q.x - 99.6 < 101.0 - q.x {
                99.6
            } else {
                101.0
            };
            Some(Vec3::new(x, q.y, 0.0))
        };
        // a straight walk crosses the wall when its ends lie on both sides of it
        let wall = |a: Vec3, c: Vec3| !(a.x.min(c.x) < 100.2 && a.x.max(c.x) > 100.4);
        let any = |_: Vec3, _: Vec3| true;
        let clear: &dyn Fn(Vec3, Vec3) -> bool = if clear_on { &wall } else { &any };
        let mut s = seeker(1, 60.0, 1);
        s.pos.z = feet_z;
        match b.step_on(&s, 0.0, &ground, clear) {
            Some(UseStep::Approach(stand)) => stand,
            other => panic!("{other:?}"),
        }
    }

    #[test]
    fn a_floor_past_a_thin_wall_is_never_the_stand_point() {
        let stand = wall_case(true, 0.0);
        assert!(stand.x <= 99.6, "the stand point is in the room: {stand:?}");
        // distance alone takes the far side
        assert!(wall_case(false, 0.0).x >= 101.0);
        // a claimant a storey up gets the same stand point (the distance comes from the point's floor)
        assert_eq!(wall_case(true, 3.0), stand);
    }

    #[test]
    fn a_point_too_high_for_the_radius_is_reached_only_close_in() {
        let mut b = UseBoard::new();
        let mut p = point(101, 100.0, 1, UseKind::Arm);
        p.radius_m = Some(2.0);
        p.position.z = 1.6;
        b.set_points(&[p]);
        // 1.6 m below: the flat reach is sqrt(4 - 2.56) - 0.35 = 0.85 m.
        let mut s = seeker(1, 98.9, 1);
        assert!(matches!(b.step(&s, 0.0), Some(UseStep::Approach(_))));
        s.pos.x = 99.2;
        assert!(matches!(b.step(&s, 0.1), Some(UseStep::Use { .. })));
    }

    #[test]
    fn the_input_is_let_go_and_held_again_when_the_point_does_not_change() {
        let mut b = UseBoard::new();
        b.set_points(&[point(101, 100.0, 1, UseKind::Arm)]);
        let s = seeker(1, 99.5, 1);
        let press_at = |b: &mut UseBoard, t: f32| match b.step(&s, t) {
            Some(UseStep::Use { press, .. }) => press,
            other => panic!("{other:?}"),
        };
        // Hold 2 s + 0.5 s, let go 0.3 s, hold again (stepped every 0.1 s, as the claim must be asked for).
        let mut presses = Vec::new();
        for k in 0..=30 {
            presses.push(press_at(&mut b, 10.0 + k as f32 * 0.1));
        }
        assert!(presses[..25].iter().all(|&p| p), "{presses:?}");
        assert!(!presses[26] && !presses[27], "{presses:?}");
        assert!(presses[29] && presses[30], "{presses:?}");
        assert_eq!(b.stats.uses_started, 1, "one use, two holds");
    }
}
