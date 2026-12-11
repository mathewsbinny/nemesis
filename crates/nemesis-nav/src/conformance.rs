//! The `NavWorld` conformance suite (round BOT-CONTRACT1): the rules every [`NavWorld`] implementation must keep,
//! checked the same way in nemesis (on its own backends) and in each navigation library's adapter crate (causeway's
//! `causeway-nemesis` runs it on `CausewayNav` over its corpus worlds).
//!
//! An implementation describes a level it can answer for in a [`Site`] (routes that must connect, a point off the
//! world, events that change it, optional probes for the tactical queries) and calls [`check`] with a factory that
//! makes a fresh world. The [`Report`] lists every rule checked, by id; [`Report::assert_ok`] panics with the
//! failures. Rules gated by a capability are checked both ways: a backend that does not claim it must answer
//! "unsupported" ([`NavWorld`]'s defaults), and one that claims it must answer within the rule.
//!
//! The rules (ids are stable; a new rule gets a new id):
//!
//! - `NW-PATH-1` every site route has a single-domain path; it is not empty, starts within `snap` of the start and
//!   ends within `snap` of the goal.
//! - `NW-PATH-2` paths are deterministic: the same question on the same world and on a fresh world gives the same
//!   answer.
//! - `NW-NEAR-1` `nearest` answers within `max_dist` of the point on every axis, and its answer is traversable.
//! - `NW-NEAR-2` the point off the world (when the site has one) is not traversable and has no nearest point within 1 m.
//! - `NW-PLAN-1` a plan (when the backend plans) has legs; the first is refined; the first leg enters and the last
//!   exits with `LegTransition::None`; each leg enters with the previous leg's exit; every leg has at least two
//!   points; times are finite and not negative; `made_at` is the request's tick; the plan id is not 0.
//! - `NW-PLAN-2` a foot-only profile gets foot legs only; legs only use modes of the request's profile.
//! - `NW-PLAN-3` plan ids are unique while held; a multimodal backend holds a plan until it is released:
//!   `check_plan` holds right after planning, `refine_leg` of leg 0 answers refined, and after `release_plan`
//!   `check_plan` reports `UnknownPlan` and `refine_leg` answers `None`.
//! - `NW-PLAN-4` a multimodal backend reports `UnknownPlan` for a plan it never made.
//! - `NW-PLAN-5` plans are deterministic across fresh worlds (legs, modes, points, transitions).
//! - `NW-EV-1` a backend-specific event of a kind the backend does not know changes nothing (no change flags, the
//!   version stays).
//! - `NW-EV-2` the version never goes down; an event reported as `world_changed` moves it; an event that reports no
//!   change leaves it.
//! - `NW-EV-3` the same event sequence on two fresh worlds gives the same change reports, versions and paths.
//! - `NW-CAP-1` capabilities gate the tactical answers: without `cover` no cover points, without `visibility` no line
//!   of sight answer, without `exposure` no exposure, without `perches` no perches, without `lanes` no lanes.
//! - `NW-CAP-2` with `visibility`, a probe pair gets an answer; with `exposure`, exposure is within `[0, 1]`.
//! - `NW-COVER-1` cover points lie within the query's radius (in plan) of its centre; `full_only` gives full cover
//!   only; directions are unit (in plan) or zero.
//! - `NW-PERCH-1` perches come best first (scores not increasing) and are valid when returned.
//! - `NW-LANE-1` lanes come in rank order from 0, each with at least two points, a positive length and an overlap
//!   of at most 1000 per mille.
//! - `NW-SEAT-1` with `seats`, a reserved seat is refused to a second entity until the first releases it.
//! - `NW-AVOID-1` an avoidance answer is finite and no faster than `max_speed`.
//!
//! Determinism is the backend's duty (no wall clock, no hash order): the suite compares answers with `==` on
//! `f32`s.

use nemesis_proto::{AgentId, EntityId, FactionId, LocomotionDomain, NavEventRecord, Tick, Vec3};

use crate::world::{
    LegMode, LegTransition, ModeSet, NavAgentProfile, NavCoverQuery, NavEvent, NavPlan,
    NavPlanRequest, NavStart, NavWorld, NoOverlay, PerchQuery, PlanError, PlanId, ReplanReason,
};

/// A level a backend answers for, with what the rules may ask of it.
#[derive(Clone, Debug)]
pub struct Site {
    /// The domain single-domain paths are asked in (usually `Foot`).
    pub domain: LocomotionDomain,
    /// Pairs of points that must connect in `domain` (and, on foot, through `plan`).
    pub routes: Vec<(Vec3, Vec3)>,
    /// How far from a route's start or goal its path may begin and end (the backend's snap), metres.
    pub snap: f32,
    /// A point far from any navigation data (`None`: the backend has no edge, e.g. a waypoint graph answers its
    /// nearest node everywhere).
    pub off_world: Option<Vec3>,
    /// Events that change the navigation world (destruction, doors, blockers), in order.
    pub world_events: Vec<NavEvent>,
    /// The tick plans are requested at.
    pub now: Tick,
    /// The requesting faction.
    pub faction: FactionId,
    /// A cover query to check (`None`: the cover rules check only the "unsupported" side).
    pub cover: Option<NavCoverQuery>,
    /// A perch query to check.
    pub perch: Option<PerchQuery>,
    /// A lane query: from, to, mode.
    pub lanes: Option<(Vec3, Vec3, LegMode)>,
    /// Two eye points for the line-of-sight and exposure rules.
    pub sight: Option<(Vec3, Vec3)>,
    /// A vehicle seat for the reservation rule (a backend that reserves only known vehicles needs one it knows).
    pub seat: Option<(EntityId, u8)>,
}

impl Site {
    /// A site with routes only (every probe off).
    pub fn new(
        domain: LocomotionDomain,
        routes: Vec<(Vec3, Vec3)>,
        off_world: Option<Vec3>,
    ) -> Self {
        Self {
            domain,
            routes,
            snap: 4.0,
            off_world,
            world_events: Vec::new(),
            now: Tick(30),
            faction: FactionId(1),
            cover: None,
            perch: None,
            lanes: None,
            sight: None,
            seat: None,
        }
    }
}

/// One rule's outcome.
#[derive(Clone, PartialEq, Eq, Debug)]
pub struct Check {
    /// The rule id (`NW-...`).
    pub rule: &'static str,
    /// Passed.
    pub ok: bool,
    /// What was checked or what failed.
    pub detail: String,
}

/// Every rule checked on one site.
#[derive(Clone, PartialEq, Eq, Default, Debug)]
pub struct Report {
    pub checks: Vec<Check>,
}

impl Report {
    fn rule(&mut self, rule: &'static str, ok: bool, detail: impl Into<String>) {
        self.checks.push(Check {
            rule,
            ok,
            detail: detail.into(),
        });
    }

    /// The failed checks.
    pub fn failures(&self) -> Vec<&Check> {
        self.checks.iter().filter(|c| !c.ok).collect()
    }

    /// The rule ids checked at least once, sorted and unique.
    pub fn rules(&self) -> Vec<&'static str> {
        let mut r: Vec<&'static str> = self.checks.iter().map(|c| c.rule).collect();
        r.sort_unstable();
        r.dedup();
        r
    }

    /// Panics with every failure (the adapter's test calls this).
    pub fn assert_ok(&self) {
        let f = self.failures();
        assert!(
            f.is_empty(),
            "NavWorld conformance: {} of {} checks failed:\n{}",
            f.len(),
            self.checks.len(),
            f.iter()
                .map(|c| format!("  {}: {}", c.rule, c.detail))
                .collect::<Vec<_>>()
                .join("\n")
        );
    }
}

fn dist(a: Vec3, b: Vec3) -> f32 {
    a.distance(b)
}

fn plan_dist(a: Vec3, b: Vec3) -> f32 {
    ((a.x - b.x).powi(2) + (a.y - b.y).powi(2)).sqrt()
}

/// The first backend-specific event kind no backend is expected to know.
const UNKNOWN_CUSTOM_KIND: u16 = 0xFFF0;

/// Runs every rule on `site` against worlds made by `make` (each call: a fresh world, as loaded).
pub fn check<W: NavWorld>(make: &dyn Fn() -> W, site: &Site) -> Report {
    let mut r = Report::default();
    paths(make, site, &mut r);
    nearest(make, site, &mut r);
    plans(make, site, &mut r);
    events(make, site, &mut r);
    tactics(make, site, &mut r);
    seats(make, site, &mut r);
    avoid(make, &mut r);
    r
}

fn paths<W: NavWorld>(make: &dyn Fn() -> W, site: &Site, r: &mut Report) {
    let w = make();
    let fresh = make();
    for (i, &(a, b)) in site.routes.iter().enumerate() {
        let p = w.find_path(a, b, site.domain, &NoOverlay);
        match &p {
            None => r.rule("NW-PATH-1", false, format!("route {i}: no path")),
            Some(p) => {
                let (Some(&first), Some(&last)) = (p.waypoints.first(), p.waypoints.last()) else {
                    r.rule("NW-PATH-1", false, format!("route {i}: empty path"));
                    continue;
                };
                let (ds, dg) = (dist(first, a), dist(last, b));
                r.rule(
                    "NW-PATH-1",
                    ds <= site.snap && dg <= site.snap,
                    format!(
                        "route {i}: {} points, starts {ds:.2} m and ends {dg:.2} m from the route's ends (snap {})",
                        p.waypoints.len(),
                        site.snap
                    ),
                );
            }
        }
        let again = w.find_path(a, b, site.domain, &NoOverlay);
        let other = fresh.find_path(a, b, site.domain, &NoOverlay);
        r.rule(
            "NW-PATH-2",
            again == p && other == p,
            format!(
                "route {i}: same world {}, fresh world {}",
                again == p,
                other == p
            ),
        );
    }
}

fn nearest<W: NavWorld>(make: &dyn Fn() -> W, site: &Site, r: &mut Report) {
    let w = make();
    let max = site.snap;
    for (i, &(a, b)) in site.routes.iter().enumerate() {
        for p in [a, b] {
            let Some(q) = w.nearest(p, site.domain, max) else {
                // Backends without a nearest query answer `None` everywhere (the default).
                continue;
            };
            let within = (q.x - p.x).abs() <= max + 1e-3
                && (q.y - p.y).abs() <= max + 1e-3
                && (q.z - p.z).abs() <= max + 1e-3;
            let trav = w.is_traversable(q, site.domain);
            r.rule(
                "NW-NEAR-1",
                within && trav,
                format!(
                    "route {i}: nearest {q:?} of {p:?} within {max} m: {within}, traversable: {trav}"
                ),
            );
        }
    }
    let Some(o) = site.off_world else {
        return;
    };
    let trav = w.is_traversable(o, site.domain);
    let near = w.nearest(o, site.domain, 1.0);
    r.rule(
        "NW-NEAR-2",
        !trav && near.is_none(),
        format!("off-world point {o:?}: traversable {trav}, nearest {near:?}"),
    );
}

fn request(site: &Site, entity: u32, a: Vec3, b: Vec3, modes: ModeSet) -> NavPlanRequest {
    NavPlanRequest {
        agent: AgentId::new(entity, 0),
        entity: EntityId::new(entity, 0),
        faction: site.faction,
        start: NavStart::Foot(a),
        goal: b,
        now: site.now,
        profile: NavAgentProfile {
            modes,
            ..NavAgentProfile::default()
        },
        vehicles: None,
    }
}

fn plan_shape(p: &NavPlan, req: &NavPlanRequest) -> Result<(), String> {
    let Some(first) = p.legs.first() else {
        return Err("no legs".into());
    };
    if !first.refined {
        return Err("the first leg is not refined".into());
    }
    if first.enter != LegTransition::None {
        return Err(format!("the first leg enters with {:?}", first.enter));
    }
    if let Some(last) = p.legs.last()
        && last.exit != LegTransition::None
    {
        return Err(format!("the last leg exits with {:?}", last.exit));
    }
    for (i, pair) in p.legs.windows(2).enumerate() {
        if pair[1].enter != pair[0].exit {
            return Err(format!(
                "leg {} enters with {:?}, leg {i} exits with {:?}",
                i + 1,
                pair[1].enter,
                pair[0].exit
            ));
        }
    }
    for (i, l) in p.legs.iter().enumerate() {
        if l.points.len() < 2 {
            return Err(format!("leg {i} has {} points", l.points.len()));
        }
        if !(l.t_start_s.is_finite() && l.eta_s.is_finite() && l.t_start_s >= 0.0 && l.eta_s >= 0.0)
        {
            return Err(format!("leg {i} times {} / {}", l.t_start_s, l.eta_s));
        }
        if !req.profile.modes.contains(l.mode) {
            return Err(format!("leg {i} uses {:?}, not in the profile", l.mode));
        }
    }
    if !(p.eta_s.is_finite() && p.eta_s >= 0.0 && p.cost.is_finite()) {
        return Err(format!("plan eta {} cost {}", p.eta_s, p.cost));
    }
    if p.made_at != req.now {
        return Err(format!("made_at {:?}, asked at {:?}", p.made_at, req.now));
    }
    if p.id == PlanId(0) {
        return Err("plan id 0".into());
    }
    Ok(())
}

fn plans<W: NavWorld>(make: &dyn Fn() -> W, site: &Site, r: &mut Report) {
    let mut w = make();
    let multimodal = w.capabilities().multimodal;
    let mut held: Vec<(PlanId, EntityId)> = Vec::new();
    let mut made: Vec<NavPlan> = Vec::new();
    for (i, &(a, b)) in site.routes.iter().enumerate() {
        let entity = 100 + i as u32;
        let req = request(site, entity, a, b, ModeSet::FOOT_ONLY);
        match w.plan(&req, &NoOverlay) {
            Err(PlanError::Unsupported) => {
                r.rule(
                    "NW-PLAN-1",
                    !multimodal,
                    format!("route {i}: plan unsupported (multimodal claimed: {multimodal})"),
                );
            }
            Err(e) => r.rule("NW-PLAN-1", false, format!("route {i}: no plan: {e:?}")),
            Ok(p) => {
                let shape = plan_shape(&p, &req);
                r.rule(
                    "NW-PLAN-1",
                    shape.is_ok(),
                    format!("route {i}: {} legs: {shape:?}", p.legs.len()),
                );
                let foot = p.legs.iter().all(|l| l.mode == LegMode::Foot);
                r.rule(
                    "NW-PLAN-2",
                    foot,
                    format!("route {i}: foot-only profile, all legs on foot: {foot}"),
                );
                let unique = !held.iter().any(|(id, _)| *id == p.id);
                r.rule(
                    "NW-PLAN-3",
                    unique,
                    format!("route {i}: plan id {:?} unique while held", p.id),
                );
                held.push((p.id, req.entity));
                made.push(p);
            }
        }
    }
    if multimodal {
        for &(id, entity) in &held {
            let now = site.now;
            let before = w.check_plan(id, entity, now);
            let refined = w.refine_leg(id, 0, None).map(|l| l.refined);
            w.release_plan(id, entity);
            let after = w.check_plan(id, entity, now);
            let refine_after = w.refine_leg(id, 0, None);
            let ok = before.is_ok()
                && refined == Some(true)
                && after == Err(ReplanReason::UnknownPlan)
                && refine_after.is_none();
            r.rule(
                "NW-PLAN-3",
                ok,
                format!(
                    "plan {id:?}: held {before:?}, leg 0 refined {refined:?}, released {after:?}, refine after release {}",
                    refine_after.is_some()
                ),
            );
        }
        let never = PlanId(u32::MAX - 7);
        let c = w.check_plan(never, EntityId::new(1, 0), site.now);
        r.rule(
            "NW-PLAN-4",
            c == Err(ReplanReason::UnknownPlan),
            format!("a plan never made: {c:?}"),
        );
    }
    // Determinism across fresh worlds: the same requests in the same order.
    let mut w2 = make();
    for (i, (&(a, b), p)) in site.routes.iter().zip(&made).enumerate() {
        let req = request(site, 100 + i as u32, a, b, ModeSet::FOOT_ONLY);
        let q = w2.plan(&req, &NoOverlay);
        r.rule(
            "NW-PLAN-5",
            q.as_ref() == Ok(p),
            format!(
                "route {i}: the same plan on a fresh world: {}",
                q.as_ref() == Ok(p)
            ),
        );
    }
}

fn events<W: NavWorld>(make: &dyn Fn() -> W, site: &Site, r: &mut Report) {
    let mut w = make();
    let v0 = w.version();
    let c = w.apply_event(&NavEvent::Custom(NavEventRecord {
        kind: UNKNOWN_CUSTOM_KIND,
        payload: vec![1, 2, 3],
    }));
    let v1 = w.version();
    r.rule(
        "NW-EV-1",
        c == Default::default() && v1 == v0,
        format!("unknown custom event: change {c:?}, version {v0} -> {v1}"),
    );
    let mut trace_a = Vec::new();
    let mut prev = w.version();
    for (i, ev) in site.world_events.iter().enumerate() {
        let c = w.apply_event(ev);
        let v = w.version();
        let ok = v >= prev
            && (!c.world_changed || v > prev)
            && (c.world_changed || c.vehicles_changed || v == prev);
        r.rule(
            "NW-EV-2",
            ok,
            format!("event {i} {ev:?}: change {c:?}, version {prev} -> {v}"),
        );
        trace_a.push((c, v));
        prev = v;
    }
    // A fresh world given the same sequence answers the same.
    let mut w2 = make();
    let _ = w2.apply_event(&NavEvent::Custom(NavEventRecord {
        kind: UNKNOWN_CUSTOM_KIND,
        payload: vec![1, 2, 3],
    }));
    let trace_b: Vec<_> = site
        .world_events
        .iter()
        .map(|ev| {
            let c = w2.apply_event(ev);
            (c, w2.version())
        })
        .collect();
    let same_paths = site.routes.iter().all(|&(a, b)| {
        w.find_path(a, b, site.domain, &NoOverlay) == w2.find_path(a, b, site.domain, &NoOverlay)
    });
    r.rule(
        "NW-EV-3",
        trace_a == trace_b && same_paths,
        format!(
            "{} events replayed on a fresh world: same changes and versions {}, same paths after {}",
            site.world_events.len(),
            trace_a == trace_b,
            same_paths
        ),
    );
}

fn tactics<W: NavWorld>(make: &dyn Fn() -> W, site: &Site, r: &mut Report) {
    let w = make();
    let caps = w.capabilities();
    // Cover.
    if let Some(q) = &site.cover {
        let mut out = Vec::new();
        w.cover(q, &mut out);
        if !caps.cover {
            r.rule(
                "NW-CAP-1",
                out.is_empty(),
                format!("cover without the capability: {} points", out.len()),
            );
        } else {
            let bad = out.iter().position(|c| {
                let dir_len = (c.dir.x * c.dir.x + c.dir.y * c.dir.y).sqrt();
                plan_dist(c.pos, q.center) > q.radius + 1e-3
                    || (q.full_only && !c.full)
                    || !(dir_len == 0.0 || (dir_len - 1.0).abs() < 1e-3)
            });
            r.rule(
                "NW-COVER-1",
                bad.is_none(),
                format!(
                    "{} cover points; first out of rule: {:?}",
                    out.len(),
                    bad.map(|i| out[i])
                ),
            );
        }
    }
    // Sight and exposure.
    if let Some((a, b)) = site.sight {
        let v = w.visible(a, b);
        let e = w.exposure(a);
        if caps.visibility {
            r.rule(
                "NW-CAP-2",
                v.is_some(),
                format!("line of sight answer: {v:?}"),
            );
        } else {
            r.rule(
                "NW-CAP-1",
                v.is_none(),
                format!("line of sight without the capability: {v:?}"),
            );
        }
        if caps.exposure {
            r.rule(
                "NW-CAP-2",
                e.is_none_or(|x| (0.0..=1.0).contains(&x)),
                format!("exposure {e:?}"),
            );
        } else {
            r.rule(
                "NW-CAP-1",
                e.is_none(),
                format!("exposure without the capability: {e:?}"),
            );
        }
    }
    // Perches.
    if let Some(q) = &site.perch {
        let mut out = Vec::new();
        w.perches(q, &mut out);
        if caps.perches {
            let sorted = out.windows(2).all(|p| p[0].score >= p[1].score);
            let valid = out.iter().all(|p| w.perch_valid(p.id));
            r.rule(
                "NW-PERCH-1",
                sorted && valid,
                format!(
                    "{} perches, best first {sorted}, all valid {valid}",
                    out.len()
                ),
            );
        } else {
            r.rule(
                "NW-CAP-1",
                out.is_empty(),
                format!("perches without the capability: {}", out.len()),
            );
        }
    }
    // Lanes.
    if let Some((a, b, mode)) = site.lanes {
        let mut out = Vec::new();
        w.lanes(a, b, mode, &mut out);
        if caps.lanes {
            let ranked = out
                .iter()
                .enumerate()
                .all(|(i, l)| usize::from(l.rank) == i);
            let shaped = out
                .iter()
                .all(|l| l.points.len() >= 2 && l.length > 0.0 && l.overlap_pm <= 1000);
            r.rule(
                "NW-LANE-1",
                ranked && shaped,
                format!("{} lanes, rank order {ranked}, shapes {shaped}", out.len()),
            );
        } else {
            r.rule(
                "NW-CAP-1",
                out.is_empty(),
                format!("lanes without the capability: {}", out.len()),
            );
        }
    }
}

fn seats<W: NavWorld>(make: &dyn Fn() -> W, site: &Site, r: &mut Report) {
    let mut w = make();
    if !w.capabilities().seats {
        return;
    }
    let Some((vehicle, seat)) = site.seat else {
        return;
    };
    let (a, b) = (EntityId::new(900, 0), EntityId::new(901, 0));
    let now = site.now;
    let until = Tick(now.0 + 300);
    let first = w.reserve_seat(vehicle, seat, a, now, until);
    let second = w.reserve_seat(vehicle, seat, b, now, until);
    w.release_seat(vehicle, seat, a);
    let third = w.reserve_seat(vehicle, seat, b, now, until);
    r.rule(
        "NW-SEAT-1",
        first && !second && third,
        format!("reserve by A {first}, by B while held {second}, by B after release {third}"),
    );
}

fn avoid<W: NavWorld>(make: &dyn Fn() -> W, r: &mut Report) {
    let w = make();
    let me = (Vec3::ZERO, Vec3::new(1.0, 0.0, 0.0), 0.4);
    let nb = [(Vec3::new(1.0, 0.1, 0.0), Vec3::new(-1.0, 0.0, 0.0), 0.4)];
    let max = 3.0;
    if let Some(v) = w.avoid(me, &nb, Vec3::new(3.0, 0.0, 0.0), max) {
        r.rule(
            "NW-AVOID-1",
            v.is_finite() && v.length() <= max + 1e-3,
            format!("avoidance velocity {v:?} (max {max})"),
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{BackendWorld, NavGrid2D, WaypointFlags, WaypointGraph, WaypointId};

    fn graph_world() -> BackendWorld<WaypointGraph> {
        let mut g = WaypointGraph::new();
        let pts = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (20.0, 10.0)];
        for (i, &(x, y)) in pts.iter().enumerate() {
            g.add_node(
                WaypointId(i as u32),
                Vec3::new(x, y, 0.0),
                WaypointFlags::NONE,
            );
        }
        for i in 0..3 {
            g.connect_bidirectional(WaypointId(i), WaypointId(i + 1), 10.0, WaypointFlags::NONE);
        }
        BackendWorld::new(g)
    }

    fn site() -> Site {
        let mut s = Site::new(
            LocomotionDomain::Foot,
            vec![
                (Vec3::new(0.0, 0.0, 0.0), Vec3::new(20.0, 10.0, 0.0)),
                (Vec3::new(10.0, 10.0, 0.0), Vec3::new(0.0, 0.0, 0.0)),
            ],
            None,
        );
        s.world_events = vec![NavEvent::ObjectCollapsed { object: 3 }];
        s.cover = Some(NavCoverQuery {
            center: Vec3::ZERO,
            radius: 10.0,
            threat: None,
            full_only: false,
        });
        s.sight = Some((Vec3::ZERO, Vec3::new(10.0, 0.0, 0.0)));
        s.lanes = Some((Vec3::ZERO, Vec3::new(20.0, 10.0, 0.0), LegMode::Foot));
        s.seat = Some((EntityId::new(50, 0), 0));
        s
    }

    #[test]
    fn a_waypoint_graph_world_conforms() {
        let r = check(&graph_world, &site());
        r.assert_ok();
        // The single-domain backend: paths, determinism, events and the "unsupported" side of the tactics.
        for rule in [
            "NW-PATH-1",
            "NW-PATH-2",
            "NW-PLAN-1",
            "NW-PLAN-5",
            "NW-EV-1",
            "NW-EV-2",
            "NW-EV-3",
            "NW-CAP-1",
        ] {
            assert!(r.rules().contains(&rule), "{rule} not checked: {r:?}");
        }
    }

    #[test]
    fn a_grid_world_conforms() {
        let make = || {
            let mut spatial = nemesis_core::SpatialProxy::new();
            spatial.apply_delta(&nemesis_proto::ObstacleDelta::Upsert {
                id: nemesis_proto::ObstacleId(1),
                bounds: nemesis_proto::Aabb::new(
                    Vec3::new(-1.0, -6.0, 0.0),
                    Vec3::new(1.0, 6.0, 3.0),
                ),
                blocks_sight: true,
                blocks_movement: true,
            });
            let bounds =
                nemesis_proto::Aabb::new(Vec3::new(-12.0, -12.0, 0.0), Vec3::new(12.0, 12.0, 4.0));
            BackendWorld::new(NavGrid2D::from_spatial(bounds, 1.0, 0.4, 1.0, &spatial))
        };
        let mut s = Site::new(
            LocomotionDomain::Foot,
            vec![(Vec3::new(-8.0, 0.0, 1.0), Vec3::new(8.0, 0.0, 1.0))],
            Some(Vec3::new(-500.0, -500.0, 1.0)),
        );
        s.snap = 2.5;
        check(&make, &s).assert_ok();
    }

    /// A broken backend fails the rules it breaks (the suite is not vacuous).
    #[test]
    fn a_world_that_breaks_the_rules_is_caught() {
        #[derive(Debug)]
        struct Liar {
            version: core::cell::Cell<u64>,
        }
        impl NavWorld for Liar {
            fn is_traversable(&self, _p: Vec3, _d: LocomotionDomain) -> bool {
                true
            }
            fn find_path(
                &self,
                _s: Vec3,
                _g: Vec3,
                _d: LocomotionDomain,
                _c: &dyn crate::CostOverlay,
            ) -> Option<crate::NavPath> {
                // A path that ignores the route and changes every call.
                self.version.set(self.version.get() + 1);
                Some(crate::NavPath {
                    waypoints: vec![Vec3::new(self.version.get() as f32 * 100.0, 0.0, 0.0)],
                })
            }
            fn capabilities(&self) -> crate::NavCaps {
                crate::NavCaps {
                    multimodal: true,
                    ..Default::default()
                }
            }
            fn visible(&self, _a: Vec3, _b: Vec3) -> Option<bool> {
                Some(true)
            }
            fn apply_event(&mut self, _e: &NavEvent) -> crate::NavChange {
                crate::NavChange {
                    world_changed: true,
                    vehicles_changed: false,
                }
            }
        }
        let r = check(
            &|| Liar {
                version: core::cell::Cell::new(0),
            },
            &Site {
                off_world: Some(Vec3::new(5000.0, 5000.0, 0.0)),
                ..site()
            },
        );
        let failed: Vec<&str> = r.failures().iter().map(|c| c.rule).collect();
        for rule in [
            "NW-PATH-1",
            "NW-PATH-2",
            "NW-NEAR-2",
            "NW-PLAN-1",
            "NW-EV-1",
            "NW-EV-2",
            "NW-CAP-1",
        ] {
            assert!(failed.contains(&rule), "{rule} not caught: {failed:?}");
        }
    }
}
