//! The [`NavWorld`] conformance suite (rounds TEST-GAPS1 and BOT-CONTRACT1): the rules every [`NavWorld`]
//! implementation must keep, checked the same way in nemesis (on its own backends: a grid, a waypoint graph, a mesh,
//! the simulator's test worlds) and in each navigation library's adapter crate (causeway's `causeway-nemesis` runs it
//! on `CausewayNav` over its corpus worlds), so both sides of the contract are pinned by the same rules instead of each
//! re-deriving them. Built for nemesis's own tests and, for other crates, behind the feature `conformance` (meant for
//! dev-dependencies).
//!
//! An implementation describes a level it can answer for in a [`Site`] (routes that must connect, a point off the
//! world, events that change it, optional probes for the tactical queries) and calls [`check`] with a factory that
//! makes a fresh world (each call must build the same world). The [`Report`] lists every rule checked, by id;
//! [`Report::assert_ok`] panics with every failure at once. Rules gated by a capability are checked both ways: a
//! backend that does not claim it must answer "unsupported" ([`NavWorld`]'s defaults), and one that claims it must
//! answer within the rule.
//!
//! The rules (ids are stable; a new rule gets a new id):
//!
//! - `NW-PATH-1` both ends of every site route are traversable, and the route has a single-domain path: not empty,
//!   every point finite and traversable, ending within `snap` of the goal. It may leave the start out (a grid skips
//!   its start cell so a replan never backtracks; a mesh path inside two polygons can be the goal alone): a follower
//!   walks from where the agent is to the first point.
//! - `NW-PATH-2` paths are deterministic: asking twice on the same world and asking a fresh world give the same path.
//! - `NW-NEAR-1` `nearest` answers within `max_dist` of the point on every axis, and its answer is traversable
//!   (probed at both route ends within `snap`, and half a metre above the start within 1 m).
//! - `NW-NEAR-2` the point off the world (when the site has one) is not traversable and has no nearest point within 1 m.
//! - `NW-RAY-1` a `raycast` along a route stops on the segment (finite, no farther from either end than its length).
//! - `NW-ADAPT-1` a cost overlay that adds nothing (but is not [`NoOverlay`]) gives the same path, and
//!   [`WorldAsBackend`] answers the world's paths and traversability.
//! - `NW-PLAN-1` a plan (when the backend plans) has legs, starts at the request's position (within `snap`) and ends
//!   within `snap` of the goal; the first leg is refined; the first leg enters and the last exits with
//!   [`LegTransition::None`], and the last leg is on foot; each leg enters with the previous leg's exit and starts
//!   where it ended (within `snap`, plus [`SEAT_REACH`] across a vehicle transition); a vehicle leg names its vehicle
//!   and a foot leg none; refined legs have points (a leg inside one polygon can be its end alone); points and
//!   times are finite, times not negative and a leg's arrival not before its start; eta, cost and danger are
//!   finite; `made_at` is the request's tick; the plan id is not 0. Checked with a foot-only and an all-modes profile.
//! - `NW-PLAN-2` a foot-only profile gets foot legs only; legs only use modes of the request's profile.
//! - `NW-PLAN-3` a multimodal backend's plan ids are unique while held (the same request asked twice included; the
//!   second plan may supersede the entity's first), and it holds a plan until it is released: `check_plan` holds
//!   right after planning (every held plan checked before any is released: a rider's plan may lean on a driver's), `refine_leg` of leg 0 answers refined, and after `release_plan` `check_plan` reports
//!   `UnknownPlan` and `refine_leg` answers `None`.
//! - `NW-PLAN-4` a multimodal backend reports `UnknownPlan` for a plan it never made.
//! - `NW-PLAN-5` plans are deterministic: the same requests in the same order on a fresh world answer the same plans
//!   (a backend may weigh the plans it holds, so the order is part of the question).
//! - `NW-EV-1` a backend-specific event of a kind the backend does not know changes nothing (no change flags, the
//!   version stays).
//! - `NW-EV-2` the version never goes down; an event reported as `world_changed` moves it; an event that reports no
//!   change leaves it.
//! - `NW-EV-3` the same event sequence on two fresh worlds gives the same change reports, versions and paths.
//! - `NW-EV-4` `observe` on a tick with no vehicles and no pending work keeps the version and the paths.
//! - `NW-EV-5` a state event applied twice in a row changes nothing the second time (`BlockerCylinder` places *or
//!   moves* a blocker, so a backend may report placing it again as a change: it is left out).
//! - `NW-EV-6` a backend that takes events (`events`) reports a world change for at least one of the site's
//!   structural events (destruction, links, blockers), when the site has any.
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

use crate::backend::NavBackend;
use crate::world::{
    CostOverlay, LegMode, LegTransition, ModeSet, NavAgentProfile, NavCoverQuery, NavEvent,
    NavPlan, NavPlanRequest, NavStart, NavWorld, NoOverlay, PerchQuery, PlanError, PlanId,
    ReplanReason, WorldAsBackend,
};

/// How far a seat's entry or exit may lie from its vehicle's position, metres (a joint across a board or a dismount).
pub const SEAT_REACH: f32 = 6.0;

/// A level a backend answers for, with what the rules may ask of it.
#[derive(Clone, Debug)]
pub struct Site {
    /// The domain single-domain paths are asked in (usually `Foot`).
    pub domain: LocomotionDomain,
    /// Pairs of points that must connect in `domain` (and, on foot, through `plan`).
    pub routes: Vec<(Vec3, Vec3)>,
    /// How far from a route's goal its path may end, and a plan from the route's ends (the backend's snap), metres.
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

/// A cost overlay that adds nothing, but is not [`NoOverlay`] (plumbing must not depend on the type).
#[derive(Copy, Clone, Debug)]
struct Zero;

impl CostOverlay for Zero {
    fn cost_per_mille(&self, _mode: LegMode, _p: Vec3) -> u32 {
        0
    }
}

fn near(a: Vec3, b: Vec3, d: f32) -> bool {
    a.distance(b) <= d + 1e-3
}

fn plan_dist(a: Vec3, b: Vec3) -> f32 {
    ((a.x - b.x).powi(2) + (a.y - b.y).powi(2)).sqrt()
}

/// The first backend-specific event kind no backend is expected to know.
const UNKNOWN_CUSTOM_KIND: u16 = 0xFFF0;

fn unknown_custom() -> NavEvent {
    NavEvent::Custom(NavEventRecord {
        kind: UNKNOWN_CUSTOM_KIND,
        payload: vec![1, 2, 3],
    })
}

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
    let d = site.domain;
    for (i, &(a, b)) in site.routes.iter().enumerate() {
        for (what, p) in [("start", a), ("goal", b)] {
            if !w.is_traversable(p, d) {
                r.rule(
                    "NW-PATH-1",
                    false,
                    format!("route {i}: the {what} {p:?} is not traversable"),
                );
            }
        }
        let p = w.find_path(a, b, d, &NoOverlay);
        match &p {
            None => r.rule("NW-PATH-1", false, format!("route {i}: no path")),
            Some(p) => {
                let Some(&last) = p.waypoints.last() else {
                    r.rule("NW-PATH-1", false, format!("route {i}: empty path"));
                    continue;
                };
                let finite = p.waypoints.iter().all(|q| q.is_finite());
                let off = p.waypoints.iter().find(|&&q| !w.is_traversable(q, d));
                let dg = last.distance(b);
                r.rule(
                    "NW-PATH-1",
                    finite && off.is_none() && dg <= site.snap + 1e-3,
                    format!(
                        "route {i}: {} points, finite {finite}, first untraversable {off:?}, ends {dg:.2} m from the goal (snap {})",
                        p.waypoints.len(),
                        site.snap
                    ),
                );
            }
        }
        let again = w.find_path(a, b, d, &NoOverlay);
        let other = fresh.find_path(a, b, d, &NoOverlay);
        r.rule(
            "NW-PATH-2",
            again == p && other == p,
            format!(
                "route {i}: same world {}, fresh world {}",
                again == p,
                other == p
            ),
        );
        let zero = w.find_path(a, b, d, &Zero);
        let adapter = NavBackend::find_path(&WorldAsBackend(&w), a, b, d);
        let trav = NavBackend::is_traversable(&WorldAsBackend(&w), a, d) == w.is_traversable(a, d);
        r.rule(
            "NW-ADAPT-1",
            zero == p && adapter == p && trav,
            format!(
                "route {i}: zero overlay same path {}, WorldAsBackend same path {}, same traversability {trav}",
                zero == p,
                adapter == p
            ),
        );
        if let Some(hit) = w.raycast(a, b, d) {
            let len = a.distance(b);
            let on = hit.is_finite()
                && hit.distance(a) <= len + site.snap
                && hit.distance(b) <= len + site.snap;
            r.rule(
                "NW-RAY-1",
                on,
                format!("route {i}: raycast stopped at {hit:?}"),
            );
        }
    }
}

fn nearest<W: NavWorld>(make: &dyn Fn() -> W, site: &Site, r: &mut Report) {
    let w = make();
    for (i, &(a, b)) in site.routes.iter().enumerate() {
        for (p, max) in [
            (a, site.snap),
            (b, site.snap),
            (a + Vec3::new(0.0, 0.0, 0.5), 1.0),
        ] {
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

fn plan_shape(p: &NavPlan, req: &NavPlanRequest, snap: f32) -> Result<(), String> {
    let (Some(first), Some(last)) = (p.legs.first(), p.legs.last()) else {
        return Err("no legs".into());
    };
    if !near(first.start, req.start.position(), snap) {
        return Err(format!(
            "starts at {:?}, not at the request's {:?}",
            first.start,
            req.start.position()
        ));
    }
    if !near(last.end, req.goal, snap) {
        return Err(format!(
            "ends at {:?}, not near the goal {:?}",
            last.end, req.goal
        ));
    }
    if !first.refined {
        return Err("the first leg is not refined".into());
    }
    if first.enter != LegTransition::None {
        return Err(format!("the first leg enters with {:?}", first.enter));
    }
    if last.exit != LegTransition::None {
        return Err(format!("the last leg exits with {:?}", last.exit));
    }
    if last.mode.in_vehicle() {
        return Err(format!(
            "the last leg is {:?}; the goal is reached on foot",
            last.mode
        ));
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
        // across a vehicle transition the agent moves between a seat's entry / exit and the vehicle
        let reach = if pair[0].exit.vehicle().is_some() {
            snap + SEAT_REACH
        } else {
            snap
        };
        if !near(pair[1].start, pair[0].end, reach) {
            return Err(format!(
                "leg {} starts at {:?}, leg {i} ends at {:?}",
                i + 1,
                pair[1].start,
                pair[0].end
            ));
        }
    }
    for (i, l) in p.legs.iter().enumerate() {
        if l.refined && l.points.is_empty() {
            return Err(format!("leg {i} is refined but has no points"));
        }
        if !(l.points.iter().all(|w| w.pos.is_finite()) && l.start.is_finite() && l.end.is_finite())
        {
            return Err(format!("leg {i} has a non-finite point"));
        }
        if !(l.t_start_s.is_finite()
            && l.eta_s.is_finite()
            && l.t_start_s >= 0.0
            && l.eta_s >= l.t_start_s)
        {
            return Err(format!("leg {i} times {} / {}", l.t_start_s, l.eta_s));
        }
        if l.mode.in_vehicle() != l.vehicle.is_some() {
            return Err(format!(
                "leg {i} is {:?} with vehicle {:?}",
                l.mode, l.vehicle
            ));
        }
    }
    if !(p.eta_s.is_finite() && p.eta_s >= 0.0 && p.cost.is_finite() && p.danger.is_finite()) {
        return Err(format!(
            "plan eta {} cost {} danger {}",
            p.eta_s, p.cost, p.danger
        ));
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
    // every successful first request and every repeat, in order, for the determinism replay
    let mut calls: Vec<(NavPlanRequest, Result<NavPlan, PlanError>)> = Vec::new();
    for (i, &(a, b)) in site.routes.iter().enumerate() {
        for (base, modes) in [(100, ModeSet::FOOT_ONLY), (200, ModeSet::ALL)] {
            let req = request(site, base + i as u32, a, b, modes);
            let p = match w.plan(&req, &NoOverlay) {
                Err(PlanError::Unsupported) => {
                    r.rule(
                        "NW-PLAN-1",
                        !multimodal,
                        format!(
                            "route {i} ({modes:?}): plan unsupported (multimodal claimed: {multimodal})"
                        ),
                    );
                    continue;
                }
                Err(e) => {
                    r.rule(
                        "NW-PLAN-1",
                        false,
                        format!("route {i} ({modes:?}): no plan: {e:?}"),
                    );
                    continue;
                }
                Ok(p) => p,
            };
            let shape = plan_shape(&p, &req, site.snap);
            r.rule(
                "NW-PLAN-1",
                shape.is_ok(),
                format!("route {i} ({modes:?}): {} legs: {shape:?}", p.legs.len()),
            );
            let in_profile = p.legs.iter().all(|l| modes.contains(l.mode));
            let foot =
                modes != ModeSet::FOOT_ONLY || p.legs.iter().all(|l| l.mode == LegMode::Foot);
            r.rule(
                "NW-PLAN-2",
                foot && in_profile,
                format!(
                    "route {i} ({modes:?}): legs in the profile {in_profile}, foot-only kept {foot}"
                ),
            );
            if multimodal {
                // only a backend that holds plans owes unique ids (a single-domain one may number each plan 1)
                let unique = !held.iter().any(|(id, _)| *id == p.id);
                r.rule(
                    "NW-PLAN-3",
                    unique,
                    format!(
                        "route {i} ({modes:?}): plan id {:?} unique while held",
                        p.id
                    ),
                );
                held.push((p.id, req.entity));
            }
            calls.push((req.clone(), Ok(p.clone())));
            // the same request again while the first is held
            if multimodal {
                let again = w.plan(&req, &NoOverlay);
                if let Ok(q) = &again {
                    let unique = !held.iter().any(|(id, _)| *id == q.id);
                    r.rule(
                        "NW-PLAN-3",
                        unique,
                        format!(
                            "route {i} ({modes:?}): asked again while {:?} is held, got {:?}",
                            p.id, q.id
                        ),
                    );
                    // a backend may hold one plan per entity: the new plan supersedes the first
                    held.retain(|&(id, _)| id != p.id);
                    held.push((q.id, req.entity));
                }
                calls.push((req, again));
            }
        }
    }
    if multimodal {
        // Every held plan is checked before any is released: a ride may lean on another agent's plan (a rider
        // holds while the driver's plan holds the driver's seat), so releasing one plan may rightly end another.
        let checked: Vec<_> = held
            .iter()
            .map(|&(id, entity)| {
                (
                    w.check_plan(id, entity, site.now),
                    w.refine_leg(id, 0, None).map(|l| l.refined),
                )
            })
            .collect();
        for (&(id, entity), (before, refined)) in held.iter().zip(checked) {
            let now = site.now;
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
        for never in [PlanId(u32::MAX - 7), PlanId(u32::MAX)] {
            let c = w.check_plan(never, EntityId::new(1, 0), site.now);
            r.rule(
                "NW-PLAN-4",
                c == Err(ReplanReason::UnknownPlan),
                format!("a plan never made ({never:?}): {c:?}"),
            );
        }
    }
    // Determinism across fresh worlds: the same requests in the same order (a backend may weigh the plans it holds,
    // e.g. spreading agents over lanes) answer the same plans, ids included.
    let mut w2 = make();
    for (i, (req, p)) in calls.iter().enumerate() {
        let q = w2.plan(req, &NoOverlay);
        let same = q == *p;
        r.rule(
            "NW-PLAN-5",
            same,
            format!("call {i}: the same plan on a fresh world: {same}"),
        );
    }
}

fn events<W: NavWorld>(make: &dyn Fn() -> W, site: &Site, r: &mut Report) {
    let mut w = make();
    let caps = w.capabilities();
    let v0 = w.version();
    let c = w.apply_event(&unknown_custom());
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
    let structural = site.world_events.iter().any(|ev| {
        !matches!(
            ev,
            NavEvent::SeatOccupancy { .. } | NavEvent::VehicleGone { .. } | NavEvent::Custom(_)
        )
    });
    if caps.events && structural {
        let changed = trace_a.iter().any(|(c, _)| c.world_changed);
        r.rule(
            "NW-EV-6",
            changed,
            format!("a structural event among the site's changed the world: {changed}"),
        );
    }
    // A fresh world given the same sequence answers the same.
    let mut w2 = make();
    let _ = w2.apply_event(&unknown_custom());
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
    // Observe with no vehicles and no pending work.
    let mut w3 = make();
    let v = w3.version();
    let before: Vec<_> = site
        .routes
        .iter()
        .map(|&(a, b)| w3.find_path(a, b, site.domain, &NoOverlay))
        .collect();
    w3.observe(Tick(site.now.0 + 1), &[]);
    let after: Vec<_> = site
        .routes
        .iter()
        .map(|&(a, b)| w3.find_path(a, b, site.domain, &NoOverlay))
        .collect();
    r.rule(
        "NW-EV-4",
        w3.version() == v && before == after,
        format!(
            "observe with no vehicles: version {v} -> {}, same paths {}",
            w3.version(),
            before == after
        ),
    );
    // Each event twice in a row: the second changes nothing.
    let mut w4 = make();
    for (i, ev) in site.world_events.iter().enumerate() {
        let _ = w4.apply_event(ev);
        if matches!(ev, NavEvent::BlockerCylinder { .. }) {
            continue;
        }
        let v = w4.version();
        let again = w4.apply_event(ev);
        r.rule(
            "NW-EV-5",
            !again.world_changed && w4.version() == v,
            format!(
                "event {i} {ev:?} again: change {again:?}, version {v} -> {}",
                w4.version()
            ),
        );
    }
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
    use crate::{
        BackendWorld, NavGrid2D, NavMesh, PolyFlags, PolyId, WaypointFlags, WaypointGraph,
        WaypointId,
    };
    use nemesis_core::SpatialProxy;
    use nemesis_proto::{Aabb, ObstacleDelta, ObstacleId};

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
                (Vec3::new(0.5, 0.0, 0.0), Vec3::new(19.5, 10.0, 0.0)),
            ],
            None,
        );
        s.snap = 1.0;
        s.world_events = vec![
            NavEvent::LinkState {
                link: 1,
                open: true,
            },
            NavEvent::ObjectCollapsed { object: 3 },
        ];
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
        // The single-domain backend: paths, adapters, determinism, events and the "unsupported" side of the tactics.
        for rule in [
            "NW-PATH-1",
            "NW-PATH-2",
            "NW-ADAPT-1",
            "NW-PLAN-1",
            "NW-PLAN-5",
            "NW-EV-1",
            "NW-EV-2",
            "NW-EV-3",
            "NW-EV-4",
            "NW-EV-5",
            "NW-CAP-1",
        ] {
            assert!(r.rules().contains(&rule), "{rule} not checked: {r:?}");
        }
    }

    fn grid_world(wall: bool) -> BackendWorld<NavGrid2D> {
        let mut spatial = SpatialProxy::new();
        if wall {
            spatial.apply_delta(&ObstacleDelta::Upsert {
                id: ObstacleId(1),
                bounds: Aabb::new(Vec3::new(-1.0, -6.0, 0.0), Vec3::new(1.0, 6.0, 3.0)),
                blocks_sight: true,
                blocks_movement: true,
            });
        }
        let bounds = Aabb::new(Vec3::new(-12.0, -12.0, 0.0), Vec3::new(12.0, 12.0, 4.0));
        BackendWorld::new(NavGrid2D::from_spatial(bounds, 1.0, 0.4, 1.0, &spatial))
    }

    #[test]
    fn a_grid_world_conforms() {
        let route = (Vec3::new(-8.0, 0.0, 1.0), Vec3::new(8.0, 0.0, 1.0));
        for wall in [false, true] {
            let mut s = Site::new(
                LocomotionDomain::Foot,
                vec![route],
                Some(Vec3::new(-500.0, -500.0, 1.0)),
            );
            s.snap = 1.0;
            let r = check(&|| grid_world(wall), &s);
            r.assert_ok();
            for rule in ["NW-PATH-1", "NW-NEAR-2", "NW-ADAPT-1"] {
                assert!(
                    r.rules().contains(&rule),
                    "{rule} not checked (wall {wall})"
                );
            }
        }
    }

    #[test]
    fn a_mesh_world_conforms() {
        let make = || {
            let mut m = NavMesh::new(1.5);
            let square = |x0: f32| {
                vec![
                    Vec3::new(x0, -4.0, 0.0),
                    Vec3::new(x0 + 8.0, -4.0, 0.0),
                    Vec3::new(x0 + 8.0, 4.0, 0.0),
                    Vec3::new(x0, 4.0, 0.0),
                ]
            };
            m.add_polygon(PolyId(1), square(-8.0), PolyFlags::WALKABLE);
            m.add_polygon(PolyId(2), square(0.0), PolyFlags::WALKABLE);
            m.connect_portal_edge(
                PolyId(1),
                PolyId(2),
                Vec3::new(0.0, -4.0, 0.0),
                Vec3::new(0.0, 4.0, 0.0),
                1.0,
            );
            BackendWorld::new(m)
        };
        let mut s = Site::new(
            LocomotionDomain::Foot,
            vec![(Vec3::new(-6.0, 0.0, 0.0), Vec3::new(6.0, 1.0, 0.0))],
            None,
        );
        s.snap = 0.5;
        check(&make, &s).assert_ok();
    }

    /// A broken backend fails the rules it breaks (the suite is not vacuous): paths that ignore the route and change
    /// every call, events that all claim a change, tactics answered without the capability.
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
            "NW-ADAPT-1",
            "NW-NEAR-2",
            "NW-PLAN-1",
            "NW-EV-1",
            "NW-EV-2",
            "NW-EV-5",
            "NW-CAP-1",
        ] {
            assert!(failed.contains(&rule), "{rule} not caught: {failed:?}");
        }
    }

    /// A world whose version goes back and whose path ends elsewhere is caught too.
    #[test]
    fn a_world_whose_version_goes_back_is_caught() {
        #[derive(Debug)]
        struct Broken(u64);
        impl NavWorld for Broken {
            fn is_traversable(&self, _p: Vec3, _d: LocomotionDomain) -> bool {
                true
            }
            fn find_path(
                &self,
                start: Vec3,
                _goal: Vec3,
                _d: LocomotionDomain,
                _c: &dyn CostOverlay,
            ) -> Option<crate::NavPath> {
                Some(crate::NavPath {
                    waypoints: vec![start, start + Vec3::new(1.0, 0.0, 0.0)],
                })
            }
            fn apply_event(&mut self, _e: &NavEvent) -> crate::NavChange {
                self.0 = self.0.saturating_sub(1);
                crate::NavChange {
                    world_changed: true,
                    vehicles_changed: false,
                }
            }
            fn version(&self) -> u64 {
                self.0
            }
        }
        let mut s = Site::new(
            LocomotionDomain::Foot,
            vec![(Vec3::ZERO, Vec3::new(10.0, 0.0, 0.0))],
            None,
        );
        s.snap = 0.5;
        s.world_events = vec![NavEvent::ObjectCollapsed { object: 1 }];
        let r = check(&|| Broken(5), &s);
        let failed: Vec<&str> = r.failures().iter().map(|c| c.rule).collect();
        for rule in ["NW-PATH-1", "NW-EV-1", "NW-EV-2", "NW-EV-5"] {
            assert!(failed.contains(&rule), "{rule} not caught: {failed:?}");
        }
    }
}
