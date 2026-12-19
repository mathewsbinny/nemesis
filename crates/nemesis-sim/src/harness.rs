//! The proof harness (round NM-AAA-5): a host loop that runs the arena, the runtime and the agents' manager the way
//! battlefield-opfor's host does (weapon readings, craft states, seat guns, mode rules), and records one round's
//! metrics as the live sessions measure them; checks with bounds; the per-round report as JSON.
//!
//! A scenario ([`crate::scenarios`]) builds a [`SimHost`], runs it, and returns an [`Outcome`]: its metrics, its
//! checks and the past bugs it guards. `nemesis-regress` runs every scenario and writes the report; the regression
//! gate in CI fails on any failed check of a scenario that guards a fixed bug.

use std::collections::{BTreeMap, VecDeque};
use std::fmt::Write as _;
use std::rc::Rc;

use nemesis_ai::{
    CoverEnd, CoverEventKind, MemberId, MemberObservation, SquadAction, TacticalAgentManager,
};
use nemesis_core::{NemesisRuntime, RuntimeConfig, WorkBudget};
use nemesis_proto::fmath::DetMath;
use nemesis_proto::{
    AgentId, EntityId, EntityStateFlags, FactionId, Tick, Vec3, WorldSeed, WorldStepOutput,
};

use crate::arena::SimArena;
use crate::gridworld::GridCounters;
use crate::rules::MatchRules;
use crate::vehicle::VehicleKind;

/// What one bot did over the round (the host's own view, from its entity and commands).
#[derive(Clone, PartialEq, Default, Debug)]
pub struct BotTrack {
    /// Positions of the last 3 s (stuck test).
    trail: VecDeque<Vec3>,
    /// Ticks asked to move (speed over 0.5 m/s) while making under 0.5 m in 3 s, on foot.
    pub stuck_ticks: u32,
    pub stuck_run_max: u32,
    stuck_run: u32,
    /// Ticks that neither moved, fired nor turned, alive (idle).
    pub idle_ticks: u32,
    pub idle_run_max: u32,
    idle_run: u32,
    /// Aim jumps over 2 rad (yaw) in one tick.
    pub aim_snaps: u32,
    last_aim_yaw: Option<f32>,
    pub crouch_cmd_ticks: u32,
    pub jump_and_crouch_ticks: u32,
}

/// One round's recorded metrics.
#[derive(Clone, Debug, Default)]
pub struct RoundRecorder {
    pub ticks: u64,
    pub dt: f32,
    pub bots: BTreeMap<EntityId, BotTrack>,
    pub cover_claims: u32,
    pub cover_arrivals: u32,
    pub cover_superseded: u32,
    /// Superseded leaves on the tick of their claim (FIX-T6: a spot claimed before the arbitration).
    pub cover_superseded_on_claim: u32,
    claim_tick: BTreeMap<AgentId, Tick>,
    /// Step wall time, microseconds (not deterministic: reported, never gated).
    pub step_us: Vec<u32>,
}

/// The game's squad fields per bot entity index: (team, squad, leader).
pub type SquadFields = BTreeMap<u32, (u16, Option<u8>, bool)>;

/// A host loop around the arena, the runtime and the agents' manager.
#[derive(Debug)]
pub struct SimHost {
    pub arena: SimArena,
    pub rt: NemesisRuntime,
    pub mgr: TacticalAgentManager,
    pub rules: Option<MatchRules>,
    pub rec: RoundRecorder,
    pub tick: u64,
    pub grid: Option<Rc<GridCounters>>,
    /// Feed the game's magazine counters (`set_weapon_reading`), as battlefield-opfor does.
    pub feed_weapons: bool,
    /// The last output (for scenario probes).
    pub last: Option<WorldStepOutput>,
    /// The game's squad fields (team, squad, leader) per bot, polled once a second when set.
    pub squads: Option<SquadFields>,
}

impl SimHost {
    pub fn new(arena: SimArena, mgr: TacticalAgentManager, seed: u64) -> Self {
        let dt = arena_dt(&arena);
        Self {
            arena,
            rt: NemesisRuntime::new(RuntimeConfig {
                seed: WorldSeed(seed),
                replan_budget: WorkBudget {
                    max_items_per_tick: 64,
                },
                ..RuntimeConfig::default()
            }),
            mgr,
            rules: None,
            rec: RoundRecorder {
                dt,
                ..RoundRecorder::default()
            },
            tick: 0,
            grid: None,
            feed_weapons: true,
            last: None,
            squads: None,
        }
    }

    /// Game squads for every autonomous entity (the host's squad fields, synced once a second as phase 20's host).
    #[must_use]
    pub fn with_squads(mut self) -> Self {
        let players = self
            .arena
            .entities()
            .filter(|e| e.autonomous)
            .map(|e| (e.id.index(), (e.faction.0, None, false)))
            .collect();
        self.squads = Some(players);
        self
    }

    fn poll_squads(&mut self) {
        let Some(players) = self.squads.as_mut() else {
            return;
        };
        let obs: Vec<MemberObservation> = players
            .iter()
            .map(|(&id, &(team, squad, leader))| MemberObservation {
                member: MemberId(id),
                team: FactionId(team),
                squad,
                is_leader: leader,
                human: false,
                agent: Some(AgentId::new(id, 0)),
            })
            .collect();
        let now = self.mgr.clock_s();
        let mut actions = self.mgr.sync_game_squads(&obs, now);
        actions.extend(self.mgr.take_squad_actions());
        for a in actions {
            match a {
                SquadAction::Join { member, squad, .. } => {
                    if let Some(p) = players.get_mut(&member.0) {
                        p.1 = Some(squad);
                        p.2 = false;
                    }
                }
                SquadAction::MakeLeader {
                    member,
                    team,
                    squad,
                } => {
                    for p in players.values_mut() {
                        if p.0 == team.0 && p.1 == Some(squad) {
                            p.2 = false;
                        }
                    }
                    if let Some(p) = players.get_mut(&member.0) {
                        p.2 = true;
                    }
                }
                SquadAction::PlaceOrder { .. } => {}
            }
        }
    }

    /// Mode rules, published to the manager now and on every change.
    #[must_use]
    pub fn with_rules(mut self, rules: MatchRules) -> Self {
        rules.publish(&mut self.mgr);
        self.rules = Some(rules);
        self
    }

    /// The synthetic world's counters, for the report.
    #[must_use]
    pub fn with_grid(mut self, counters: Rc<GridCounters>) -> Self {
        self.grid = Some(counters);
        self
    }

    /// One tick: host reads in, step, record, apply, rules. The output stays in [`Self::last`].
    pub fn step(&mut self) {
        self.tick += 1;
        let t = Tick(self.tick);
        // What battlefield-opfor gives the manager every frame: magazines, craft states, seat guns.
        let mut seated = Vec::new();
        for e in self.arena.entities() {
            if self.feed_weapons
                && let Some(w) = e.weapon
            {
                self.mgr.set_weapon_reading(e.id.index(), Some(w.reading()));
            }
            if let Some((v, seat)) = self.arena.seat_of(e.id) {
                seated.push((e.id, v, seat));
            }
        }
        for (who, v, seat) in &seated {
            if let Some(veh) = self.arena.vehicle(*v) {
                let craft = if *seat == 0 { veh.craft_state() } else { None };
                self.mgr.set_craft(*who, craft);
                self.mgr.set_seat_gun(*who, veh.armed(*seat));
            }
        }
        let input = self.arena.build_step_input(t);
        let started = std::time::Instant::now();
        let out = self.rt.step(&input, &mut self.mgr);
        let us = started.elapsed().as_micros().min(u128::from(u32::MAX)) as u32;
        self.rec.step_us.push(us);
        self.record(&out);
        self.arena.apply_step_output(&out);
        if let Some(r) = self.rules.as_mut()
            && r.step(&mut self.arena, &out)
        {
            r.publish(&mut self.mgr);
        }
        self.rec.ticks += 1;
        self.last = Some(out);
        let per_s = (1.0 / self.rec.dt.max(1e-3)).round() as u64;
        if per_s > 0 && self.tick.is_multiple_of(per_s) {
            self.poll_squads();
        }
    }

    /// Runs for `secs` simulated seconds.
    pub fn run_for(&mut self, secs: f32) {
        let n = (secs / self.rec.dt.max(1e-4)).round() as u64;
        for _ in 0..n {
            self.step();
        }
    }

    /// Runs until `done` or `secs` pass; whether `done` held.
    pub fn run_until(&mut self, secs: f32, mut done: impl FnMut(&Self) -> bool) -> bool {
        let n = (secs / self.rec.dt.max(1e-4)).round() as u64;
        for _ in 0..n {
            self.step();
            if done(self) {
                return true;
            }
        }
        false
    }

    /// Simulated seconds so far.
    pub fn seconds(&self) -> f32 {
        self.tick as f32 * self.rec.dt
    }

    fn record(&mut self, out: &WorldStepOutput) {
        let window = (3.0 / self.rec.dt.max(1e-3)) as usize;
        for c in &out.commands {
            let Some(e) = self.arena.entity(c.entity_id) else {
                continue;
            };
            if !e.flags.contains(EntityStateFlags::ALIVE) {
                continue;
            }
            let riding = e.flags.contains(EntityStateFlags::IN_VEHICLE);
            let b = self.rec.bots.entry(c.entity_id).or_default();
            let pos = e.transform.position;
            b.trail.push_back(pos);
            while b.trail.len() > window {
                b.trail.pop_front();
            }
            let span = b.trail.front().map_or(f32::MAX, |f| f.distance(pos));
            let asked = c.desired_speed > 0.5 && c.move_dir.length_sq() > 0.01;
            if !riding && asked && b.trail.len() >= window && span < 0.5 {
                b.stuck_ticks += 1;
                b.stuck_run += 1;
                b.stuck_run_max = b.stuck_run_max.max(b.stuck_run);
            } else {
                b.stuck_run = 0;
            }
            let fired = c.actions.contains(nemesis_proto::ActionFlags::FIRE_PRIMARY);
            let aim = c.aim_dir;
            let yaw = (aim.x * aim.x + aim.y * aim.y > 1e-6).then(|| aim.y.det_atan2(aim.x));
            let turned = match (b.last_aim_yaw, yaw) {
                (Some(a), Some(y)) => {
                    let d = wrap(y - a).abs();
                    if d > 2.0 {
                        b.aim_snaps += 1;
                    }
                    d > 0.01
                }
                _ => false,
            };
            if yaw.is_some() {
                b.last_aim_yaw = yaw;
            }
            if !riding && !asked && !fired && !turned && span < 0.5 && b.trail.len() >= window {
                b.idle_ticks += 1;
                b.idle_run += 1;
                b.idle_run_max = b.idle_run_max.max(b.idle_run);
            } else {
                b.idle_run = 0;
            }
            let crouch = c.actions.contains(nemesis_proto::ActionFlags::CROUCH);
            b.crouch_cmd_ticks += u32::from(crouch);
            b.jump_and_crouch_ticks +=
                u32::from(crouch && c.actions.contains(nemesis_proto::ActionFlags::JUMP));
        }
        for ev in self.mgr.take_cover_events() {
            match ev.event.kind {
                CoverEventKind::Claim => {
                    self.rec.cover_claims += 1;
                    self.rec.claim_tick.insert(ev.agent, ev.event.tick);
                }
                CoverEventKind::Arrive => self.rec.cover_arrivals += 1,
                CoverEventKind::Leave(CoverEnd::Superseded) => {
                    self.rec.cover_superseded += 1;
                    if self.rec.claim_tick.get(&ev.agent) == Some(&ev.event.tick) {
                        self.rec.cover_superseded_on_claim += 1;
                    }
                }
                CoverEventKind::Leave(_) | CoverEventKind::Peek => {}
            }
        }
    }

    /// The round's report.
    pub fn report(&self) -> RoundReport {
        let dt = self.rec.dt;
        let mut r = RoundReport {
            seconds: self.seconds(),
            ticks: self.tick,
            ..RoundReport::default()
        };
        let mut teams: BTreeMap<FactionId, TeamReport> = BTreeMap::new();
        for e in self.arena.entities() {
            if !e.autonomous {
                continue;
            }
            let t = teams.entry(e.faction).or_insert_with(|| TeamReport {
                team: e.faction.0,
                ..TeamReport::default()
            });
            let m = e.metrics;
            t.bots += 1;
            t.kills += m.kills;
            t.deaths += m.deaths;
            t.rounds_fired += m.rounds_fired;
            t.hits += m.hits;
            t.alive_ticks += m.ticks_alive;
            t.crouched_ticks += m.ticks_crouched;
            t.sprint_ticks += m.ticks_sprinting;
            t.distance_m += m.distance_m;
            if let Some(b) = self.rec.bots.get(&e.id) {
                t.stuck_s += b.stuck_ticks as f32 * dt;
                t.stuck_max_s = t.stuck_max_s.max(b.stuck_run_max as f32 * dt);
                t.idle_s += b.idle_ticks as f32 * dt;
                t.idle_max_s = t.idle_max_s.max(b.idle_run_max as f32 * dt);
                t.aim_snaps += b.aim_snaps;
                t.crouch_cmd_ticks += b.crouch_cmd_ticks;
                t.jump_and_crouch_ticks += b.jump_and_crouch_ticks;
            }
            if let Some(ns) = self.mgr.nav_status(AgentId::new(e.id.index(), 0)) {
                let s = ns.stats;
                r.nav.plans += s.plans;
                r.nav.replans_world += s.replans_world;
                r.nav.replans_check += s.replans_check;
                r.nav.replans_stuck += s.replans_stuck;
                r.nav.failures += s.failures;
                r.nav.deferred += s.deferred;
                r.nav.mounts += s.mounts;
                r.nav.dismounts += s.dismounts;
                r.nav.ride_stalls += s.ride_stalls;
                r.nav.off_plan_seats += s.off_plan_seats;
                r.nav.board_timeouts += s.board_timeouts;
                if ns.phase != nemesis_ai::LegPhase::Idle {
                    r.nav.holding_plan += 1;
                }
            }
        }
        r.teams = teams.into_values().collect();
        for v in self.arena.vehicles() {
            let m = v.metrics;
            r.vehicles.push(VehicleReport {
                entity: v.id.index(),
                kind: match v.kind {
                    VehicleKind::Ground(_) => "ground",
                    VehicleKind::Heli(_) => "heli",
                    VehicleKind::Boat(_) => "boat",
                },
                driven_s: m.driven_ticks as f32 * dt,
                stuck_s: m.stuck_ticks as f32 * dt,
                stuck_max_s: m.stuck_run_max as f32 * dt,
                blocked_s: m.blocked_ticks as f32 * dt,
                grounded_pilot_s: m.grounded_pilot_ticks as f32 * dt,
                airborne_s: m.airborne_ticks as f32 * dt,
                distance_m: m.distance_m,
                mounts: m.mounts,
                dismounts: m.dismounts,
                refused_mounts: m.refused_mounts,
            });
        }
        r.cover = CoverReport {
            claims: self.rec.cover_claims,
            arrivals: self.rec.cover_arrivals,
            superseded: self.rec.cover_superseded,
            superseded_on_claim: self.rec.cover_superseded_on_claim,
        };
        let u = self.mgr.use_board().stats;
        r.objectives.use_claims = u.claims;
        r.objectives.uses_started = u.uses_started;
        r.objectives.use_timeouts = u.timeouts;
        if let Some(g) = &self.grid {
            r.world = Some(WorldReport {
                plans: g.plans.get(),
                searches: g.searches.get(),
                expansions: g.expansions.get(),
                no_path: g.no_path.get(),
                off_mesh: g.off_mesh.get(),
                checks: g.checks.get(),
                checks_failed: g.checks_failed.get(),
                events: g.events.get(),
                parts_destroyed: g.parts_destroyed.get(),
                boardings_planned: g.boardings_planned.get(),
                deferred: g.deferred.get(),
            });
        }
        r.ceiling_stops = self.arena.ceiling_stops;
        let mut us = self.rec.step_us.clone();
        us.sort_unstable();
        if let Some(&max) = us.last() {
            r.step_us_p50 = us[us.len() / 2];
            r.step_us_p99 = us[(us.len() * 99 / 100).min(us.len() - 1)];
            r.step_us_max = max;
        }
        r
    }
}

fn arena_dt(a: &SimArena) -> f32 {
    a.dt_seconds()
}

fn wrap(a: f32) -> f32 {
    (a + core::f32::consts::PI).rem_euclid(core::f32::consts::TAU) - core::f32::consts::PI
}

/// One team's numbers.
#[derive(Clone, PartialEq, Default, Debug)]
pub struct TeamReport {
    pub team: u16,
    pub bots: u32,
    pub kills: u32,
    pub deaths: u32,
    pub rounds_fired: u32,
    pub hits: u32,
    pub alive_ticks: u32,
    pub crouched_ticks: u32,
    pub sprint_ticks: u32,
    pub distance_m: f32,
    /// Bot-seconds asked to move but held in place (on foot).
    pub stuck_s: f32,
    pub stuck_max_s: f32,
    /// Bot-seconds doing nothing at all.
    pub idle_s: f32,
    pub idle_max_s: f32,
    pub aim_snaps: u32,
    pub crouch_cmd_ticks: u32,
    pub jump_and_crouch_ticks: u32,
}

/// One vehicle's numbers.
#[derive(Clone, PartialEq, Default, Debug)]
pub struct VehicleReport {
    pub entity: u32,
    pub kind: &'static str,
    pub driven_s: f32,
    pub stuck_s: f32,
    pub stuck_max_s: f32,
    pub blocked_s: f32,
    pub grounded_pilot_s: f32,
    pub airborne_s: f32,
    pub distance_m: f32,
    pub mounts: u32,
    pub dismounts: u32,
    pub refused_mounts: u32,
}

/// The leg executors' totals.
#[derive(Clone, PartialEq, Default, Debug)]
pub struct NavReport {
    pub plans: u32,
    pub replans_world: u32,
    pub replans_check: u32,
    pub replans_stuck: u32,
    pub failures: u32,
    pub deferred: u32,
    pub mounts: u32,
    pub dismounts: u32,
    pub ride_stalls: u32,
    pub off_plan_seats: u32,
    pub board_timeouts: u32,
    /// Bots with a plan in hand at the end.
    pub holding_plan: u32,
}

/// Cover use.
#[derive(Clone, PartialEq, Default, Debug)]
pub struct CoverReport {
    pub claims: u32,
    pub arrivals: u32,
    pub superseded: u32,
    pub superseded_on_claim: u32,
}

/// Objective use (M-COMs, flags).
#[derive(Clone, PartialEq, Default, Debug)]
pub struct ObjectiveReport {
    pub use_claims: u32,
    pub uses_started: u32,
    pub use_timeouts: u32,
}

/// The synthetic world's counters.
#[derive(Clone, PartialEq, Default, Debug)]
pub struct WorldReport {
    pub plans: u32,
    pub searches: u32,
    pub expansions: u64,
    pub no_path: u32,
    pub off_mesh: u32,
    pub checks: u32,
    pub checks_failed: u32,
    pub events: u32,
    pub parts_destroyed: u32,
    pub boardings_planned: u32,
    pub deferred: u32,
}

/// One round's report.
#[derive(Clone, PartialEq, Default, Debug)]
pub struct RoundReport {
    pub seconds: f32,
    pub ticks: u64,
    pub teams: Vec<TeamReport>,
    pub vehicles: Vec<VehicleReport>,
    pub nav: NavReport,
    pub cover: CoverReport,
    pub objectives: ObjectiveReport,
    pub world: Option<WorldReport>,
    pub ceiling_stops: u32,
    pub step_us_p50: u32,
    pub step_us_p99: u32,
    pub step_us_max: u32,
}

/// How a check compares.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub enum Cmp {
    AtLeast,
    AtMost,
    Equal,
}

/// One gated number.
#[derive(Clone, PartialEq, Debug)]
pub struct Check {
    pub name: String,
    pub value: f64,
    pub cmp: Cmp,
    pub bound: f64,
}

impl Check {
    pub fn pass(&self) -> bool {
        match self.cmp {
            Cmp::AtLeast => self.value >= self.bound,
            Cmp::AtMost => self.value <= self.bound,
            Cmp::Equal => (self.value - self.bound).abs() < 1e-9,
        }
    }
}

/// Whether a scenario guards a fixed bug (gated) or reproduces an open one (reported, the gate does not fail on it).
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub enum Status {
    /// Every check must pass.
    Fixed,
    /// A bug not fixed yet (its round named in `note`): the checks state the bar it must reach; failing is expected.
    Open,
}

/// What one scenario run gives.
#[derive(Clone, Debug)]
pub struct Outcome {
    pub id: &'static str,
    pub title: &'static str,
    /// The past bugs it guards (ids as in `regress/bugs.tsv`).
    pub bugs: &'static [&'static str],
    pub status: Status,
    pub note: &'static str,
    pub checks: Vec<Check>,
    pub rounds: Vec<RoundReport>,
}

impl Outcome {
    pub fn new(
        id: &'static str,
        title: &'static str,
        bugs: &'static [&'static str],
        status: Status,
    ) -> Self {
        Self {
            id,
            title,
            bugs,
            status,
            note: "",
            checks: Vec::new(),
            rounds: Vec::new(),
        }
    }

    pub fn at_least(&mut self, name: &str, value: f64, bound: f64) -> &mut Self {
        self.push(name, value, Cmp::AtLeast, bound)
    }

    pub fn at_most(&mut self, name: &str, value: f64, bound: f64) -> &mut Self {
        self.push(name, value, Cmp::AtMost, bound)
    }

    pub fn equal(&mut self, name: &str, value: f64, bound: f64) -> &mut Self {
        self.push(name, value, Cmp::Equal, bound)
    }

    fn push(&mut self, name: &str, value: f64, cmp: Cmp, bound: f64) -> &mut Self {
        self.checks.push(Check {
            name: name.to_string(),
            value,
            cmp,
            bound,
        });
        self
    }

    /// Every check passes.
    pub fn pass(&self) -> bool {
        self.checks.iter().all(Check::pass)
    }

    /// Whether the gate fails on it: a fixed bug's scenario with a failed check.
    pub fn gate_fails(&self) -> bool {
        self.status == Status::Fixed && !self.pass()
    }

    /// The failed checks, one per line.
    pub fn failures(&self) -> String {
        let mut s = String::new();
        for c in self.checks.iter().filter(|c| !c.pass()) {
            let _ = writeln!(
                s,
                "  {}: {} (bound {:?} {})",
                c.name, c.value, c.cmp, c.bound
            );
        }
        s
    }
}

// ---- JSON (nemesis has no dependencies: a small writer) ----

fn esc(s: &str) -> String {
    let mut o = String::with_capacity(s.len() + 2);
    o.push('"');
    for ch in s.chars() {
        match ch {
            '"' => o.push_str("\\\""),
            '\\' => o.push_str("\\\\"),
            '\n' => o.push_str("\\n"),
            c if (c as u32) < 0x20 => {
                let _ = write!(o, "\\u{:04x}", c as u32);
            }
            c => o.push(c),
        }
    }
    o.push('"');
    o
}

fn num(v: f64) -> String {
    if v.is_finite() {
        let r = (v * 1000.0).round() / 1000.0;
        if r == r.trunc() && r.abs() < 1e15 {
            format!("{}", r as i64)
        } else {
            format!("{r}")
        }
    } else {
        "null".to_string()
    }
}

/// A JSON object written field by field.
struct Obj(String, bool);

impl Obj {
    fn new() -> Self {
        Self(String::from("{"), false)
    }
    fn raw(&mut self, k: &str, v: &str) -> &mut Self {
        if self.1 {
            self.0.push(',');
        }
        self.1 = true;
        self.0.push_str(&esc(k));
        self.0.push(':');
        self.0.push_str(v);
        self
    }
    fn n(&mut self, k: &str, v: f64) -> &mut Self {
        self.raw(k, &num(v))
    }
    fn s(&mut self, k: &str, v: &str) -> &mut Self {
        self.raw(k, &esc(v))
    }
    fn done(&mut self) -> String {
        self.0.push('}');
        std::mem::take(&mut self.0)
    }
}

fn arr(items: impl Iterator<Item = String>) -> String {
    let v: Vec<String> = items.collect();
    format!("[{}]", v.join(","))
}

impl RoundReport {
    /// The report as a JSON object.
    pub fn to_json(&self) -> String {
        let teams = arr(self.teams.iter().map(|t| {
            Obj::new()
                .n("team", f64::from(t.team))
                .n("bots", f64::from(t.bots))
                .n("kills", f64::from(t.kills))
                .n("deaths", f64::from(t.deaths))
                .n("rounds_fired", f64::from(t.rounds_fired))
                .n("hits", f64::from(t.hits))
                .n(
                    "hit_rate",
                    if t.rounds_fired == 0 {
                        0.0
                    } else {
                        f64::from(t.hits) / f64::from(t.rounds_fired)
                    },
                )
                .n(
                    "crouch_share",
                    if t.alive_ticks == 0 {
                        0.0
                    } else {
                        f64::from(t.crouched_ticks) / f64::from(t.alive_ticks)
                    },
                )
                .n(
                    "sprint_share",
                    if t.alive_ticks == 0 {
                        0.0
                    } else {
                        f64::from(t.sprint_ticks) / f64::from(t.alive_ticks)
                    },
                )
                .n("distance_m", f64::from(t.distance_m))
                .n("stuck_s", f64::from(t.stuck_s))
                .n("stuck_max_s", f64::from(t.stuck_max_s))
                .n("idle_s", f64::from(t.idle_s))
                .n("idle_max_s", f64::from(t.idle_max_s))
                .n("aim_snaps", f64::from(t.aim_snaps))
                .done()
        }));
        let vehicles = arr(self.vehicles.iter().map(|v| {
            Obj::new()
                .n("entity", f64::from(v.entity))
                .s("kind", v.kind)
                .n("driven_s", f64::from(v.driven_s))
                .n("stuck_s", f64::from(v.stuck_s))
                .n("stuck_max_s", f64::from(v.stuck_max_s))
                .n("blocked_s", f64::from(v.blocked_s))
                .n("grounded_pilot_s", f64::from(v.grounded_pilot_s))
                .n("airborne_s", f64::from(v.airborne_s))
                .n("distance_m", f64::from(v.distance_m))
                .n("mounts", f64::from(v.mounts))
                .n("dismounts", f64::from(v.dismounts))
                .n("refused_mounts", f64::from(v.refused_mounts))
                .done()
        }));
        let n = &self.nav;
        let nav = Obj::new()
            .n("plans", f64::from(n.plans))
            .n("replans_world", f64::from(n.replans_world))
            .n("replans_check", f64::from(n.replans_check))
            .n("replans_stuck", f64::from(n.replans_stuck))
            .n("failures", f64::from(n.failures))
            .n("deferred", f64::from(n.deferred))
            .n("mounts", f64::from(n.mounts))
            .n("dismounts", f64::from(n.dismounts))
            .n("ride_stalls", f64::from(n.ride_stalls))
            .n("off_plan_seats", f64::from(n.off_plan_seats))
            .n("board_timeouts", f64::from(n.board_timeouts))
            .n("holding_plan", f64::from(n.holding_plan))
            .done();
        let c = &self.cover;
        let cover = Obj::new()
            .n("claims", f64::from(c.claims))
            .n("arrivals", f64::from(c.arrivals))
            .n("superseded", f64::from(c.superseded))
            .n("superseded_on_claim", f64::from(c.superseded_on_claim))
            .done();
        let o = &self.objectives;
        let objectives = Obj::new()
            .n("use_claims", f64::from(o.use_claims))
            .n("uses_started", f64::from(o.uses_started))
            .n("use_timeouts", f64::from(o.use_timeouts))
            .done();
        let world = self.world.as_ref().map_or("null".to_string(), |w| {
            Obj::new()
                .n("plans", f64::from(w.plans))
                .n("searches", f64::from(w.searches))
                .n("expansions", w.expansions as f64)
                .n("no_path", f64::from(w.no_path))
                .n("off_mesh", f64::from(w.off_mesh))
                .n("checks", f64::from(w.checks))
                .n("checks_failed", f64::from(w.checks_failed))
                .n("events", f64::from(w.events))
                .n("parts_destroyed", f64::from(w.parts_destroyed))
                .n("boardings_planned", f64::from(w.boardings_planned))
                .n("deferred", f64::from(w.deferred))
                .done()
        });
        Obj::new()
            .n("seconds", f64::from(self.seconds))
            .n("ticks", self.ticks as f64)
            .raw("teams", &teams)
            .raw("vehicles", &vehicles)
            .raw("nav", &nav)
            .raw("cover", &cover)
            .raw("objectives", &objectives)
            .raw("world", &world)
            .n("ceiling_stops", f64::from(self.ceiling_stops))
            .n("step_us_p50", f64::from(self.step_us_p50))
            .n("step_us_p99", f64::from(self.step_us_p99))
            .n("step_us_max", f64::from(self.step_us_max))
            .done()
    }
}

impl Outcome {
    /// The outcome as a JSON object.
    pub fn to_json(&self) -> String {
        let checks = arr(self.checks.iter().map(|c| {
            Obj::new()
                .s("name", &c.name)
                .n("value", c.value)
                .s(
                    "cmp",
                    match c.cmp {
                        Cmp::AtLeast => ">=",
                        Cmp::AtMost => "<=",
                        Cmp::Equal => "==",
                    },
                )
                .n("bound", c.bound)
                .raw("pass", if c.pass() { "true" } else { "false" })
                .done()
        }));
        Obj::new()
            .s("id", self.id)
            .s("title", self.title)
            .raw("bugs", &arr(self.bugs.iter().map(|b| esc(b))))
            .s(
                "status",
                match self.status {
                    Status::Fixed => "fixed",
                    Status::Open => "open",
                },
            )
            .s("note", self.note)
            .raw("pass", if self.pass() { "true" } else { "false" })
            .raw(
                "gate_fails",
                if self.gate_fails() { "true" } else { "false" },
            )
            .raw("checks", &checks)
            .raw("rounds", &arr(self.rounds.iter().map(RoundReport::to_json)))
            .done()
    }
}

/// The whole report: every outcome, and the gate's verdict.
pub fn report_json(outcomes: &[Outcome]) -> String {
    let gate_failed: Vec<&str> = outcomes
        .iter()
        .filter(|o| o.gate_fails())
        .map(|o| o.id)
        .collect();
    Obj::new()
        .s("schema", "nemesis-regress/1")
        .n("scenarios", outcomes.len() as f64)
        .n(
            "fixed",
            outcomes
                .iter()
                .filter(|o| o.status == Status::Fixed)
                .count() as f64,
        )
        .n(
            "open",
            outcomes.iter().filter(|o| o.status == Status::Open).count() as f64,
        )
        .raw("gate_failed", &arr(gate_failed.iter().map(|s| esc(s))))
        .raw("outcomes", &arr(outcomes.iter().map(Outcome::to_json)))
        .done()
}

/// `id` + a point, for scenario code that names spots.
pub fn v3(x: f32, y: f32, z: f32) -> Vec3 {
    Vec3::new(x, y, z)
}

/// The agent id the runtime gives an entity's first agent.
pub fn agent_of(e: EntityId) -> AgentId {
    AgentId::new(e.index(), 0)
}
