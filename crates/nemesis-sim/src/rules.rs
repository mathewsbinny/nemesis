//! Shared game-mode rules for scripted hosts (round SIM-1): Conquest, Rush and Squad Deathmatch, tickets, scores and
//! respawns, the game's side of a match as a host reads it. Before, each scenario carried its own copy (phase 13, 16
//! and 20's fakes); these are the one implementation that `nemesis-sim` scenarios and other hosts' simulations (a
//! real-level twin) both run.
//!
//! The rules read the arena (who stands where, who died) and the agents' commands (who holds the interact input),
//! change the match state, and tell the agents what every player's HUD shows: objectives, their owners and charges,
//! tickets and scores ([`MatchRules::publish`]). They never read an agent's internal state.
//!
//! The numbers are the defaults of the game the hosts play (BFBC2: Rush's 2 m / 30 degree use test with 2 s to arm
//! and 5 s to defuse, round BOT-RUSH-2); each is a field, so a host sets its own. Deterministic: entities in id order,
//! objectives in list order, and fixed-step time.

use std::collections::BTreeMap;

use nemesis_ai::{
    ChargeState, ModeState, ObjectiveState, TacticalAgentManager, TeamScore, UseKind, UsePoint,
    ZoneObjective,
};
use nemesis_proto::{
    ActionFlags, AgentCommand, EntityId, EntityStateFlags, FactionId, Tick, Vec3, WorldEvent,
    WorldStepOutput, ZoneId,
};

use crate::arena::SimArena;
use crate::metrics::Kill;

// ---------------------------------------------------------------------------------------------------------------
// Conquest
// ---------------------------------------------------------------------------------------------------------------

/// One Conquest flag.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct Flag {
    pub zone: ZoneId,
    pub position: Vec3,
    /// Soldiers within this flat distance (and `ConquestTuning::capture_height_m` up or down) count.
    pub radius_m: f32,
    /// The team that holds it (`None`: neutral).
    pub owner: Option<FactionId>,
    /// The team whose bar is on the flag, and how full it is (`0..=1`; full: owned by it).
    pub bar_team: Option<FactionId>,
    pub bar: f32,
    /// A team other than the owner stands on it.
    pub contested: bool,
}

impl Flag {
    /// A flag owned by `owner` (full bar), or neutral.
    pub fn new(zone: ZoneId, position: Vec3, radius_m: f32, owner: Option<FactionId>) -> Self {
        Self {
            zone,
            position,
            radius_m,
            owner,
            bar_team: owner,
            bar: if owner.is_some() { 1.0 } else { 0.0 },
            contested: false,
        }
    }
}

/// Conquest's numbers.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct ConquestTuning {
    /// Seconds for one soldier to fill an empty bar (and as long to drain a full enemy one).
    pub capture_s: f32,
    /// At most this many soldiers speed a capture up.
    pub max_capturers: u32,
    pub capture_height_m: f32,
    /// A team holding fewer flags than another loses a ticket every this many seconds.
    pub bleed_interval_s: f32,
    /// Tickets a team loses per death.
    pub tickets_per_death: u32,
}

impl Default for ConquestTuning {
    fn default() -> Self {
        Self {
            capture_s: 10.0,
            max_capturers: 3,
            capture_height_m: 5.0,
            bleed_interval_s: 5.0,
            tickets_per_death: 1,
        }
    }
}

/// One team's tickets.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub struct Tickets {
    pub team: FactionId,
    pub left: u32,
    pub start: u32,
}

/// Conquest: flags captured by standing on them, tickets lost to deaths and to holding fewer flags.
#[derive(Clone, PartialEq, Debug)]
pub struct Conquest {
    /// The mode's name the agents get (`ModeState::mode`).
    pub mode_name: String,
    pub flags: Vec<Flag>,
    pub tickets: Vec<Tickets>,
    pub tuning: ConquestTuning,
    /// Captures and neutralisations so far: (second, zone, new owner).
    pub log: Vec<(f32, ZoneId, Option<FactionId>)>,
    bleed: BTreeMap<FactionId, f32>,
}

impl Conquest {
    /// Two or more teams with `tickets` each.
    pub fn new(mode_name: &str, flags: Vec<Flag>, teams: &[FactionId], tickets: u32) -> Self {
        Self {
            mode_name: mode_name.to_string(),
            flags,
            tickets: teams
                .iter()
                .map(|&team| Tickets {
                    team,
                    left: tickets,
                    start: tickets,
                })
                .collect(),
            tuning: ConquestTuning::default(),
            log: Vec::new(),
            bleed: BTreeMap::new(),
        }
    }

    /// Flags `team` holds.
    pub fn flags_held(&self, team: FactionId) -> u32 {
        self.flags.iter().filter(|f| f.owner == Some(team)).count() as u32
    }

    /// `team`'s tickets left.
    pub fn tickets_left(&self, team: FactionId) -> Option<u32> {
        self.tickets.iter().find(|t| t.team == team).map(|t| t.left)
    }

    fn lose_tickets(&mut self, team: FactionId, n: u32) {
        if let Some(t) = self.tickets.iter_mut().find(|t| t.team == team) {
            t.left = t.left.saturating_sub(n);
        }
    }

    /// One fixed step: captures, then the bleed. Queues a `ZoneControlChanged` event for each change of owner.
    /// Returns whether anything the HUD shows changed.
    pub fn tick(&mut self, arena: &mut SimArena, now_s: f32) -> bool {
        let dt = arena.dt_seconds();
        let mut changed = false;
        for f in &mut self.flags {
            let mut present: BTreeMap<FactionId, u32> = BTreeMap::new();
            for e in arena.entities() {
                if e.on_foot()
                    && e.flags.contains(EntityStateFlags::ALIVE)
                    && flat_distance(e.transform.position, f.position) <= f.radius_m
                    && (e.transform.position.z - f.position.z).abs() <= self.tuning.capture_height_m
                {
                    *present.entry(e.faction).or_insert(0) += 1;
                }
            }
            let contested = present.keys().any(|&t| Some(t) != f.owner);
            if contested != f.contested {
                f.contested = contested;
                changed = true;
            }
            let mut teams = present.iter();
            let (Some((&team, &n)), None) = (teams.next(), teams.next()) else {
                continue; // nobody, or two teams: the bar holds
            };
            let rate = n.min(self.tuning.max_capturers) as f32 / self.tuning.capture_s.max(1e-3);
            if f.bar_team.is_none() || f.bar_team == Some(team) {
                f.bar_team = Some(team);
                f.bar = (f.bar + rate * dt).min(1.0);
                // A tolerance for the fixed step's rounding (10 s is 300 steps of 1/30 s).
                if f.bar >= 1.0 - 1e-4 {
                    f.bar = 1.0;
                }
                if f.bar >= 1.0 && f.owner != Some(team) {
                    f.owner = Some(team);
                    self.log.push((now_s, f.zone, f.owner));
                    arena.queue_event(WorldEvent::ZoneControlChanged {
                        zone: f.zone,
                        owner: f.owner,
                    });
                    changed = true;
                }
            } else {
                f.bar = (f.bar - rate * dt).max(0.0);
                if f.bar <= 1e-4 {
                    f.bar = 0.0;
                    f.bar_team = None;
                    if f.owner.is_some() {
                        f.owner = None;
                        self.log.push((now_s, f.zone, None));
                        arena.queue_event(WorldEvent::ZoneControlChanged {
                            zone: f.zone,
                            owner: None,
                        });
                        changed = true;
                    }
                }
            }
        }
        // The bleed: a team with fewer flags than the best other team.
        let held: Vec<(FactionId, u32)> = self
            .tickets
            .iter()
            .map(|t| (t.team, self.flags_held(t.team)))
            .collect();
        for &(team, mine) in &held {
            let best_other = held
                .iter()
                .filter(|(t, _)| *t != team)
                .map(|(_, n)| *n)
                .max()
                .unwrap_or(0);
            let acc = self.bleed.entry(team).or_insert(0.0);
            if best_other > mine {
                *acc += dt;
            } else {
                *acc = 0.0;
            }
            let mut lost = 0;
            while *acc >= self.tuning.bleed_interval_s && self.tuning.bleed_interval_s > 0.0 {
                *acc -= self.tuning.bleed_interval_s;
                lost += 1;
            }
            if lost > 0 {
                self.lose_tickets(team, lost);
                changed = true;
            }
        }
        changed
    }

    /// A death costs its team tickets.
    pub fn on_kill(&mut self, kill: &Kill) -> bool {
        self.lose_tickets(kill.victim_faction, self.tuning.tickets_per_death);
        true
    }

    /// The team left with tickets when every other team has none.
    pub fn winner(&self) -> Option<FactionId> {
        let alive: Vec<_> = self.tickets.iter().filter(|t| t.left > 0).collect();
        match alive.as_slice() {
            [one] if self.tickets.len() > 1 => Some(one.team),
            _ => None,
        }
    }

    /// The flags as objectives and the mode state, as every player sees them.
    pub fn publish(&self, m: &mut TacticalAgentManager) {
        for f in &self.flags {
            m.upsert_zone_objective(ZoneObjective {
                zone_id: f.zone,
                position: f.position,
                owner: f.owner,
                strategic_value: 1.0,
                contested: f.contested,
            });
        }
        let mut mode = ModeState {
            mode: self.mode_name.clone(),
            ..ModeState::default()
        };
        for t in &self.tickets {
            mode.set_team(TeamScore {
                team: t.team,
                tickets: Some(t.left),
                tickets_max: Some(t.start),
                flags_held: Some(self.flags_held(t.team)),
                ..TeamScore::default()
            });
        }
        m.set_mode_state(Some(mode));
    }
}

fn flat_distance(a: Vec3, b: Vec3) -> f32 {
    let dx = a.x - b.x;
    let dy = a.y - b.y;
    (dx * dx + dy * dy).sqrt()
}

// ---------------------------------------------------------------------------------------------------------------
// Rush
// ---------------------------------------------------------------------------------------------------------------

/// An objective's charge.
#[derive(Copy, Clone, PartialEq, Debug)]
pub enum Charge {
    /// A later stage's objective, not in play yet.
    Idle,
    InPlay,
    Armed {
        since_s: f32,
    },
    Destroyed,
}

/// One Rush objective (an M-COM, a Gold Rush crate).
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct Mcom {
    pub zone: ZoneId,
    pub position: Vec3,
    /// Its forward axis (flat): the use test's angle is measured to the point `use_radius_m` ahead on it.
    pub facing: Vec3,
    /// Stage number (0 first); a stage starts when every objective of the earlier ones is destroyed.
    pub stage: u32,
    pub charge: Charge,
}

impl Mcom {
    /// An objective of `stage`: in play for stage 0, idle for later ones.
    pub fn new(zone: ZoneId, position: Vec3, facing: Vec3, stage: u32) -> Self {
        Self {
            zone,
            position,
            facing,
            stage,
            charge: if stage == 0 {
                Charge::InPlay
            } else {
                Charge::Idle
            },
        }
    }
}

/// Rush's numbers: the use test and the charge (BFBC2's `UseWithinRadius`, `UseWithinAngle`, `HoldToInteractTime`).
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct RushTuning {
    pub use_radius_m: f32,
    pub use_angle_deg: f32,
    /// cos(`use_angle_deg`), a constant (the platform cos is not deterministic).
    pub cos_use_angle: f32,
    pub arm_hold_s: f32,
    pub defuse_hold_s: f32,
    /// Seconds from arming to destruction.
    pub fuse_s: f32,
    /// The attackers' tickets go back to their start when a stage falls.
    pub refill_per_stage: bool,
    /// The user must see the objective (a clear line from 1 m over the feet to it; round NM-AAA-5): no arming
    /// through a wall, as in the game, where the use test runs from the soldier's side of the wall. Off by default
    /// (the scenarios recorded before).
    pub use_needs_line: bool,
}

impl Default for RushTuning {
    fn default() -> Self {
        Self {
            use_radius_m: 2.0,
            use_angle_deg: 30.0,
            cos_use_angle: 0.866_025_4,
            arm_hold_s: 2.0,
            defuse_hold_s: 5.0,
            fuse_s: 8.0,
            refill_per_stage: true,
            use_needs_line: false,
        }
    }
}

/// Rush: the attackers arm objectives stage by stage on limited tickets; the defenders defuse.
#[derive(Clone, PartialEq, Debug)]
pub struct Rush {
    pub mode_name: String,
    pub attackers: FactionId,
    pub defenders: FactionId,
    pub mcoms: Vec<Mcom>,
    pub tuning: RushTuning,
    pub tickets: u32,
    pub tickets_start: u32,
    /// The ticket count the HUD shows as full.
    pub tickets_max: u32,
    pub arms: u32,
    pub defuses: u32,
    pub destroyed: u32,
    /// (second, entity index, zone) of each arm.
    pub log: Vec<(f32, u32, ZoneId)>,
    hold: BTreeMap<u32, f32>,
    stage: Option<u32>,
}

impl Rush {
    pub fn new(
        mode_name: &str,
        attackers: FactionId,
        defenders: FactionId,
        mcoms: Vec<Mcom>,
        tickets: u32,
    ) -> Self {
        let stage = live_stage(&mcoms);
        Self {
            mode_name: mode_name.to_string(),
            attackers,
            defenders,
            mcoms,
            tuning: RushTuning::default(),
            tickets,
            tickets_start: tickets,
            tickets_max: tickets,
            arms: 0,
            defuses: 0,
            destroyed: 0,
            log: Vec::new(),
            hold: BTreeMap::new(),
            stage,
        }
    }

    /// The use point an objective offers now (arm in play, defuse when armed), with the use test's values.
    pub fn point(&self, c: &Mcom) -> Option<UsePoint> {
        let (team, kind, hold) = match c.charge {
            Charge::InPlay => (self.attackers, UseKind::Arm, self.tuning.arm_hold_s),
            Charge::Armed { .. } => (self.defenders, UseKind::Defuse, self.tuning.defuse_hold_s),
            _ => return None,
        };
        let mut p = UsePoint::new(c.zone, c.position, team, kind, hold);
        p.radius_m = Some(self.tuning.use_radius_m);
        p.angle_deg = Some(self.tuning.use_angle_deg);
        p.facing = Some(c.facing);
        Some(p)
    }

    /// The game's use test for one command: the user's team, within the radius (3D), the flat facing within the
    /// angle of the point the radius ahead on the objective's axis.
    pub fn usable(&self, c: &Mcom, team: FactionId, pos: Vec3, aim: Vec3) -> bool {
        let Some(p) = self.point(c) else {
            return false;
        };
        if p.team != team || pos.distance(c.position) > self.tuning.use_radius_m {
            return false;
        }
        let t = p.aim_point();
        let want = Vec3::new(t.x - pos.x, t.y - pos.y, 0.0).normalize_or_zero();
        let have = Vec3::new(aim.x, aim.y, 0.0).normalize_or_zero();
        want.dot(have) >= self.tuning.cos_use_angle
    }

    /// One fixed step after the agents' commands: holds, arms and defuses, fuses, the next stage. Returns whether
    /// anything the HUD shows changed.
    pub fn tick(&mut self, arena: &SimArena, cmds: &[AgentCommand], tick: Tick) -> bool {
        let dt = arena.dt_seconds();
        let now_s = tick.0 as f32 * dt;
        let mut changed = false;
        let mut held_now = Vec::new();
        for cmd in cmds {
            if !cmd.actions.contains(ActionFlags::INTERACT) {
                continue;
            }
            let Some(e) = arena.entity(cmd.entity_id) else {
                continue;
            };
            if !e.flags.contains(EntityStateFlags::ALIVE) {
                continue;
            }
            let idx = cmd.entity_id.index();
            let Some(i) = self.mcoms.iter().position(|c| {
                self.usable(c, e.faction, e.transform.position, cmd.aim_dir)
                    && (!self.tuning.use_needs_line
                        || arena.line_clear(
                            e.transform.position + Vec3::new(0.0, 0.0, 1.0),
                            c.position + Vec3::new(0.0, 0.0, 0.5),
                        ))
            }) else {
                continue;
            };
            held_now.push(idx);
            let need = self.point(&self.mcoms[i]).map_or(f32::MAX, |p| p.hold_s);
            let h = self.hold.entry(idx).or_insert(0.0);
            *h += dt;
            if *h + 1e-4 >= need {
                *h = 0.0;
                let c = &mut self.mcoms[i];
                c.charge = match c.charge {
                    Charge::InPlay => {
                        self.arms += 1;
                        self.log.push((now_s, idx, c.zone));
                        Charge::Armed { since_s: now_s }
                    }
                    Charge::Armed { .. } => {
                        self.defuses += 1;
                        Charge::InPlay
                    }
                    other => other,
                };
                changed = true;
            }
        }
        // The game's hold restarts when the input is let go.
        self.hold.retain(|k, _| held_now.contains(k));
        for c in &mut self.mcoms {
            if let Charge::Armed { since_s } = c.charge
                && now_s - since_s >= self.tuning.fuse_s
            {
                c.charge = Charge::Destroyed;
                self.destroyed += 1;
                changed = true;
            }
        }
        // The next stage starts once every objective of the current one is destroyed.
        let live = live_stage(&self.mcoms);
        if let Some(st) = live {
            for c in &mut self.mcoms {
                if c.stage == st && c.charge == Charge::Idle {
                    c.charge = Charge::InPlay;
                    changed = true;
                }
            }
        }
        if live != self.stage {
            self.stage = live;
            if self.tuning.refill_per_stage && live.is_some() && self.tickets != self.tickets_start
            {
                self.tickets = self.tickets_start;
                changed = true;
            }
        }
        changed
    }

    /// An attacker's death costs a ticket.
    pub fn on_kill(&mut self, kill: &Kill) -> bool {
        if kill.victim_faction == self.attackers && self.tickets > 0 {
            self.tickets -= 1;
            return true;
        }
        false
    }

    /// Attackers win when every objective is destroyed; defenders when the attackers are out of tickets.
    pub fn winner(&self) -> Option<FactionId> {
        if self.mcoms.iter().all(|c| c.charge == Charge::Destroyed) {
            Some(self.attackers)
        } else if self.tickets == 0 {
            Some(self.defenders)
        } else {
            None
        }
    }

    /// The objectives in play, the mode state and the use points, as every player's HUD shows them.
    pub fn publish(&self, m: &mut TacticalAgentManager) {
        let mut mode = ModeState {
            mode: self.mode_name.clone(),
            attackers: Some(self.attackers),
            ..ModeState::default()
        };
        mode.set_team(TeamScore {
            team: self.attackers,
            tickets: Some(self.tickets),
            tickets_max: Some(self.tickets_max),
            ..TeamScore::default()
        });
        mode.set_team(TeamScore {
            team: self.defenders,
            ..TeamScore::default()
        });
        mode.objectives_remaining = Some(
            self.mcoms
                .iter()
                .filter(|c| c.charge != Charge::Destroyed)
                .count() as u32,
        );
        for c in &self.mcoms {
            if matches!(c.charge, Charge::InPlay | Charge::Armed { .. }) {
                let armed = matches!(c.charge, Charge::Armed { .. });
                m.upsert_zone_objective(ZoneObjective {
                    zone_id: c.zone,
                    position: c.position,
                    owner: Some(self.defenders),
                    strategic_value: if armed { 2.0 } else { 1.2 },
                    contested: armed,
                });
            }
            mode.set_objective(ObjectiveState {
                zone: c.zone,
                charge: match c.charge {
                    Charge::Armed { .. } => ChargeState::Armed,
                    Charge::Destroyed => ChargeState::Destroyed,
                    _ => ChargeState::None,
                },
            });
        }
        m.set_mode_state(Some(mode));
        let pts: Vec<UsePoint> = self.mcoms.iter().filter_map(|c| self.point(c)).collect();
        m.set_use_points(&pts);
    }
}

/// The lowest stage with an objective not destroyed.
fn live_stage(mcoms: &[Mcom]) -> Option<u32> {
    mcoms
        .iter()
        .filter(|c| c.charge != Charge::Destroyed)
        .map(|c| c.stage)
        .min()
}

// ---------------------------------------------------------------------------------------------------------------
// Squad Deathmatch
// ---------------------------------------------------------------------------------------------------------------

/// Squad Deathmatch: no objectives; each kill of another team scores; first to the target wins.
#[derive(Clone, PartialEq, Debug)]
pub struct SquadDeathmatch {
    pub mode_name: String,
    pub scores: BTreeMap<FactionId, u32>,
    pub target: u32,
}

impl SquadDeathmatch {
    pub fn new(mode_name: &str, teams: &[FactionId], target: u32) -> Self {
        Self {
            mode_name: mode_name.to_string(),
            scores: teams.iter().map(|&t| (t, 0)).collect(),
            target,
        }
    }

    pub fn on_kill(&mut self, kill: &Kill) -> bool {
        match kill.attacker_faction {
            Some(a) if a != kill.victim_faction => {
                if let Some(s) = self.scores.get_mut(&a) {
                    *s += 1;
                    return true;
                }
                false
            }
            _ => false,
        }
    }

    pub fn winner(&self) -> Option<FactionId> {
        self.scores
            .iter()
            .find(|&(_, &s)| s >= self.target)
            .map(|(&t, _)| t)
    }

    pub fn publish(&self, m: &mut TacticalAgentManager) {
        let mut mode = ModeState {
            mode: self.mode_name.clone(),
            ..ModeState::default()
        };
        for (&team, &score) in &self.scores {
            mode.set_team(TeamScore {
                team,
                score: Some(score),
                score_target: Some(self.target),
                ..TeamScore::default()
            });
        }
        m.set_mode_state(Some(mode));
    }
}

// ---------------------------------------------------------------------------------------------------------------
// Respawns and the match
// ---------------------------------------------------------------------------------------------------------------

/// Brings killed soldiers back after a delay at their team's spawn points (taken in turn).
#[derive(Clone, PartialEq, Debug)]
pub struct Respawn {
    pub delay_s: f32,
    pub spawns: BTreeMap<FactionId, Vec<Vec3>>,
    /// Entity -> the second it comes back.
    pending: BTreeMap<EntityId, f32>,
    next: BTreeMap<FactionId, usize>,
    pub respawns: u32,
}

impl Respawn {
    pub fn new(delay_s: f32, spawns: BTreeMap<FactionId, Vec<Vec3>>) -> Self {
        Self {
            delay_s,
            spawns,
            pending: BTreeMap::new(),
            next: BTreeMap::new(),
            respawns: 0,
        }
    }

    fn on_kill(&mut self, kill: &Kill, now_s: f32) {
        self.pending.insert(kill.victim, now_s + self.delay_s);
    }

    /// Respawns everyone due whose team may still spawn.
    fn tick(&mut self, arena: &mut SimArena, now_s: f32, may_spawn: impl Fn(FactionId) -> bool) {
        let due: Vec<EntityId> = self
            .pending
            .iter()
            .filter(|&(_, &at)| at <= now_s)
            .map(|(&id, _)| id)
            .collect();
        for id in due {
            let Some(team) = arena.entity(id).map(|e| e.faction) else {
                self.pending.remove(&id);
                continue;
            };
            let Some(points) = self.spawns.get(&team).filter(|p| !p.is_empty()) else {
                continue;
            };
            if !may_spawn(team) {
                continue;
            }
            let k = self.next.entry(team).or_insert(0);
            let at = points[*k % points.len()];
            *k += 1;
            self.pending.remove(&id);
            arena.respawn(id, at);
            self.respawns += 1;
        }
    }
}

/// A mode's rules.
#[derive(Clone, PartialEq, Debug)]
pub enum ModeRules {
    Conquest(Conquest),
    Rush(Rush),
    SquadDeathmatch(SquadDeathmatch),
}

/// A whole match: the mode, its respawns and the kills read from the arena.
#[derive(Clone, PartialEq, Debug)]
pub struct MatchRules {
    pub mode: ModeRules,
    pub respawn: Option<Respawn>,
    kills_seen: usize,
}

impl MatchRules {
    pub fn new(mode: ModeRules, respawn: Option<Respawn>) -> Self {
        Self {
            mode,
            respawn,
            kills_seen: 0,
        }
    }

    /// One fixed step after `arena.apply_step_output(output)`: the new kills (tickets, scores, respawn timers), the
    /// mode's own step, then the respawns due. Returns whether the HUD changed (publish again).
    pub fn step(&mut self, arena: &mut SimArena, output: &WorldStepOutput) -> bool {
        let now_s = output.tick.0 as f32 * arena.dt_seconds();
        let mut changed = false;
        let new_kills: Vec<Kill> = arena.kills()[self.kills_seen..].to_vec();
        self.kills_seen = arena.kills().len();
        for k in &new_kills {
            changed |= match &mut self.mode {
                ModeRules::Conquest(c) => c.on_kill(k),
                ModeRules::Rush(r) => r.on_kill(k),
                ModeRules::SquadDeathmatch(s) => s.on_kill(k),
            };
            if let Some(r) = self.respawn.as_mut() {
                r.on_kill(k, now_s);
            }
        }
        changed |= match &mut self.mode {
            ModeRules::Conquest(c) => c.tick(arena, now_s),
            ModeRules::Rush(r) => r.tick(arena, &output.commands, output.tick),
            ModeRules::SquadDeathmatch(_) => false,
        };
        if let Some(r) = self.respawn.as_mut() {
            let mode = &self.mode;
            r.tick(arena, now_s, |team| match mode {
                ModeRules::Conquest(c) => c.tickets_left(team).is_none_or(|n| n > 0),
                ModeRules::Rush(r) => team != r.attackers || r.tickets > 0,
                ModeRules::SquadDeathmatch(_) => true,
            });
        }
        changed
    }

    /// Tells the agents what every player sees.
    pub fn publish(&self, m: &mut TacticalAgentManager) {
        match &self.mode {
            ModeRules::Conquest(c) => c.publish(m),
            ModeRules::Rush(r) => r.publish(m),
            ModeRules::SquadDeathmatch(s) => s.publish(m),
        }
    }

    /// The winning team, once the match is decided.
    pub fn winner(&self) -> Option<FactionId> {
        match &self.mode {
            ModeRules::Conquest(c) => c.winner(),
            ModeRules::Rush(r) => r.winner(),
            ModeRules::SquadDeathmatch(s) => s.winner(),
        }
    }
}
