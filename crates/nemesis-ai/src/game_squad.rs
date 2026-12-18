//! Game squads: the host's own squads as squad `CommandNode`s under each team's commander, the team plan turned
//! into squad orders, human leaders' orders, the lead handover, followers weighing an order against their own
//! goals, and each team's request board (medic / ammo / repair / ride).
//!
//! The game's squads are the truth. The host reports every player's team, squad and leader flag
//! ([`MemberObservation`]); [`GameSquads::sync`] mirrors them as nodes and answers with the [`SquadAction`]s the
//! host should perform (put a squadless bot into a squad, make a leader, place an order). Nothing here names an
//! engine: squad ids, zones and members are the host's own numbers.
//!
//! Rules (the user's decisions B2 and B3):
//! - Only a squad's own leader orders it ([`GameSquads::observe_order`] refuses anyone else).
//! - A human leader's order overrides the team plan until that human stops leading the squad.
//! - A bot leader hands the lead to a human who joins its squad, unless [`GameSquadConfig::hand_lead_to_human`]
//!   is off.
//! - No bot places a game order on a human leader's behalf; the squad's bots still follow the plan internally.
//!
//! How the orders are shown (a game order on the HUD, request wheel, spot markers) is the host's choice. Nothing
//! in this module depends on it, so the bots behave identically whether the order UI is shown or not.

use std::collections::{BTreeMap, BTreeSet};

use nemesis_proto::{AgentId, CommandNodeId, EntityId, FactionId, OrderId, Tick, Vec3, ZoneId};

use crate::command::{CommandGraph, MissionType, Order, RulesOfEngagement};
use crate::domains::AgentRole;

/// A player as the host knows it (its own player id).
#[derive(Copy, Clone, Eq, PartialEq, Ord, PartialOrd, Hash, Default, Debug)]
pub struct MemberId(pub u32);

/// One player's squad state, polled by the host.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct MemberObservation {
    pub member: MemberId,
    pub team: FactionId,
    /// The game squad, `None` when the player is in no squad.
    pub squad: Option<u8>,
    /// The game's leader flag.
    pub is_leader: bool,
    pub human: bool,
    /// The bot's nemesis agent (`None` for humans, and for bots the runtime has not registered yet).
    pub agent: Option<AgentId>,
}

/// Attack or defend: what a squad order asks for.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub enum OrderKind {
    Attack,
    Defend,
}

/// Where a squad's current order came from.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub enum OrderSource {
    /// The team plan (the commander's mission for the squad).
    Plan,
    /// The squad's bot leader, observed in the game (normally the echo of a plan order it placed).
    BotLeader,
    /// The squad's human leader, observed in the game: overrides the plan.
    HumanLeader,
}

/// A squad's current order.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct SquadOrder {
    pub zone: ZoneId,
    pub position: Vec3,
    pub kind: OrderKind,
    /// The game's sequence number for observed orders; an internal counter for plan orders.
    pub seq: u32,
    pub source: OrderSource,
    /// The leader who placed it (observed orders).
    pub issuer: Option<MemberId>,
    /// When it became the squad's order (seconds).
    pub since_s: f32,
}

/// The commander's order values for a planned mission (`crate::commander`).
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct OrderTuning {
    pub priority: f32,
    pub acceptable_risk: f32,
    pub roe: RulesOfEngagement,
    /// Replace the squad's plan order at once, without waiting for the hysteresis (a committed reserve, all in).
    pub urgent: bool,
}

/// The team plan's mission for one squad.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct PlannedMission {
    pub zone: ZoneId,
    pub position: Vec3,
    pub kind: OrderKind,
    /// The commander's order values; `None`: the fixed values (`bot_order_weight`, risk 0.45, weapons free).
    pub tuning: Option<OrderTuning>,
}

/// One squad member.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub struct SquadMember {
    pub member: MemberId,
    pub human: bool,
    pub agent: Option<AgentId>,
}

/// One game squad, mirrored as a squad `CommandNode` under its team's commander.
#[derive(Clone, PartialEq, Debug)]
pub struct GameSquad {
    pub team: FactionId,
    pub squad: u8,
    pub node: CommandNodeId,
    pub leader: Option<MemberId>,
    pub members: Vec<SquadMember>,
    pub order: Option<SquadOrder>,
    pub planned: Option<PlannedMission>,
    /// How far from the order's position a member counts as "in the order area" (metres).
    pub leash_radius_m: f32,
    /// The order's target was taken, lost or destroyed: the next plan replaces it at once.
    pub invalidated: bool,
    /// The bot leader who placed the current plan order in the game (a new bot leader places it again).
    pub placed_by: Option<MemberId>,
    /// When the squad's current defence (or urgent order) was given or last called urgent (rounds BOT-43,
    /// BOT-16): it is held against non-urgent missions for `urgent_hold_s` after that, so a threat that flickers
    /// around the commander's threshold does not flip the squad between defending and attacking.
    pub urgent_seen_s: Option<f32>,
}

impl GameSquad {
    /// The leader's member record.
    pub fn leader_member(&self) -> Option<&SquadMember> {
        let lead = self.leader?;
        self.members.iter().find(|m| m.member == lead)
    }

    /// The leader is a human.
    pub fn human_led(&self) -> bool {
        self.leader_member().is_some_and(|m| m.human)
    }

    /// The order weight followers give the current order (`w_order`): 1.0 for a human leader's order, else the
    /// configured bot / plan weight.
    pub fn order_weight(&self, cfg: &GameSquadConfig) -> f32 {
        match self.order.map(|o| o.source) {
            Some(OrderSource::HumanLeader) => cfg.human_order_weight,
            Some(_) => cfg.bot_order_weight,
            None => 0.0,
        }
    }

    /// The squad's order as a nemesis mission (`AssaultObjective` / `HoldPosition`).
    pub fn mission(&self) -> Option<MissionType> {
        self.order.map(|o| match o.kind {
            OrderKind::Attack => MissionType::AssaultObjective(o.position),
            OrderKind::Defend => MissionType::HoldPosition(o.position),
        })
    }
}

/// Settings of the squad layer.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct GameSquadConfig {
    /// Members a squad takes when the host puts bots into squads (BFBC2: 4).
    pub squad_size: u8,
    /// Squad ids `0..max_squads` per team (BFBC2: 24).
    pub max_squads: u8,
    /// A squad keeps a plan order at least this long unless it was invalidated (seconds).
    pub hysteresis_s: f32,
    /// A bot leader hands the lead to a human who joins its squad (decision B2).
    pub hand_lead_to_human: bool,
    /// The order area's radius (metres) until the host reports the game's own.
    pub default_leash_m: f32,
    /// `w_order` for a human leader's order.
    pub human_order_weight: f32,
    /// `w_order` for a bot leader's or the plan's order.
    pub bot_order_weight: f32,
    /// A join or leader request is repeated after this long without the game showing it (seconds).
    pub action_retry_s: f32,
    /// Requests expire after this long (seconds).
    pub request_ttl_s: f32,
    /// Commitment (round BOT-42): a squad still on its way to its order's objective keeps the order past the
    /// hysteresis unless the new objective's score is at least this share higher (0.25: 25 % better), its own
    /// objective is gone (taken, lost, destroyed, no longer in the plan) or the new order is urgent.
    pub commit_margin: f32,
    /// A squad whose members' mean position is within this distance of its order's position has arrived: from
    /// then on the plan may re-task it after the hysteresis as before (metres, on the ground plane).
    pub arrive_radius_m: f32,
    /// A squad stays committed at most this long after its order (seconds): one that cannot get there is
    /// re-tasked as before.
    pub commit_max_s: f32,
    /// A defence or an urgent order (a threatened own objective, a committed reserve) is kept against non-urgent
    /// missions for this long after it was given or last called urgent (seconds; rounds BOT-43, BOT-16). An urgent
    /// mission or a change of the objective's owner still replaces any order at once.
    pub urgent_hold_s: f32,
}

impl Default for GameSquadConfig {
    fn default() -> Self {
        Self {
            squad_size: 4,
            max_squads: 24,
            hysteresis_s: 20.0,
            hand_lead_to_human: true,
            default_leash_m: 30.0,
            human_order_weight: 1.0,
            bot_order_weight: 0.8,
            action_retry_s: 5.0,
            request_ttl_s: 20.0,
            commit_margin: 0.25,
            arrive_radius_m: 30.0,
            commit_max_s: 120.0,
            urgent_hold_s: 45.0,
        }
    }
}

/// What one replan knows beyond the missions, for commitment (round BOT-42): each live objective's score and each
/// squad's position. An empty context turns commitment off (the hysteresis alone, as before).
#[derive(Clone, PartialEq, Default, Debug)]
pub struct PlanContext {
    /// The score of every live objective in this plan; an objective missing here is gone.
    pub zone_scores: BTreeMap<ZoneId, f32>,
    /// Each squad's mean live member position, by squad id.
    pub squad_positions: BTreeMap<u8, Vec3>,
}

impl PlanContext {
    /// Whether a squad at `squad_pos` (if known) on its way to `current` (ordered at `since_s`) should keep it rather
    /// than take `want`: it has not arrived, its objective is still live, the commitment has not run out, and `want`
    /// is not clearly better (`cfg.commit_margin`). Without scores nothing is committed.
    pub fn keeps(
        &self,
        cfg: &GameSquadConfig,
        squad_pos: Option<Vec3>,
        current: &SquadOrder,
        want: &PlannedMission,
        now_s: f32,
    ) -> bool {
        if self.zone_scores.is_empty() || now_s - current.since_s >= cfg.commit_max_s {
            return false;
        }
        let Some(pos) = squad_pos else { return false };
        let (dx, dy) = (pos.x - current.position.x, pos.y - current.position.y);
        if (dx * dx + dy * dy).sqrt() <= cfg.arrive_radius_m {
            return false;
        }
        let Some(&cur) = self.zone_scores.get(&current.zone) else {
            return false;
        };
        let new = self
            .zone_scores
            .get(&want.zone)
            .copied()
            .unwrap_or(f32::MIN);
        let bar = if cur > 0.0 {
            cur * (1.0 + cfg.commit_margin)
        } else {
            cur + cfg.commit_margin
        };
        new < bar
    }
}

/// What the host should do in the game.
#[derive(Copy, Clone, PartialEq, Debug)]
pub enum SquadAction {
    /// Put a squadless bot into `squad`.
    Join {
        member: MemberId,
        team: FactionId,
        squad: u8,
    },
    /// Make `member` its squad's leader (the game demotes the old one).
    MakeLeader {
        member: MemberId,
        team: FactionId,
        squad: u8,
    },
    /// A bot leader places the squad's order (shown to humans only where the host's display allows).
    PlaceOrder {
        leader: MemberId,
        team: FactionId,
        squad: u8,
        zone: ZoneId,
        position: Vec3,
        kind: OrderKind,
    },
}

/// What happened to an observed order.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub enum OrderVerdict {
    Accepted,
    /// Only the squad's own leader may order it (B3).
    NotLeader,
    /// Not newer than the order the squad has.
    Stale,
    UnknownSquad,
}

/// Result of one [`GameSquads::sync`].
#[derive(Clone, Default, Debug)]
pub struct SyncResult {
    pub actions: Vec<SquadAction>,
    /// Squad nodes created by this sync.
    pub new_nodes: Vec<CommandNodeId>,
    /// Every registered bot agent and its squad node.
    pub assignments: Vec<(AgentId, CommandNodeId)>,
}

/// The squads, leaders, orders and requests of every team (any number of teams).
#[derive(Clone, Default, Debug)]
pub struct GameSquads {
    config: GameSquadConfig,
    teams: BTreeMap<FactionId, TeamSquads>,
    plan_seq: u32,
}

#[derive(Clone, Default, Debug)]
struct TeamSquads {
    commander: Option<CommandNodeId>,
    squads: BTreeMap<u8, GameSquad>,
    requests: RequestBoard,
    /// Joins and leader changes asked for and not yet seen: member -> (action, when).
    pending: BTreeMap<MemberId, (SquadAction, f32)>,
}

impl GameSquads {
    pub fn new(config: GameSquadConfig) -> Self {
        Self {
            config,
            teams: BTreeMap::new(),
            plan_seq: 0,
        }
    }

    pub fn config(&self) -> &GameSquadConfig {
        &self.config
    }

    pub fn config_mut(&mut self) -> &mut GameSquadConfig {
        &mut self.config
    }

    /// Teams seen so far, in id order.
    pub fn teams(&self) -> impl Iterator<Item = FactionId> + '_ {
        self.teams.keys().copied()
    }

    /// Records `team`'s commander node (squad nodes are created under it).
    pub fn set_commander(&mut self, team: FactionId, commander: CommandNodeId) {
        self.teams.entry(team).or_default().commander = Some(commander);
    }

    /// `team`'s commander node.
    pub fn commander(&self, team: FactionId) -> Option<CommandNodeId> {
        self.teams.get(&team).and_then(|t| t.commander)
    }

    /// `team`'s squads, by squad id.
    pub fn squads(&self, team: FactionId) -> impl Iterator<Item = &GameSquad> + '_ {
        self.teams
            .get(&team)
            .into_iter()
            .flat_map(|t| t.squads.values())
    }

    pub fn squad(&self, team: FactionId, squad: u8) -> Option<&GameSquad> {
        self.teams.get(&team).and_then(|t| t.squads.get(&squad))
    }

    /// The squad `member` belongs to.
    pub fn squad_of(&self, member: MemberId) -> Option<&GameSquad> {
        self.teams
            .values()
            .flat_map(|t| t.squads.values())
            .find(|s| s.members.iter().any(|m| m.member == member))
    }

    /// The squad of the bot driven by `agent`.
    pub fn squad_of_agent(&self, agent: AgentId) -> Option<&GameSquad> {
        self.teams
            .values()
            .flat_map(|t| t.squads.values())
            .find(|s| s.members.iter().any(|m| m.agent == Some(agent)))
    }

    /// The member driven by `agent`.
    pub fn member_of_agent(&self, agent: AgentId) -> Option<(FactionId, SquadMember)> {
        self.teams.iter().find_map(|(&team, t)| {
            t.squads
                .values()
                .flat_map(|s| s.members.iter())
                .find(|m| m.agent == Some(agent))
                .map(|m| (team, *m))
        })
    }

    /// Sets the order area radius of a squad (the game's own, when the host reads it).
    pub fn set_leash_radius(&mut self, team: FactionId, squad: u8, radius_m: f32) {
        if let Some(s) = self
            .teams
            .get_mut(&team)
            .and_then(|t| t.squads.get_mut(&squad))
            && radius_m.is_finite()
            && radius_m > 0.0
        {
            s.leash_radius_m = radius_m;
        }
    }

    /// Mirrors the host's squads: one node per (team, squad) under the team's commander (set with
    /// [`Self::set_commander`] first; a team without one gets parentless nodes), members, leaders, and the
    /// actions that fill squads with squadless bots, give every squad a leader and hand a bot's lead to a human.
    pub fn sync(
        &mut self,
        observed: &[MemberObservation],
        now_s: f32,
        graph: &mut CommandGraph,
    ) -> SyncResult {
        let cfg = self.config;
        let mut out = SyncResult::default();

        let mut by_team: BTreeMap<FactionId, Vec<MemberObservation>> = BTreeMap::new();
        for o in observed {
            by_team.entry(o.team).or_default().push(*o);
        }
        // Teams no longer observed lose their members (their nodes stay for the round).
        for (team, t) in &mut self.teams {
            if !by_team.contains_key(team) {
                for s in t.squads.values_mut() {
                    s.members.clear();
                    s.leader = None;
                }
            }
        }

        for (team, mut members) in by_team {
            members.sort_by_key(|m| m.member);
            let t = self.teams.entry(team).or_default();
            // Drop pending actions the game now shows, or that timed out.
            t.pending.retain(|member, (action, at)| {
                let done = match *action {
                    SquadAction::Join { squad, .. } => members
                        .iter()
                        .any(|m| m.member == *member && m.squad == Some(squad)),
                    SquadAction::MakeLeader { squad, .. } => members
                        .iter()
                        .any(|m| m.member == *member && m.squad == Some(squad) && m.is_leader),
                    SquadAction::PlaceOrder { .. } => true,
                };
                !done && now_s - *at < cfg.action_retry_s
            });

            // Members per squad, rebuilt from this poll.
            for s in t.squads.values_mut() {
                s.members.clear();
                s.leader = None;
            }
            for m in &members {
                let Some(sq) = m.squad else { continue };
                let commander = t.commander;
                let squad = t.squads.entry(sq).or_insert_with(|| {
                    let node = graph.create_unit(team, commander);
                    out.new_nodes.push(node);
                    GameSquad {
                        team,
                        squad: sq,
                        node,
                        leader: None,
                        members: Vec::new(),
                        order: None,
                        planned: None,
                        leash_radius_m: cfg.default_leash_m,
                        invalidated: false,
                        placed_by: None,
                        urgent_seen_s: None,
                    }
                });
                squad.members.push(SquadMember {
                    member: m.member,
                    human: m.human,
                    agent: m.agent,
                });
                if m.is_leader && squad.leader.is_none() {
                    squad.leader = Some(m.member);
                }
            }

            for s in t.squads.values_mut() {
                // A human leader's order lasts only while that human leads the squad.
                if let Some(o) = s.order
                    && o.source == OrderSource::HumanLeader
                    && (s.leader != o.issuer || !s.human_led())
                {
                    s.order = None;
                }
                // Leaders: hand a bot's lead to a human (B2), else give a leaderless squad its first bot.
                let first_human = s.members.iter().find(|m| m.human).map(|m| m.member);
                let first_bot = s.members.iter().find(|m| !m.human).map(|m| m.member);
                let want = if cfg.hand_lead_to_human && !s.human_led() && first_human.is_some() {
                    first_human
                } else if s.leader.is_none() {
                    first_bot
                } else {
                    None
                };
                if let Some(member) = want
                    && !t.pending.contains_key(&member)
                {
                    let action = SquadAction::MakeLeader {
                        member,
                        team,
                        squad: s.squad,
                    };
                    t.pending.insert(member, (action, now_s));
                    out.actions.push(action);
                }
                for m in &s.members {
                    if let Some(agent) = m.agent {
                        out.assignments.push((agent, s.node));
                    }
                }
            }

            // Squadless bots join the fullest squad with room, else the lowest free squad id.
            let mut counts: BTreeMap<u8, u8> = t
                .squads
                .iter()
                .map(|(&id, s)| (id, s.members.len() as u8))
                .collect();
            for (action, _) in t.pending.values() {
                if let SquadAction::Join { squad, .. } = *action {
                    *counts.entry(squad).or_insert(0) += 1;
                }
            }
            for m in members.iter().filter(|m| m.squad.is_none() && !m.human) {
                if t.pending.contains_key(&m.member) {
                    continue;
                }
                let fullest = counts
                    .iter()
                    .filter(|&(_, &n)| n > 0 && n < cfg.squad_size)
                    .max_by(|a, b| a.1.cmp(b.1).then_with(|| b.0.cmp(a.0)))
                    .map(|(&id, _)| id);
                let free = (0..cfg.max_squads).find(|id| counts.get(id).copied().unwrap_or(0) == 0);
                let Some(squad) = fullest.or(free) else {
                    continue;
                };
                *counts.entry(squad).or_insert(0) += 1;
                let action = SquadAction::Join {
                    member: m.member,
                    team,
                    squad,
                };
                t.pending.insert(m.member, (action, now_s));
                out.actions.push(action);
            }
        }
        out
    }

    /// An order the game shows on a squad (the squad's newest member order). Only the squad's leader may have
    /// placed it (B3); a human leader's order overrides the plan.
    #[allow(clippy::too_many_arguments)]
    pub fn observe_order(
        &mut self,
        team: FactionId,
        squad: u8,
        issuer: MemberId,
        zone: ZoneId,
        position: Vec3,
        kind: OrderKind,
        seq: u32,
        now_s: f32,
    ) -> OrderVerdict {
        let Some(s) = self
            .teams
            .get_mut(&team)
            .and_then(|t| t.squads.get_mut(&squad))
        else {
            return OrderVerdict::UnknownSquad;
        };
        if s.leader != Some(issuer) {
            return OrderVerdict::NotLeader;
        }
        let human = s.members.iter().any(|m| m.member == issuer && m.human);
        if let Some(o) = s.order
            && o.source != OrderSource::Plan
            && seq <= o.seq
        {
            return OrderVerdict::Stale;
        }
        if !human
            && let Some(o) = s.order
            && o.zone == zone
            && o.kind == kind
        {
            // The echo of the bot leader's own plan order: keep its age (the hysteresis runs from the plan).
            s.order = Some(SquadOrder {
                seq,
                source: OrderSource::BotLeader,
                issuer: Some(issuer),
                ..o
            });
            return OrderVerdict::Accepted;
        }
        s.order = Some(SquadOrder {
            zone,
            position,
            kind,
            seq,
            source: if human {
                OrderSource::HumanLeader
            } else {
                OrderSource::BotLeader
            },
            issuer: Some(issuer),
            since_s: now_s,
        });
        s.invalidated = false;
        s.urgent_seen_s = None;
        s.placed_by = (!human).then_some(issuer);
        OrderVerdict::Accepted
    }

    /// Clears a human leader's order (the game shows none any more); the squad falls back to the plan.
    pub fn clear_order(&mut self, team: FactionId, squad: u8) {
        if let Some(s) = self
            .teams
            .get_mut(&team)
            .and_then(|t| t.squads.get_mut(&squad))
        {
            s.order = None;
        }
    }

    /// The target `zone` changed hands or was destroyed: every squad order on it is replaced at the next plan,
    /// without waiting for the hysteresis.
    /// [`Self::invalidate_zone`] for `team`'s plan orders (and their bot leaders' echoes) only (round BOT-PERF-2: an objective it cannot reach).
    pub fn invalidate_zone_for(&mut self, team: FactionId, zone: ZoneId) {
        for s in self
            .teams
            .get_mut(&team)
            .into_iter()
            .flat_map(|t| t.squads.values_mut())
        {
            if s.order
                .is_some_and(|o| o.zone == zone && o.source != OrderSource::HumanLeader)
            {
                s.invalidated = true;
            }
        }
    }

    pub fn invalidate_zone(&mut self, zone: ZoneId) {
        for s in self.teams.values_mut().flat_map(|t| t.squads.values_mut()) {
            if s.order.is_some_and(|o| o.zone == zone) {
                s.invalidated = true;
            }
        }
    }

    /// The team plan -> squad orders step. `missions` are the plan's missions in rank order; squads with members
    /// are dealt them in squad id order (wrapping). See [`Self::plan_team_assigned`].
    pub fn plan_team(
        &mut self,
        team: FactionId,
        missions: &[PlannedMission],
        now_s: f32,
    ) -> Vec<SquadAction> {
        if missions.is_empty() {
            return Vec::new();
        }
        let Some(t) = self.teams.get(&team) else {
            return Vec::new();
        };
        let assigned: BTreeMap<u8, PlannedMission> = t
            .squads
            .values()
            .filter(|s| !s.members.is_empty())
            .enumerate()
            .map(|(i, s)| (s.squad, missions[i % missions.len()]))
            .collect();
        self.plan_team_assigned(team, &assigned, now_s)
    }

    /// The team plan -> squad orders step with one mission per squad id (the commander's allocation). Squads
    /// without an entry, or without members, keep what they have. A squad keeps its order for `hysteresis_s`
    /// unless the order was invalidated or the new mission is urgent; a human leader's order is kept. A bot-led
    /// squad's changed order comes back as [`SquadAction::PlaceOrder`].
    pub fn plan_team_assigned(
        &mut self,
        team: FactionId,
        missions: &BTreeMap<u8, PlannedMission>,
        now_s: f32,
    ) -> Vec<SquadAction> {
        self.plan_team_committed(team, missions, &PlanContext::default(), now_s)
    }

    /// [`Self::plan_team_assigned`] with commitment (round BOT-42): past the hysteresis, a squad still on its way to
    /// its order's objective keeps the order unless [`PlanContext::keeps`] says otherwise (the new objective is
    /// clearly better, its own is gone, it has arrived, or the commitment ran out). An invalidated order and an
    /// urgent mission replace it at once, as before.
    pub fn plan_team_committed(
        &mut self,
        team: FactionId,
        missions: &BTreeMap<u8, PlannedMission>,
        ctx: &PlanContext,
        now_s: f32,
    ) -> Vec<SquadAction> {
        let cfg = self.config;
        let mut actions = Vec::new();
        let Some(t) = self.teams.get_mut(&team) else {
            return actions;
        };
        for s in t.squads.values_mut() {
            if s.members.is_empty() {
                continue;
            }
            let Some(&want) = missions.get(&s.squad) else {
                continue;
            };
            s.planned = Some(want);
            let urgent = want.tuning.is_some_and(|t| t.urgent);
            if s.order
                .is_some_and(|o| o.source == OrderSource::HumanLeader)
            {
                continue;
            }
            let same = s
                .order
                .is_some_and(|o| o.zone == want.zone && o.kind == want.kind);
            if same && urgent {
                s.urgent_seen_s = Some(now_s);
            }
            let urgent_held = s
                .urgent_seen_s
                .is_some_and(|t| now_s - t < cfg.urgent_hold_s);
            let change = match s.order {
                None => true,
                Some(_) if same => false,
                Some(o) => {
                    s.invalidated
                        || urgent
                        || (!urgent_held
                            && now_s - o.since_s >= cfg.hysteresis_s
                            && !ctx.keeps(
                                &cfg,
                                ctx.squad_positions.get(&s.squad).copied(),
                                &o,
                                &want,
                                now_s,
                            ))
                }
            };
            if change {
                self.plan_seq = self.plan_seq.wrapping_add(1);
                s.order = Some(SquadOrder {
                    zone: want.zone,
                    position: want.position,
                    kind: want.kind,
                    seq: self.plan_seq,
                    source: OrderSource::Plan,
                    issuer: None,
                    since_s: now_s,
                });
                s.invalidated = false;
                s.placed_by = None;
                // Any defence starts the hold (BOT-16 live: a squad that had arrived on a non-urgent defence of flag 1
                // went back to attacking flag 5 after the 19-20 s hysteresis); an urgent one renews it while urgent.
                s.urgent_seen_s = (urgent || want.kind == OrderKind::Defend).then_some(now_s);
            }
            // A bot leader places the squad's plan order once (again when the squad gets a new bot leader).
            let Some(o) = s.order else { continue };
            if o.source == OrderSource::HumanLeader {
                continue;
            }
            if let Some(lead) = s.leader_member().copied()
                && !lead.human
                && s.placed_by != Some(lead.member)
            {
                s.placed_by = Some(lead.member);
                actions.push(SquadAction::PlaceOrder {
                    leader: lead.member,
                    team,
                    squad: s.squad,
                    zone: o.zone,
                    position: o.position,
                    kind: o.kind,
                });
            }
        }
        actions
    }

    /// Writes every squad's order into its node (`active_order`), so the squad policy hands it to the members.
    /// Squads without an order keep whatever the commander sent.
    pub fn apply_to_graph(&self, graph: &mut CommandGraph, tick: Tick) {
        let cfg = self.config;
        for s in self.teams.values().flat_map(|t| t.squads.values()) {
            let Some(mission) = s.mission() else { continue };
            let Some(o) = s.order else { continue };
            let leader_agent = s.leader_member().and_then(|m| m.agent);
            // The commander's values when the order is (the echo of) the plan's current mission.
            let tuning = s
                .planned
                .filter(|p| {
                    o.source != OrderSource::HumanLeader && p.zone == o.zone && p.kind == o.kind
                })
                .and_then(|p| p.tuning);
            if let Some(node) = graph.node_mut(s.node) {
                let issuer = node.parent.unwrap_or(s.node);
                node.active_order = Some(Order {
                    id: OrderId((1u64 << 48) | u64::from(o.seq)),
                    issuer,
                    recipient: s.node,
                    delivery_tick: tick,
                    mission,
                    priority: tuning.map_or(s.order_weight(&cfg), |t| t.priority),
                    acceptable_risk: tuning.map_or(0.45, |t| t.acceptable_risk),
                    roe: tuning.map_or(RulesOfEngagement::WeaponsFree, |t| t.roe),
                });
                if leader_agent.is_some() {
                    node.leader_agent = leader_agent;
                }
            }
        }
    }

    /// `team`'s request board.
    pub fn requests(&self, team: FactionId) -> Option<&RequestBoard> {
        self.teams.get(&team).map(|t| &t.requests)
    }

    /// `team`'s request board (created on first use).
    pub fn requests_mut(&mut self, team: FactionId) -> &mut RequestBoard {
        let ttl = self.config.request_ttl_s;
        let b = &mut self.teams.entry(team).or_default().requests;
        b.ttl_s = ttl;
        b
    }
}

// ---------------------------------------------------------------------------------------------------------------
// Followers: an order against survival, combat, kit duty and claimed requests.
// ---------------------------------------------------------------------------------------------------------------

/// How strongly an order pulls a member at `distance_m` from its position, for an order area of `radius_m`: 0.6
/// inside (stay around), growing quadratically outside, capped at 2.5.
pub fn leash_factor(distance_m: f32, radius_m: f32) -> f32 {
    let r = radius_m.max(1.0);
    if !distance_m.is_finite() || distance_m <= r {
        return 0.6;
    }
    let over = (distance_m - r) / r;
    (0.6 + 1.2 * over + 0.9 * over * over).min(2.5)
}

/// One follower's situation for [`weigh_follower`].
#[derive(Copy, Clone, PartialEq, Debug, Default)]
pub struct FollowerSituation {
    pub health_ratio: f32,
    pub suppressed: bool,
    pub threat_visible: bool,
    /// `0..=1`.
    pub threat_score: f32,
    /// Distance to a friendly to revive or repair, when the member's kit can.
    pub kit_duty_m: Option<f32>,
    /// The member holds an accepted request claim.
    pub claimed_request: bool,
    /// Distance to the squad order's position, when the squad has an order.
    pub order_distance_m: Option<f32>,
    pub leash_radius_m: f32,
    /// `w_order`: 1.0 for a human leader's order, 0.8 otherwise.
    pub order_weight: f32,
}

/// What a follower does this decision.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub enum FollowerChoice {
    Survive,
    Engage,
    KitDuty,
    AnswerRequest,
    FollowOrder,
    Free,
}

/// Each follower's share of decisions that followed the order, kept above a floor so the "followed" ratio is
/// stable for every role.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct ComplianceTracker {
    pub followed: u32,
    pub decided: u32,
    /// Below this share (and outside the order area, no emergency) the order wins.
    pub min_share: f32,
}

impl Default for ComplianceTracker {
    fn default() -> Self {
        Self {
            followed: 0,
            decided: 0,
            min_share: 0.3,
        }
    }
}

impl ComplianceTracker {
    pub fn share(&self) -> f32 {
        if self.decided == 0 {
            1.0
        } else {
            self.followed as f32 / self.decided as f32
        }
    }
}

/// Revives and repairs win over an order only this close (metres).
pub const KIT_DUTY_RANGE_M: f32 = 25.0;

/// Scores a follower's candidates (survive, engage, kit duty, a claimed request, the order) and picks one; the
/// tracker counts decisions taken while the squad has an order.
pub fn weigh_follower(s: &FollowerSituation, tracker: &mut ComplianceTracker) -> FollowerChoice {
    let emergency = s.health_ratio < 0.3 || (s.suppressed && s.health_ratio < 0.5);
    let survive = if emergency {
        2.2 - s.health_ratio
    } else if s.suppressed {
        0.55
    } else {
        0.0
    };
    let engage = if s.threat_visible {
        0.75 + 0.25 * s.threat_score.clamp(0.0, 1.0)
    } else {
        0.0
    };
    let kit = match s.kit_duty_m {
        Some(d) if d <= KIT_DUTY_RANGE_M => 0.9 - 0.3 * d / KIT_DUTY_RANGE_M,
        _ => 0.0,
    };
    let request = if s.claimed_request { 0.7 } else { 0.0 };
    let order = s.order_distance_m.map_or(0.0, |d| {
        s.order_weight * leash_factor(d, s.leash_radius_m) * 0.75
    });

    let outside = s
        .order_distance_m
        .is_some_and(|d| d > s.leash_radius_m.max(1.0));
    let forced = outside && !emergency && tracker.share() < tracker.min_share;
    let mut best = (FollowerChoice::Free, 0.05);
    for (c, v) in [
        (FollowerChoice::Survive, survive),
        (FollowerChoice::Engage, engage),
        (FollowerChoice::KitDuty, kit),
        (FollowerChoice::AnswerRequest, request),
        (FollowerChoice::FollowOrder, order),
    ] {
        if v > best.1 {
            best = (c, v);
        }
    }
    let choice = if forced {
        FollowerChoice::FollowOrder
    } else {
        best.0
    };
    if s.order_distance_m.is_some() {
        tracker.decided += 1;
        if choice == FollowerChoice::FollowOrder {
            tracker.followed += 1;
        }
    }
    choice
}

// ---------------------------------------------------------------------------------------------------------------
// The per-team request board.
// ---------------------------------------------------------------------------------------------------------------

/// What a member asks for.
#[derive(Copy, Clone, Eq, PartialEq, Ord, PartialOrd, Debug)]
pub enum RequestKind {
    Medic,
    Ammo,
    Repair,
    Ride,
    Revive,
}

impl RequestKind {
    /// How far a responder may be (metres).
    pub const fn range_m(self) -> f32 {
        match self {
            Self::Medic | Self::Ammo | Self::Revive => 60.0,
            Self::Repair => 80.0,
            Self::Ride => 150.0,
        }
    }

    /// How urgent it is, `0..=1`.
    pub const fn urgency(self) -> f32 {
        match self {
            Self::Revive => 1.0,
            Self::Medic => 0.9,
            Self::Repair => 0.8,
            Self::Ammo => 0.6,
            Self::Ride => 0.5,
        }
    }

    /// Whether a member of `role` (and a driver with a free seat, for rides) can answer.
    pub fn answered_by(self, role: AgentRole, driver_with_free_seat: bool) -> bool {
        match self {
            Self::Medic | Self::Revive => role == AgentRole::Medic,
            Self::Ammo => role == AgentRole::Support,
            Self::Repair => matches!(role, AgentRole::Engineer | AgentRole::AntiArmor),
            Self::Ride => driver_with_free_seat,
        }
    }
}

/// Request id, unique per board.
#[derive(Copy, Clone, Eq, PartialEq, Ord, PartialOrd, Hash, Debug)]
pub struct RequestId(pub u32);

/// One open request.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct TeamRequest {
    pub id: RequestId,
    pub requester: MemberId,
    pub kind: RequestKind,
    pub position: Vec3,
    pub vehicle: Option<EntityId>,
    pub created_s: f32,
    pub claimed_by: Option<MemberId>,
}

/// A member who could answer requests.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct Responder {
    pub member: MemberId,
    pub role: AgentRole,
    pub position: Vec3,
    pub driver_with_free_seat: bool,
    /// What dropping its current task costs (`0..=1`).
    pub busy_cost: f32,
}

/// How a claim ended.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub enum ClaimOutcome {
    Satisfied,
    Failed,
}

/// A team's open requests; one responder claims each, and each responder holds at most one claim.
#[derive(Clone, Debug)]
pub struct RequestBoard {
    next_id: u32,
    open: BTreeMap<RequestId, TeamRequest>,
    ttl_s: f32,
    pub satisfied: u32,
    pub failed: u32,
    pub expired: u32,
}

impl Default for RequestBoard {
    fn default() -> Self {
        Self {
            next_id: 0,
            open: BTreeMap::new(),
            ttl_s: 20.0,
            satisfied: 0,
            failed: 0,
            expired: 0,
        }
    }
}

impl RequestBoard {
    /// Posts a request (a member's open request of the same kind is refreshed instead).
    pub fn post(
        &mut self,
        requester: MemberId,
        kind: RequestKind,
        position: Vec3,
        vehicle: Option<EntityId>,
        now_s: f32,
    ) -> RequestId {
        if let Some(r) = self
            .open
            .values_mut()
            .find(|r| r.requester == requester && r.kind == kind)
        {
            r.position = position;
            r.vehicle = vehicle;
            return r.id;
        }
        self.next_id = self.next_id.wrapping_add(1);
        let id = RequestId(self.next_id);
        self.open.insert(
            id,
            TeamRequest {
                id,
                requester,
                kind,
                position,
                vehicle,
                created_s: now_s,
                claimed_by: None,
            },
        );
        id
    }

    pub fn open(&self) -> impl Iterator<Item = &TeamRequest> + '_ {
        self.open.values()
    }

    pub fn get(&self, id: RequestId) -> Option<&TeamRequest> {
        self.open.get(&id)
    }

    /// The request `member` has claimed.
    pub fn claim_of(&self, member: MemberId) -> Option<&TeamRequest> {
        self.open.values().find(|r| r.claimed_by == Some(member))
    }

    /// Drops requests older than the ttl (their claims with them).
    pub fn expire(&mut self, now_s: f32) {
        let ttl = self.ttl_s;
        let before = self.open.len();
        self.open.retain(|_, r| now_s - r.created_s < ttl);
        self.expired += (before - self.open.len()) as u32;
    }

    /// Ends a claim: the request is closed on success, and released for another responder on failure.
    pub fn finish(&mut self, id: RequestId, outcome: ClaimOutcome) {
        match outcome {
            ClaimOutcome::Satisfied => {
                if self.open.remove(&id).is_some() {
                    self.satisfied += 1;
                }
            }
            ClaimOutcome::Failed => {
                if let Some(r) = self.open.get_mut(&id) {
                    r.claimed_by = None;
                    self.failed += 1;
                }
            }
        }
    }

    /// Withdraws a request (the requester died, or no longer needs it).
    pub fn withdraw(&mut self, id: RequestId) {
        self.open.remove(&id);
    }

    /// Hands unclaimed requests, oldest first, to the best free responder:
    /// `urgency x (1 - distance / range) - busy_cost`, positive only; the requester never answers itself.
    /// Returns the new claims.
    pub fn assign(&mut self, responders: &[Responder]) -> Vec<(RequestId, MemberId)> {
        let mut busy: BTreeSet<MemberId> =
            self.open.values().filter_map(|r| r.claimed_by).collect();
        let mut order: Vec<RequestId> = self
            .open
            .values()
            .filter(|r| r.claimed_by.is_none())
            .map(|r| r.id)
            .collect();
        order.sort_by(|a, b| {
            let (ra, rb) = (&self.open[a], &self.open[b]);
            ra.created_s.total_cmp(&rb.created_s).then_with(|| a.cmp(b))
        });
        let mut claims = Vec::new();
        for id in order {
            let r = self.open[&id];
            let range = r.kind.range_m();
            let mut best: Option<(MemberId, f32)> = None;
            for c in responders {
                if c.member == r.requester
                    || busy.contains(&c.member)
                    || !r.kind.answered_by(c.role, c.driver_with_free_seat)
                {
                    continue;
                }
                let d = c.position.distance(r.position);
                if d > range {
                    continue;
                }
                let score = r.kind.urgency() * (1.0 - d / range) - c.busy_cost;
                if score <= 0.0 {
                    continue;
                }
                if best.is_none_or(|(bm, bs)| score > bs || (score == bs && c.member < bm)) {
                    best = Some((c.member, score));
                }
            }
            if let Some((m, _)) = best {
                busy.insert(m);
                if let Some(rm) = self.open.get_mut(&id) {
                    rm.claimed_by = Some(m);
                }
                claims.push((id, m));
            }
        }
        claims
    }
}

/// A bot's own state, for [`bot_request_need`].
#[derive(Copy, Clone, PartialEq, Debug, Default)]
pub struct BotNeeds {
    pub health_ratio: f32,
    /// A friendly medic within 15 m.
    pub medic_near: bool,
    /// Ammunition left, `0..=1`.
    pub ammo_ratio: f32,
    /// Its vehicle's health, when in one.
    pub vehicle_health_ratio: Option<f32>,
    pub objective_distance_m: f32,
    pub in_vehicle: bool,
    /// A friendly driver with a free seat is near.
    pub ride_available: bool,
}

/// What a bot asks its team for, if anything: health below 50 % without a medic within 15 m -> Medic; its
/// vehicle below 50 % -> Repair; ammunition below 25 % -> Ammo; on foot more than 250 m from its objective with a
/// ride available -> Ride.
pub fn bot_request_need(n: &BotNeeds) -> Option<RequestKind> {
    if n.health_ratio < 0.5 && !n.medic_near && !n.in_vehicle {
        return Some(RequestKind::Medic);
    }
    if n.vehicle_health_ratio.is_some_and(|h| h < 0.5) {
        return Some(RequestKind::Repair);
    }
    if n.ammo_ratio < 0.25 && !n.in_vehicle {
        return Some(RequestKind::Ammo);
    }
    if !n.in_vehicle && n.objective_distance_m > 250.0 && n.ride_available {
        return Some(RequestKind::Ride);
    }
    None
}

#[cfg(test)]
#[allow(clippy::expect_used)]
mod tests {
    use super::*;

    fn obs(
        member: u32,
        team: u16,
        squad: Option<u8>,
        leader: bool,
        human: bool,
    ) -> MemberObservation {
        MemberObservation {
            member: MemberId(member),
            team: FactionId(team),
            squad,
            is_leader: leader,
            human,
            agent: (!human).then(|| AgentId::new(member, 0)),
        }
    }

    fn setup(teams: u16) -> (GameSquads, CommandGraph) {
        let mut g = CommandGraph::new();
        let mut gs = GameSquads::new(GameSquadConfig::default());
        for t in 1..=teams {
            let c = g.create_unit(FactionId(t), None);
            gs.set_commander(FactionId(t), c);
        }
        (gs, g)
    }

    fn mission(zone: u32, kind: OrderKind) -> PlannedMission {
        PlannedMission {
            zone: ZoneId(zone),
            position: Vec3::new(zone as f32 * 100.0, 0.0, 0.0),
            kind,
            tuning: None,
        }
    }

    #[test]
    fn squads_become_nodes_under_their_teams_commander() {
        let (mut gs, mut g) = setup(2);
        let r = gs.sync(
            &[
                obs(1, 1, Some(0), true, false),
                obs(2, 1, Some(0), false, false),
                obs(3, 2, Some(5), true, false),
            ],
            0.0,
            &mut g,
        );
        assert_eq!(r.new_nodes.len(), 2);
        let s = gs.squad(FactionId(1), 0).expect("squad 0");
        assert_eq!(s.members.len(), 2);
        assert_eq!(s.leader, Some(MemberId(1)));
        let cmd = gs.commander(FactionId(1)).expect("commander");
        assert_eq!(g.node(s.node).and_then(|n| n.parent), Some(cmd));
        assert!(
            g.node(cmd)
                .is_some_and(|n| n.subordinates.contains(&s.node))
        );
        assert_eq!(r.assignments.len(), 3);
        // A second sync reuses the nodes.
        let r2 = gs.sync(&[obs(1, 1, Some(0), true, false)], 1.0, &mut g);
        assert!(r2.new_nodes.is_empty());
        assert_eq!(gs.squad(FactionId(1), 0).map(|s| s.members.len()), Some(1));
        assert_eq!(gs.squad(FactionId(2), 5).map(|s| s.members.len()), Some(0));
    }

    #[test]
    fn squadless_bots_fill_squads_of_four_and_leaderless_squads_get_a_leader() {
        let (mut gs, mut g) = setup(1);
        let all: Vec<_> = (1..=6).map(|i| obs(i, 1, None, false, false)).collect();
        let r = gs.sync(&all, 0.0, &mut g);
        let joins: Vec<_> = r
            .actions
            .iter()
            .filter_map(|a| match *a {
                SquadAction::Join { member, squad, .. } => Some((member.0, squad)),
                _ => None,
            })
            .collect();
        assert_eq!(joins, vec![(1, 0), (2, 0), (3, 0), (4, 0), (5, 1), (6, 1)]);
        // The game applied the joins: squad 0 has no leader yet -> its first bot is made leader.
        let joined: Vec<_> = joins
            .iter()
            .map(|&(m, s)| obs(m, 1, Some(s), false, false))
            .collect();
        let r = gs.sync(&joined, 1.0, &mut g);
        let leaders: Vec<_> = r
            .actions
            .iter()
            .filter_map(|a| match *a {
                SquadAction::MakeLeader { member, squad, .. } => Some((member.0, squad)),
                _ => None,
            })
            .collect();
        assert_eq!(leaders, vec![(1, 0), (5, 1)]);
        // Not repeated while pending ...
        let r = gs.sync(&joined, 2.0, &mut g);
        assert!(r.actions.is_empty());
        // ... but retried once the retry time passes without the game showing it.
        let r = gs.sync(&joined, 7.5, &mut g);
        assert_eq!(r.actions.len(), 2);
    }

    #[test]
    fn humans_are_never_moved_and_a_bot_leader_hands_the_lead_to_a_joining_human() {
        let (mut gs, mut g) = setup(1);
        let r = gs.sync(
            &[
                obs(0, 1, None, false, true),
                obs(1, 1, Some(2), true, false),
            ],
            0.0,
            &mut g,
        );
        assert!(r.actions.is_empty(), "a squadless human is left alone");
        let r = gs.sync(
            &[
                obs(0, 1, Some(2), false, true),
                obs(1, 1, Some(2), true, false),
            ],
            1.0,
            &mut g,
        );
        assert_eq!(
            r.actions,
            vec![SquadAction::MakeLeader {
                member: MemberId(0),
                team: FactionId(1),
                squad: 2
            }]
        );
        // With the switch off (B2 opt-out) the bot keeps the lead.
        let (mut gs, mut g) = setup(1);
        gs.config_mut().hand_lead_to_human = false;
        let r = gs.sync(
            &[
                obs(0, 1, Some(2), false, true),
                obs(1, 1, Some(2), true, false),
            ],
            1.0,
            &mut g,
        );
        assert!(r.actions.is_empty());
    }

    #[test]
    fn plan_orders_keep_a_20_second_hysteresis_unless_invalidated() {
        let (mut gs, mut g) = setup(1);
        gs.sync(
            &[
                obs(1, 1, Some(0), true, false),
                obs(2, 1, Some(0), false, false),
            ],
            0.0,
            &mut g,
        );
        let a = gs.plan_team(FactionId(1), &[mission(1, OrderKind::Attack)], 0.0);
        assert!(matches!(
            a.as_slice(),
            [SquadAction::PlaceOrder {
                leader: MemberId(1),
                zone: ZoneId(1),
                kind: OrderKind::Attack,
                ..
            }]
        ));
        // A new plan 10 s later does not move the squad yet.
        assert!(
            gs.plan_team(FactionId(1), &[mission(2, OrderKind::Defend)], 10.0)
                .is_empty()
        );
        assert_eq!(
            gs.squad(FactionId(1), 0)
                .and_then(|s| s.order)
                .map(|o| o.zone),
            Some(ZoneId(1))
        );
        // The same plan never re-orders.
        assert!(
            gs.plan_team(FactionId(1), &[mission(1, OrderKind::Attack)], 40.0)
                .is_empty()
        );
        // After 20 s it does.
        let a = gs.plan_team(FactionId(1), &[mission(2, OrderKind::Defend)], 41.0);
        assert_eq!(a.len(), 1);
        // A capture of the target invalidates the order: replaced at once.
        gs.invalidate_zone(ZoneId(2));
        let a = gs.plan_team(FactionId(1), &[mission(3, OrderKind::Attack)], 42.0);
        assert_eq!(a.len(), 1);
        assert_eq!(
            gs.squad(FactionId(1), 0)
                .and_then(|s| s.order)
                .map(|o| o.zone),
            Some(ZoneId(3))
        );
    }

    /// Round BOT-42: a squad on its way keeps its objective past the hysteresis unless the new one is clearly better,
    /// its own is gone, it has arrived, or the commitment ran out.
    #[test]
    fn a_squad_en_route_keeps_its_objective_unless_the_new_one_is_clearly_better() {
        let (mut gs, mut g) = setup(1);
        gs.sync(&[obs(1, 1, Some(0), true, false)], 0.0, &mut g);
        let zone_of = |gs: &GameSquads| {
            gs.squad(FactionId(1), 0)
                .and_then(|s| s.order)
                .map(|o| o.zone)
        };
        let plan = |gs: &mut GameSquads, zone: u32, scores: &[(u32, f32)], pos: Vec3, t: f32| {
            let ctx = PlanContext {
                zone_scores: scores.iter().map(|&(z, s)| (ZoneId(z), s)).collect(),
                squad_positions: [(0u8, pos)].into_iter().collect(),
            };
            let missions = [(0u8, mission(zone, OrderKind::Attack))]
                .into_iter()
                .collect();
            gs.plan_team_committed(FactionId(1), &missions, &ctx, t)
        };
        // Zone 1 is at x = 100, zone 2 at x = 200 (`mission`); the squad starts at the origin.
        let start = Vec3::new(0.0, 0.0, 0.0);
        plan(&mut gs, 1, &[(1, 1.0), (2, 1.0)], start, 0.0);
        assert_eq!(zone_of(&gs), Some(ZoneId(1)));
        // Past the hysteresis, on the way, an equal or slightly better objective: kept.
        plan(&mut gs, 2, &[(1, 1.0), (2, 1.0)], start, 25.0);
        plan(
            &mut gs,
            2,
            &[(1, 1.0), (2, 1.2)],
            Vec3::new(30.0, 0.0, 0.0),
            50.0,
        );
        assert_eq!(zone_of(&gs), Some(ZoneId(1)), "committed on the way");
        // Clearly better (+ 50 %): taken.
        plan(
            &mut gs,
            2,
            &[(1, 1.0), (2, 1.5)],
            Vec3::new(40.0, 0.0, 0.0),
            55.0,
        );
        assert_eq!(zone_of(&gs), Some(ZoneId(2)));
        // Its own objective gone from the plan: replaced after the hysteresis.
        plan(&mut gs, 1, &[(1, 1.0)], Vec3::new(50.0, 0.0, 0.0), 80.0);
        assert_eq!(zone_of(&gs), Some(ZoneId(1)));
        // Arrived (within 30 m of zone 1): re-tasked after the hysteresis as before.
        plan(
            &mut gs,
            2,
            &[(1, 1.0), (2, 1.0)],
            Vec3::new(95.0, 0.0, 0.0),
            101.0,
        );
        assert_eq!(zone_of(&gs), Some(ZoneId(2)));
        // Stuck on the way for longer than the commitment: re-tasked.
        plan(
            &mut gs,
            1,
            &[(1, 1.0), (2, 1.0)],
            Vec3::new(95.0, 0.0, 0.0),
            102.0 + 120.0,
        );
        assert_eq!(zone_of(&gs), Some(ZoneId(1)));
        // Invalidated: replaced at once, whatever the scores.
        gs.invalidate_zone(ZoneId(1));
        plan(&mut gs, 2, &[(1, 1.0), (2, 0.5)], start, 223.0);
        assert_eq!(zone_of(&gs), Some(ZoneId(2)));
        // No context: the hysteresis alone (BOT-41's behaviour).
        let missions = [(0u8, mission(1, OrderKind::Attack))].into_iter().collect();
        gs.plan_team_assigned(FactionId(1), &missions, 244.0);
        assert_eq!(zone_of(&gs), Some(ZoneId(1)));
    }

    /// Round BOT-43: an urgent defence of an own objective is held against non-urgent missions until the plan has
    /// not called it urgent for `urgent_hold_s`, so a threat flickering around the commander's threshold no longer
    /// flips the squad between defending flag 1 and attacking flag 5 every 20-40 s (BOT-42-LIVE, MP_005).
    #[test]
    fn an_urgent_defence_is_held_while_the_threat_flickers() {
        let (mut gs, mut g) = setup(1);
        gs.sync(&[obs(1, 1, Some(0), true, false)], 0.0, &mut g);
        let order = |gs: &GameSquads| {
            gs.squad(FactionId(1), 0)
                .and_then(|s| s.order)
                .map(|o| (o.zone.0, o.kind))
        };
        let tuned = |zone: u32, kind: OrderKind, urgent: bool| PlannedMission {
            tuning: Some(OrderTuning {
                priority: 0.7,
                acceptable_risk: 0.45,
                roe: RulesOfEngagement::WeaponsFree,
                urgent,
            }),
            ..mission(zone, kind)
        };
        let plan = |gs: &mut GameSquads, m: PlannedMission, t: f32| {
            let missions = [(0u8, m)].into_iter().collect();
            gs.plan_team_assigned(FactionId(1), &missions, t);
        };
        plan(&mut gs, tuned(5, OrderKind::Attack, false), 0.0);
        assert_eq!(order(&gs), Some((5, OrderKind::Attack)));
        // Flag 1 threatened: the urgent defence replaces the attack at once (as before).
        plan(&mut gs, tuned(1, OrderKind::Defend, true), 30.0);
        assert_eq!(order(&gs), Some((1, OrderKind::Defend)));
        // The threat drops below the threshold: past the 20 s hysteresis the old plan would send it back to flag 5;
        // now it holds while the threat was seen within 45 s.
        plan(&mut gs, tuned(5, OrderKind::Attack, false), 55.0);
        assert_eq!(order(&gs), Some((1, OrderKind::Defend)), "held at 25 s");
        // The threat flickers back: still the same urgent order, the hold restarts from here.
        plan(&mut gs, tuned(1, OrderKind::Defend, true), 60.0);
        plan(&mut gs, tuned(5, OrderKind::Attack, false), 100.0);
        assert_eq!(
            order(&gs),
            Some((1, OrderKind::Defend)),
            "held 40 s after the flicker"
        );
        // Quiet for 45 s: the squad goes back to the attack.
        plan(&mut gs, tuned(5, OrderKind::Attack, false), 106.0);
        assert_eq!(order(&gs), Some((5, OrderKind::Attack)));
        // An attack does not hold: a new urgent defence still comes at once.
        plan(&mut gs, tuned(1, OrderKind::Defend, true), 107.0);
        assert_eq!(order(&gs), Some((1, OrderKind::Defend)));
        // An invalidated urgent order is replaced at once.
        gs.invalidate_zone(ZoneId(1));
        plan(&mut gs, tuned(5, OrderKind::Attack, false), 108.0);
        assert_eq!(order(&gs), Some((5, OrderKind::Attack)));
    }

    /// Round BOT-16 live (MP_005): a squad sent to defend flag 1 without urgency went back to attacking flag 5
    /// after the 20 s hysteresis. A defence now holds for `urgent_hold_s` too.
    #[test]
    fn a_plain_defence_is_held_for_the_hold_time() {
        let (mut gs, mut g) = setup(1);
        gs.sync(&[obs(1, 1, Some(0), true, false)], 0.0, &mut g);
        let order = |gs: &GameSquads| {
            gs.squad(FactionId(1), 0)
                .and_then(|s| s.order)
                .map(|o| (o.zone.0, o.kind))
        };
        let plan = |gs: &mut GameSquads, m: PlannedMission, t: f32| {
            let missions = [(0u8, m)].into_iter().collect();
            gs.plan_team_assigned(FactionId(1), &missions, t);
        };
        plan(&mut gs, mission(1, OrderKind::Defend), 0.0);
        plan(&mut gs, mission(5, OrderKind::Attack), 21.0);
        assert_eq!(
            order(&gs),
            Some((1, OrderKind::Defend)),
            "held past the hysteresis"
        );
        plan(&mut gs, mission(5, OrderKind::Attack), 46.0);
        assert_eq!(order(&gs), Some((5, OrderKind::Attack)));
    }

    #[test]
    fn a_human_leaders_order_overrides_the_plan_and_only_the_leader_may_order() {
        let (mut gs, mut g) = setup(1);
        let members = [
            obs(0, 1, Some(0), true, true),
            obs(1, 1, Some(0), false, false),
        ];
        gs.sync(&members, 0.0, &mut g);
        // A human-led squad gets the plan internally, but no bot places a game order for the human.
        assert!(
            gs.plan_team(FactionId(1), &[mission(1, OrderKind::Attack)], 0.0)
                .is_empty()
        );
        assert_eq!(
            gs.squad(FactionId(1), 0)
                .and_then(|s| s.order)
                .map(|o| o.source),
            Some(OrderSource::Plan)
        );
        // A member who is not the leader cannot order the squad (B3).
        assert_eq!(
            gs.observe_order(
                FactionId(1),
                0,
                MemberId(1),
                ZoneId(4),
                Vec3::ZERO,
                OrderKind::Defend,
                3,
                1.0
            ),
            OrderVerdict::NotLeader
        );
        assert_eq!(
            gs.observe_order(
                FactionId(1),
                0,
                MemberId(0),
                ZoneId(4),
                Vec3::ZERO,
                OrderKind::Defend,
                3,
                1.0
            ),
            OrderVerdict::Accepted
        );
        let s = gs.squad(FactionId(1), 0).expect("squad");
        assert_eq!(s.order.map(|o| o.source), Some(OrderSource::HumanLeader));
        assert_eq!(s.order_weight(gs.config()), 1.0);
        // The plan cannot replace it, however long it waits.
        assert!(
            gs.plan_team(FactionId(1), &[mission(1, OrderKind::Attack)], 500.0)
                .is_empty()
        );
        assert_eq!(
            gs.squad(FactionId(1), 0)
                .and_then(|s| s.order)
                .map(|o| o.zone),
            Some(ZoneId(4))
        );
        // An older sequence number is stale.
        assert_eq!(
            gs.observe_order(
                FactionId(1),
                0,
                MemberId(0),
                ZoneId(5),
                Vec3::ZERO,
                OrderKind::Attack,
                2,
                2.0
            ),
            OrderVerdict::Stale
        );
        // The human leaves the lead (a bot leads now): the human order lapses and the plan takes over.
        gs.sync(
            &[
                obs(0, 1, Some(0), false, true),
                obs(1, 1, Some(0), true, false),
            ],
            600.0,
            &mut g,
        );
        assert!(gs.squad(FactionId(1), 0).and_then(|s| s.order).is_none());
        assert_eq!(
            gs.plan_team(FactionId(1), &[mission(1, OrderKind::Attack)], 600.0)
                .len(),
            1
        );
    }

    #[test]
    fn four_teams_each_get_their_own_squads_and_orders() {
        let (mut gs, mut g) = setup(4);
        let all: Vec<_> = (1..=4u16)
            .flat_map(|t| {
                (0..4u32).map(move |i| obs(u32::from(t) * 10 + i, t, Some(0), i == 0, false))
            })
            .collect();
        let r = gs.sync(&all, 0.0, &mut g);
        assert_eq!(r.new_nodes.len(), 4);
        assert_eq!(gs.teams().count(), 4);
        for t in 1..=4u16 {
            let a = gs.plan_team(
                FactionId(t),
                &[mission(u32::from(t), OrderKind::Attack)],
                0.0,
            );
            assert_eq!(a.len(), 1);
            assert_eq!(gs.squad(FactionId(t), 0).map(|s| s.members.len()), Some(4));
        }
        assert_eq!(
            gs.squad(FactionId(4), 0)
                .and_then(|s| s.order)
                .map(|o| o.zone),
            Some(ZoneId(4))
        );
    }

    #[test]
    fn apply_to_graph_writes_the_squad_order_with_its_weight() {
        let (mut gs, mut g) = setup(1);
        gs.sync(&[obs(1, 1, Some(0), true, false)], 0.0, &mut g);
        gs.plan_team(FactionId(1), &[mission(1, OrderKind::Defend)], 0.0);
        gs.apply_to_graph(&mut g, Tick(5));
        let node = gs.squad(FactionId(1), 0).map(|s| s.node).expect("node");
        let o = g.node(node).and_then(|n| n.active_order).expect("order");
        assert!(matches!(o.mission, MissionType::HoldPosition(p) if p.x == 100.0));
        assert_eq!(o.priority, 0.8);
        assert_eq!(
            g.node(node).and_then(|n| n.leader_agent),
            Some(AgentId::new(1, 0))
        );
    }

    #[test]
    fn the_leash_grows_sharply_outside_the_order_area() {
        assert_eq!(leash_factor(10.0, 30.0), 0.6);
        assert!(leash_factor(45.0, 30.0) > 1.0);
        assert!(leash_factor(60.0, 30.0) > leash_factor(45.0, 30.0));
        assert_eq!(leash_factor(1000.0, 30.0), 2.5);
    }

    #[test]
    fn followers_weigh_survival_combat_kit_and_requests_against_the_order() {
        let mut t = ComplianceTracker::default();
        let base = FollowerSituation {
            health_ratio: 1.0,
            order_distance_m: Some(80.0),
            leash_radius_m: 30.0,
            order_weight: 0.8,
            ..FollowerSituation::default()
        };
        assert_eq!(weigh_follower(&base, &mut t), FollowerChoice::FollowOrder);
        let hurt = FollowerSituation {
            health_ratio: 0.2,
            ..base
        };
        assert_eq!(weigh_follower(&hurt, &mut t), FollowerChoice::Survive);
        // Inside the area a visible threat wins; a revive wins only within 25 m.
        let near = FollowerSituation {
            order_distance_m: Some(5.0),
            ..base
        };
        assert_eq!(
            weigh_follower(
                &FollowerSituation {
                    threat_visible: true,
                    ..near
                },
                &mut t
            ),
            FollowerChoice::Engage
        );
        assert_eq!(
            weigh_follower(
                &FollowerSituation {
                    kit_duty_m: Some(10.0),
                    ..near
                },
                &mut t
            ),
            FollowerChoice::KitDuty
        );
        assert_eq!(
            weigh_follower(
                &FollowerSituation {
                    kit_duty_m: Some(40.0),
                    ..near
                },
                &mut t
            ),
            FollowerChoice::FollowOrder
        );
        assert_eq!(
            weigh_follower(
                &FollowerSituation {
                    claimed_request: true,
                    ..near
                },
                &mut t
            ),
            FollowerChoice::AnswerRequest
        );
        // A human leader's order pulls harder than the plan's.
        let human = FollowerSituation {
            order_weight: 1.0,
            threat_visible: true,
            threat_score: 0.0,
            ..base
        };
        assert_eq!(weigh_follower(&human, &mut t), FollowerChoice::FollowOrder);
    }

    #[test]
    fn the_compliance_floor_returns_a_distracted_follower_to_the_order() {
        let mut t = ComplianceTracker {
            followed: 1,
            decided: 10,
            min_share: 0.3,
        };
        let s = FollowerSituation {
            health_ratio: 1.0,
            threat_visible: true,
            threat_score: 1.0,
            order_distance_m: Some(35.0),
            leash_radius_m: 30.0,
            order_weight: 0.8,
            ..FollowerSituation::default()
        };
        assert_eq!(weigh_follower(&s, &mut t), FollowerChoice::FollowOrder);
        // An emergency still wins.
        let s = FollowerSituation {
            health_ratio: 0.1,
            ..s
        };
        assert_eq!(weigh_follower(&s, &mut t), FollowerChoice::Survive);
    }

    fn responder(m: u32, role: AgentRole, x: f32) -> Responder {
        Responder {
            member: MemberId(m),
            role,
            position: Vec3::new(x, 0.0, 0.0),
            driver_with_free_seat: false,
            busy_cost: 0.0,
        }
    }

    #[test]
    fn one_bot_claims_each_request_and_each_bot_holds_one_claim() {
        let mut b = RequestBoard::default();
        let r1 = b.post(MemberId(1), RequestKind::Medic, Vec3::ZERO, None, 0.0);
        let r2 = b.post(
            MemberId(2),
            RequestKind::Medic,
            Vec3::new(5.0, 0.0, 0.0),
            None,
            1.0,
        );
        // Re-posting refreshes, not duplicates.
        assert_eq!(
            b.post(MemberId(1), RequestKind::Medic, Vec3::ZERO, None, 2.0),
            r1
        );
        let rs = [
            responder(10, AgentRole::Medic, 10.0),
            responder(11, AgentRole::Medic, 30.0),
            responder(12, AgentRole::Support, 1.0),
        ];
        let claims = b.assign(&rs);
        assert_eq!(claims, vec![(r1, MemberId(10)), (r2, MemberId(11))]);
        assert!(b.assign(&rs).is_empty(), "no double claims");
        assert_eq!(b.claim_of(MemberId(10)).map(|r| r.id), Some(r1));
        b.finish(r1, ClaimOutcome::Satisfied);
        b.finish(r2, ClaimOutcome::Failed);
        assert_eq!((b.satisfied, b.failed), (1, 1));
        // The failed one is free again; the first medic takes it.
        assert_eq!(b.assign(&rs), vec![(r2, MemberId(10))]);
        b.expire(25.0);
        assert_eq!(b.open().count(), 0);
        assert_eq!(b.expired, 1);
    }

    #[test]
    fn requests_need_the_right_kit_and_range() {
        let mut b = RequestBoard::default();
        b.post(MemberId(1), RequestKind::Ammo, Vec3::ZERO, None, 0.0);
        b.post(MemberId(2), RequestKind::Repair, Vec3::ZERO, None, 0.0);
        b.post(MemberId(3), RequestKind::Ride, Vec3::ZERO, None, 0.0);
        let mut driver = responder(13, AgentRole::Rifleman, 140.0);
        driver.driver_with_free_seat = true;
        let rs = [
            responder(10, AgentRole::Medic, 1.0),
            responder(11, AgentRole::Support, 70.0), // out of ammo range (60 m)
            responder(12, AgentRole::Engineer, 75.0),
            driver,
        ];
        let claims: Vec<_> = b.assign(&rs).into_iter().map(|(_, m)| m.0).collect();
        assert_eq!(claims, vec![12, 13]);
        // The requester never answers itself.
        let mut b = RequestBoard::default();
        b.post(MemberId(10), RequestKind::Medic, Vec3::ZERO, None, 0.0);
        assert!(b.assign(&[responder(10, AgentRole::Medic, 0.0)]).is_empty());
    }

    #[test]
    fn bots_ask_for_what_they_need() {
        let fine = BotNeeds {
            health_ratio: 1.0,
            ammo_ratio: 1.0,
            ..BotNeeds::default()
        };
        assert_eq!(bot_request_need(&fine), None);
        assert_eq!(
            bot_request_need(&BotNeeds {
                health_ratio: 0.4,
                ..fine
            }),
            Some(RequestKind::Medic)
        );
        assert_eq!(
            bot_request_need(&BotNeeds {
                health_ratio: 0.4,
                medic_near: true,
                ..fine
            }),
            None
        );
        assert_eq!(
            bot_request_need(&BotNeeds {
                ammo_ratio: 0.2,
                ..fine
            }),
            Some(RequestKind::Ammo)
        );
        assert_eq!(
            bot_request_need(&BotNeeds {
                in_vehicle: true,
                vehicle_health_ratio: Some(0.3),
                ..fine
            }),
            Some(RequestKind::Repair)
        );
        assert_eq!(
            bot_request_need(&BotNeeds {
                objective_distance_m: 300.0,
                ride_available: true,
                ..fine
            }),
            Some(RequestKind::Ride)
        );
    }
}
