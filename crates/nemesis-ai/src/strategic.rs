//! Operational (Platoon) and Strategic (Theatre Commander) policies operating on `CommandGraph`.

use std::collections::BTreeMap;

use nemesis_proto::{CommandNodeId, EntityId, FactionId, Tick, Vec3, ZoneId};

use crate::command::{CommandGraph, MissionType, Order, OrderRequest, RulesOfEngagement};
use crate::commander::{
    CommanderConfig, CommanderInput, ForceUnit, ModeState, Posture, TeamPlan, plan_forces,
    rank_zones_in_mode,
};
use crate::influence::InfluenceMap2D;
use crate::learning::OpponentModel;
use crate::perception::ContactRecord;

/// Strategic objective zone tracked by a theatre-level commander.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct ZoneObjective {
    pub zone_id: ZoneId,
    pub position: Vec3,
    pub owner: Option<FactionId>,
    pub strategic_value: f32,
    pub contested: bool,
}

/// Operational (Platoon/Company) policy managing multiple subordinate Squad `CommandNode`s.
///
/// Balances main effort vs. supporting effort and holds a tactical reserve squad that is
/// committed automatically when another squad reports heavy enemy contact or casualties.
#[derive(Copy, Clone, Debug)]
pub struct PlatoonPolicy {
    pub replan_interval_ticks: u64,
    pub comms_latency_ticks: u64,
}

impl Default for PlatoonPolicy {
    fn default() -> Self {
        Self {
            replan_interval_ticks: 20,
            comms_latency_ticks: 2,
        }
    }
}

impl PlatoonPolicy {
    /// Evaluates a platoon `CommandNode` and tasks its subordinate squads.
    pub fn evaluate_platoon(
        &self,
        platoon_id: CommandNodeId,
        current_tick: Tick,
        graph: &mut CommandGraph,
    ) -> Vec<Order> {
        if !current_tick.0.is_multiple_of(self.replan_interval_ticks) {
            return Vec::new();
        }
        let Some(platoon) = graph.node(platoon_id).cloned() else {
            return Vec::new();
        };
        if platoon.subordinates.is_empty() {
            return Vec::new();
        }

        let delivery_tick = Tick(current_tick.0 + self.comms_latency_ticks);
        let mut issued = Vec::new();

        // Check whether any subordinate squad has detected a threat or needs reinforcement.
        let mut hotspot: Option<Vec3> = None;
        for &sq_id in &platoon.subordinates {
            if let Some(sq) = graph.node(sq_id)
                && let Some(threat) = sq.picture.primary_threat()
            {
                hotspot = Some(threat.last_known_pos);
                break;
            }
        }

        let base_mission = platoon
            .active_order
            .map(|o| o.mission)
            .unwrap_or(MissionType::HoldPosition(Vec3::ZERO));
        let base_priority = platoon.active_order.map_or(0.7, |o| o.priority);
        let base_risk = platoon.active_order.map_or(0.35, |o| o.acceptable_risk);
        let base_roe = platoon
            .active_order
            .map_or(RulesOfEngagement::WeaponsFree, |o| o.roe);

        let sub_count = platoon.subordinates.len();
        for (idx, &sq_id) in platoon.subordinates.iter().enumerate() {
            let is_reserve = sub_count >= 2 && idx == sub_count - 1;
            let mission = if is_reserve {
                if let Some(threat_pos) = hotspot {
                    // Commit tactical reserve to reinforce the active hotspot.
                    MissionType::AssaultObjective(threat_pos)
                } else {
                    // Hold reserve slightly behind the main objective.
                    match base_mission {
                        MissionType::AssaultObjective(pos) | MissionType::MoveTo(pos) => {
                            MissionType::HoldPosition(pos - Vec3::new(10.0, 0.0, 0.0))
                        }
                        other => other,
                    }
                }
            } else {
                base_mission
            };

            let ord = graph.issue_order(OrderRequest {
                issuer: platoon_id,
                recipient: sq_id,
                delivery_tick,
                mission,
                priority: if is_reserve && hotspot.is_some() {
                    (base_priority + 0.15).min(1.0)
                } else {
                    base_priority
                },
                acceptable_risk: base_risk,
                roe: base_roe,
            });
            issued.push(ord);
        }

        issued
    }
}

/// Theatre-level Strategic Commander policy allocating subordinate Platoons/Squads across zones by force ratio
/// (`crate::commander::plan_forces`): reported enemy strength per objective against the units' reported strength,
/// a commander-level reserve, regrouping depleted units, and situational order values.
#[derive(Copy, Clone, Debug)]
pub struct StrategicCommanderPolicy {
    pub replan_interval_ticks: u64,
    pub comms_latency_ticks: u64,
    /// The allocation settings.
    pub allocation: CommanderConfig,
}

impl Default for StrategicCommanderPolicy {
    fn default() -> Self {
        Self {
            replan_interval_ticks: 30,
            comms_latency_ticks: 3,
            allocation: CommanderConfig::default(),
        }
    }
}

impl StrategicCommanderPolicy {
    /// The team plan for `commander_id`'s subordinates (unit keys are their subordinate indices), built only from
    /// what the command graph's pictures hold (reported contacts and member status), the objectives, the team's
    /// influence map and opponent model, and the optional mode state. `None` without such a node or subordinates.
    pub fn plan_theatre(
        &self,
        commander_id: CommandNodeId,
        objectives: &[ZoneObjective],
        influence: &InfluenceMap2D,
        opponent_model: Option<&OpponentModel>,
        mode: Option<&ModeState>,
        graph: &CommandGraph,
    ) -> Option<TeamPlan> {
        let cmd = graph.node(commander_id)?;
        if cmd.subordinates.is_empty() {
            return None;
        }
        let contacts = team_contacts(graph, commander_id);
        let units: Vec<ForceUnit> = cmd
            .subordinates
            .iter()
            .enumerate()
            .map(|(i, &sub)| {
                unit_from_graph(graph, Some(commander_id), sub, i as u32, &self.allocation)
            })
            .collect();
        Some(plan_forces(
            &CommanderInput {
                faction: cmd.faction,
                objectives,
                contacts: &contacts,
                influence,
                opponent_model,
                units: &units,
                mode,
            },
            &self.allocation,
        ))
    }

    /// Replans every `replan_interval_ticks` and orders the subordinates ([`Self::plan_theatre`]) with the mode
    /// state (`None`: no mode input).
    #[allow(clippy::too_many_arguments)]
    pub fn evaluate_theatre_with_state(
        &self,
        commander_id: CommandNodeId,
        current_tick: Tick,
        objectives: &[ZoneObjective],
        influence: &InfluenceMap2D,
        opponent_model: Option<&OpponentModel>,
        mode: Option<&ModeState>,
        graph: &mut CommandGraph,
    ) -> Vec<Order> {
        if !current_tick.0.is_multiple_of(self.replan_interval_ticks) || objectives.is_empty() {
            return Vec::new();
        }
        let Some(plan) = self.plan_theatre(
            commander_id,
            objectives,
            influence,
            opponent_model,
            mode,
            graph,
        ) else {
            return Vec::new();
        };
        self.issue_plan(commander_id, current_tick, &plan, graph)
    }

    /// Orders `commander_id`'s subordinates as `plan` says (task keys are subordinate indices).
    pub fn issue_plan(
        &self,
        commander_id: CommandNodeId,
        current_tick: Tick,
        plan: &TeamPlan,
        graph: &mut CommandGraph,
    ) -> Vec<Order> {
        let subs = graph
            .node(commander_id)
            .map(|n| n.subordinates.clone())
            .unwrap_or_default();
        let delivery_tick = Tick(current_tick.0 + self.comms_latency_ticks);
        let mut issued = Vec::new();
        for t in &plan.tasks {
            let Some(&sub_id) = subs.get(t.key as usize) else {
                continue;
            };
            issued.push(graph.issue_order(OrderRequest {
                issuer: commander_id,
                recipient: sub_id,
                delivery_tick,
                mission: t.mission(),
                priority: t.priority,
                acceptable_risk: t.acceptable_risk,
                roe: t.roe,
            }));
        }
        issued
    }

    /// [`Self::evaluate_theatre_with_state`] without a mode state.
    pub fn evaluate_theatre_with_model(
        &self,
        commander_id: CommandNodeId,
        current_tick: Tick,
        objectives: &[ZoneObjective],
        influence: &InfluenceMap2D,
        opponent_model: Option<&OpponentModel>,
        graph: &mut CommandGraph,
    ) -> Vec<Order> {
        self.evaluate_theatre_with_state(
            commander_id,
            current_tick,
            objectives,
            influence,
            opponent_model,
            None,
            graph,
        )
    }

    /// Convenience wrapper without an `OpponentModel`.
    pub fn evaluate_theatre(
        &self,
        commander_id: CommandNodeId,
        current_tick: Tick,
        objectives: &[ZoneObjective],
        influence: &InfluenceMap2D,
        graph: &mut CommandGraph,
    ) -> Vec<Order> {
        self.evaluate_theatre_with_model(
            commander_id,
            current_tick,
            objectives,
            influence,
            None,
            graph,
        )
    }
}

/// Every contact reported anywhere under `root` (its own picture and its descendants'), one per entity, the
/// freshest kept. Pictures hold only what members reported, so this is the team's knowledge, not ground truth.
pub fn team_contacts(graph: &CommandGraph, root: CommandNodeId) -> Vec<ContactRecord> {
    let mut out: BTreeMap<EntityId, ContactRecord> = BTreeMap::new();
    let mut stack = vec![(root, 0u8)];
    while let Some((id, depth)) = stack.pop() {
        let Some(n) = graph.node(id) else { continue };
        for rec in n.picture.contacts.values() {
            match out.get(&rec.entity_id) {
                Some(e) if e.last_sensed_tick >= rec.last_sensed_tick => {}
                _ => {
                    out.insert(rec.entity_id, *rec);
                }
            }
        }
        if depth < 8 {
            for &s in &n.subordinates {
                stack.push((s, depth + 1));
            }
        }
    }
    out.into_values().collect()
}

/// A subordinate as a [`ForceUnit`]: members' strength and mean position from the status reports in the pictures
/// (a member with no report counts as fit; a unit with no members counts `unit_default_strength`), and the
/// contacts its own picture and its descendants' hold.
pub fn unit_from_graph(
    graph: &CommandGraph,
    parent: Option<CommandNodeId>,
    node: CommandNodeId,
    key: u32,
    cfg: &CommanderConfig,
) -> ForceUnit {
    let mut strength = 0.0f32;
    let mut full = 0.0f32;
    let mut sum = Vec3::ZERO;
    let mut n_pos = 0u32;
    // A unit bound to one agent: its status sits in the parent's picture.
    if let Some(n) = graph.node(node)
        && n.bound_agent.is_some()
    {
        let st = parent
            .and_then(|p| graph.node(p))
            .and_then(|p| p.picture.subordinates.get(&node));
        full = 1.0;
        match st {
            Some(s) if s.alive => {
                strength = 0.5 + 0.5 * s.health_ratio.clamp(0.0, 1.0);
                sum = s.position;
                n_pos = 1;
            }
            Some(_) => {}
            None => strength = 1.0,
        }
    } else {
        let mut stack = vec![(node, 0u8)];
        while let Some((id, depth)) = stack.pop() {
            let Some(n) = graph.node(id) else { continue };
            if n.subordinates.is_empty() {
                full += cfg.unit_default_strength;
                strength += cfg.unit_default_strength;
                continue;
            }
            for &sub in &n.subordinates {
                let is_agent = graph.node(sub).is_some_and(|s| s.bound_agent.is_some());
                if !is_agent {
                    if depth < 8 {
                        stack.push((sub, depth + 1));
                    }
                    continue;
                }
                full += 1.0;
                match n.picture.subordinates.get(&sub) {
                    Some(s) if s.alive => {
                        strength += 0.5 + 0.5 * s.health_ratio.clamp(0.0, 1.0);
                        sum = sum + s.position;
                        n_pos += 1;
                    }
                    Some(_) => {}
                    None => strength += 1.0,
                }
            }
        }
    }
    let contacts = team_contacts(graph, node);
    let centroid = mean(contacts.iter().map(|c| c.last_known_pos));
    ForceUnit {
        key,
        position: (n_pos > 0).then(|| scale(sum, 1.0 / n_pos as f32)),
        strength,
        full_strength: full,
        contacts: contacts.len(),
        contact_centroid: centroid,
    }
}

/// The mean of `points` (`None` when empty).
pub(crate) fn mean(points: impl Iterator<Item = Vec3>) -> Option<Vec3> {
    let mut sum = Vec3::ZERO;
    let mut n = 0u32;
    for p in points {
        sum = sum + p;
        n += 1;
    }
    (n > 0).then(|| scale(sum, 1.0 / n as f32))
}

fn scale(v: Vec3, k: f32) -> Vec3 {
    Vec3::new(v.x * k, v.y * k, v.z * k)
}

/// Scores `objectives` for `faction` (ownership, strategic value, contested state, theatre threat influence and the
/// optional `OpponentModel`'s pressure history) and sorts them, highest priority first, ties by `ZoneId`. The
/// theatre commander allocates over this list (`crate::commander::plan_forces`, which adds the mode state); game
/// squads use the same planner, so both see one team plan.
pub fn rank_zones(
    faction: FactionId,
    objectives: &[ZoneObjective],
    influence: &InfluenceMap2D,
    opponent_model: Option<&OpponentModel>,
) -> Vec<(ZoneObjective, f32)> {
    rank_zones_in_mode(
        faction,
        objectives,
        influence,
        opponent_model,
        None,
        Posture::Normal,
    )
}
