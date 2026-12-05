//! Operational (Platoon) and Strategic (Theatre Commander) policies operating on `CommandGraph`.

use nemesis_proto::{CommandNodeId, FactionId, Tick, Vec3, ZoneId};

use crate::command::{CommandGraph, MissionType, Order, OrderRequest, RulesOfEngagement};
use crate::influence::InfluenceMap2D;
use crate::learning::OpponentModel;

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

/// Theatre-level Strategic Commander policy allocating subordinate Platoons/Squads across zones.
#[derive(Copy, Clone, Debug)]
pub struct StrategicCommanderPolicy {
    pub replan_interval_ticks: u64,
    pub comms_latency_ticks: u64,
}

impl Default for StrategicCommanderPolicy {
    fn default() -> Self {
        Self {
            replan_interval_ticks: 30,
            comms_latency_ticks: 3,
        }
    }
}

impl StrategicCommanderPolicy {
    /// Scores all `objectives` for `commander_id`'s faction using ownership, strategic value,
    /// contested state, theatre threat influence, and optional `OpponentModel` pressure history,
    /// then assigns subordinate echelons.
    pub fn evaluate_theatre_with_model(
        &self,
        commander_id: CommandNodeId,
        current_tick: Tick,
        objectives: &[ZoneObjective],
        influence: &InfluenceMap2D,
        opponent_model: Option<&OpponentModel>,
        graph: &mut CommandGraph,
    ) -> Vec<Order> {
        if !current_tick.0.is_multiple_of(self.replan_interval_ticks) || objectives.is_empty() {
            return Vec::new();
        }
        let Some(cmd) = graph.node(commander_id).cloned() else {
            return Vec::new();
        };
        if cmd.subordinates.is_empty() {
            return Vec::new();
        }

        let scored = rank_zones(cmd.faction, objectives, influence, opponent_model);

        let delivery_tick = Tick(current_tick.0 + self.comms_latency_ticks);
        let mut issued = Vec::new();

        for (idx, &sub_id) in cmd.subordinates.iter().enumerate() {
            let (zone, _) = scored[idx % scored.len()];
            let mission = if zone.owner == Some(cmd.faction) {
                MissionType::HoldPosition(zone.position)
            } else {
                MissionType::AssaultObjective(zone.position)
            };

            let ord = graph.issue_order(OrderRequest {
                issuer: commander_id,
                recipient: sub_id,
                delivery_tick,
                mission,
                priority: 0.9,
                acceptable_risk: 0.45,
                roe: RulesOfEngagement::WeaponsFree,
            });
            issued.push(ord);
        }

        issued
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

/// Scores `objectives` for `faction` (ownership, strategic value, contested state, theatre threat influence and the
/// optional `OpponentModel`'s pressure history) and sorts them, highest priority first, ties by `ZoneId`. The
/// theatre commander deals its subordinates over this list in order; game squads (`crate::game_squad`) use the
/// same ranking, so both see one team plan.
pub fn rank_zones(
    faction: FactionId,
    objectives: &[ZoneObjective],
    influence: &InfluenceMap2D,
    opponent_model: Option<&OpponentModel>,
) -> Vec<(ZoneObjective, f32)> {
    let mut scored: Vec<(ZoneObjective, f32)> = objectives
        .iter()
        .copied()
        .map(|z| {
            let threat = influence.sample_threat(z.position);
            let learned_pressure = opponent_model.map_or(0.0, |m| m.expected_pressure(z.zone_id));
            let ownership_weight = match z.owner {
                Some(owner) if owner == faction => {
                    if z.contested || threat > 0.3 || learned_pressure > 0.5 {
                        1.15 // Defend threatened or historically targeted friendly zone
                    } else {
                        0.25 // Secure friendly zone
                    }
                }
                None => 1.0,    // Neutral zone
                Some(_) => 0.9, // Enemy-held zone
            };
            let score =
                z.strategic_value * ownership_weight + threat * 0.2 + learned_pressure * 0.3;
            (z, score)
        })
        .collect();
    scored.sort_by(|a, b| {
        b.1.total_cmp(&a.1)
            .then_with(|| a.0.zone_id.cmp(&b.0.zone_id))
    });
    scored
}
