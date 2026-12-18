//! Squad-level tactical policy (fix-and-flank, role allocation) and cover-slot deconfliction.

use std::collections::BTreeMap;

use nemesis_core::SpatialProxy;
use nemesis_nav::NavBackend;
use nemesis_proto::{AgentId, CommandNodeId, LocomotionDomain, Tick, Vec3};

use crate::command::{CommandGraph, MissionType, Order, OrderRequest, RulesOfEngagement};
use crate::influence::InfluenceMap2D;
use crate::learning::TacticalBandit;

/// Parameters for querying and reserving a deconflicted cover slot.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct CoverQuery {
    pub agent: AgentId,
    pub agent_pos: Vec3,
    pub threat_pos: Vec3,
    pub domain: LocomotionDomain,
    pub search_radius: f32,
}

/// Dynamic tactical role assigned within a squad.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub enum SquadRole {
    Suppressor,
    FlankerLeft,
    FlankerRight,
    Assault,
}

/// Prevents multiple squadmates from stacking on the exact same cover point.
#[derive(Clone, Default, Debug)]
pub struct CoverReservationTable {
    claims: BTreeMap<AgentId, Vec3>,
    min_spacing: f32,
}

impl CoverReservationTable {
    pub fn new(min_spacing: f32) -> Self {
        Self {
            claims: BTreeMap::new(),
            min_spacing,
        }
    }

    pub fn release(&mut self, agent: AgentId) {
        self.claims.remove(&agent);
    }

    /// Finds and reserves the closest valid, unoccupied cover position relative to `query.threat_pos`.
    pub fn claim_cover(
        &mut self,
        query: CoverQuery,
        spatial: &SpatialProxy,
        nav: &dyn NavBackend,
    ) -> Option<Vec3> {
        let margin = 1.25;
        let mut best: Option<(Vec3, f32)> = None;

        for obs in spatial.obstacles() {
            if !obs.blocks_sight || !obs.blocks_movement {
                continue;
            }
            let cx = 0.5 * (obs.bounds.min.x + obs.bounds.max.x);
            let cy = 0.5 * (obs.bounds.min.y + obs.bounds.max.y);
            let z = query.agent_pos.z;
            let candidates = [
                Vec3::new(obs.bounds.min.x - margin, cy, z),
                Vec3::new(obs.bounds.max.x + margin, cy, z),
                Vec3::new(cx, obs.bounds.min.y - margin, z),
                Vec3::new(cx, obs.bounds.max.y + margin, z),
                Vec3::new(obs.bounds.min.x - margin, obs.bounds.min.y - margin, z),
                Vec3::new(obs.bounds.max.x + margin, obs.bounds.max.y + margin, z),
            ];

            for cand in candidates {
                let dist = query.agent_pos.distance(cand);
                if dist > query.search_radius || !nav.is_traversable(cand, query.domain) {
                    continue;
                }
                if spatial.has_line_of_sight(cand, query.threat_pos) {
                    continue;
                }
                let occupied_by_other = self.claims.iter().any(|(&other, &pos)| {
                    other != query.agent && pos.distance(cand) < self.min_spacing
                });
                if occupied_by_other {
                    continue;
                }
                let better = match best {
                    Some((_, best_d)) => dist < best_d,
                    None => true,
                };
                if better {
                    best = Some((cand, dist));
                }
            }
        }

        if let Some((pos, _)) = best {
            self.claims.insert(query.agent, pos);
            Some(pos)
        } else {
            None
        }
    }

    /// Whether another agent holds a spot within the minimum spacing of `pos` (round BOT-44: no stacking).
    pub fn is_taken(&self, agent: AgentId, pos: Vec3) -> bool {
        self.claims
            .iter()
            .any(|(&other, &p)| other != agent && p.distance(pos) < self.min_spacing)
    }

    /// Reserves a spot found elsewhere (the navigation world's cover; round BOT-44).
    pub fn claim_point(&mut self, agent: AgentId, pos: Vec3) {
        self.claims.insert(agent, pos);
    }

    #[inline]
    pub fn claimed_position(&self, agent: AgentId) -> Option<Vec3> {
        self.claims.get(&agent).copied()
    }
}

/// Reusable Squad-level tactical policy operating on a unit `CommandNode`.
///
/// Implements coordinated fix-and-flank: assigns half the squad to suppress/pin the primary
/// threat while the remaining members flank through low-threat corridors on `InfluenceMap2D`.
#[derive(Copy, Clone, Debug)]
pub struct SquadPolicy {
    pub replan_interval_ticks: u64,
    pub comms_latency_ticks: u64,
    pub flank_radius: f32,
}

impl Default for SquadPolicy {
    fn default() -> Self {
        Self {
            replan_interval_ticks: 10,
            comms_latency_ticks: 1,
            flank_radius: 10.0,
        }
    }
}

impl SquadPolicy {
    /// Evaluates `unit_id`'s `SituationPicture` and issues coordinated tactical `Order`s
    /// to alive subordinate nodes, optionally consulting `bandit` for learned flank preference.
    pub fn evaluate_unit(
        &self,
        unit_id: CommandNodeId,
        current_tick: Tick,
        graph: &mut CommandGraph,
        influence: &InfluenceMap2D,
        nav: &dyn NavBackend,
        bandit: Option<&TacticalBandit>,
    ) -> Vec<Order> {
        if !current_tick.0.is_multiple_of(self.replan_interval_ticks) {
            return Vec::new();
        }

        let Some(unit) = graph.node(unit_id).cloned() else {
            return Vec::new();
        };
        if unit.leader_agent.is_none() {
            return Vec::new();
        }

        // Collect alive subordinates in deterministic order.
        let alive_subs: Vec<(CommandNodeId, Vec3)> = unit
            .subordinates
            .iter()
            .copied()
            .filter_map(|sub_id| {
                let st = unit.picture.subordinates.get(&sub_id);
                if st.is_some_and(|s| !s.alive) {
                    return None;
                }
                let pos = st.map_or(Vec3::ZERO, |s| s.position);
                Some((sub_id, pos))
            })
            .collect();

        if alive_subs.is_empty() {
            return Vec::new();
        }

        let delivery_tick = Tick(current_tick.0 + self.comms_latency_ticks);
        let mut issued = Vec::new();

        if let Some(threat) = unit.picture.primary_threat().copied() {
            // Fix-and-Flank: first half suppresses/pins; second half flanks around low-threat arcs.
            let preferred_side = bandit.map_or(1.0, TacticalBandit::preferred_flank_sign);
            let split = (alive_subs.len() / 2).max(1);
            for (idx, &(sub_id, sub_pos)) in alive_subs.iter().enumerate() {
                let mission = if idx < split || alive_subs.len() == 1 {
                    MissionType::SuppressArea {
                        target: threat.last_known_pos,
                        from_pos: sub_pos,
                    }
                } else {
                    let side = if (idx - split).is_multiple_of(2) {
                        preferred_side
                    } else {
                        -preferred_side
                    };
                    let flank_pos = influence
                        .find_flank_position(
                            sub_pos,
                            threat.last_known_pos,
                            self.flank_radius,
                            side,
                            nav,
                            LocomotionDomain::Foot,
                        )
                        .unwrap_or(threat.last_known_pos);
                    MissionType::FlankTarget {
                        flank_pos,
                        target: threat.last_known_pos,
                    }
                };

                let ord = graph.issue_order(OrderRequest {
                    issuer: unit_id,
                    recipient: sub_id,
                    delivery_tick,
                    mission,
                    priority: 0.85,
                    // The commander's situational risk and rules of engagement carry into the fight.
                    acceptable_risk: unit.active_order.map_or(0.4, |o| o.acceptable_risk),
                    roe: unit
                        .active_order
                        .map_or(RulesOfEngagement::WeaponsFree, |o| o.roe),
                });
                issued.push(ord);
            }
        } else if let Some(unit_order) = unit.active_order {
            // Propagate squad's high-level objective to subordinates in spread formation.
            for (idx, &(sub_id, _)) in alive_subs.iter().enumerate() {
                let offset = Vec3::new((idx as f32 - 1.5) * 2.0, 0.0, 0.0);
                let sub_mission = match unit_order.mission {
                    MissionType::AssaultObjective(goal) => {
                        MissionType::AssaultObjective(goal + offset)
                    }
                    MissionType::MoveTo(goal) => MissionType::MoveTo(goal + offset),
                    MissionType::HoldPosition(pos) => MissionType::HoldPosition(pos + offset),
                    other => other,
                };
                let ord = graph.issue_order(OrderRequest {
                    issuer: unit_id,
                    recipient: sub_id,
                    delivery_tick,
                    mission: sub_mission,
                    priority: unit_order.priority,
                    acceptable_risk: unit_order.acceptable_risk,
                    roe: unit_order.roe,
                });
                issued.push(ord);
            }
        }

        issued
    }
}
