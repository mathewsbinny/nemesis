//! Combined-arms capability profiles, target-effector matching, and multi-crew vehicle holons.

use std::collections::BTreeMap;

use nemesis_proto::{AgentId, CommandNodeId, EntityId, LocomotionDomain, Tick, Vec3};

use crate::command::{CommandGraph, MissionType, Order, OrderRequest, RulesOfEngagement};

/// Protection/domain classification for capability-based target matching.
#[derive(Copy, Clone, Eq, PartialEq, Hash, Default, Debug)]
pub enum ArmorClass {
    #[default]
    Unarmored,
    LightArmor,
    HeavyArmor,
    Aircraft,
}

/// Bitflags describing the effectors a unit or vehicle carries.
#[derive(Copy, Clone, Eq, PartialEq, Hash, Default, Debug)]
pub struct EffectorCaps(pub u32);

impl EffectorCaps {
    pub const NONE: Self = Self(0);
    pub const ANTI_INFANTRY: Self = Self(1 << 0);
    pub const ANTI_ARMOR: Self = Self(1 << 1);
    pub const ANTI_AIR: Self = Self(1 << 2);
    pub const INDIRECT_FIRE: Self = Self(1 << 3);
    pub const TRANSPORT: Self = Self(1 << 4);
    pub const REPAIR: Self = Self(1 << 5);

    #[inline]
    pub const fn contains(self, other: Self) -> bool {
        (self.0 & other.0) == other.0
    }
}

/// Composable combined-arms capability profile attached to any entity (infantry, tank, jet, etc.).
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct CapabilityProfile {
    pub domain: LocomotionDomain,
    pub armor: ArmorClass,
    pub effectors: EffectorCaps,
    pub max_speed: f32,
    pub engagement_range: f32,
}

impl CapabilityProfile {
    pub const fn infantry() -> Self {
        Self {
            domain: LocomotionDomain::Foot,
            armor: ArmorClass::Unarmored,
            effectors: EffectorCaps::ANTI_INFANTRY,
            max_speed: 5.5,
            engagement_range: 45.0,
        }
    }

    pub const fn anti_armor_tank() -> Self {
        Self {
            domain: LocomotionDomain::Tracked,
            armor: ArmorClass::HeavyArmor,
            effectors: EffectorCaps(EffectorCaps::ANTI_ARMOR.0 | EffectorCaps::ANTI_INFANTRY.0),
            max_speed: 14.0,
            engagement_range: 120.0,
        }
    }

    pub const fn anti_air_platform() -> Self {
        Self {
            domain: LocomotionDomain::Wheeled,
            armor: ArmorClass::LightArmor,
            effectors: EffectorCaps::ANTI_AIR,
            max_speed: 16.0,
            engagement_range: 180.0,
        }
    }

    pub const fn attack_helicopter() -> Self {
        Self {
            domain: LocomotionDomain::RotaryAir,
            armor: ArmorClass::Aircraft,
            effectors: EffectorCaps(EffectorCaps::ANTI_ARMOR.0 | EffectorCaps::ANTI_INFANTRY.0),
            max_speed: 35.0,
            engagement_range: 150.0,
        }
    }

    /// Returns a `[0.0, 1.0]` effectiveness multiplier against a target of `target_armor`.
    pub const fn effectiveness_against(&self, target_armor: ArmorClass) -> f32 {
        match target_armor {
            ArmorClass::Unarmored => {
                if self.effectors.contains(EffectorCaps::ANTI_INFANTRY) {
                    1.0
                } else if self.effectors.contains(EffectorCaps::ANTI_ARMOR) {
                    0.4
                } else {
                    0.1
                }
            }
            ArmorClass::LightArmor => {
                if self.effectors.contains(EffectorCaps::ANTI_ARMOR) {
                    1.0
                } else if self.effectors.contains(EffectorCaps::ANTI_AIR) {
                    0.5
                } else {
                    0.15
                }
            }
            ArmorClass::HeavyArmor => {
                if self.effectors.contains(EffectorCaps::ANTI_ARMOR) {
                    1.0
                } else {
                    0.05
                }
            }
            ArmorClass::Aircraft => {
                if self.effectors.contains(EffectorCaps::ANTI_AIR) {
                    1.0
                } else if self.effectors.contains(EffectorCaps::ANTI_INFANTRY) {
                    0.15
                } else {
                    0.05
                }
            }
        }
    }
}

/// Picks the highest-value target from `(entity_id, armor_class, distance)` candidates for `profile`.
pub fn select_best_combined_arms_target(
    profile: &CapabilityProfile,
    candidates: &[(EntityId, ArmorClass, f32)],
) -> Option<EntityId> {
    let mut best: Option<(EntityId, f32)> = None;
    for &(id, armor, dist) in candidates {
        if dist > profile.engagement_range {
            continue;
        }
        let eff = profile.effectiveness_against(armor);
        let armor_priority = match armor {
            ArmorClass::HeavyArmor => 1.5,
            ArmorClass::Aircraft => 1.4,
            ArmorClass::LightArmor => 1.2,
            ArmorClass::Unarmored => 0.9,
        };
        let range_factor = (1.0 - (dist / profile.engagement_range.max(1.0))).clamp(0.1, 1.0);
        let score = eff * armor_priority * range_factor;
        let better = match best {
            Some((best_id, best_s)) => score > best_s || (score == best_s && id < best_id),
            None => true,
        };
        if better {
            best = Some((id, score));
        }
    }
    best.map(|(id, _)| id)
}

/// Role of a crew member inside a multi-crew vehicle holon.
#[derive(Copy, Clone, Eq, PartialEq, Ord, PartialOrd, Hash, Debug)]
pub enum CrewSeatRole {
    Commander,
    Driver,
    Gunner,
    Passenger,
}

/// Coordinates a multi-crew vehicle as a local holonic `CommandNode`.
///
/// The vehicle `CommandNode` receives mission orders from its parent platoon/squad and
/// translates them into seat-specific orders: `Driver` handles hull movement while `Gunner`
/// handles target engagement/suppression.
#[derive(Clone, Debug)]
pub struct VehicleCrewHolon {
    pub vehicle_node: CommandNodeId,
    pub profile: CapabilityProfile,
    pub seats: BTreeMap<CrewSeatRole, AgentId>,
}

impl VehicleCrewHolon {
    pub fn new(vehicle_node: CommandNodeId, profile: CapabilityProfile) -> Self {
        Self {
            vehicle_node,
            profile,
            seats: BTreeMap::new(),
        }
    }

    pub fn assign_seat(&mut self, role: CrewSeatRole, agent: AgentId) {
        self.seats.insert(role, agent);
    }

    /// Translates the vehicle `CommandNode`'s active order + primary threat into
    /// coordinated `Driver` and `Gunner` orders on `graph`.
    pub fn coordinate_crew(&self, current_tick: Tick, graph: &mut CommandGraph) -> Vec<Order> {
        let Some(veh_node) = graph.node(self.vehicle_node).cloned() else {
            return Vec::new();
        };
        let mut issued = Vec::new();

        // Driver executes the vehicle's movement/positioning order.
        if let Some(&driver_agent) = self.seats.get(&CrewSeatRole::Driver)
            && let Some(driver_node) = graph.node_for_agent(driver_agent)
            && let Some(veh_order) = veh_node.active_order
        {
            let ord = graph.issue_order(OrderRequest {
                issuer: self.vehicle_node,
                recipient: driver_node,
                delivery_tick: current_tick,
                mission: veh_order.mission,
                priority: veh_order.priority,
                acceptable_risk: veh_order.acceptable_risk,
                roe: RulesOfEngagement::HoldFire, // Driver focuses on hull positioning
            });
            issued.push(ord);
        }

        // Gunner engages the vehicle's primary known threat.
        if let Some(&gunner_agent) = self.seats.get(&CrewSeatRole::Gunner)
            && let Some(gunner_node) = graph.node_for_agent(gunner_agent)
            && let Some(threat) = veh_node.picture.primary_threat()
        {
            let ord = graph.issue_order(OrderRequest {
                issuer: self.vehicle_node,
                recipient: gunner_node,
                delivery_tick: current_tick,
                mission: MissionType::SuppressArea {
                    target: threat.last_known_pos,
                    from_pos: Vec3::ZERO,
                },
                priority: 0.95,
                acceptable_risk: 0.5,
                roe: RulesOfEngagement::WeaponsFree,
            });
            issued.push(ord);
        }

        issued
    }
}
