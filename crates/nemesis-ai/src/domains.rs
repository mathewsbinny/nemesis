//! Specialized engine-agnostic domain controllers:
//! - Fixed-wing 6-DOF flight (bank-to-turn, stall guard, attack run, low-HP RTB)
//! - Rotary-wing (helicopter) altitude-band & orbit steering
//! - Naval / landing-craft steering & beaching dismount
//! - Aerial drop / parachute deployment
//! - Kit / support role behaviors (Medic heal/revive, Engineer vehicle repair, Support resupply)

use nemesis_core::WorldView;
use nemesis_proto::fmath::DetMath;
use nemesis_proto::{
    EntityId, EntityStateFlags, FactionId, HighLevelIntent, LocomotionDomain, SeatCommand, Vec3,
};

use crate::channels::AgentIntents;
use crate::perception::ContactRecord;

/// Composable tactical kit/support role for an autonomous agent.
#[derive(Copy, Clone, Eq, PartialEq, Hash, Default, Debug)]
#[repr(u8)]
pub enum AgentRole {
    #[default]
    Rifleman = 0,
    Medic = 1,
    Engineer = 2,
    Support = 3,
    AntiArmor = 4,
}

impl AgentRole {
    pub const fn from_u8(v: u8) -> Option<Self> {
        match v {
            0 => Some(Self::Rifleman),
            1 => Some(Self::Medic),
            2 => Some(Self::Engineer),
            3 => Some(Self::Support),
            4 => Some(Self::AntiArmor),
            _ => None,
        }
    }
}

/// Snapshot of a fixed-wing aircraft's kinematic & mission state.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct FixedWingState {
    pub pos: Vec3,
    pub yaw: f32,
    pub vel: Vec3,
    pub health_ratio: f32,
    pub target_pos: Vec3,
    pub rtb_pos: Option<Vec3>,
}

/// Computes 6-DOF fixed-wing flight controls (`throttle`, `roll`, `pitch`, `yaw_rate`) toward
/// `state.target_pos` (or returns to `state.rtb_pos` when `health_ratio < 0.35`).
pub fn drive_fixed_wing(
    state: FixedWingState,
    primary_threat: Option<&ContactRecord>,
    intents: &mut AgentIntents,
) {
    let returning_to_base = state.health_ratio < 0.35 && state.rtb_pos.is_some();
    let goal = if returning_to_base {
        state.rtb_pos.unwrap_or(state.target_pos)
    } else if let Some(t) = primary_threat {
        t.last_known_pos
    } else {
        state.target_pos
    };

    let to_goal = (goal - state.pos).normalize_or_zero();
    let fwd = Vec3::new(state.yaw.det_cos(), state.yaw.det_sin(), 0.0);
    let right = Vec3::new(state.yaw.det_sin(), -state.yaw.det_cos(), 0.0);

    let lateral = to_goal.dot(right);
    let forward_align = to_goal.dot(fwd);
    let speed = state.vel.length();

    // Bank-to-turn: roll into the turn, pull pitch to match target altitude, guard against stall.
    intents.vehicle_controls.roll = (lateral * 1.5).clamp(-1.0, 1.0);
    intents.vehicle_controls.yaw_rate = (lateral * 0.6).clamp(-1.0, 1.0);
    intents.vehicle_controls.pitch = (to_goal.z * 1.4).clamp(-1.0, 1.0);
    intents.vehicle_controls.throttle = if speed < 25.0 {
        1.0 // Stall guard: full throttle
    } else if returning_to_base {
        0.85
    } else {
        0.9
    };

    intents.locomotion.move_dir = to_goal;
    intents.locomotion.desired_speed = 45.0;
    intents.aim.aim_dir = to_goal;

    if returning_to_base {
        intents.intent.intent = HighLevelIntent::MoveTo;
        intents.intent.target_pos = goal;
    } else if let Some(t) = primary_threat {
        intents.intent.intent = HighLevelIntent::Engage;
        intents.intent.target_pos = t.last_known_pos;
        intents.intent.target_entity = Some(t.entity_id);
        if t.engageable() && forward_align > 0.92 && state.pos.distance(t.last_known_pos) < 180.0 {
            intents.engagement.fire_primary = true;
        }
    } else {
        intents.intent.intent = HighLevelIntent::MoveTo;
        intents.intent.target_pos = goal;
    }
}

/// Computes 6-DOF rotary-wing (helicopter) controls maintaining a safe altitude band above
/// `min_altitude_z` while maneuvering or orbiting `target_pos`.
pub fn drive_rotary_wing(
    my_pos: Vec3,
    my_yaw: f32,
    min_altitude_z: f32,
    target_pos: Vec3,
    primary_threat: Option<&ContactRecord>,
    intents: &mut AgentIntents,
) {
    let desired_z = target_pos.z.max(min_altitude_z);
    let alt_err = desired_z - my_pos.z;
    let goal = Vec3::new(target_pos.x, target_pos.y, desired_z);
    let to_goal = (goal - my_pos).normalize_or_zero();

    let fwd = Vec3::new(my_yaw.det_cos(), my_yaw.det_sin(), 0.0);
    let right = Vec3::new(my_yaw.det_sin(), -my_yaw.det_cos(), 0.0);

    intents.vehicle_controls.collective = (alt_err * 0.15).clamp(-1.0, 1.0);
    intents.vehicle_controls.throttle = 0.75;
    intents.vehicle_controls.pitch = (to_goal.dot(fwd) * 0.6).clamp(-0.8, 0.8);
    intents.vehicle_controls.roll = (to_goal.dot(right) * 0.5).clamp(-0.7, 0.7);
    intents.vehicle_controls.yaw_rate = to_goal.dot(right).clamp(-1.0, 1.0);

    intents.locomotion.move_dir = to_goal;
    intents.locomotion.desired_speed = 25.0;
    intents.intent.target_pos = goal;

    if let Some(t) = primary_threat {
        let aim = (t.last_known_pos - my_pos).normalize_or_zero();
        intents.aim.aim_dir = aim;
        intents.intent.intent = HighLevelIntent::Engage;
        intents.intent.target_entity = Some(t.entity_id);
        if t.engageable() {
            intents.engagement.fire_primary = true;
        }
    } else {
        intents.aim.aim_dir = to_goal;
        intents.intent.intent = HighLevelIntent::MoveTo;
    }
}

/// Computes naval / landing-craft steering toward `target_pos` and triggers beaching/dismount
/// once within `beach_radius` of the landing shoreline.
pub fn drive_naval_craft(
    my_pos: Vec3,
    my_yaw: f32,
    target_pos: Vec3,
    beach_radius: f32,
    intents: &mut AgentIntents,
) {
    let flat_delta = Vec3::new(target_pos.x - my_pos.x, target_pos.y - my_pos.y, 0.0);
    let dist = flat_delta.length();
    if dist <= beach_radius {
        // Beached at shoreline: cut throttle, brake, and signal troop dismount.
        intents.vehicle_controls.throttle = 0.0;
        intents.vehicle_controls.brake = 1.0;
        intents.seat_command = SeatCommand::Dismount;
        intents.intent.intent = HighLevelIntent::DismountVehicle;
        intents.intent.target_pos = target_pos;
        return;
    }

    let dir = flat_delta.scale(1.0 / dist.max(1e-4));
    let fwd = Vec3::new(my_yaw.det_cos(), my_yaw.det_sin(), 0.0);
    let right = Vec3::new(my_yaw.det_sin(), -my_yaw.det_cos(), 0.0);

    intents.vehicle_controls.throttle = dir.dot(fwd).clamp(0.2, 1.0);
    intents.vehicle_controls.steer = dir.dot(right).clamp(-1.0, 1.0);
    intents.vehicle_controls.yaw_rate = intents.vehicle_controls.steer;
    intents.locomotion.move_dir = dir;
    intents.locomotion.desired_speed = 12.0;
    intents.aim.aim_dir = dir;
    intents.intent.intent = HighLevelIntent::MoveTo;
    intents.intent.target_pos = target_pos;
}

/// Checks whether a `Foot` agent is in a high-altitude aerial drop (e.g., parachute spawn)
/// and triggers `deploy_chute` while gliding horizontally toward `landing_goal`.
pub fn evaluate_parachute_drop(
    my_pos: Vec3,
    my_vel: Vec3,
    ground_z: f32,
    landing_goal: Option<Vec3>,
    intents: &mut AgentIntents,
) -> bool {
    let altitude = my_pos.z - ground_z;
    if altitude > 12.0 && my_vel.z < -4.0 {
        intents.locomotion.deploy_chute = true;
        if let Some(goal) = landing_goal {
            let glide = Vec3::new(goal.x - my_pos.x, goal.y - my_pos.y, 0.0).normalize_or_zero();
            intents.locomotion.move_dir = glide;
            intents.locomotion.desired_speed = 6.0;
            intents.intent.intent = HighLevelIntent::MoveTo;
            intents.intent.target_pos = goal;
        }
        return true;
    }
    false
}

/// Evaluates kit/support actions for `Medic`, `Engineer`, and `Support` roles.
/// Returns `Some((support_target_pos, support_entity_id))` if a friendly support task took priority.
pub fn evaluate_kit_support(
    role: AgentRole,
    self_entity: EntityId,
    my_pos: Vec3,
    my_faction: FactionId,
    world: &WorldView<'_>,
    intents: &mut AgentIntents,
) -> Option<(Vec3, EntityId)> {
    match role {
        AgentRole::Medic => {
            // Find closest wounded or incapacitated friendly foot soldier within 25m.
            let mut best: Option<(EntityId, Vec3, f32)> = None;
            for (id, tf) in world.components.transforms.sorted_entries() {
                if id == self_entity {
                    continue;
                }
                if world.components.factions.get(id).copied() != Some(my_faction) {
                    continue;
                }
                let domain = world
                    .components
                    .domains
                    .get(id)
                    .copied()
                    .unwrap_or(LocomotionDomain::Foot);
                if domain != LocomotionDomain::Foot {
                    continue;
                }
                let flags = world
                    .components
                    .flags
                    .get(id)
                    .copied()
                    .unwrap_or(EntityStateFlags::NONE);
                let hp_ratio = world
                    .components
                    .health
                    .get(id)
                    .map_or(1.0, |h| h.current / h.max.max(1.0));
                let needs_medic = flags.contains(EntityStateFlags::INCAPACITATED) || hp_ratio < 0.7;
                if !needs_medic {
                    continue;
                }
                let dist = my_pos.distance(tf.position);
                if dist <= 25.0 && best.is_none_or(|(_, _, bd)| dist < bd) {
                    best = Some((id, tf.position, dist));
                }
            }
            if let Some((ally_id, ally_pos, dist)) = best {
                intents.intent.intent = HighLevelIntent::SupportAlly;
                intents.intent.target_pos = ally_pos;
                intents.intent.target_entity = Some(ally_id);
                intents.engagement.desired_slot = Some(2); // Medic kit/defib slot
                if dist <= 3.0 {
                    intents.engagement.heal_or_revive = true;
                    intents.engagement.use_gadget = true;
                }
                return Some((ally_pos, ally_id));
            }
            None
        }
        AgentRole::Engineer => {
            // Find closest damaged friendly vehicle within 25m.
            let mut best: Option<(EntityId, Vec3, f32)> = None;
            for (id, tf) in world.components.transforms.sorted_entries() {
                if id == self_entity {
                    continue;
                }
                if world.components.factions.get(id).copied() != Some(my_faction) {
                    continue;
                }
                let domain = world
                    .components
                    .domains
                    .get(id)
                    .copied()
                    .unwrap_or(LocomotionDomain::Foot);
                let is_vehicle = !matches!(
                    domain,
                    LocomotionDomain::Foot | LocomotionDomain::Stationary
                );
                if !is_vehicle {
                    continue;
                }
                let hp_ratio = world
                    .components
                    .health
                    .get(id)
                    .map_or(1.0, |h| h.current / h.max.max(1.0));
                if hp_ratio >= 0.85 {
                    continue;
                }
                let dist = my_pos.distance(tf.position);
                if dist <= 25.0 && best.is_none_or(|(_, _, bd)| dist < bd) {
                    best = Some((id, tf.position, dist));
                }
            }
            if let Some((veh_id, veh_pos, dist)) = best {
                intents.intent.intent = HighLevelIntent::SupportAlly;
                intents.intent.target_pos = veh_pos;
                intents.intent.target_entity = Some(veh_id);
                intents.engagement.desired_slot = Some(2); // Repair tool slot
                if dist <= 4.0 {
                    intents.engagement.repair = true;
                    intents.engagement.use_gadget = true;
                }
                return Some((veh_pos, veh_id));
            }
            None
        }
        AgentRole::Support => {
            // Resupply nearby friendly infantry within 12m.
            for (id, tf) in world.components.transforms.sorted_entries() {
                if id == self_entity {
                    continue;
                }
                if world.components.factions.get(id).copied() != Some(my_faction) {
                    continue;
                }
                let dist = my_pos.distance(tf.position);
                if dist <= 6.0 {
                    intents.intent.intent = HighLevelIntent::SupportAlly;
                    intents.intent.target_pos = tf.position;
                    intents.intent.target_entity = Some(id);
                    intents.engagement.desired_slot = Some(2); // Ammo box slot
                    intents.engagement.resupply = true;
                    intents.engagement.use_gadget = true;
                    return Some((tf.position, id));
                }
            }
            None
        }
        AgentRole::Rifleman | AgentRole::AntiArmor => None,
    }
}
