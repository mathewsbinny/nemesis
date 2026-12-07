//! Orthogonal agent control channels (Locomotion, Aim, Engagement, Intent, Vehicle, Seat)
//! composed cleanly into `AgentCommand`.

use nemesis_proto::{
    ActionFlags, AgentCommand, AgentId, EntityId, HighLevelIntent, SeatCommand, Vec3,
    VehicleControlAxes,
};

/// Movement intent produced independently of aiming or firing.
#[derive(Copy, Clone, PartialEq, Default, Debug)]
pub struct LocomotionChannel {
    pub move_dir: Vec3,
    pub desired_speed: f32,
    pub crouch: bool,
    pub prone: bool,
    pub sprint: bool,
    pub jump: bool,
    pub deploy_chute: bool,
    /// An aeroplane's landing gear held up (round BOT-15).
    pub gear_up: bool,
}

/// Orientation / aiming intent produced independently of locomotion.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct AimChannel {
    pub aim_dir: Vec3,
}

impl Default for AimChannel {
    fn default() -> Self {
        Self {
            aim_dir: Vec3::new(1.0, 0.0, 0.0),
        }
    }
}

/// Engagement, gadget, slot, and support intent produced independently of locomotion.
#[derive(Copy, Clone, Eq, PartialEq, Default, Debug)]
pub struct EngagementChannel {
    pub fire_primary: bool,
    pub fire_secondary: bool,
    pub reload: bool,
    /// Aim down the sights (round BOT-40).
    pub zoom: bool,
    pub interact: bool,
    pub use_gadget: bool,
    pub throw_ordnance: bool,
    pub heal_or_revive: bool,
    pub repair: bool,
    pub resupply: bool,
    pub spot_target: bool,
    pub desired_slot: Option<u8>,
    /// Fire the seat's countermeasure weapon: flares, or a BF1943 aircraft's bombs (round BOT-15).
    pub countermeasure: bool,
    /// A melee swing (ROADMAP 11.2: the stuck ladder's first stage at a breachable barrier).
    pub melee: bool,
}

/// High-level semantic intent channel for hosts that consume tactical orders directly.
#[derive(Copy, Clone, PartialEq, Default, Debug)]
pub struct IntentChannel {
    pub intent: HighLevelIntent,
    pub target_pos: Vec3,
    pub target_entity: Option<EntityId>,
}

/// Combined orthogonal intents for a single tick.
#[derive(Copy, Clone, PartialEq, Default, Debug)]
pub struct AgentIntents {
    pub locomotion: LocomotionChannel,
    pub aim: AimChannel,
    pub engagement: EngagementChannel,
    pub intent: IntentChannel,
    pub vehicle_controls: VehicleControlAxes,
    pub seat_command: SeatCommand,
}

impl AgentIntents {
    /// Flattens orthogonal channels into a single protocol `AgentCommand`.
    pub fn into_command(self, agent_id: AgentId, entity_id: EntityId) -> AgentCommand {
        let mut actions = ActionFlags::NONE.0;
        if self.engagement.fire_primary {
            actions |= ActionFlags::FIRE_PRIMARY.0;
        }
        if self.engagement.fire_secondary {
            actions |= ActionFlags::FIRE_SECONDARY.0;
        }
        if self.engagement.reload {
            actions |= ActionFlags::RELOAD.0;
        }
        if self.engagement.zoom {
            actions |= ActionFlags::ZOOM.0;
        }
        if self.engagement.interact {
            actions |= ActionFlags::INTERACT.0;
        }
        if self.engagement.use_gadget {
            actions |= ActionFlags::USE_GADGET.0;
        }
        if self.engagement.throw_ordnance {
            actions |= ActionFlags::THROW_ORDNANCE.0;
        }
        if self.engagement.heal_or_revive {
            actions |= ActionFlags::HEAL_OR_REVIVE.0;
        }
        if self.engagement.repair {
            actions |= ActionFlags::REPAIR.0;
        }
        if self.engagement.resupply {
            actions |= ActionFlags::RESUPPLY.0;
        }
        if self.engagement.spot_target {
            actions |= ActionFlags::SPOT_TARGET.0;
        }
        if self.locomotion.crouch {
            actions |= ActionFlags::CROUCH.0;
        }
        if self.locomotion.prone {
            actions |= ActionFlags::PRONE.0;
        }
        if self.locomotion.sprint {
            actions |= ActionFlags::SPRINT.0;
        }
        if self.locomotion.jump {
            actions |= ActionFlags::JUMP.0;
        }
        if self.locomotion.deploy_chute {
            actions |= ActionFlags::DEPLOY_CHUTE.0;
        }
        if self.locomotion.gear_up {
            actions |= ActionFlags::GEAR_UP.0;
        }
        if self.engagement.countermeasure {
            actions |= ActionFlags::FIRE_COUNTERMEASURE.0;
        }
        if self.engagement.melee {
            actions |= ActionFlags::MELEE.0;
        }

        AgentCommand {
            agent_id,
            entity_id,
            move_dir: self.locomotion.move_dir.normalize_or_zero(),
            desired_speed: self.locomotion.desired_speed.max(0.0),
            aim_dir: self.aim.aim_dir.normalize_or_zero(),
            actions: ActionFlags(actions),
            intent: self.intent.intent,
            intent_target_pos: self.intent.target_pos,
            intent_target_entity: self.intent.target_entity,
            vehicle_controls: self.vehicle_controls,
            seat_command: self.seat_command,
            desired_slot: self.engagement.desired_slot,
        }
    }
}
