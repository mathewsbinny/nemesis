//! Orthogonal agent control channels (Locomotion, Aim, Engagement) composed cleanly into `AgentCommand`.

use nemesis_proto::{ActionFlags, AgentCommand, AgentId, EntityId, Vec3};

/// Movement intent produced independently of aiming or firing.
#[derive(Copy, Clone, PartialEq, Default, Debug)]
pub struct LocomotionChannel {
    pub move_dir: Vec3,
    pub desired_speed: f32,
    pub crouch: bool,
    pub sprint: bool,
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

/// Engagement / actuator intent produced independently of locomotion.
#[derive(Copy, Clone, Eq, PartialEq, Default, Debug)]
pub struct EngagementChannel {
    pub fire_primary: bool,
    pub fire_secondary: bool,
    pub reload: bool,
    pub interact: bool,
}

/// Combined orthogonal intents for a single tick.
#[derive(Copy, Clone, PartialEq, Default, Debug)]
pub struct AgentIntents {
    pub locomotion: LocomotionChannel,
    pub aim: AimChannel,
    pub engagement: EngagementChannel,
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
        if self.engagement.interact {
            actions |= ActionFlags::INTERACT.0;
        }
        if self.locomotion.crouch {
            actions |= ActionFlags::CROUCH.0;
        }
        if self.locomotion.sprint {
            actions |= ActionFlags::SPRINT.0;
        }

        AgentCommand {
            agent_id,
            entity_id,
            move_dir: self.locomotion.move_dir.normalize_or_zero(),
            desired_speed: self.locomotion.desired_speed.max(0.0),
            aim_dir: self.aim.aim_dir.normalize_or_zero(),
            actions: ActionFlags(actions),
        }
    }
}
