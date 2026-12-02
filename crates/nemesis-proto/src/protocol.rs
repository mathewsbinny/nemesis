//! Versioned host-to-Nemesis and Nemesis-to-host data contracts.

use crate::ids::{AgentId, EntityId, FactionId, ObstacleId, Tick, ZoneId};
use crate::math::{Aabb, Transform, Vec3};

/// Wire/contract version exchanged during adapter handshake and replay headers.
#[derive(Copy, Clone, Eq, PartialEq, Ord, PartialOrd, Hash, Debug)]
pub struct ProtocolVersion {
    pub major: u16,
    pub minor: u16,
}

/// Current `nemesis-proto` contract version.
pub const CURRENT_PROTOCOL_VERSION: ProtocolVersion = ProtocolVersion { major: 0, minor: 1 };

/// Locomotion domain of an entity (supports combined arms without hardcoding unit types).
#[derive(Copy, Clone, Eq, PartialEq, Ord, PartialOrd, Hash, Default, Debug)]
#[repr(u8)]
pub enum LocomotionDomain {
    #[default]
    Foot = 0,
    Wheeled = 1,
    Tracked = 2,
    Amphibious = 3,
    RotaryAir = 4,
    FixedWingAir = 5,
    Naval = 6,
    Stationary = 7,
}

impl LocomotionDomain {
    pub const fn from_u8(v: u8) -> Option<Self> {
        match v {
            0 => Some(Self::Foot),
            1 => Some(Self::Wheeled),
            2 => Some(Self::Tracked),
            3 => Some(Self::Amphibious),
            4 => Some(Self::RotaryAir),
            5 => Some(Self::FixedWingAir),
            6 => Some(Self::Naval),
            7 => Some(Self::Stationary),
            _ => None,
        }
    }
}

/// Bitflags describing entity status observed from the host.
#[derive(Copy, Clone, Eq, PartialEq, Hash, Default, Debug)]
pub struct EntityStateFlags(pub u32);

impl EntityStateFlags {
    pub const NONE: Self = Self(0);
    pub const ALIVE: Self = Self(1 << 0);
    pub const INCAPACITATED: Self = Self(1 << 1);
    pub const CROUCHED: Self = Self(1 << 2);
    pub const PRONE: Self = Self(1 << 3);
    pub const IN_VEHICLE: Self = Self(1 << 4);

    #[inline]
    pub const fn contains(self, other: Self) -> bool {
        (self.0 & other.0) == other.0
    }
}

/// Bitflags describing discrete agent action outputs.
#[derive(Copy, Clone, Eq, PartialEq, Hash, Default, Debug)]
pub struct ActionFlags(pub u32);

impl ActionFlags {
    pub const NONE: Self = Self(0);
    pub const FIRE_PRIMARY: Self = Self(1 << 0);
    pub const FIRE_SECONDARY: Self = Self(1 << 1);
    pub const RELOAD: Self = Self(1 << 2);
    pub const CROUCH: Self = Self(1 << 3);
    pub const SPRINT: Self = Self(1 << 4);
    pub const INTERACT: Self = Self(1 << 5);
}

/// Capabilities declared by a host adapter during initialization.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub struct HostCapabilities {
    pub protocol_version: ProtocolVersion,
    /// Host exports/streams obstacle/nav geometry into Nemesis's spatial proxy.
    pub provides_spatial_proxy: bool,
    /// Host can answer deferred batched LOS raycasts when no proxy is provided.
    pub supports_host_raycasts: bool,
    /// Host supports dynamic obstacle/destruction deltas.
    pub supports_dynamic_obstacles: bool,
    /// Host exposes multi-seat vehicle kinematics.
    pub supports_vehicles: bool,
}

impl Default for HostCapabilities {
    fn default() -> Self {
        Self {
            protocol_version: CURRENT_PROTOCOL_VERSION,
            provides_spatial_proxy: true,
            supports_host_raycasts: false,
            supports_dynamic_obstacles: true,
            supports_vehicles: false,
        }
    }
}

/// Spawns a new entity in the Observed World.
#[derive(Clone, PartialEq, Debug)]
pub struct EntitySpawn {
    pub entity_id: EntityId,
    pub faction: FactionId,
    pub domain: LocomotionDomain,
    pub transform: Transform,
    pub velocity: Vec3,
    pub health: f32,
    pub max_health: f32,
    pub flags: EntityStateFlags,
    /// If `true`, Nemesis allocates an autonomous agent bound to this entity.
    pub autonomous: bool,
}

/// Incremental state update for an existing entity.
#[derive(Clone, PartialEq, Debug)]
pub struct EntityUpdate {
    pub entity_id: EntityId,
    pub transform: Transform,
    pub velocity: Vec3,
    pub health: f32,
    pub flags: EntityStateFlags,
}

/// Static or dynamic obstacle mutation applied to the owned spatial proxy.
#[derive(Clone, PartialEq, Debug)]
pub enum ObstacleDelta {
    Upsert {
        id: ObstacleId,
        bounds: Aabb,
        blocks_sight: bool,
        blocks_movement: bool,
    },
    Remove(ObstacleId),
}

/// Discrete event reported by the host.
#[derive(Clone, PartialEq, Debug)]
pub enum WorldEvent {
    DamageTaken {
        victim: EntityId,
        attacker: Option<EntityId>,
        amount: f32,
        impact_pos: Vec3,
    },
    SoundEmitted {
        source: Option<EntityId>,
        position: Vec3,
        loudness: f32,
    },
    ZoneControlChanged {
        zone: ZoneId,
        owner: Option<FactionId>,
    },
}

/// Deferred host spatial query (fallback when no local spatial proxy is available).
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct SpatialQueryRequest {
    pub request_id: u64,
    pub from: Vec3,
    pub to: Vec3,
}

/// Response to a previous tick's deferred spatial query.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct SpatialQueryResponse {
    pub request_id: u64,
    pub clear_line_of_sight: bool,
    pub hit_distance: f32,
}

/// Batched host -> Nemesis input for a single deterministic simulation tick.
#[derive(Clone, PartialEq, Debug)]
pub struct WorldStepInput {
    pub tick: Tick,
    pub dt_seconds: f32,
    pub spawns: Vec<EntitySpawn>,
    pub updates: Vec<EntityUpdate>,
    pub despawns: Vec<EntityId>,
    pub obstacle_deltas: Vec<ObstacleDelta>,
    pub events: Vec<WorldEvent>,
    pub query_responses: Vec<SpatialQueryResponse>,
}

impl WorldStepInput {
    pub fn empty(tick: Tick, dt_seconds: f32) -> Self {
        Self {
            tick,
            dt_seconds,
            spawns: Vec::new(),
            updates: Vec::new(),
            despawns: Vec::new(),
            obstacle_deltas: Vec::new(),
            events: Vec::new(),
            query_responses: Vec::new(),
        }
    }
}

/// Orthogonal motor/action command emitted for a single autonomous agent.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct AgentCommand {
    pub agent_id: AgentId,
    pub entity_id: EntityId,
    /// Normalized desired movement direction in canonical world coordinates.
    pub move_dir: Vec3,
    /// Desired movement speed in m/s.
    pub desired_speed: f32,
    /// Normalized desired aim/look direction.
    pub aim_dir: Vec3,
    pub actions: ActionFlags,
}

/// Batched Nemesis -> host output for a single deterministic simulation tick.
#[derive(Clone, PartialEq, Debug)]
pub struct WorldStepOutput {
    pub tick: Tick,
    pub commands: Vec<AgentCommand>,
    pub query_requests: Vec<SpatialQueryRequest>,
    /// Deterministic FNV-1a hash of the post-step runtime state for replay/CI verification.
    pub state_hash: u64,
}
