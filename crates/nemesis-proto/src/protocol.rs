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
///
/// History: 0.1 initial contract; 0.2 adds `WorldEvent::Nav` (recorded navigation-world events, round CW12); 0.3
/// adds the entity flags `SPRINTING`, `FIRING` and `SPOTTED` (concealment cues, round BOT-17; older readers ignore
/// unknown flag bits); 0.4 adds the action flags `FIRE_COUNTERMEASURE`, `GEAR_UP` and `MELEE` (bits 16-18, rounds
/// BOT-15 / BOT-44; a 0.3 host never sees them unless it asks for them and maps unknown action bits to no input);
/// 0.5 adds `EntityUpdate::faction` and `EntityUpdate::domain` (round BOT-PROTO-05: an entity's side and locomotion
/// domain follow it every update, not only its spawn; `None`, what a 0.4 host sends, keeps the value it had).
/// Readers accept any minor of their major; a 0.1 reader rejects a 0.2 stream only if it carries a `Nav` event, and a
/// 0.4 reader a 0.5 stream only if a frame's updates carry a side or a domain (replay frame tag 2).
pub const CURRENT_PROTOCOL_VERSION: ProtocolVersion = ProtocolVersion { major: 0, minor: 5 };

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
    /// Sprinting (protocol 0.3, round BOT-17: cuts grass concealment).
    pub const SPRINTING: Self = Self(1 << 5);
    /// Fired within the last moments (protocol 0.3: reveals a concealed shooter).
    pub const FIRING: Self = Self(1 << 6);
    /// Marked by an enemy spot (protocol 0.3: the 3D spot marker its enemies see).
    pub const SPOTTED: Self = Self(1 << 7);

    #[inline]
    pub const fn contains(self, other: Self) -> bool {
        (self.0 & other.0) == other.0
    }
}

/// Bitflags describing discrete agent action, stance, gadget, and support outputs.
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
    pub const JUMP: Self = Self(1 << 6);
    pub const PRONE: Self = Self(1 << 7);
    pub const USE_GADGET: Self = Self(1 << 8);
    pub const THROW_ORDNANCE: Self = Self(1 << 9);
    pub const HEAL_OR_REVIVE: Self = Self(1 << 10);
    pub const REPAIR: Self = Self(1 << 11);
    pub const RESUPPLY: Self = Self(1 << 12);
    pub const SPOT_TARGET: Self = Self(1 << 13);
    pub const DEPLOY_CHUTE: Self = Self(1 << 14);
    /// Aim down the sights (round BOT-40): held while engaging past close range; hip fire spreads too wide there.
    pub const ZOOM: Self = Self(1 << 15);
    /// Fire the seat's countermeasure weapon (round BOT-15): BFBC2's flares, BF1943's aircraft bombs.
    pub const FIRE_COUNTERMEASURE: Self = Self(1 << 16);
    /// Hold an aeroplane's landing gear up (round BOT-15).
    pub const GEAR_UP: Self = Self(1 << 17);
    /// A melee swing (ROADMAP 11.2, round BOT-44): breaches a low or destructible barrier the agent is stuck on, on
    /// hosts whose melee breaks one.
    pub const MELEE: Self = Self(1 << 18);

    #[inline]
    pub const fn contains(self, other: Self) -> bool {
        (self.0 & other.0) == other.0
    }
}

/// High-level semantic intent emitted alongside low-level motor inputs so host engines can
/// choose between engine-native order/behavior execution or direct input injection.
#[derive(Copy, Clone, Eq, PartialEq, Hash, Default, Debug)]
#[repr(u8)]
pub enum HighLevelIntent {
    #[default]
    Idle = 0,
    MoveTo = 1,
    TakeCover = 2,
    Engage = 3,
    Suppress = 4,
    Flank = 5,
    AssaultObjective = 6,
    BoardVehicle = 7,
    DismountVehicle = 8,
    SupportAlly = 9,
}

/// Normalized engine-agnostic control axes for ground vehicles, watercraft, and aircraft.
#[derive(Copy, Clone, PartialEq, Default, Debug)]
pub struct VehicleControlAxes {
    /// Forward/reverse throttle in `[-1.0, 1.0]`.
    pub throttle: f32,
    /// Horizontal steering in `[-1.0, 1.0]` (`-1.0` = left, `+1.0` = right).
    pub steer: f32,
    /// Braking/handbrake intensity in `[0.0, 1.0]`.
    pub brake: f32,
    /// Aircraft/turret pitch axis in `[-1.0, 1.0]`.
    pub pitch: f32,
    /// Aircraft roll axis in `[-1.0, 1.0]`.
    pub roll: f32,
    /// Yaw/rudder rate axis in `[-1.0, 1.0]`.
    pub yaw_rate: f32,
    /// Rotary-wing collective / vertical thrust in `[-1.0, 1.0]`.
    pub collective: f32,
}

impl VehicleControlAxes {
    #[inline]
    pub fn is_finite(self) -> bool {
        self.throttle.is_finite()
            && self.steer.is_finite()
            && self.brake.is_finite()
            && self.pitch.is_finite()
            && self.roll.is_finite()
            && self.yaw_rate.is_finite()
            && self.collective.is_finite()
    }
}

/// Vehicle/emplacement seat mount or dismount intent.
#[derive(Copy, Clone, Eq, PartialEq, Default, Debug)]
pub enum SeatCommand {
    #[default]
    None,
    Mount {
        vehicle_entity: EntityId,
        /// Preferred seat index (`0` = driver/pilot, `1` = gunner, `2+` = passenger).
        preferred_seat: u8,
    },
    Dismount,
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
    /// The entity's side now (protocol 0.5, round BOT-PROTO-05): a player who changes team changes side on this
    /// update. `None` keeps the side it had (a 0.4 host's updates).
    pub faction: Option<FactionId>,
    /// The entity's locomotion domain now (protocol 0.5): a soldier who boards a tank is `Tracked` on this update,
    /// `Foot` again when it gets out. `None` keeps the domain it had (a 0.4 host's updates).
    pub domain: Option<LocomotionDomain>,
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
    /// A navigation-world change (a destructible part's state, a door, a blocker, a vehicle seat's occupant ...),
    /// recorded so replays reproduce the navigation world exactly. The payload is opaque to `nemesis-proto`;
    /// `nemesis-nav` defines the well-known kinds (`nemesis_nav::NavEvent`) and navigation backends define their
    /// own (kinds `>= 0x8000`).
    Nav(NavEventRecord),
}

/// An opaque, recorded navigation-world event: a kind tag and its little-endian payload (protocol 0.2).
#[derive(Clone, Eq, PartialEq, Hash, Default, Debug)]
pub struct NavEventRecord {
    /// Event kind. `0x0000..0x8000`: kinds defined by `nemesis-nav`; `0x8000..`: backend-specific.
    pub kind: u16,
    /// Little-endian payload; its layout is defined by the kind.
    pub payload: Vec<u8>,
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

/// Orthogonal motor, high-level intent, vehicle, seat, and slot command emitted for an agent.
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
    /// High-level tactical intent (useful for hosts driving native order/behavior systems).
    pub intent: HighLevelIntent,
    /// Primary spatial target associated with `intent` (e.g., cover point, flank pos, objective).
    pub intent_target_pos: Vec3,
    /// Optional target entity associated with `intent` (e.g., enemy to engage, ally to heal).
    pub intent_target_entity: Option<EntityId>,
    /// Vehicle/aircraft control axes (zeroed for foot locomotion).
    pub vehicle_controls: VehicleControlAxes,
    /// Vehicle/emplacement seat mount or dismount command.
    pub seat_command: SeatCommand,
    /// Optional generic equipment/weapon slot index (`None` = keep current slot).
    pub desired_slot: Option<u8>,
}

impl AgentCommand {
    /// Creates an idle command with zeroed motor/vehicle axes and no active intent.
    pub const fn idle(agent_id: AgentId, entity_id: EntityId) -> Self {
        Self {
            agent_id,
            entity_id,
            move_dir: Vec3::ZERO,
            desired_speed: 0.0,
            aim_dir: Vec3::new(1.0, 0.0, 0.0),
            actions: ActionFlags::NONE,
            intent: HighLevelIntent::Idle,
            intent_target_pos: Vec3::ZERO,
            intent_target_entity: None,
            vehicle_controls: VehicleControlAxes {
                throttle: 0.0,
                steer: 0.0,
                brake: 0.0,
                pitch: 0.0,
                roll: 0.0,
                yaw_rate: 0.0,
                collective: 0.0,
            },
            seat_command: SeatCommand::None,
            desired_slot: None,
        }
    }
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
