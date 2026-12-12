//! `nemesis-proto`: Engine-agnostic, versioned data contracts, canonical math primitives,
//! and binary replay codecs shared across Nemesis crates and external host adapters.

pub mod fmath;
pub mod ids;
pub mod math;
pub mod protocol;
pub mod replay;

pub use ids::{
    AgentId, CommandNodeId, EntityId, FactionId, ObstacleId, OrderId, Tick, WorldSeed, ZoneId,
};
pub use math::{Aabb, Ray, RayHit, Transform, Vec3};
pub use protocol::{
    ActionFlags, AgentCommand, CURRENT_PROTOCOL_VERSION, EntitySpawn, EntityStateFlags,
    EntityUpdate, HighLevelIntent, HostCapabilities, LocomotionDomain, NavEventRecord,
    ObstacleDelta, ProtocolVersion, SeatCommand, SpatialQueryRequest, SpatialQueryResponse,
    VehicleControlAxes, WorldEvent, WorldStepInput, WorldStepOutput,
};
pub use replay::{ReplayError, ReplayFile, ReplayFrame, ReplayHeader};
