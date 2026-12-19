//! `nemesis-nav`: Pluggable navigation backends, deterministic A* pathfinding,
//! semantic waypoint graphs, path smoothing, local steering, and the multi-domain `NavWorld`
//! contract that richer navigation libraries implement (multimodal plans, seats, tactics, events).

pub mod backend;
pub mod blocking;
/// The `NavWorld` conformance suite (feature `conformance`; built for nemesis's own tests too).
#[cfg(any(test, feature = "conformance"))]
pub mod conformance;
pub mod graph;
pub mod grid;
pub mod navmesh;
pub mod steering;
pub mod world;

pub use backend::{NavBackend, NavPath};
pub use blocking::{AreaBlock, AreaBlocks, BLOCKED_COST, FENCE_COST, STEEP_SLOPE_COST, WATER_COST};
pub use graph::{WaypointEdge, WaypointFlags, WaypointGraph, WaypointId, WaypointNode};
pub use grid::NavGrid2D;
pub use navmesh::{MeshPath, NavMesh, NavPoly, PolyFlags, PolyId, PolyPortal, area_cost};
pub use steering::{PathFollower, blend_steering, compute_separation};
pub use world::{
    BackendWorld, CostOverlay, LegMode, LegTransition, LegWaypoint, ModeSet, NavAgentProfile,
    NavCaps, NavChange, NavCover, NavCoverQuery, NavEvent, NavLane, NavLeg, NavPerch, NavPlan,
    NavPlanRequest, NavPosture, NavStart, NavVehicleState, NavWorld, NoOverlay, PerchQuery,
    PerchRole, PlanError, PlanId, ReplanReason, SeatRole, WaypointAction, WorldAsBackend,
    nav_event_kind,
};
