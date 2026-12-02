//! `nemesis-nav`: Pluggable navigation backends, deterministic A* pathfinding,
//! semantic waypoint graphs, path smoothing, and local steering.

pub mod backend;
pub mod graph;
pub mod grid;
pub mod steering;

pub use backend::{NavBackend, NavPath};
pub use graph::{WaypointEdge, WaypointFlags, WaypointGraph, WaypointId, WaypointNode};
pub use grid::NavGrid2D;
pub use steering::PathFollower;
