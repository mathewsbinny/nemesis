//! `nemesis-ai`: Non-omniscient perception, orthogonal control channels, unified Utility +
//! Hierarchical Task decision engine, tactical combat/cover reasoning, and structured telemetry.

pub mod channels;
pub mod combat;
pub mod decision;
pub mod perception;
pub mod telemetry;

pub use channels::{AgentIntents, AimChannel, EngagementChannel, LocomotionChannel};
pub use combat::{TacticalAgentManager, TacticalIntent, find_cover_position};
pub use decision::{Brain, TaskNode, TaskStatus, UtilityArbitrator, UtilityScore};
pub use perception::{BeliefState, ContactRecord, ContactSource, SensorConfig};
pub use telemetry::{AgentTraceEvent, TelemetryLog, TelemetryMask};
