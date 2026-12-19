//! `nemesis-sim`: Headless deterministic synthetic simulator, scenario runner, and replay verifier.

pub mod arena;
pub mod combat;
pub mod gridworld;
pub mod harness;
pub mod layout;
pub mod metrics;
pub mod rules;
pub mod scenario;
pub mod scenarios;
pub mod terrain;
pub mod vehicle;

pub use arena::{BodyState, ScheduledTrigger, SimArena, SimEntity};
pub use combat::{
    BodyTuning, CombatModel, CombatTuning, DEFAULT_RIFLE, Stance, WeaponSpec, WeaponState,
};
pub use gridworld::{CheckMode, GridCounters, GridWorld, PartEffect, PartKey};
pub use metrics::{AgentMetrics, Kill};
pub use rules::{
    Charge, Conquest, ConquestTuning, Flag, MatchRules, Mcom, ModeRules, Respawn, Rush, RushTuning,
    SquadDeathmatch, Tickets,
};
pub use scenario::{ScenarioError, ScenarioReport, run_scenario, verify_replay};
pub use terrain::{HeightGrid, Terrain};
pub use vehicle::{
    SeatLayout, SimVehicle, Steering, VehicleBody, VehicleKind, VehicleMetrics, YawReport,
};
