//! `nemesis-sim`: Headless deterministic synthetic simulator, scenario runner, and replay verifier.

pub mod arena;
pub mod scenario;

pub use arena::{ScheduledTrigger, SimArena, SimEntity};
pub use scenario::{ScenarioError, ScenarioReport, run_scenario, verify_replay};
