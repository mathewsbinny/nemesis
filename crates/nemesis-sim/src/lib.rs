//! `nemesis-sim`: Headless deterministic synthetic simulator, scenario runner, and replay verifier.

pub mod arena;
pub mod combat;
pub mod metrics;
pub mod rules;
pub mod scenario;
pub mod terrain;

pub use arena::{BodyState, ScheduledTrigger, SimArena, SimEntity};
pub use combat::{
    BodyTuning, CombatModel, CombatTuning, DEFAULT_RIFLE, Stance, WeaponSpec, WeaponState,
};
pub use metrics::{AgentMetrics, Kill};
pub use rules::{
    Charge, Conquest, ConquestTuning, Flag, MatchRules, Mcom, ModeRules, Respawn, Rush, RushTuning,
    SquadDeathmatch, Tickets,
};
pub use scenario::{ScenarioError, ScenarioReport, run_scenario, verify_replay};
pub use terrain::{HeightGrid, Terrain};
