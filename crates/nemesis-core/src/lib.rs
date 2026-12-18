//! `nemesis-core`: Deterministic fixed-timestep runtime, sparse-set world storage,
//! owned 0-tick spatial proxy, budgeted multi-rate scheduler, and agent lifecycle management.

pub mod lifecycle;
pub mod prof;
pub mod rng;
pub mod runtime;
pub mod scheduler;
pub mod spatial;
pub mod storage;

pub use lifecycle::{AgentLifecycleState, AgentRecord, AgentRegistry, AiLodTier};
pub use rng::{DeterministicRng, RngDomain};
pub use runtime::{
    AgentController, Health, IdleController, NemesisRuntime, RuntimeConfig, SyncAgentController,
    WorldComponents, WorldView,
};
pub use scheduler::{BudgetedScheduler, WorkBudget};
pub use spatial::{ObstacleVolume, SpatialProxy};
pub use storage::ComponentTable;
