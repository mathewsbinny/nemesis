//! Explicit autonomous agent lifecycle management.

use std::collections::BTreeMap;

use nemesis_proto::{AgentId, CommandNodeId, EntityId, WorldSeed};

use crate::rng::{DeterministicRng, RngDomain};

/// Explicit agent lifecycle state machine.
#[derive(Copy, Clone, Eq, PartialEq, Hash, Debug)]
pub enum AgentLifecycleState {
    Spawned,
    Active,
    Suspended,
    Incapacitated,
    Despawned,
}

/// AI Level-of-Detail tier allowing distant forces to remain simulated at lower CPU cost.
#[derive(Copy, Clone, Eq, PartialEq, Hash, Default, Debug)]
#[repr(u8)]
pub enum AiLodTier {
    #[default]
    FullTactical = 0,
    Simplified = 1,
    StrategicOnly = 2,
}

/// Runtime state record for a single autonomous agent.
#[derive(Clone, Debug)]
pub struct AgentRecord {
    pub agent_id: AgentId,
    pub entity_id: EntityId,
    pub state: AgentLifecycleState,
    pub lod: AiLodTier,
    pub command_node: Option<CommandNodeId>,
    pub rng: DeterministicRng,
}

/// Deterministic registry mapping `AgentId` <-> `EntityId`.
#[derive(Clone, Debug)]
pub struct AgentRegistry {
    seed: WorldSeed,
    next_index: u32,
    agents: BTreeMap<AgentId, AgentRecord>,
    entity_to_agent: BTreeMap<EntityId, AgentId>,
}

impl AgentRegistry {
    pub fn new(seed: WorldSeed) -> Self {
        Self {
            seed,
            next_index: 0,
            agents: BTreeMap::new(),
            entity_to_agent: BTreeMap::new(),
        }
    }

    /// Allocates a new autonomous agent bound to `entity_id`.
    pub fn spawn(&mut self, entity_id: EntityId) -> AgentId {
        if let Some(&existing) = self.entity_to_agent.get(&entity_id) {
            return existing;
        }
        let agent_id = AgentId::new(self.next_index, 0);
        self.next_index += 1;

        let rng = DeterministicRng::from_stream(self.seed, RngDomain::Agent, agent_id.to_raw());
        let record = AgentRecord {
            agent_id,
            entity_id,
            state: AgentLifecycleState::Spawned,
            lod: AiLodTier::FullTactical,
            command_node: None,
            rng,
        };
        self.agents.insert(agent_id, record);
        self.entity_to_agent.insert(entity_id, agent_id);
        agent_id
    }

    /// Removes the agent bound to `entity_id`, returning its `AgentId` if present.
    pub fn despawn_by_entity(&mut self, entity_id: EntityId) -> Option<AgentId> {
        let agent_id = self.entity_to_agent.remove(&entity_id)?;
        self.agents.remove(&agent_id);
        Some(agent_id)
    }

    #[inline]
    pub fn agent_for_entity(&self, entity_id: EntityId) -> Option<AgentId> {
        self.entity_to_agent.get(&entity_id).copied()
    }

    #[inline]
    pub fn get(&self, agent_id: AgentId) -> Option<&AgentRecord> {
        self.agents.get(&agent_id)
    }

    #[inline]
    pub fn get_mut(&mut self, agent_id: AgentId) -> Option<&mut AgentRecord> {
        self.agents.get_mut(&agent_id)
    }

    #[inline]
    pub fn len(&self) -> usize {
        self.agents.len()
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.agents.is_empty()
    }

    /// Iterates over all agents in deterministic `AgentId` order.
    pub fn iter(&self) -> impl Iterator<Item = &AgentRecord> {
        self.agents.values()
    }

    /// Mutable iteration over all agents in deterministic `AgentId` order.
    pub fn iter_mut(&mut self) -> impl Iterator<Item = &mut AgentRecord> {
        self.agents.values_mut()
    }
}
