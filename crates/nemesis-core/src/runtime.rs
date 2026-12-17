//! Deterministic core runtime, sparse-set world tables, and 6-phase tick pipeline.

use nemesis_proto::{
    AgentCommand, AgentId, EntityId, EntityStateFlags, FactionId, HostCapabilities,
    LocomotionDomain, ReplayFile, ReplayFrame, ReplayHeader, SeatCommand, Tick, Transform, Vec3,
    WorldEvent, WorldSeed, WorldStepInput, WorldStepOutput,
};

use crate::lifecycle::{AgentLifecycleState, AgentRecord, AgentRegistry};
use crate::rng::DeterministicRng;
use crate::scheduler::{BudgetedScheduler, WorkBudget};
use crate::spatial::SpatialProxy;
use crate::storage::ComponentTable;

/// Health component stored sparsely for entities with hit points.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct Health {
    pub current: f32,
    pub max: f32,
}

/// Sparse-set storage for Observed World components.
#[derive(Clone, Default, Debug)]
pub struct WorldComponents {
    pub transforms: ComponentTable<Transform>,
    pub velocities: ComponentTable<Vec3>,
    pub health: ComponentTable<Health>,
    pub factions: ComponentTable<FactionId>,
    pub domains: ComponentTable<LocomotionDomain>,
    pub flags: ComponentTable<EntityStateFlags>,
}

impl WorldComponents {
    pub fn remove_entity(&mut self, entity_id: EntityId) {
        self.transforms.remove(entity_id);
        self.velocities.remove(entity_id);
        self.health.remove(entity_id);
        self.factions.remove(entity_id);
        self.domains.remove(entity_id);
        self.flags.remove(entity_id);
    }
}

/// Read-only view of the Observed World and owned Spatial Proxy passed to decision controllers.
#[derive(Debug)]
pub struct WorldView<'a> {
    pub tick: Tick,
    pub dt_seconds: f32,
    pub components: &'a WorldComponents,
    pub spatial: &'a SpatialProxy,
    pub events: &'a [WorldEvent],
}

/// Pluggable decision hook executed for each active agent during the Decision phase.
///
/// In Phase 2, `nemesis-ai` will implement this seam with the unified Utility + Hierarchical Task
/// decision engine. In Phase 1, tests and headless harnesses can supply deterministic controllers.
pub trait AgentController {
    /// Runs once per tick before any agent decides, also on ticks without an active agent, so world-level work
    /// (such as applying this tick's events) is never skipped when every agent is dead or none has spawned yet.
    fn begin_tick(&mut self, _world: &WorldView<'_>) {}

    fn decide(
        &mut self,
        agent: &AgentRecord,
        rng: &mut DeterministicRng,
        world: &WorldView<'_>,
        is_budgeted_replan: bool,
    ) -> AgentCommand;
}

/// Read-only/thread-safe decision hook for deterministic parallel phase execution.
pub trait SyncAgentController: Sync {
    fn decide(
        &self,
        agent: &AgentRecord,
        rng: &mut DeterministicRng,
        world: &WorldView<'_>,
        is_budgeted_replan: bool,
    ) -> AgentCommand;
}

/// Default no-op controller that emits idle commands (used when no AI brain is attached).
#[derive(Copy, Clone, Default, Debug)]
pub struct IdleController;

impl AgentController for IdleController {
    fn decide(
        &mut self,
        agent: &AgentRecord,
        _rng: &mut DeterministicRng,
        _world: &WorldView<'_>,
        _is_budgeted_replan: bool,
    ) -> AgentCommand {
        AgentCommand::idle(agent.agent_id, agent.entity_id)
    }
}

/// Configuration parameters for creating a `NemesisRuntime`.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub struct RuntimeConfig {
    pub seed: WorldSeed,
    pub capabilities: HostCapabilities,
    pub replan_budget: WorkBudget,
    pub record_replay: bool,
}

impl Default for RuntimeConfig {
    fn default() -> Self {
        Self {
            seed: WorldSeed(1),
            capabilities: HostCapabilities::default(),
            replan_budget: WorkBudget::default(),
            record_replay: false,
        }
    }
}

/// Core deterministic Nemesis runtime.
#[derive(Debug)]
pub struct NemesisRuntime {
    config: RuntimeConfig,
    tick: Tick,
    components: WorldComponents,
    spatial: SpatialProxy,
    agents: AgentRegistry,
    replan_scheduler: BudgetedScheduler<AgentId>,
    last_events: Vec<WorldEvent>,
    replay_frames: Vec<ReplayFrame>,
}

impl NemesisRuntime {
    pub fn new(config: RuntimeConfig) -> Self {
        Self {
            tick: Tick(0),
            components: WorldComponents::default(),
            spatial: SpatialProxy::new(),
            agents: AgentRegistry::new(config.seed),
            replan_scheduler: BudgetedScheduler::new(config.replan_budget),
            last_events: Vec::new(),
            replay_frames: Vec::new(),
            config,
        }
    }

    #[inline]
    pub const fn tick(&self) -> Tick {
        self.tick
    }

    #[inline]
    pub const fn components(&self) -> &WorldComponents {
        &self.components
    }

    #[inline]
    pub const fn spatial(&self) -> &SpatialProxy {
        &self.spatial
    }

    #[inline]
    pub const fn agents(&self) -> &AgentRegistry {
        &self.agents
    }

    /// Exports the recorded replay if `RuntimeConfig::record_replay` was enabled.
    pub fn export_replay(&self) -> ReplayFile {
        ReplayFile {
            header: ReplayHeader {
                protocol_version: self.config.capabilities.protocol_version,
                seed: self.config.seed,
                capabilities: self.config.capabilities,
            },
            frames: self.replay_frames.clone(),
        }
    }

    /// Executes one deterministic simulation tick across the 6-phase pipeline:
    /// 1. Ingest -> 2. Lifecycle/Perception -> 3. Budgeted Scheduling -> 4. Decision -> 5. Commit -> 6. Emit & Hash.
    pub fn step<C: AgentController>(
        &mut self,
        input: &WorldStepInput,
        controller: &mut C,
    ) -> WorldStepOutput {
        let _step = crate::prof::scope(crate::prof::Phase::Step);
        let ingest = crate::prof::scope(crate::prof::Phase::Ingest);
        // Phase 1: Ingest authoritative host deltas and spatial proxy updates.
        self.tick = input.tick;
        self.ingest(input);

        // Phase 2: Lifecycle transitions based on observed flags/health.
        self.update_lifecycles();

        // Phase 3: Budgeted multi-rate scheduling (selects which agents get expensive replans this tick).
        let budgeted_batch = self.replan_scheduler.next_batch(self.tick);
        drop(ingest);

        // Phase 4 & 5: Decision & Motor command generation in deterministic AgentId order.
        let mut commands = Vec::with_capacity(self.agents.len());
        let world_view = WorldView {
            tick: self.tick,
            dt_seconds: input.dt_seconds,
            components: &self.components,
            spatial: &self.spatial,
            events: &self.last_events,
        };
        {
            let _command = crate::prof::scope(crate::prof::Phase::Command);
            controller.begin_tick(&world_view);
        }

        for record in self.agents.iter_mut() {
            if record.state != AgentLifecycleState::Active {
                continue;
            }
            let is_budgeted = budgeted_batch.contains(&record.agent_id);
            let mut rng_clone = record.rng.clone();
            let snapshot_record = AgentRecord {
                agent_id: record.agent_id,
                entity_id: record.entity_id,
                state: record.state,
                lod: record.lod,
                command_node: record.command_node,
                rng: record.rng.clone(),
            };
            let decide = crate::prof::scope(crate::prof::Phase::Decide);
            let cmd = controller.decide(&snapshot_record, &mut rng_clone, &world_view, is_budgeted);
            drop(decide);
            record.rng = rng_clone;
            commands.push(cmd);
        }

        // Phase 6: Deterministic state hash & optional replay recording.
        let hash = crate::prof::scope(crate::prof::Phase::Hash);
        let state_hash = self.compute_state_hash(&commands);
        drop(hash);

        if self.config.record_replay {
            self.replay_frames.push(ReplayFrame {
                input: input.clone(),
                expected_state_hash: Some(state_hash),
            });
        }

        WorldStepOutput {
            tick: self.tick,
            commands,
            query_requests: Vec::new(),
            state_hash,
        }
    }

    /// Executes one deterministic simulation tick with parallel Decision/Motor evaluation across
    /// `worker_threads` scoped OS threads, merging RNG updates and commands in exact `AgentId`
    /// order to guarantee bit-identical results to single-threaded execution.
    pub fn step_parallel<C: SyncAgentController>(
        &mut self,
        input: &WorldStepInput,
        controller: &C,
        worker_threads: usize,
    ) -> WorldStepOutput {
        self.tick = input.tick;
        self.ingest(input);
        self.update_lifecycles();

        let budgeted_batch = self.replan_scheduler.next_batch(self.tick);

        // Snapshot active agents in deterministic AgentId order.
        let active_work: Vec<(AgentRecord, bool)> = self
            .agents
            .iter()
            .filter(|r| r.state == AgentLifecycleState::Active)
            .map(|r| (r.clone(), budgeted_batch.contains(&r.agent_id)))
            .collect();

        let world_view = WorldView {
            tick: self.tick,
            dt_seconds: input.dt_seconds,
            components: &self.components,
            spatial: &self.spatial,
            events: &self.last_events,
        };

        let threads = worker_threads.max(1).min(active_work.len().max(1));
        let mut results: Vec<(AgentId, DeterministicRng, AgentCommand)> =
            Vec::with_capacity(active_work.len());

        if threads == 1 || active_work.len() < 8 {
            for (rec, is_budgeted) in &active_work {
                let mut rng = rec.rng.clone();
                let cmd = controller.decide(rec, &mut rng, &world_view, *is_budgeted);
                results.push((rec.agent_id, rng, cmd));
            }
        } else {
            let chunk_size = active_work.len().div_ceil(threads);
            let chunk_outputs: Vec<Vec<(AgentId, DeterministicRng, AgentCommand)>> =
                std::thread::scope(|scope| {
                    let mut handles = Vec::with_capacity(threads);
                    for chunk in active_work.chunks(chunk_size) {
                        let wv = &world_view;
                        handles.push(scope.spawn(move || {
                            let mut local = Vec::with_capacity(chunk.len());
                            for (rec, is_budgeted) in chunk {
                                let mut rng = rec.rng.clone();
                                let cmd = controller.decide(rec, &mut rng, wv, *is_budgeted);
                                local.push((rec.agent_id, rng, cmd));
                            }
                            local
                        }));
                    }
                    handles
                        .into_iter()
                        .map(|h| h.join().unwrap_or_default())
                        .collect()
                });

            for chunk_res in chunk_outputs {
                results.extend(chunk_res);
            }
        }

        // Phase 6: Deterministic commit in exact AgentId order.
        let mut commands = Vec::with_capacity(results.len());
        for (agent_id, new_rng, cmd) in results {
            if let Some(rec) = self.agents.get_mut(agent_id) {
                rec.rng = new_rng;
            }
            commands.push(cmd);
        }

        let state_hash = self.compute_state_hash(&commands);
        if self.config.record_replay {
            self.replay_frames.push(ReplayFrame {
                input: input.clone(),
                expected_state_hash: Some(state_hash),
            });
        }

        WorldStepOutput {
            tick: self.tick,
            commands,
            query_requests: Vec::new(),
            state_hash,
        }
    }

    fn ingest(&mut self, input: &WorldStepInput) {
        for delta in &input.obstacle_deltas {
            self.spatial.apply_delta(delta);
        }

        for spawn in &input.spawns {
            let id = spawn.entity_id;
            self.components.transforms.insert(id, spawn.transform);
            self.components.velocities.insert(id, spawn.velocity);
            self.components.health.insert(
                id,
                Health {
                    current: spawn.health,
                    max: spawn.max_health,
                },
            );
            self.components.factions.insert(id, spawn.faction);
            self.components.domains.insert(id, spawn.domain);
            self.components.flags.insert(id, spawn.flags);

            if spawn.autonomous {
                let agent_id = self.agents.spawn(id);
                self.replan_scheduler.register(agent_id);
            }
        }

        for upd in &input.updates {
            let id = upd.entity_id;
            self.components.transforms.insert(id, upd.transform);
            self.components.velocities.insert(id, upd.velocity);
            if let Some(h) = self.components.health.get_mut(id) {
                h.current = upd.health;
            }
            self.components.flags.insert(id, upd.flags);
            // Protocol 0.5 (round BOT-PROTO-05): the side and domain follow the entity; `None` keeps them.
            if let Some(f) = upd.faction {
                self.components.factions.insert(id, f);
            }
            if let Some(d) = upd.domain {
                self.components.domains.insert(id, d);
            }
        }

        for &despawn_id in &input.despawns {
            self.components.remove_entity(despawn_id);
            if let Some(agent_id) = self.agents.despawn_by_entity(despawn_id) {
                self.replan_scheduler.unregister(agent_id);
            }
        }

        self.last_events.clear();
        self.last_events.extend_from_slice(&input.events);
    }

    fn update_lifecycles(&mut self) {
        let mut to_register = Vec::new();
        let mut to_unregister = Vec::new();

        for record in self.agents.iter_mut() {
            let flags = self
                .components
                .flags
                .get(record.entity_id)
                .copied()
                .unwrap_or(EntityStateFlags::NONE);
            let hp = self
                .components
                .health
                .get(record.entity_id)
                .map_or(0.0, |h| h.current);

            let prev = record.state;
            if !flags.contains(EntityStateFlags::ALIVE)
                || hp <= 0.0
                || flags.contains(EntityStateFlags::INCAPACITATED)
            {
                record.state = AgentLifecycleState::Incapacitated;
                if prev != AgentLifecycleState::Incapacitated {
                    to_unregister.push(record.agent_id);
                }
            } else if record.state == AgentLifecycleState::Spawned
                || record.state == AgentLifecycleState::Incapacitated
            {
                record.state = AgentLifecycleState::Active;
                if prev == AgentLifecycleState::Incapacitated {
                    to_register.push(record.agent_id);
                }
            }
        }

        for id in to_unregister {
            self.replan_scheduler.unregister(id);
        }
        for id in to_register {
            self.replan_scheduler.register(id);
        }
    }

    /// Computes a deterministic 64-bit FNV-1a hash of the post-step world, agents, and commands.
    pub fn compute_state_hash(&self, commands: &[AgentCommand]) -> u64 {
        let mut h = Fnv1a::new();
        h.u64(self.tick.0);

        for (id, tf) in self.components.transforms.sorted_entries() {
            h.u64(id.to_raw());
            h.f32(tf.position.x);
            h.f32(tf.position.y);
            h.f32(tf.position.z);
            h.f32(tf.yaw_rad);
            h.f32(tf.pitch_rad);
        }

        for (id, health) in self.components.health.sorted_entries() {
            h.u64(id.to_raw());
            h.f32(health.current);
        }

        for obs in self.spatial.obstacles() {
            h.u32(obs.id.0);
            h.f32(obs.bounds.min.x);
            h.f32(obs.bounds.min.y);
            h.f32(obs.bounds.max.x);
            h.f32(obs.bounds.max.y);
        }

        for agent in self.agents.iter() {
            h.u64(agent.agent_id.to_raw());
            h.u8(agent.state as u8);
            for w in agent.rng.state_words() {
                h.u64(w);
            }
        }

        for cmd in commands {
            h.u64(cmd.agent_id.to_raw());
            h.f32(cmd.move_dir.x);
            h.f32(cmd.move_dir.y);
            h.f32(cmd.move_dir.z);
            h.f32(cmd.desired_speed);
            h.f32(cmd.aim_dir.x);
            h.f32(cmd.aim_dir.y);
            h.f32(cmd.aim_dir.z);
            h.u32(cmd.actions.0);
            h.u8(cmd.intent as u8);
            h.f32(cmd.intent_target_pos.x);
            h.f32(cmd.intent_target_pos.y);
            h.f32(cmd.intent_target_pos.z);
            h.u64(cmd.intent_target_entity.map_or(0, EntityId::to_raw));
            h.f32(cmd.vehicle_controls.throttle);
            h.f32(cmd.vehicle_controls.steer);
            h.f32(cmd.vehicle_controls.brake);
            h.f32(cmd.vehicle_controls.pitch);
            h.f32(cmd.vehicle_controls.roll);
            h.f32(cmd.vehicle_controls.yaw_rate);
            h.f32(cmd.vehicle_controls.collective);
            match cmd.seat_command {
                SeatCommand::None => h.u8(0),
                SeatCommand::Mount {
                    vehicle_entity,
                    preferred_seat,
                } => {
                    h.u8(1);
                    h.u64(vehicle_entity.to_raw());
                    h.u8(preferred_seat);
                }
                SeatCommand::Dismount => h.u8(2),
            }
            h.u8(cmd.desired_slot.unwrap_or(0xFF));
        }

        h.finish()
    }
}

struct Fnv1a(u64);

impl Fnv1a {
    const OFFSET: u64 = 0xcbf2_9ce4_8422_2325;
    const PRIME: u64 = 0x0000_0100_0000_01B3;

    const fn new() -> Self {
        Self(Self::OFFSET)
    }

    fn bytes(&mut self, data: &[u8]) {
        for &b in data {
            self.0 ^= u64::from(b);
            self.0 = self.0.wrapping_mul(Self::PRIME);
        }
    }

    fn u8(&mut self, v: u8) {
        self.bytes(&[v]);
    }

    fn u32(&mut self, v: u32) {
        self.bytes(&v.to_le_bytes());
    }

    fn u64(&mut self, v: u64) {
        self.bytes(&v.to_le_bytes());
    }

    fn f32(&mut self, v: f32) {
        // Canonicalize -0.0 to +0.0 for clean hashing.
        let bits = if v == 0.0 { 0u32 } else { v.to_bits() };
        self.u32(bits);
    }

    const fn finish(self) -> u64 {
        self.0
    }
}
