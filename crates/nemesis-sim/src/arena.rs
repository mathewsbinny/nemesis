//! Headless synthetic arena implementing the exact `nemesis-proto` host contract.

use std::collections::BTreeMap;

use nemesis_proto::{
    Aabb, EntityId, EntitySpawn, EntityStateFlags, EntityUpdate, FactionId, LocomotionDomain,
    ObstacleDelta, ObstacleId, Tick, Transform, Vec3, WorldEvent, WorldStepInput, WorldStepOutput,
};

/// Authoritative entity record owned by the synthetic simulator.
#[derive(Clone, Debug)]
pub struct SimEntity {
    pub id: EntityId,
    pub faction: FactionId,
    pub domain: LocomotionDomain,
    pub transform: Transform,
    pub velocity: Vec3,
    pub health: f32,
    pub max_health: f32,
    pub flags: EntityStateFlags,
    pub autonomous: bool,
}

/// Scheduled world mutation fired at a specific simulation tick.
#[derive(Clone, Debug)]
pub struct ScheduledTrigger {
    pub tick: Tick,
    pub obstacle_deltas: Vec<ObstacleDelta>,
    pub events: Vec<WorldEvent>,
}

/// Deterministic synthetic 2D/3D arena that acts as a host engine for `NemesisRuntime`.
#[derive(Clone, Debug)]
pub struct SimArena {
    bounds: Aabb,
    dt_seconds: f32,
    next_entity_index: u32,
    entities: BTreeMap<EntityId, SimEntity>,
    obstacles: BTreeMap<ObstacleId, (Aabb, bool, bool)>,
    pending_spawns: Vec<EntitySpawn>,
    pending_obstacle_deltas: Vec<ObstacleDelta>,
    triggers: Vec<ScheduledTrigger>,
}

impl SimArena {
    pub fn new(bounds: Aabb, dt_seconds: f32) -> Self {
        Self {
            bounds,
            dt_seconds,
            next_entity_index: 0,
            entities: BTreeMap::new(),
            obstacles: BTreeMap::new(),
            pending_spawns: Vec::new(),
            pending_obstacle_deltas: Vec::new(),
            triggers: Vec::new(),
        }
    }

    #[inline]
    pub const fn bounds(&self) -> Aabb {
        self.bounds
    }

    #[inline]
    pub const fn dt_seconds(&self) -> f32 {
        self.dt_seconds
    }

    /// Spawns a synthetic entity and queues its `EntitySpawn` delta for the next tick.
    pub fn spawn_entity(
        &mut self,
        faction: FactionId,
        domain: LocomotionDomain,
        position: Vec3,
        max_health: f32,
        autonomous: bool,
    ) -> EntityId {
        let id = EntityId::new(self.next_entity_index, 0);
        self.next_entity_index += 1;

        let transform = Transform::from_position(position);
        let entity = SimEntity {
            id,
            faction,
            domain,
            transform,
            velocity: Vec3::ZERO,
            health: max_health,
            max_health,
            flags: EntityStateFlags::ALIVE,
            autonomous,
        };
        self.entities.insert(id, entity);
        self.pending_spawns.push(EntitySpawn {
            entity_id: id,
            faction,
            domain,
            transform,
            velocity: Vec3::ZERO,
            health: max_health,
            max_health,
            flags: EntityStateFlags::ALIVE,
            autonomous,
        });
        id
    }

    /// Adds a static or dynamic obstacle to the arena and queues its delta.
    pub fn add_obstacle(
        &mut self,
        id: ObstacleId,
        bounds: Aabb,
        blocks_sight: bool,
        blocks_movement: bool,
    ) {
        self.obstacles
            .insert(id, (bounds, blocks_sight, blocks_movement));
        self.pending_obstacle_deltas.push(ObstacleDelta::Upsert {
            id,
            bounds,
            blocks_sight,
            blocks_movement,
        });
    }

    /// Schedules a dynamic world mutation (e.g., destroying a wall or spawning smoke) at `tick`.
    pub fn add_trigger(&mut self, trigger: ScheduledTrigger) {
        self.triggers.push(trigger);
    }

    #[inline]
    pub fn entity(&self, id: EntityId) -> Option<&SimEntity> {
        self.entities.get(&id)
    }

    /// Builds the `WorldStepInput` snapshot/delta for `tick`.
    pub fn build_step_input(&mut self, tick: Tick) -> WorldStepInput {
        let mut input = WorldStepInput::empty(tick, self.dt_seconds);
        input.spawns.append(&mut self.pending_spawns);
        input
            .obstacle_deltas
            .append(&mut self.pending_obstacle_deltas);

        for trig in &self.triggers {
            if trig.tick == tick {
                for delta in &trig.obstacle_deltas {
                    match *delta {
                        ObstacleDelta::Upsert {
                            id,
                            bounds,
                            blocks_sight,
                            blocks_movement,
                        } => {
                            self.obstacles
                                .insert(id, (bounds, blocks_sight, blocks_movement));
                        }
                        ObstacleDelta::Remove(id) => {
                            self.obstacles.remove(&id);
                        }
                    }
                    input.obstacle_deltas.push(delta.clone());
                }
                input.events.extend_from_slice(&trig.events);
            }
        }

        for ent in self.entities.values() {
            input.updates.push(EntityUpdate {
                entity_id: ent.id,
                transform: ent.transform,
                velocity: ent.velocity,
                health: ent.health,
                flags: ent.flags,
            });
        }

        input
    }

    /// Integrates Nemesis's emitted `AgentCommand`s into the synthetic world.
    pub fn apply_step_output(&mut self, output: &WorldStepOutput) {
        let dt = self.dt_seconds;
        for cmd in &output.commands {
            let Some(ent) = self.entities.get_mut(&cmd.entity_id) else {
                continue;
            };
            if !ent.flags.contains(EntityStateFlags::ALIVE) {
                continue;
            }

            let dir = cmd.move_dir.normalize_or_zero();
            let speed = cmd.desired_speed.clamp(0.0, 25.0);
            let vel = dir.scale(speed);
            let proposed = ent.transform.position + vel.scale(dt);

            // Clamp to arena bounds.
            let clamped = Vec3::new(
                proposed.x.clamp(self.bounds.min.x, self.bounds.max.x),
                proposed.y.clamp(self.bounds.min.y, self.bounds.max.y),
                proposed.z.clamp(self.bounds.min.z, self.bounds.max.z),
            );

            // Simple movement obstacle rejection.
            let blocked = self.obstacles.values().any(|(aabb, _, blocks_move)| {
                *blocks_move && aabb.contains_point(clamped)
            });

            if !blocked {
                ent.transform.position = clamped;
                ent.velocity = vel;
            } else {
                ent.velocity = Vec3::ZERO;
            }

            let aim = cmd.aim_dir.normalize_or_zero();
            if aim.length_sq() > 1e-6 {
                ent.transform.yaw_rad = aim.y.atan2(aim.x);
            }
        }
    }
}
