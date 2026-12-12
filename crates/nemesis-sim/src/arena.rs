//! Headless synthetic arena implementing the exact `nemesis-proto` host contract.

use nemesis_proto::fmath::DetMath;
use std::collections::BTreeMap;

use nemesis_proto::{
    Aabb, ActionFlags, EntityId, EntitySpawn, EntityStateFlags, EntityUpdate, FactionId,
    LocomotionDomain, ObstacleDelta, ObstacleId, Ray, Tick, Transform, Vec3, WorldEvent,
    WorldStepInput, WorldStepOutput,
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
    pub fire_cooldown_ticks: u32,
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
    pending_events: Vec<WorldEvent>,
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
            pending_events: Vec::new(),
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
            fire_cooldown_ticks: 0,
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

    /// Turns an entity to `yaw_rad` (radians from +x towards +y), also in its queued spawn.
    pub fn set_yaw(&mut self, id: EntityId, yaw_rad: f32) {
        if let Some(e) = self.entities.get_mut(&id) {
            e.transform.yaw_rad = yaw_rad;
        }
        for s in self.pending_spawns.iter_mut().filter(|s| s.entity_id == id) {
            s.transform.yaw_rad = yaw_rad;
        }
    }

    /// Sets an entity's velocity (scripted movers: perception reads it; positions do not integrate it).
    pub fn set_velocity(&mut self, id: EntityId, velocity: Vec3) {
        if let Some(e) = self.entities.get_mut(&id) {
            e.velocity = velocity;
        }
    }

    /// Sets an entity's state flags (a scripted host seating an agent: `IN_VEHICLE`; a kill: no `ALIVE`).
    pub fn set_flags(&mut self, id: EntityId, flags: EntityStateFlags) {
        if let Some(e) = self.entities.get_mut(&id) {
            e.flags = flags;
            if !flags.contains(EntityStateFlags::ALIVE) {
                e.health = 0.0;
            }
        }
    }

    /// Moves an entity to another side (a player changing team); sent on its next update (protocol 0.5).
    pub fn set_faction(&mut self, id: EntityId, faction: FactionId) {
        if let Some(e) = self.entities.get_mut(&id) {
            e.faction = faction;
        }
    }

    /// Sets an entity's locomotion domain (a soldier boarding a tank: `Tracked`; out again: `Foot`); sent on its
    /// next update (protocol 0.5).
    pub fn set_domain(&mut self, id: EntityId, domain: LocomotionDomain) {
        if let Some(e) = self.entities.get_mut(&id) {
            e.domain = domain;
        }
    }

    /// Builds the `WorldStepInput` snapshot/delta for `tick`.
    pub fn build_step_input(&mut self, tick: Tick) -> WorldStepInput {
        let mut input = WorldStepInput::empty(tick, self.dt_seconds);
        input.spawns.append(&mut self.pending_spawns);
        input
            .obstacle_deltas
            .append(&mut self.pending_obstacle_deltas);
        input.events.append(&mut self.pending_events);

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
                // A 0.5 host: the side and domain on every update.
                faction: Some(ent.faction),
                domain: Some(ent.domain),
            });
        }

        input
    }

    /// Integrates Nemesis's emitted `AgentCommand`s into the synthetic world (kinematics + combat).
    pub fn apply_step_output(&mut self, output: &WorldStepOutput) {
        let dt = self.dt_seconds;

        // Decrement weapon cooldowns deterministically.
        for ent in self.entities.values_mut() {
            ent.fire_cooldown_ticks = ent.fire_cooldown_ticks.saturating_sub(1);
        }

        // 1. Movement & orientation integration.
        let mut shooters: Vec<(EntityId, FactionId, Vec3, Vec3)> = Vec::new();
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
            let blocked = self
                .obstacles
                .values()
                .any(|(aabb, _, blocks_move)| *blocks_move && aabb.contains_point(clamped));

            if !blocked {
                ent.transform.position = clamped;
                ent.velocity = vel;
            } else {
                ent.velocity = Vec3::ZERO;
            }

            let aim = cmd.aim_dir.normalize_or_zero();
            if aim.length_sq() > 1e-6 {
                ent.transform.yaw_rad = aim.y.det_atan2(aim.x);
            }

            if (cmd.actions.0 & ActionFlags::FIRE_PRIMARY.0) != 0 && ent.fire_cooldown_ticks == 0 {
                ent.fire_cooldown_ticks = 8; // ~3.75 shots/sec at 30 Hz
                let fire_dir = if aim.length_sq() > 1e-6 {
                    aim
                } else {
                    Vec3::new(
                        ent.transform.yaw_rad.det_cos(),
                        ent.transform.yaw_rad.det_sin(),
                        0.0,
                    )
                };
                shooters.push((ent.id, ent.faction, ent.transform.position, fire_dir));
            }
        }

        // 2. Deterministic hitscan/LOS combat resolution.
        for (shooter_id, shooter_faction, origin, fire_dir) in shooters {
            self.pending_events.push(WorldEvent::SoundEmitted {
                source: Some(shooter_id),
                position: origin,
                loudness: 1.0,
            });

            let mut best_target: Option<(EntityId, f32, Vec3)> = None;
            for (&cand_id, cand) in &self.entities {
                if cand_id == shooter_id
                    || cand.faction == shooter_faction
                    || !cand.flags.contains(EntityStateFlags::ALIVE)
                {
                    continue;
                }
                let delta = cand.transform.position - origin;
                let dist = delta.length();
                if !(0.1..=45.0).contains(&dist) {
                    continue;
                }
                let to_target = delta.scale(1.0 / dist);
                // Aim alignment cone (~18 deg).
                if to_target.dot(fire_dir) < 0.95 {
                    continue;
                }
                // Check sight occlusion against arena obstacles.
                let occluded =
                    Ray::from_segment(origin, cand.transform.position).is_some_and(|r| {
                        self.obstacles.values().any(|(aabb, blocks_sight, _)| {
                            *blocks_sight && aabb.intersect_ray(r).is_some()
                        })
                    });
                if occluded {
                    continue;
                }
                let closer = match best_target {
                    Some((_, prev_d, _)) => dist < prev_d,
                    None => true,
                };
                if closer {
                    best_target = Some((cand_id, dist, cand.transform.position));
                }
            }

            if let Some((victim_id, _, impact_pos)) = best_target
                && let Some(victim) = self.entities.get_mut(&victim_id)
            {
                let damage = 20.0;
                victim.health = (victim.health - damage).max(0.0);
                if victim.health <= 0.0 {
                    victim.flags = EntityStateFlags::NONE;
                }
                self.pending_events.push(WorldEvent::DamageTaken {
                    victim: victim_id,
                    attacker: Some(shooter_id),
                    amount: damage,
                    impact_pos,
                });
            }
        }
    }
}
