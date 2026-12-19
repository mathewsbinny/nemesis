//! Headless synthetic arena implementing the exact `nemesis-proto` host contract.
//!
//! By default the arena is the flat box with the fixed combat model every scenario before round SIM-1 was recorded
//! with. Three opt-in models make it closer to a game (round SIM-1), each set when the arena is built:
//! - [`SimArena::with_terrain`]: a [`Terrain`] for the ground under foot entities and for lines of fire;
//! - [`SimArena::with_combat`]: [`CombatModel::Ballistic`], rounds with spread, falloff, magazines and body sizes;
//! - [`SimArena::with_body`]: stance and sprint kinematics with transition times ([`BodyTuning`]).
//!
//! Every entity's [`AgentMetrics`] and every [`Kill`] are counted in all models.
//!
//! Vehicles (round NM-AAA-5, [`SimArena::spawn_vehicle`]) are opt-in too: hulls with a yaw of their own driven by the
//! driver's axes, footprints that collide, seats mounted and left by `SeatCommand`s (see [`crate::vehicle`]).

use nemesis_proto::fmath::DetMath;
use std::collections::BTreeMap;
use std::sync::Arc;

use nemesis_proto::{
    Aabb, ActionFlags, EntityId, EntitySpawn, EntityStateFlags, EntityUpdate, FactionId,
    LocomotionDomain, ObstacleDelta, ObstacleId, Ray, Tick, Transform, Vec3, WorldEvent,
    WorldStepInput, WorldStepOutput,
};

use crate::combat::{
    BODY_HALF_WIDTH_M, BODY_HEIGHT_M, BodyTuning, CombatModel, CombatTuning, MUZZLE_HEIGHT_M,
    Stance, WeaponSpec, WeaponState, body_plane_crossing, deviate, mix64, unit_f32,
};
use crate::metrics::{AgentMetrics, Kill};
use crate::terrain::Terrain;
use crate::vehicle::{SeatLayout, SimVehicle, VehicleKind, YawReport, craft_step, ground_step};

/// The first entity index of the arena's vehicles (round NM-AAA-5): soldiers count up from 0.
pub const VEHICLE_ENTITY_BASE: u32 = 1 << 20;
use nemesis_nav::{NavEvent, NavPosture};
use nemesis_proto::{SeatCommand, VehicleControlAxes};

/// An entity's stance kinematics (used with [`BodyTuning`]).
#[derive(Copy, Clone, PartialEq, Default, Debug)]
pub struct BodyState {
    /// The stance reached.
    pub stance: Stance,
    /// The stance asked for.
    pub target: Stance,
    /// Seconds until `target` is reached.
    pub transition_left_s: f32,
    /// Seconds the sprint input has been held while able to sprint.
    pub sprint_held_s: f32,
    /// Seconds `FIRING` stays set.
    pub firing_left_s: f32,
}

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
    /// The weapon in the ballistic model (`None` until it first fires, then the tuning's default unless set).
    pub weapon: Option<WeaponState>,
    pub body: BodyState,
    pub metrics: AgentMetrics,
}

impl SimEntity {
    /// Whether the entity stands on its feet (on foot, not seated): the terrain and body models apply to it.
    pub fn on_foot(&self) -> bool {
        self.domain == LocomotionDomain::Foot && !self.flags.contains(EntityStateFlags::IN_VEHICLE)
    }

    /// The stance its flags show (0 standing, 1 crouched, 2 prone).
    pub fn stance_index(&self) -> usize {
        if self.flags.contains(EntityStateFlags::PRONE) {
            2
        } else if self.flags.contains(EntityStateFlags::CROUCHED) {
            1
        } else {
            0
        }
    }
}

/// Scheduled world mutation fired at a specific simulation tick.
#[derive(Clone, Debug)]
pub struct ScheduledTrigger {
    pub tick: Tick,
    pub obstacle_deltas: Vec<ObstacleDelta>,
    pub events: Vec<WorldEvent>,
}

/// One round resolved by the ballistic model.
struct Round {
    shooter: EntityId,
    faction: FactionId,
    muzzle: Vec3,
    dir: Vec3,
    spec: WeaponSpec,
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
    terrain: Option<Arc<dyn Terrain>>,
    combat: CombatModel,
    body: Option<BodyTuning>,
    kills: Vec<Kill>,
    /// Vehicles by their entity (round NM-AAA-5); empty in every scenario before it.
    vehicles: BTreeMap<EntityId, SimVehicle>,
    /// Seated agents: agent entity -> vehicle.
    riders: BTreeMap<EntityId, EntityId>,
    yaw_report: YawReport,
    /// Places a soldier fits only crouched or prone (round NM-AAA-5): standing there refuses the move, as the
    /// game's capsule does under a low ceiling.
    ceilings: Vec<(Aabb, NavPosture)>,
    /// Moves refused by a ceiling, all entities.
    pub ceiling_stops: u32,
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
            terrain: None,
            combat: CombatModel::Fixed,
            body: None,
            kills: Vec::new(),
            vehicles: BTreeMap::new(),
            riders: BTreeMap::new(),
            yaw_report: YawReport::Hull,
            ceilings: Vec::new(),
            ceiling_stops: 0,
        }
    }

    /// Stands foot entities on `terrain` and tests lines of fire against it (set before spawning).
    #[must_use]
    pub fn with_terrain(mut self, terrain: Arc<dyn Terrain>) -> Self {
        self.terrain = Some(terrain);
        self
    }

    /// Resolves fire with `model`.
    #[must_use]
    pub fn with_combat(mut self, model: CombatModel) -> Self {
        self.combat = model;
        self
    }

    /// Follows the agents' stance and sprint inputs with `tuning`'s kinematics.
    #[must_use]
    pub fn with_body(mut self, tuning: BodyTuning) -> Self {
        self.body = Some(tuning);
        self
    }

    #[inline]
    pub const fn bounds(&self) -> Aabb {
        self.bounds
    }

    #[inline]
    pub const fn dt_seconds(&self) -> f32 {
        self.dt_seconds
    }

    /// The terrain, if any.
    pub fn terrain(&self) -> Option<&dyn Terrain> {
        self.terrain.as_deref()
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
        self.spawn_with_id(id, faction, domain, position, max_health, autonomous)
    }

    fn spawn_with_id(
        &mut self,
        id: EntityId,
        faction: FactionId,
        domain: LocomotionDomain,
        position: Vec3,
        max_health: f32,
        autonomous: bool,
    ) -> EntityId {
        let position = if domain == LocomotionDomain::Foot {
            self.on_ground(position)
        } else {
            position
        };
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
            weapon: None,
            body: BodyState::default(),
            metrics: AgentMetrics::default(),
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

    /// `p` on the terrain's ground under it (unchanged without a terrain or ground there).
    fn on_ground(&self, p: Vec3) -> Vec3 {
        match self.terrain.as_deref().and_then(|t| t.ground_z(p.x, p.y)) {
            Some(z) => Vec3::new(p.x, p.y, z),
            None => p,
        }
    }

    /// Brings a dead entity back at `position` (standing on the ground there): full health, a full weapon, standing,
    /// still. The agents see it alive again on its next update.
    pub fn respawn(&mut self, id: EntityId, position: Vec3) {
        let position = match self.entities.get(&id) {
            Some(e) if e.domain == LocomotionDomain::Foot => self.on_ground(position),
            _ => position,
        };
        if let Some(e) = self.entities.get_mut(&id) {
            e.transform.position = position;
            e.velocity = Vec3::ZERO;
            e.health = e.max_health;
            e.flags = EntityStateFlags::ALIVE;
            e.fire_cooldown_ticks = 0;
            e.weapon = e.weapon.map(|w| WeaponState::new(w.spec));
            e.body = BodyState::default();
        }
    }

    /// Gives an entity a weapon (ballistic model); full.
    pub fn set_weapon(&mut self, id: EntityId, spec: WeaponSpec) {
        if let Some(e) = self.entities.get_mut(&id) {
            e.weapon = Some(WeaponState::new(spec));
        }
    }

    /// Queues a host event for the next tick's input (a flag changing hands, a sound).
    pub fn queue_event(&mut self, event: WorldEvent) {
        self.pending_events.push(event);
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

    /// Every entity, by id.
    pub fn entities(&self) -> impl Iterator<Item = &SimEntity> {
        self.entities.values()
    }

    /// Every death so far, in order.
    pub fn kills(&self) -> &[Kill] {
        &self.kills
    }

    /// Whether the straight line between two points is clear of sight-blocking obstacles and of the terrain.
    pub fn line_clear(&self, from: Vec3, to: Vec3) -> bool {
        let obstacle = Ray::from_segment(from, to).is_some_and(|r| {
            self.obstacles
                .values()
                .any(|(aabb, blocks_sight, _)| *blocks_sight && aabb.intersect_ray(r).is_some())
        });
        !obstacle
            && self
                .terrain
                .as_deref()
                .is_none_or(|t| t.line_clear(from, to))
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

    /// Removes an obstacle (a wall destroyed) and queues its delta.
    pub fn remove_obstacle(&mut self, id: ObstacleId) {
        if self.obstacles.remove(&id).is_some() {
            self.pending_obstacle_deltas.push(ObstacleDelta::Remove(id));
        }
    }

    /// The obstacles still standing.
    pub fn obstacle_count(&self) -> usize {
        self.obstacles.len()
    }

    /// A place a soldier fits only in `posture` (round NM-AAA-5): standing in it refuses the move, crouching under a
    /// prone-only one too, as the game's soldier capsule stops under a low ceiling.
    pub fn add_ceiling(&mut self, area: Aabb, posture: NavPosture) {
        self.ceilings.push((area, posture));
    }

    /// Which heading seated agents report (round NM-AAA-5; [`YawReport::Hull`] by default).
    pub fn set_yaw_report(&mut self, report: YawReport) {
        self.yaw_report = report;
    }

    /// Spawns a vehicle (round NM-AAA-5): an entity of the vehicle's domain, not autonomous, turned to `yaw_rad`.
    pub fn spawn_vehicle(
        &mut self,
        faction: FactionId,
        mut kind: VehicleKind,
        layout: SeatLayout,
        position: Vec3,
        yaw_rad: f32,
        max_health: f32,
    ) -> EntityId {
        let position = match kind {
            VehicleKind::Ground(_) => self.on_ground(position),
            _ => position,
        };
        match &mut kind {
            VehicleKind::Heli(h) => {
                h.st.pos = position;
                h.st.yaw = yaw_rad;
            }
            VehicleKind::Boat(b) => {
                b.st.pos = position;
                b.st.yaw = yaw_rad;
            }
            VehicleKind::Ground(_) => {}
        }
        let v = SimVehicle::new(EntityId::new(0, 0), kind, layout);
        let domain = v.domain();
        // Vehicles take ids of their own range, so the runtime's agent ids (one per autonomous spawn, in order) stay
        // the soldiers' entity indices that scenarios address agents by.
        let next = self
            .vehicles
            .keys()
            .next_back()
            .map_or(VEHICLE_ENTITY_BASE, |k| k.index() + 1);
        let id = EntityId::new(next, 0);
        let id = self.spawn_with_id(id, faction, domain, position, max_health, false);
        self.set_yaw(id, yaw_rad);
        self.vehicles.insert(id, SimVehicle { id, ..v });
        id
    }

    /// A vehicle.
    pub fn vehicle(&self, id: EntityId) -> Option<&SimVehicle> {
        self.vehicles.get(&id)
    }

    /// A vehicle, to change (a scripted host: its craft model, its seats).
    pub fn vehicle_mut(&mut self, id: EntityId) -> Option<&mut SimVehicle> {
        self.vehicles.get_mut(&id)
    }

    /// Every vehicle, by entity.
    pub fn vehicles(&self) -> impl Iterator<Item = &SimVehicle> {
        self.vehicles.values()
    }

    /// The vehicle and seat an agent sits in.
    pub fn seat_of(&self, who: EntityId) -> Option<(EntityId, u8)> {
        let v = *self.riders.get(&who)?;
        Some((v, self.vehicles.get(&v)?.seat_of(who)?))
    }

    /// Seats an agent at once, wherever it is (the host's own seating: a spawn in the vehicle, the game's
    /// ChangeVehicle). `false` if the seat is taken or there is no such seat.
    pub fn seat_now(&mut self, who: EntityId, vehicle: EntityId, seat: u8) -> bool {
        if self.riders.contains_key(&who) {
            return false;
        }
        let Some(v) = self.vehicles.get_mut(&vehicle) else {
            return false;
        };
        let Some(slot) = v.seats.get_mut(seat as usize) else {
            return false;
        };
        if slot.is_some() {
            return false;
        }
        *slot = Some(who);
        v.metrics.mounts += 1;
        let domain = v.domain();
        let Some(vt) = self.entities.get(&vehicle).map(|e| e.transform) else {
            return false;
        };
        self.riders.insert(who, vehicle);
        if let Some(e) = self.entities.get_mut(&who) {
            e.flags.0 |= EntityStateFlags::IN_VEHICLE.0;
            e.domain = domain;
            e.transform.position = vt.position;
            e.transform.yaw_rad = vt.yaw_rad;
            e.velocity = Vec3::ZERO;
        }
        self.pending_events.push(WorldEvent::Nav(
            NavEvent::SeatOccupancy {
                vehicle,
                seat,
                occupant: Some(who),
            }
            .to_record(),
        ));
        true
    }

    /// Gets an agent out of its seat, beside the hull.
    pub fn unseat(&mut self, who: EntityId) {
        let Some(vehicle) = self.riders.remove(&who) else {
            return;
        };
        let mut beside = None;
        if let Some(v) = self.vehicles.get_mut(&vehicle) {
            let seat = v.seat_of(who);
            if let Some(s) = seat {
                v.seats[s as usize] = None;
                v.metrics.dismounts += 1;
                self.pending_events.push(WorldEvent::Nav(
                    NavEvent::SeatOccupancy {
                        vehicle,
                        seat: s,
                        occupant: None,
                    }
                    .to_record(),
                ));
            }
            let half_w = match &v.kind {
                VehicleKind::Ground(b) => b.half_width_m,
                _ => 1.5,
            };
            if let Some(vt) = self.entities.get(&vehicle).map(|e| e.transform) {
                let (s, c) = vt.yaw_rad.det_sin_cos();
                beside = Some(vt.position + Vec3::new(-s, c, 0.0).scale(half_w + 1.0));
            }
        }
        let beside = beside.map(|p| self.on_ground(p));
        if let Some(e) = self.entities.get_mut(&who) {
            e.flags.0 &= !EntityStateFlags::IN_VEHICLE.0;
            e.domain = LocomotionDomain::Foot;
            if let Some(p) = beside {
                e.transform.position = p;
            }
        }
    }

    /// Seat commands, then every vehicle's move by its driver's axes, then the riders carried along (round
    /// NM-AAA-5). Runs before the soldiers' own moves.
    fn step_vehicles(&mut self, output: &WorldStepOutput) {
        let dt = self.dt_seconds;
        // Dead riders leave their seats.
        let dead: Vec<EntityId> = self
            .riders
            .keys()
            .copied()
            .filter(|r| {
                self.entities
                    .get(r)
                    .is_none_or(|e| !e.flags.contains(EntityStateFlags::ALIVE))
            })
            .collect();
        for r in dead {
            self.unseat(r);
        }
        for cmd in &output.commands {
            match cmd.seat_command {
                SeatCommand::Mount {
                    vehicle_entity,
                    preferred_seat,
                } => {
                    if self.riders.contains_key(&cmd.entity_id) {
                        continue;
                    }
                    let (Some(me), Some(ve)) = (
                        self.entities.get(&cmd.entity_id),
                        self.entities.get(&vehicle_entity),
                    ) else {
                        continue;
                    };
                    let alive = me.flags.contains(EntityStateFlags::ALIVE)
                        && ve.flags.contains(EntityStateFlags::ALIVE);
                    let d = me.transform.position.distance(ve.transform.position);
                    let Some(v) = self.vehicles.get_mut(&vehicle_entity) else {
                        continue;
                    };
                    let seat = if v.occupant(preferred_seat).is_none()
                        && (preferred_seat as usize) < v.seats.len()
                    {
                        Some(preferred_seat)
                    } else {
                        v.seats.iter().position(Option::is_none).map(|i| i as u8)
                    };
                    match seat {
                        Some(s) if alive && d <= v.layout.entry_m => {
                            self.seat_now(cmd.entity_id, vehicle_entity, s);
                        }
                        _ => v.metrics.refused_mounts += 1,
                    }
                }
                SeatCommand::Dismount => self.unseat(cmd.entity_id),
                SeatCommand::None => {}
            }
        }

        let ids: Vec<EntityId> = self.vehicles.keys().copied().collect();
        for vid in ids {
            let driver_axes = self
                .vehicles
                .get(&vid)
                .and_then(|v| v.occupant(0))
                .and_then(|d| output.commands.iter().find(|c| c.entity_id == d))
                .map(|c| c.vehicle_controls);
            let Some(vt) = self.entities.get(&vid).map(|e| e.transform) else {
                continue;
            };
            let others: Vec<(Vec3, f32)> = self
                .vehicles
                .values()
                .filter(|o| o.id != vid)
                .filter_map(|o| match &o.kind {
                    VehicleKind::Ground(b) => self
                        .entities
                        .get(&o.id)
                        .map(|e| (e.transform.position, b.half_width_m)),
                    _ => None,
                })
                .collect();
            let axes = driver_axes.unwrap_or(VehicleControlAxes {
                brake: 1.0,
                ..VehicleControlAxes::default()
            });
            let Some(mut v) = self.vehicles.remove(&vid) else {
                continue;
            };
            let (mut pos, mut yaw) = (vt.position, vt.yaw_rad);
            let mut blocked = false;
            match &mut v.kind {
                VehicleKind::Ground(body) => {
                    let body = *body;
                    let (next, new_yaw) = ground_step(&body, &mut v.speed, pos, yaw, &axes, dt);
                    let fits = |p: Vec3, y: f32| -> Option<f32> {
                        let ground = match self.terrain.as_deref() {
                            Some(t) => t.ground_z(p.x, p.y)?,
                            None => p.z,
                        };
                        if ground - vt.position.z > body.max_step_m {
                            return None;
                        }
                        for q in body.outline(Vec3::new(p.x, p.y, ground), y) {
                            let probe = Vec3::new(q.x, q.y, ground + 0.75);
                            if self
                                .obstacles
                                .values()
                                .any(|(a, _, m)| *m && a.contains_point(probe))
                            {
                                return None;
                            }
                            if let Some(t) = self.terrain.as_deref()
                                && t.ground_z(q.x, q.y)
                                    .is_none_or(|z| z - ground > body.max_step_m)
                            {
                                return None;
                            }
                        }
                        let me = Vec3::new(p.x, p.y, 0.0);
                        if others.iter().any(|(o, r)| {
                            Vec3::new(o.x, o.y, 0.0).distance(me) < body.half_width_m + r
                                && Vec3::new(o.x, o.y, 0.0).distance(me)
                                    < Vec3::new(o.x - pos.x, o.y - pos.y, 0.0).length()
                        }) {
                            return None;
                        }
                        Some(ground)
                    };
                    if let Some(z) = fits(next, new_yaw) {
                        pos = Vec3::new(next.x, next.y, z);
                        yaw = new_yaw;
                    } else {
                        blocked = true;
                        v.speed = 0.0;
                        if let Some(z) = fits(pos, new_yaw) {
                            pos.z = z;
                            yaw = new_yaw;
                        }
                    }
                }
                kind @ (VehicleKind::Heli(_) | VehicleKind::Boat(_)) => {
                    craft_step(kind, &axes, dt);
                    if let Some(st) = match kind {
                        VehicleKind::Heli(h) => Some(h.st),
                        VehicleKind::Boat(b) => Some(b.st),
                        VehicleKind::Ground(_) => None,
                    } {
                        pos = st.pos;
                        yaw = st.yaw;
                    }
                }
            }

            // Counters.
            let m = &mut v.metrics;
            let moved = vt.position.distance(pos);
            m.distance_m += moved;
            m.blocked_ticks += u32::from(blocked);
            v.trail.push_back(pos);
            let window = (3.0 / dt.max(1e-3)) as usize;
            while v.trail.len() > window {
                v.trail.pop_front();
            }
            if driver_axes.is_some() {
                m.driven_ticks += 1;
                let pushing = axes.throttle.abs() > 0.2 || axes.collective > 0.2;
                m.throttle_ticks += u32::from(pushing);
                let span = v.trail.front().map_or(f32::MAX, |f| f.distance(pos));
                if pushing && v.trail.len() >= window && span < 0.5 {
                    m.stuck_ticks += 1;
                    v.stuck_run += 1;
                    m.stuck_run_max = m.stuck_run_max.max(v.stuck_run);
                } else {
                    v.stuck_run = 0;
                }
                if matches!(v.kind, VehicleKind::Heli(_)) {
                    let floor = 0.0;
                    if pos.z - floor < 3.0 {
                        m.grounded_pilot_ticks += 1;
                    }
                }
            }
            if matches!(v.kind, VehicleKind::Heli(_)) && pos.z > 3.0 {
                m.airborne_ticks += 1;
            }
            let riders: Vec<EntityId> = v.seats.iter().flatten().copied().collect();
            self.vehicles.insert(vid, v);

            if let Some(e) = self.entities.get_mut(&vid) {
                e.velocity = (pos - vt.position).scale(1.0 / dt.max(1e-4));
                e.transform.position = pos;
                e.transform.yaw_rad = yaw;
            }
            for r in riders {
                if let Some(e) = self.entities.get_mut(&r) {
                    e.metrics.distance_m += e.transform.position.distance(pos);
                    e.transform.position = pos;
                    e.velocity = (pos - vt.position).scale(1.0 / dt.max(1e-4));
                    if self.yaw_report == YawReport::Hull {
                        e.transform.yaw_rad = yaw;
                    }
                }
            }
        }
    }

    /// Whether a soldier in `flags` may stand at `p` (round NM-AAA-5 ceilings).
    fn ceiling_allows(&self, p: Vec3, flags: EntityStateFlags) -> bool {
        let posture = if flags.contains(EntityStateFlags::PRONE) {
            NavPosture::Prone
        } else if flags.contains(EntityStateFlags::CROUCHED) {
            NavPosture::Crouch
        } else {
            NavPosture::Stand
        };
        let rank = |n: NavPosture| match n {
            NavPosture::Stand => 0,
            NavPosture::Crouch => 1,
            NavPosture::Prone => 2,
        };
        self.ceilings
            .iter()
            .filter(|(a, _)| a.contains_point(p))
            .all(|(_, need)| rank(posture) >= rank(*need))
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
        let combat = self.combat;
        let body = self.body;

        // Decrement weapon cooldowns deterministically.
        for ent in self.entities.values_mut() {
            ent.fire_cooldown_ticks = ent.fire_cooldown_ticks.saturating_sub(1);
            if let Some(w) = ent.weapon.as_mut() {
                w.tick(dt);
            }
            ent.body.firing_left_s = (ent.body.firing_left_s - dt).max(0.0);
        }

        // 0. Vehicles: seats, hulls, riders (round NM-AAA-5; none in older scenarios).
        if !self.vehicles.is_empty() {
            self.step_vehicles(output);
        }

        // 1. Movement & orientation integration.
        let mut shooters: Vec<(EntityId, FactionId, Vec3, Vec3)> = Vec::new();
        let mut rounds: Vec<Round> = Vec::new();
        for cmd in &output.commands {
            let riding = self.riders.contains_key(&cmd.entity_id);
            let hull_yaw = riding && self.yaw_report == YawReport::Hull;
            let ceiling_ok = |s: &Self, p: Vec3, flags: EntityStateFlags| {
                s.ceilings.is_empty() || s.ceiling_allows(p, flags)
            };
            let Some(ent) = self.entities.get(&cmd.entity_id) else {
                continue;
            };
            let posture_flags = if body.is_some() {
                ent.flags
            } else {
                let mut f = EntityStateFlags::NONE;
                set_flag(
                    &mut f,
                    EntityStateFlags::CROUCHED,
                    cmd.actions.contains(ActionFlags::CROUCH),
                );
                set_flag(
                    &mut f,
                    EntityStateFlags::PRONE,
                    cmd.actions.contains(ActionFlags::PRONE),
                );
                f
            };
            let probe_from = ent.transform.position;
            let Some(ent) = self.entities.get_mut(&cmd.entity_id) else {
                continue;
            };
            if !ent.flags.contains(EntityStateFlags::ALIVE) {
                continue;
            }

            let dir = if riding {
                Vec3::ZERO
            } else {
                cmd.move_dir.normalize_or_zero()
            };
            let mut speed = cmd.desired_speed.clamp(0.0, 25.0);
            if let Some(bt) = body
                && ent.on_foot()
            {
                speed = speed.min(step_body(ent, cmd.actions, speed, dt, &bt));
            }
            let vel = dir.scale(speed);
            let proposed = ent.transform.position + vel.scale(dt);

            // Clamp to arena bounds.
            let mut clamped = Vec3::new(
                proposed.x.clamp(self.bounds.min.x, self.bounds.max.x),
                proposed.y.clamp(self.bounds.min.y, self.bounds.max.y),
                proposed.z.clamp(self.bounds.min.z, self.bounds.max.z),
            );

            // On a terrain, a foot entity stands on the ground: no ground or too tall a step refuses the move.
            let mut off_ground = false;
            if let Some(t) = self.terrain.as_deref()
                && ent.on_foot()
            {
                match t.ground_z(clamped.x, clamped.y) {
                    Some(z) if z - ent.transform.position.z <= t.max_step_m() => clamped.z = z,
                    _ => off_ground = true,
                }
            }

            // Simple movement obstacle rejection.
            let mut blocked = off_ground
                || self
                    .obstacles
                    .values()
                    .any(|(aabb, _, blocks_move)| *blocks_move && aabb.contains_point(clamped));
            if !blocked && !riding && !self.ceilings.is_empty() && clamped != probe_from {
                let probe = Vec3::new(clamped.x, clamped.y, clamped.z + 0.1);
                if !ceiling_ok(self, probe, posture_flags) {
                    blocked = true;
                    self.ceiling_stops += 1;
                }
            }
            let Some(ent) = self.entities.get_mut(&cmd.entity_id) else {
                continue;
            };

            if riding {
                // Carried by the hull (step_vehicles).
            } else if !blocked {
                ent.metrics.distance_m += ent.transform.position.distance(clamped);
                ent.transform.position = clamped;
                ent.velocity = vel;
            } else {
                ent.velocity = Vec3::ZERO;
            }

            let aim = cmd.aim_dir.normalize_or_zero();
            if aim.length_sq() > 1e-6 && !hull_yaw {
                ent.transform.yaw_rad = aim.y.det_atan2(aim.x);
            }
            let fire_dir = if aim.length_sq() > 1e-6 {
                aim
            } else {
                Vec3::new(
                    ent.transform.yaw_rad.det_cos(),
                    ent.transform.yaw_rad.det_sin(),
                    0.0,
                )
            };
            let wants_fire = (cmd.actions.0 & ActionFlags::FIRE_PRIMARY.0) != 0;

            match combat {
                CombatModel::Fixed => {
                    if wants_fire && ent.fire_cooldown_ticks == 0 {
                        ent.fire_cooldown_ticks = 8; // ~3.75 shots/sec at 30 Hz
                        ent.metrics.rounds_fired += 1;
                        shooters.push((ent.id, ent.faction, ent.transform.position, fire_dir));
                    }
                }
                CombatModel::Ballistic(tuning) => {
                    if let Some(round) =
                        ballistic_trigger(ent, cmd.actions, fire_dir, output.tick, &tuning)
                    {
                        if let Some(b) = body {
                            ent.body.firing_left_s = b.firing_flag_s;
                        }
                        rounds.push(round);
                    }
                }
            }
            if body.is_some() && ent.on_foot() {
                set_flag(
                    &mut ent.flags,
                    EntityStateFlags::FIRING,
                    ent.body.firing_left_s > 0.0,
                );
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
                // Check sight occlusion against arena obstacles (and the terrain, when there is one).
                if !self.line_clear(origin, cand.transform.position) {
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

            match best_target {
                Some((victim_id, _, impact_pos)) => {
                    self.damage(output.tick, victim_id, shooter_id, 20.0, impact_pos);
                }
                None => {
                    if let Some(s) = self.entities.get_mut(&shooter_id) {
                        s.metrics.misses += 1;
                    }
                }
            }
        }

        if let CombatModel::Ballistic(tuning) = combat {
            for round in rounds {
                self.resolve_round(output.tick, &round, &tuning);
            }
        }

        // 3. Counters (never part of the agents' input).
        for ent in self.entities.values_mut() {
            if ent.flags.contains(EntityStateFlags::ALIVE) {
                let m = &mut ent.metrics;
                m.ticks_alive += 1;
                m.ticks_crouched += u32::from(ent.flags.contains(EntityStateFlags::CROUCHED));
                m.ticks_prone += u32::from(ent.flags.contains(EntityStateFlags::PRONE));
                m.ticks_sprinting += u32::from(ent.flags.contains(EntityStateFlags::SPRINTING));
            }
        }
    }

    /// Applies one hit: health, the damage event, the counters and, at zero health, the kill.
    fn damage(
        &mut self,
        tick: Tick,
        victim_id: EntityId,
        shooter_id: EntityId,
        amount: f32,
        impact_pos: Vec3,
    ) {
        let shooter_faction = self.entities.get(&shooter_id).map(|s| s.faction);
        let Some(victim) = self.entities.get_mut(&victim_id) else {
            return;
        };
        victim.health = (victim.health - amount).max(0.0);
        victim.metrics.damage_taken += amount;
        let mut killed = None;
        if victim.health <= 0.0 {
            victim.flags = EntityStateFlags::NONE;
            victim.metrics.deaths += 1;
            killed = Some(victim.faction);
        }
        self.pending_events.push(WorldEvent::DamageTaken {
            victim: victim_id,
            attacker: Some(shooter_id),
            amount,
            impact_pos,
        });
        if let Some(s) = self.entities.get_mut(&shooter_id) {
            s.metrics.hits += 1;
            s.metrics.damage_dealt += amount;
            s.metrics.kills += u32::from(killed.is_some());
        }
        if let Some(victim_faction) = killed {
            self.kills.push(Kill {
                tick,
                victim: victim_id,
                victim_faction,
                attacker: Some(shooter_id),
                attacker_faction: shooter_faction,
            });
        }
    }

    /// The ballistic model: the round hits the first enemy body it passes through on a clear line, or cracks past
    /// the first enemy it misses closely (or is stopped by cover in front of).
    fn resolve_round(&mut self, tick: Tick, round: &Round, tuning: &CombatTuning) {
        self.pending_events.push(WorldEvent::SoundEmitted {
            source: Some(round.shooter),
            position: round.muzzle,
            loudness: tuning.report_loudness,
        });
        let mut candidates: Vec<(f32, EntityId, Vec3, usize)> = self
            .entities
            .values()
            .filter(|c| {
                c.id != round.shooter
                    && c.faction != round.faction
                    && c.flags.contains(EntityStateFlags::ALIVE)
            })
            .map(|c| {
                (
                    c.transform.position.distance(round.muzzle),
                    c.id,
                    c.transform.position,
                    c.stance_index(),
                )
            })
            .filter(|(d, ..)| *d <= round.spec.max_range_m)
            .collect();
        // Nearest first; ties by id (the map's order, kept by the stable sort).
        candidates.sort_by(|a, b| a.0.total_cmp(&b.0));

        let mut crack: Option<(EntityId, Vec3)> = None;
        for (dist, id, feet, posture) in candidates {
            let Some((lateral, height, t)) = body_plane_crossing(round.muzzle, round.dir, feet)
            else {
                continue;
            };
            let p = round.muzzle + round.dir.scale(t);
            let body_h = BODY_HEIGHT_M[posture];
            let through_body =
                lateral.abs() <= BODY_HALF_WIDTH_M && (0.0..=body_h).contains(&height);
            if through_body {
                if self.line_clear(round.muzzle, p) {
                    let amount = round.spec.damage_at(dist);
                    self.damage(tick, id, round.shooter, amount, p);
                    return;
                }
                // Stopped by cover in front of the body: a near miss for the one behind it.
                crack.get_or_insert((id, p));
                break;
            }
            let off_h = if height < 0.0 {
                -height
            } else {
                (height - body_h).max(0.0)
            };
            let off_w = (lateral.abs() - BODY_HALF_WIDTH_M).max(0.0);
            if (off_w * off_w + off_h * off_h).sqrt() <= tuning.crack_m {
                crack.get_or_insert((id, p));
            }
        }
        if let Some(s) = self.entities.get_mut(&round.shooter) {
            s.metrics.misses += 1;
        }
        if let Some((id, at)) = crack {
            if let Some(e) = self.entities.get_mut(&id) {
                e.metrics.near_misses += 1;
            }
            self.pending_events.push(WorldEvent::SoundEmitted {
                source: Some(round.shooter),
                position: at,
                loudness: tuning.crack_loudness,
            });
        }
    }
}

/// Sets or clears `flag` in `flags`.
fn set_flag(flags: &mut EntityStateFlags, flag: EntityStateFlags, on: bool) {
    if on {
        flags.0 |= flag.0;
    } else {
        flags.0 &= !flag.0;
    }
}

/// The ballistic model's trigger for one command: a reload on `RELOAD`, and a round (with its spread) when the input
/// fires and the weapon is ready.
fn ballistic_trigger(
    ent: &mut SimEntity,
    actions: ActionFlags,
    aim: Vec3,
    tick: Tick,
    tuning: &CombatTuning,
) -> Option<Round> {
    let posture = ent.stance_index();
    let moving = ent.velocity.length() > tuning.moving_speed;
    let w = ent
        .weapon
        .get_or_insert_with(|| WeaponState::new(tuning.default_weapon));
    let reloading = w.reload_left_s > 0.0;
    if actions.contains(ActionFlags::RELOAD) {
        w.start_reload();
    }
    if !(actions.contains(ActionFlags::FIRE_PRIMARY) && w.ready()) {
        ent.metrics.reloads += u32::from(!reloading && w.reload_left_s > 0.0);
        return None;
    }
    // The bloom before this round's own.
    let bloom = w.bloom_deg;
    w.spend();
    let spec = w.spec;
    let base = if actions.contains(ActionFlags::ZOOM) {
        spec.zoom_spread_deg
    } else {
        spec.hip_spread_deg
    };
    let stance_scale = match posture {
        2 => tuning.prone_spread_scale,
        1 => tuning.crouch_spread_scale,
        _ => 1.0,
    };
    let spread_deg = base * stance_scale + if moving { spec.move_spread_deg } else { 0.0 } + bloom;
    let dir = spread_round(aim, spread_deg, tuning.seed, tick, ent.id, w.fired);
    ent.metrics.reloads += u32::from(w.reload_left_s > 0.0);
    ent.metrics.rounds_fired += 1;
    Some(Round {
        shooter: ent.id,
        faction: ent.faction,
        muzzle: ent.transform.position + Vec3::new(0.0, 0.0, MUZZLE_HEIGHT_M[posture]),
        dir,
        spec,
    })
}

/// One tick of stance and sprint kinematics for an entity on foot: follows the inputs after their transition time,
/// shows the stance reached in the flags, and returns the speed cap.
fn step_body(
    ent: &mut SimEntity,
    actions: ActionFlags,
    speed: f32,
    dt: f32,
    t: &BodyTuning,
) -> f32 {
    let want = if actions.contains(ActionFlags::PRONE) {
        Stance::Prone
    } else if actions.contains(ActionFlags::CROUCH) {
        Stance::Crouch
    } else {
        Stance::Stand
    };
    let b = &mut ent.body;
    if want != b.target {
        b.target = want;
        b.transition_left_s = b.stance.transition_s(want, t);
    }
    if b.stance != b.target {
        b.transition_left_s -= dt;
        // A tolerance for the fixed step's rounding (1 s is 30 steps of 1/30 s).
        if b.transition_left_s <= 1e-4 {
            b.transition_left_s = 0.0;
            b.stance = b.target;
            ent.metrics.stance_changes += 1;
        }
    }
    let can_sprint = b.stance == Stance::Stand && b.target == Stance::Stand && speed > 0.5;
    if actions.contains(ActionFlags::SPRINT) && can_sprint {
        b.sprint_held_s += dt;
    } else {
        b.sprint_held_s = 0.0;
    }
    let sprinting = b.sprint_held_s >= t.sprint_start_s;
    let cap_of = |s: Stance| match s {
        Stance::Stand => t.walk_speed,
        Stance::Crouch => t.crouch_speed,
        Stance::Prone => t.prone_speed,
    };
    let stance = b.stance;
    let cap = if sprinting {
        t.sprint_speed
    } else {
        cap_of(stance).min(cap_of(b.target))
    };
    set_flag(
        &mut ent.flags,
        EntityStateFlags::CROUCHED,
        stance == Stance::Crouch,
    );
    set_flag(
        &mut ent.flags,
        EntityStateFlags::PRONE,
        stance == Stance::Prone,
    );
    set_flag(&mut ent.flags, EntityStateFlags::SPRINTING, sprinting);
    cap
}

/// `aim` thrown off by a random deviation inside the spread cone (uniform over its disc), from the seeded stream.
fn spread_round(
    aim: Vec3,
    spread_deg: f32,
    seed: u64,
    tick: Tick,
    shooter: EntityId,
    key: u64,
) -> Vec3 {
    let h = mix64(
        seed ^ tick.0.wrapping_mul(0xD1B5_4A32_D192_ED03)
            ^ (u64::from(shooter.index()) << 40)
            ^ key.wrapping_mul(0x8CB9_2BA7_2F3D_8DD7),
    );
    let u = unit_f32(h);
    let v = unit_f32(mix64(h));
    let r = spread_deg.max(0.0) * (core::f32::consts::PI / 180.0) * u.sqrt();
    let (s, c) = (v * core::f32::consts::TAU).det_sin_cos();
    deviate(aim, r * c, r * s)
}
