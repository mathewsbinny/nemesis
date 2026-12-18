//! `nemesis-ffi`: Versioned `extern "C"` ABI boundary for Nemesis.
//!
//! All `unsafe` code in the Nemesis workspace is strictly isolated to this crate and documented
//! with `// SAFETY:` invariants. Host engines exchange batched `#[repr(C)]` POD arrays in a single
//! `nemesis_world_step` call per tick rather than chatty per-entity virtual callbacks.

use core::slice;

use nemesis_ai::{
    ChargeState, ObjectiveState, SensorConfig, SkillTier, TacticalAgentManager, TeamScore,
    TelemetryMask, ZoneObjective,
};
use nemesis_core::{NemesisRuntime, RuntimeConfig, WorkBudget};
use nemesis_nav::{PolyFlags, PolyId};
use nemesis_proto::{
    Aabb, AgentCommand, CURRENT_PROTOCOL_VERSION, CommandNodeId, EntityId, EntitySpawn,
    EntityStateFlags, EntityUpdate, FactionId, HostCapabilities, LocomotionDomain, ObstacleDelta,
    ObstacleId, ProtocolVersion, SeatCommand, Tick, Transform, Vec3, WorldEvent, WorldSeed,
    WorldStepInput, ZoneId,
};

/// Current C ABI major/minor version (packed as `(major << 16) | minor`).
pub const NEMESIS_ABI_VERSION: u32 =
    ((CURRENT_PROTOCOL_VERSION.major as u32) << 16) | (CURRENT_PROTOCOL_VERSION.minor as u32);

/// Status code returned by C ABI functions.
#[repr(i32)]
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub enum NemesisStatus {
    Ok = 0,
    NullPointer = -1,
    IncompatibleAbiVersion = -2,
    InvalidStructSize = -3,
    InvalidArgument = -4,
}

/// 3D vector in canonical right-handed Z-up metric coordinates.
#[repr(C)]
#[derive(Copy, Clone, Default, PartialEq, Debug)]
pub struct NemesisVec3 {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

impl From<NemesisVec3> for Vec3 {
    fn from(v: NemesisVec3) -> Self {
        Self::new(v.x, v.y, v.z)
    }
}

impl From<Vec3> for NemesisVec3 {
    fn from(v: Vec3) -> Self {
        Self {
            x: v.x,
            y: v.y,
            z: v.z,
        }
    }
}

/// World creation configuration passed across the C ABI.
#[repr(C)]
#[derive(Copy, Clone, Debug)]
pub struct NemesisWorldConfig {
    /// Must equal `nemesis_abi_version()`.
    pub abi_version: u32,
    /// Must equal `sizeof(NemesisWorldConfig)` to guard against header/binary mismatch.
    pub struct_size: u32,
    pub seed: u64,
    pub bounds_min: NemesisVec3,
    pub bounds_max: NemesisVec3,
    pub nav_cell_size: f32,
    pub agent_radius: f32,
    pub plane_z: f32,
    pub replan_budget_per_tick: u32,
    pub provides_spatial_proxy: u8,
    pub supports_dynamic_obstacles: u8,
    pub record_replay: u8,
    pub _reserved: u8,
}

/// Entity spawn record passed in `NemesisStepInput`.
#[repr(C)]
#[derive(Copy, Clone, Debug)]
pub struct NemesisEntitySpawn {
    pub entity_id_raw: u64,
    pub faction_id: u16,
    pub locomotion_domain: u8,
    pub autonomous: u8,
    pub position: NemesisVec3,
    pub yaw_rad: f32,
    pub pitch_rad: f32,
    pub velocity: NemesisVec3,
    pub health: f32,
    pub max_health: f32,
    pub flags: u32,
}

/// Entity incremental update record passed in `NemesisStepInput`.
#[repr(C)]
#[derive(Copy, Clone, Debug)]
pub struct NemesisEntityUpdate {
    pub entity_id_raw: u64,
    pub position: NemesisVec3,
    pub yaw_rad: f32,
    pub pitch_rad: f32,
    pub velocity: NemesisVec3,
    pub health: f32,
    pub flags: u32,
    /// The entity's side now (protocol 0.5); read when `identity_flags` bit 0 is set.
    pub faction_id: u16,
    /// The entity's `LocomotionDomain` now (protocol 0.5); read when `identity_flags` bit 1 is set.
    pub locomotion_domain: u8,
    /// Bit 0: `faction_id` is set; bit 1: `locomotion_domain` is set. `0` keeps both as they were.
    pub identity_flags: u8,
}

/// Static or dynamic obstacle mutation record.
#[repr(C)]
#[derive(Copy, Clone, Debug)]
pub struct NemesisObstacleDelta {
    pub obstacle_id: u32,
    /// `0` = Upsert, `1` = Remove.
    pub op: u8,
    pub blocks_sight: u8,
    pub blocks_movement: u8,
    pub _reserved: u8,
    pub bounds_min: NemesisVec3,
    pub bounds_max: NemesisVec3,
}

/// Discrete world event passed across the C ABI.
#[repr(C)]
#[derive(Copy, Clone, Debug)]
pub struct NemesisWorldEvent {
    /// `0` = DamageTaken, `1` = SoundEmitted, `2` = ZoneControlChanged.
    pub kind: u8,
    pub has_secondary_id: u8,
    pub faction_id: u16,
    pub zone_id: u32,
    pub primary_entity_raw: u64,
    pub secondary_entity_raw: u64,
    pub position: NemesisVec3,
    pub value: f32,
}

/// Batched host -> Nemesis input for a single tick.
#[repr(C)]
#[derive(Copy, Clone, Debug)]
pub struct NemesisStepInput {
    pub struct_size: u32,
    pub _pad: u32,
    pub tick: u64,
    pub dt_seconds: f32,
    pub spawns_len: u32,
    pub spawns: *const NemesisEntitySpawn,
    pub updates_len: u32,
    pub _pad2: u32,
    pub updates: *const NemesisEntityUpdate,
    pub despawns_len: u32,
    pub _pad3: u32,
    pub despawns: *const u64,
    pub obstacle_deltas_len: u32,
    pub _pad4: u32,
    pub obstacle_deltas: *const NemesisObstacleDelta,
    pub events_len: u32,
    pub _pad5: u32,
    pub events: *const NemesisWorldEvent,
}

/// Orthogonal motor, intent, vehicle, seat, and slot command emitted in `NemesisStepOutput`.
#[repr(C)]
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct NemesisAgentCommand {
    pub agent_id_raw: u64,
    pub entity_id_raw: u64,
    pub move_dir: NemesisVec3,
    pub desired_speed: f32,
    pub aim_dir: NemesisVec3,
    pub action_flags: u32,
    /// `HighLevelIntent` discriminant (`0=Idle .. 9=SupportAlly`).
    pub intent: u8,
    /// `0=None, 1=Mount, 2=Dismount`.
    pub seat_op: u8,
    pub preferred_seat: u8,
    /// Equipment slot index (`0xFF` = keep current slot).
    pub desired_slot: u8,
    pub intent_target_pos: NemesisVec3,
    pub intent_target_entity_raw: u64,
    pub seat_vehicle_entity_raw: u64,
    pub vehicle_throttle: f32,
    pub vehicle_steer: f32,
    pub vehicle_brake: f32,
    pub vehicle_pitch: f32,
    pub vehicle_roll: f32,
    pub vehicle_yaw_rate: f32,
    pub vehicle_collective: f32,
    pub _pad: u32,
}

impl From<&AgentCommand> for NemesisAgentCommand {
    fn from(c: &AgentCommand) -> Self {
        let (seat_op, preferred_seat, seat_vehicle_entity_raw) = match c.seat_command {
            SeatCommand::None => (0, 0, 0),
            SeatCommand::Mount {
                vehicle_entity,
                preferred_seat,
            } => (1, preferred_seat, vehicle_entity.to_raw()),
            SeatCommand::Dismount => (2, 0, 0),
        };
        Self {
            agent_id_raw: c.agent_id.to_raw(),
            entity_id_raw: c.entity_id.to_raw(),
            move_dir: c.move_dir.into(),
            desired_speed: c.desired_speed,
            aim_dir: c.aim_dir.into(),
            action_flags: c.actions.0,
            intent: c.intent as u8,
            seat_op,
            preferred_seat,
            desired_slot: c.desired_slot.unwrap_or(0xFF),
            intent_target_pos: c.intent_target_pos.into(),
            intent_target_entity_raw: c.intent_target_entity.map_or(0, EntityId::to_raw),
            seat_vehicle_entity_raw,
            vehicle_throttle: c.vehicle_controls.throttle,
            vehicle_steer: c.vehicle_controls.steer,
            vehicle_brake: c.vehicle_controls.brake,
            vehicle_pitch: c.vehicle_controls.pitch,
            vehicle_roll: c.vehicle_controls.roll,
            vehicle_yaw_rate: c.vehicle_controls.yaw_rate,
            vehicle_collective: c.vehicle_controls.collective,
            _pad: 0,
        }
    }
}

/// Batched Nemesis -> host output view (buffer owned by `NemesisWorld`, valid until next step/destroy).
#[repr(C)]
#[derive(Copy, Clone, Debug)]
pub struct NemesisStepOutput {
    pub tick: u64,
    pub state_hash: u64,
    pub commands: *const NemesisAgentCommand,
    pub commands_len: u32,
    pub _pad: u32,
}

/// 3D debug line primitive for live in-engine playtest visualization.
#[repr(C)]
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct NemesisDebugLine {
    pub start: NemesisVec3,
    pub end: NemesisVec3,
    pub color_rgba: u32,
}

/// 3D debug sphere primitive for live in-engine playtest visualization.
#[repr(C)]
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct NemesisDebugSphere {
    pub center: NemesisVec3,
    pub radius: f32,
    pub color_rgba: u32,
}

/// Opaque handle owning a `NemesisRuntime` + `TacticalAgentManager` + reusable FFI output buffers.
#[derive(Debug)]
pub struct NemesisWorld {
    runtime: NemesisRuntime,
    manager: TacticalAgentManager,
    last_commands: Vec<NemesisAgentCommand>,
    last_export_buf: Vec<u8>,
    last_debug_lines: Vec<NemesisDebugLine>,
    last_debug_spheres: Vec<NemesisDebugSphere>,
}

/// Returns the packed C ABI version `(major << 16) | minor`.
#[unsafe(no_mangle)]
pub extern "C" fn nemesis_abi_version() -> u32 {
    NEMESIS_ABI_VERSION
}

/// Creates a new opaque `NemesisWorld` instance.
///
/// # Safety
/// `config` must be a valid non-null pointer to an initialized `NemesisWorldConfig`, and
/// `out_world` must be a valid non-null writable pointer.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nemesis_world_create(
    config: *const NemesisWorldConfig,
    out_world: *mut *mut NemesisWorld,
) -> NemesisStatus {
    if config.is_null() || out_world.is_null() {
        return NemesisStatus::NullPointer;
    }
    // SAFETY: Caller guarantees `config` is non-null and properly aligned/initialized.
    let cfg = unsafe { &*config };

    if cfg.abi_version != NEMESIS_ABI_VERSION {
        return NemesisStatus::IncompatibleAbiVersion;
    }
    if cfg.struct_size as usize != core::mem::size_of::<NemesisWorldConfig>() {
        return NemesisStatus::InvalidStructSize;
    }
    if cfg.nav_cell_size <= 0.0 || cfg.replan_budget_per_tick == 0 {
        return NemesisStatus::InvalidArgument;
    }

    let capabilities = HostCapabilities {
        protocol_version: ProtocolVersion {
            major: (cfg.abi_version >> 16) as u16,
            minor: (cfg.abi_version & 0xFFFF) as u16,
        },
        provides_spatial_proxy: cfg.provides_spatial_proxy != 0,
        supports_host_raycasts: false,
        supports_dynamic_obstacles: cfg.supports_dynamic_obstacles != 0,
        supports_vehicles: false,
    };

    let runtime = NemesisRuntime::new(RuntimeConfig {
        seed: WorldSeed(cfg.seed),
        capabilities,
        replan_budget: WorkBudget {
            max_items_per_tick: cfg.replan_budget_per_tick as usize,
        },
        record_replay: cfg.record_replay != 0,
    });

    let bounds = Aabb::new(cfg.bounds_min.into(), cfg.bounds_max.into());
    let manager = TacticalAgentManager::new(
        bounds,
        cfg.nav_cell_size,
        cfg.agent_radius.max(0.1),
        cfg.plane_z,
        SensorConfig::default(),
        TelemetryMask::NONE,
    );

    let boxed = Box::new(NemesisWorld {
        runtime,
        manager,
        last_commands: Vec::new(),
        last_export_buf: Vec::new(),
        last_debug_lines: Vec::new(),
        last_debug_spheres: Vec::new(),
    });
    // SAFETY: Caller guarantees `out_world` is non-null and writable.
    unsafe {
        *out_world = Box::into_raw(boxed);
    }
    NemesisStatus::Ok
}

/// Destroys a `NemesisWorld` previously created by `nemesis_world_create`.
/// Passing null is a safe no-op.
///
/// # Safety
/// `world` must be null or a pointer previously returned by `nemesis_world_create` and not yet freed.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nemesis_world_destroy(world: *mut NemesisWorld) {
    if !world.is_null() {
        // SAFETY: `world` was allocated via `Box::into_raw` in `nemesis_world_create`.
        drop(unsafe { Box::from_raw(world) });
    }
}

/// Assigns a navigation objective to an agent index inside `world`.
///
/// # Safety
/// `world` must be a valid non-null pointer returned by `nemesis_world_create`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nemesis_world_set_objective(
    world: *mut NemesisWorld,
    agent_index: u32,
    objective: NemesisVec3,
) -> NemesisStatus {
    if world.is_null() {
        return NemesisStatus::NullPointer;
    }
    // SAFETY: Caller guarantees `world` is valid and exclusively borrowed for this call.
    let w = unsafe { &mut *world };
    w.manager.set_objective(agent_index, objective.into());
    NemesisStatus::Ok
}

/// Assigns a skill tier (`0=Recruit, 1=Regular, 2=Veteran, 3=Elite`) to an agent index.
///
/// # Safety
/// `world` must be a valid non-null pointer returned by `nemesis_world_create`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nemesis_world_set_skill_tier(
    world: *mut NemesisWorld,
    agent_index: u32,
    skill_tier: u8,
) -> NemesisStatus {
    if world.is_null() {
        return NemesisStatus::NullPointer;
    }
    let Some(tier) = SkillTier::from_u8(skill_tier) else {
        return NemesisStatus::InvalidArgument;
    };
    // SAFETY: Caller guarantees `world` is valid and exclusively borrowed.
    let w = unsafe { &mut *world };
    w.manager.set_skill_tier(agent_index, tier);
    NemesisStatus::Ok
}

/// Creates a squad-level `CommandNode` for `faction_id` and writes its raw handle to `out_squad_id`.
///
/// # Safety
/// `world` and `out_squad_id` must be valid non-null pointers.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nemesis_world_create_squad(
    world: *mut NemesisWorld,
    faction_id: u16,
    out_squad_id: *mut u64,
) -> NemesisStatus {
    if world.is_null() || out_squad_id.is_null() {
        return NemesisStatus::NullPointer;
    }
    // SAFETY: Caller guarantees valid pointers.
    let w = unsafe { &mut *world };
    let squad = w.manager.create_squad(FactionId(faction_id));
    // SAFETY: Caller guarantees `out_squad_id` is non-null and writable.
    unsafe {
        *out_squad_id = squad.to_raw();
    }
    NemesisStatus::Ok
}

/// Assigns an agent (by `agent_index`) to a squad `CommandNode` created by `nemesis_world_create_squad`.
///
/// # Safety
/// `world` must be a valid non-null pointer returned by `nemesis_world_create`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nemesis_world_assign_squad(
    world: *mut NemesisWorld,
    agent_index: u32,
    squad_id_raw: u64,
) -> NemesisStatus {
    if world.is_null() {
        return NemesisStatus::NullPointer;
    }
    // SAFETY: Caller guarantees `world` is valid and exclusively borrowed.
    let w = unsafe { &mut *world };
    w.manager
        .assign_agent_to_squad(agent_index, CommandNodeId::from_raw(squad_id_raw));
    NemesisStatus::Ok
}

/// Creates a theatre-level Strategic Commander `CommandNode` for `faction_id`.
///
/// # Safety
/// `world` and `out_commander_id` must be valid non-null pointers.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nemesis_world_create_commander(
    world: *mut NemesisWorld,
    faction_id: u16,
    out_commander_id: *mut u64,
) -> NemesisStatus {
    if world.is_null() || out_commander_id.is_null() {
        return NemesisStatus::NullPointer;
    }
    // SAFETY: Caller guarantees valid non-null pointers.
    let w = unsafe { &mut *world };
    let id = w.manager.create_commander(FactionId(faction_id));
    // SAFETY: Caller guarantees writable pointer.
    unsafe {
        *out_commander_id = id.to_raw();
    }
    NemesisStatus::Ok
}

/// Creates a Platoon `CommandNode`, optionally parented to `parent_commander_id` (pass `u64::MAX` for none).
///
/// # Safety
/// `world` and `out_platoon_id` must be valid non-null pointers.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nemesis_world_create_platoon(
    world: *mut NemesisWorld,
    faction_id: u16,
    parent_commander_id: u64,
    out_platoon_id: *mut u64,
) -> NemesisStatus {
    if world.is_null() || out_platoon_id.is_null() {
        return NemesisStatus::NullPointer;
    }
    // SAFETY: Caller guarantees valid non-null pointers.
    let w = unsafe { &mut *world };
    let parent =
        (parent_commander_id != u64::MAX).then(|| CommandNodeId::from_raw(parent_commander_id));
    let id = w.manager.create_platoon(FactionId(faction_id), parent);
    // SAFETY: Caller guarantees writable pointer.
    unsafe {
        *out_platoon_id = id.to_raw();
    }
    NemesisStatus::Ok
}

/// Creates a Squad `CommandNode` parented under `parent_id` (pass `u64::MAX` for standalone).
///
/// # Safety
/// `world` and `out_squad_id` must be valid non-null pointers.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nemesis_world_create_squad_under(
    world: *mut NemesisWorld,
    faction_id: u16,
    parent_id: u64,
    out_squad_id: *mut u64,
) -> NemesisStatus {
    if world.is_null() || out_squad_id.is_null() {
        return NemesisStatus::NullPointer;
    }
    // SAFETY: Caller guarantees valid non-null pointers.
    let w = unsafe { &mut *world };
    let parent = (parent_id != u64::MAX).then(|| CommandNodeId::from_raw(parent_id));
    let id = w.manager.create_squad_under(FactionId(faction_id), parent);
    // SAFETY: Caller guarantees writable pointer.
    unsafe {
        *out_squad_id = id.to_raw();
    }
    NemesisStatus::Ok
}

/// Inserts or updates a strategic `ZoneObjective` tracked by theatre commanders.
///
/// # Safety
/// `world` must be a valid non-null pointer.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nemesis_world_upsert_zone(
    world: *mut NemesisWorld,
    zone_id: u32,
    position: NemesisVec3,
    has_owner: u8,
    owner_faction: u16,
    strategic_value: f32,
    contested: u8,
) -> NemesisStatus {
    if world.is_null() {
        return NemesisStatus::NullPointer;
    }
    // SAFETY: Caller guarantees valid non-null pointer.
    let w = unsafe { &mut *world };
    w.manager.upsert_zone_objective(ZoneObjective {
        zone_id: ZoneId(zone_id),
        position: position.into(),
        owner: (has_owner != 0).then_some(FactionId(owner_faction)),
        strategic_value,
        contested: contested != 0,
    });
    NemesisStatus::Ok
}

/// Reports one team's score for the commander's mode state (round BOT-35). Negative values mean unknown or not
/// used by the mode. Everything here is shown to every player (scoreboard, HUD).
///
/// # Safety
/// `world` must be a valid non-null pointer.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nemesis_world_set_team_score(
    world: *mut NemesisWorld,
    faction_id: u16,
    tickets: i32,
    tickets_max: i32,
    flags_held: i32,
) -> NemesisStatus {
    if world.is_null() {
        return NemesisStatus::NullPointer;
    }
    // SAFETY: Caller guarantees valid non-null pointer.
    let w = unsafe { &mut *world };
    let known = |v: i32| u32::try_from(v).ok();
    w.manager.mode_state_mut().set_team(TeamScore {
        team: FactionId(faction_id),
        tickets: known(tickets),
        tickets_max: known(tickets_max),
        flags_held: known(flags_held),
        ..TeamScore::default()
    });
    NemesisStatus::Ok
}

/// Reports the round's time left in seconds (negative: no clock) and the attackers' objectives left in the
/// match (negative: unknown; 1 = the last objective) for the commander's mode state (round BOT-35).
///
/// # Safety
/// `world` must be a valid non-null pointer.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nemesis_world_set_round_state(
    world: *mut NemesisWorld,
    time_left_s: f32,
    objectives_remaining: i32,
) -> NemesisStatus {
    if world.is_null() {
        return NemesisStatus::NullPointer;
    }
    // SAFETY: Caller guarantees valid non-null pointer.
    let w = unsafe { &mut *world };
    let m = w.manager.mode_state_mut();
    m.time_left_s = (time_left_s >= 0.0 && time_left_s.is_finite()).then_some(time_left_s);
    m.objectives_remaining = u32::try_from(objectives_remaining).ok();
    NemesisStatus::Ok
}

/// Reports one objective's charge for the commander's mode state (round BOT-35): `0` none, `1` armed,
/// `2` destroyed. Anything else is `InvalidArgument`.
///
/// # Safety
/// `world` must be a valid non-null pointer.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nemesis_world_set_objective_charge(
    world: *mut NemesisWorld,
    zone_id: u32,
    charge: u8,
) -> NemesisStatus {
    if world.is_null() {
        return NemesisStatus::NullPointer;
    }
    let charge = match charge {
        0 => ChargeState::None,
        1 => ChargeState::Armed,
        2 => ChargeState::Destroyed,
        _ => return NemesisStatus::InvalidArgument,
    };
    // SAFETY: Caller guarantees valid non-null pointer.
    let w = unsafe { &mut *world };
    w.manager.mode_state_mut().set_objective(ObjectiveState {
        zone: ZoneId(zone_id),
        charge,
    });
    NemesisStatus::Ok
}

/// Names the game mode for the commander's mode state (round BOT-35): `name_len` bytes of UTF-8 (invalid
/// UTF-8 is `InvalidArgument`).
///
/// # Safety
/// `world` must be non-null; `name` must point to `name_len` readable bytes (it may be null when `name_len` is 0).
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nemesis_world_set_mode_name(
    world: *mut NemesisWorld,
    name: *const u8,
    name_len: u32,
) -> NemesisStatus {
    if world.is_null() || (name.is_null() && name_len > 0) {
        return NemesisStatus::NullPointer;
    }
    let bytes: &[u8] = if name_len == 0 {
        &[]
    } else {
        // SAFETY: Caller guarantees `name` points to `name_len` readable bytes.
        unsafe { slice::from_raw_parts(name, name_len as usize) }
    };
    let Ok(text) = core::str::from_utf8(bytes) else {
        return NemesisStatus::InvalidArgument;
    };
    // SAFETY: Caller guarantees valid non-null pointer.
    let w = unsafe { &mut *world };
    w.manager.mode_state_mut().mode = text.to_owned();
    NemesisStatus::Ok
}

/// Drops the whole mode state: the commander plans without mode input again (the default).
///
/// # Safety
/// `world` must be a valid non-null pointer.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nemesis_world_clear_mode_state(world: *mut NemesisWorld) -> NemesisStatus {
    if world.is_null() {
        return NemesisStatus::NullPointer;
    }
    // SAFETY: Caller guarantees valid non-null pointer.
    let w = unsafe { &mut *world };
    w.manager.set_mode_state(None);
    NemesisStatus::Ok
}

/// Uploads a convex 3D polygon to the world's `NavMesh` (activates 3D NavMesh navigation).
///
/// # Safety
/// `world` must be non-null; `vertices` must point to `vertices_len` (>= 3) initialized `NemesisVec3`s.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nemesis_world_navmesh_add_poly(
    world: *mut NemesisWorld,
    poly_id: u32,
    vertices: *const NemesisVec3,
    vertices_len: u32,
    flags: u32,
) -> NemesisStatus {
    if world.is_null() || vertices.is_null() {
        return NemesisStatus::NullPointer;
    }
    if vertices_len < 3 {
        return NemesisStatus::InvalidArgument;
    }
    // SAFETY: Caller guarantees valid pointers and vertex count.
    let w = unsafe { &mut *world };
    let verts: Vec<Vec3> = unsafe { slice::from_raw_parts(vertices, vertices_len as usize) }
        .iter()
        .map(|&v| v.into())
        .collect();
    w.manager
        .navmesh_or_create_mut()
        .add_polygon(PolyId(poly_id), verts, PolyFlags(flags));
    NemesisStatus::Ok
}

/// Connects two 3D `NavMesh` polygons across a shared portal midpoint.
///
/// # Safety
/// `world` must be a valid non-null pointer.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nemesis_world_navmesh_connect(
    world: *mut NemesisWorld,
    poly_a: u32,
    poly_b: u32,
    portal_midpoint: NemesisVec3,
    cost_multiplier: f32,
) -> NemesisStatus {
    if world.is_null() {
        return NemesisStatus::NullPointer;
    }
    // SAFETY: Caller guarantees valid non-null pointer.
    let w = unsafe { &mut *world };
    w.manager.navmesh_or_create_mut().connect_portals(
        PolyId(poly_a),
        PolyId(poly_b),
        portal_midpoint.into(),
        cost_multiplier,
    );
    NemesisStatus::Ok
}

/// Updates traversal flags on a 3D `NavMesh` polygon (e.g., disabling a destroyed bridge).
///
/// # Safety
/// `world` must be a valid non-null pointer.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nemesis_world_navmesh_set_flags(
    world: *mut NemesisWorld,
    poly_id: u32,
    flags: u32,
) -> NemesisStatus {
    if world.is_null() {
        return NemesisStatus::NullPointer;
    }
    // SAFETY: Caller guarantees valid non-null pointer.
    let w = unsafe { &mut *world };
    w.manager
        .navmesh_or_create_mut()
        .set_polygon_flags(PolyId(poly_id), PolyFlags(flags));
    NemesisStatus::Ok
}

/// Enables or disables live debug draw generation for in-engine playtest overlays.
///
/// # Safety
/// `world` must be a valid non-null pointer.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nemesis_world_set_debug_draw(
    world: *mut NemesisWorld,
    enabled: u8,
) -> NemesisStatus {
    if world.is_null() {
        return NemesisStatus::NullPointer;
    }
    // SAFETY: Caller guarantees valid non-null pointer.
    let w = unsafe { &mut *world };
    w.manager.set_debug_draw_enabled(enabled != 0);
    NemesisStatus::Ok
}

/// Retrieves the debug draw lines and spheres emitted during the most recent `nemesis_world_step`.
///
/// # Safety
/// All output pointers must be valid non-null writable pointers.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nemesis_world_get_debug_draw(
    world: *mut NemesisWorld,
    out_lines: *mut *const NemesisDebugLine,
    out_lines_len: *mut u32,
    out_spheres: *mut *const NemesisDebugSphere,
    out_spheres_len: *mut u32,
) -> NemesisStatus {
    if world.is_null()
        || out_lines.is_null()
        || out_lines_len.is_null()
        || out_spheres.is_null()
        || out_spheres_len.is_null()
    {
        return NemesisStatus::NullPointer;
    }
    // SAFETY: Caller guarantees valid non-null pointers.
    let w = unsafe { &mut *world };
    w.last_debug_lines.clear();
    w.last_debug_lines.extend(
        w.manager
            .debug_draw()
            .lines
            .iter()
            .map(|l| NemesisDebugLine {
                start: l.start.into(),
                end: l.end.into(),
                color_rgba: l.color_rgba,
            }),
    );
    w.last_debug_spheres.clear();
    w.last_debug_spheres
        .extend(
            w.manager
                .debug_draw()
                .spheres
                .iter()
                .map(|s| NemesisDebugSphere {
                    center: s.center.into(),
                    radius: s.radius,
                    color_rgba: s.color_rgba,
                }),
        );
    // SAFETY: Caller guarantees writable output pointers.
    unsafe {
        *out_lines = w.last_debug_lines.as_ptr();
        *out_lines_len = w.last_debug_lines.len() as u32;
        *out_spheres = w.last_debug_spheres.as_ptr();
        *out_spheres_len = w.last_debug_spheres.len() as u32;
    }
    NemesisStatus::Ok
}

/// Exports learned `TacticalMemory` for `faction_id` into an internal buffer owned by `world`.
/// Pointer remains valid until the next export or `nemesis_world_destroy`.
///
/// # Safety
/// `world`, `out_ptr`, and `out_len` must be valid non-null pointers.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nemesis_world_export_memory(
    world: *mut NemesisWorld,
    faction_id: u16,
    out_ptr: *mut *const u8,
    out_len: *mut u32,
) -> NemesisStatus {
    if world.is_null() || out_ptr.is_null() || out_len.is_null() {
        return NemesisStatus::NullPointer;
    }
    // SAFETY: Caller guarantees valid non-null pointers.
    let w = unsafe { &mut *world };
    w.last_export_buf.clear();
    if let Some(bytes) = w.manager.export_tactical_memory(FactionId(faction_id)) {
        w.last_export_buf = bytes;
    }
    // SAFETY: Caller guarantees `out_ptr` and `out_len` are writable.
    unsafe {
        *out_ptr = w.last_export_buf.as_ptr();
        *out_len = w.last_export_buf.len() as u32;
    }
    NemesisStatus::Ok
}

/// Imports persisted `TacticalMemory` bytes for `faction_id`.
///
/// # Safety
/// `world` must be non-null; `data` must point to `len` valid bytes.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nemesis_world_import_memory(
    world: *mut NemesisWorld,
    faction_id: u16,
    data: *const u8,
    len: u32,
) -> NemesisStatus {
    if world.is_null() || (len > 0 && data.is_null()) {
        return NemesisStatus::NullPointer;
    }
    // SAFETY: Caller guarantees valid pointers and byte slice length.
    let w = unsafe { &mut *world };
    let bytes = if len == 0 {
        &[]
    } else {
        unsafe { slice::from_raw_parts(data, len as usize) }
    };
    match w
        .manager
        .import_tactical_memory(FactionId(faction_id), bytes)
    {
        Ok(()) => NemesisStatus::Ok,
        Err(_) => NemesisStatus::InvalidArgument,
    }
}

/// Exports the recorded `.nemreplay` stream into an internal buffer owned by `world`.
///
/// # Safety
/// `world`, `out_ptr`, and `out_len` must be valid non-null pointers.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nemesis_world_export_replay(
    world: *mut NemesisWorld,
    out_ptr: *mut *const u8,
    out_len: *mut u32,
) -> NemesisStatus {
    if world.is_null() || out_ptr.is_null() || out_len.is_null() {
        return NemesisStatus::NullPointer;
    }
    // SAFETY: Caller guarantees valid non-null pointers.
    let w = unsafe { &mut *world };
    w.last_export_buf = w.runtime.export_replay().encode();
    // SAFETY: Caller guarantees `out_ptr` and `out_len` are writable.
    unsafe {
        *out_ptr = w.last_export_buf.as_ptr();
        *out_len = w.last_export_buf.len() as u32;
    }
    NemesisStatus::Ok
}

/// Steps `world` by one deterministic simulation tick and populates `out_output`.
///
/// # Safety
/// `world`, `input`, and `out_output` must be valid non-null pointers. Any slice pointers inside
/// `input` with non-zero lengths must point to valid arrays of at least that many elements.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nemesis_world_step(
    world: *mut NemesisWorld,
    input: *const NemesisStepInput,
    out_output: *mut NemesisStepOutput,
) -> NemesisStatus {
    if world.is_null() || input.is_null() || out_output.is_null() {
        return NemesisStatus::NullPointer;
    }
    // SAFETY: Caller guarantees non-null valid pointers.
    let w = unsafe { &mut *world };
    let inp = unsafe { &*input };

    if inp.struct_size as usize != core::mem::size_of::<NemesisStepInput>() {
        return NemesisStatus::InvalidStructSize;
    }

    let mut step_in = WorldStepInput::empty(Tick(inp.tick), inp.dt_seconds);

    if inp.spawns_len > 0 {
        if inp.spawns.is_null() {
            return NemesisStatus::NullPointer;
        }
        // SAFETY: `spawns` is non-null with `spawns_len` initialized elements.
        let spawns = unsafe { slice::from_raw_parts(inp.spawns, inp.spawns_len as usize) };
        step_in.spawns.reserve(spawns.len());
        for s in spawns {
            let Some(domain) = LocomotionDomain::from_u8(s.locomotion_domain) else {
                return NemesisStatus::InvalidArgument;
            };
            step_in.spawns.push(EntitySpawn {
                entity_id: EntityId::from_raw(s.entity_id_raw),
                faction: FactionId(s.faction_id),
                domain,
                transform: Transform {
                    position: s.position.into(),
                    yaw_rad: s.yaw_rad,
                    pitch_rad: s.pitch_rad,
                },
                velocity: s.velocity.into(),
                health: s.health,
                max_health: s.max_health,
                flags: EntityStateFlags(s.flags),
                autonomous: s.autonomous != 0,
            });
        }
    }

    if inp.updates_len > 0 {
        if inp.updates.is_null() {
            return NemesisStatus::NullPointer;
        }
        // SAFETY: `updates` is non-null with `updates_len` initialized elements.
        let updates = unsafe { slice::from_raw_parts(inp.updates, inp.updates_len as usize) };
        step_in.updates.reserve(updates.len());
        for u in updates {
            step_in.updates.push(EntityUpdate {
                entity_id: EntityId::from_raw(u.entity_id_raw),
                transform: Transform {
                    position: u.position.into(),
                    yaw_rad: u.yaw_rad,
                    pitch_rad: u.pitch_rad,
                },
                velocity: u.velocity.into(),
                health: u.health,
                flags: EntityStateFlags(u.flags),
                faction: (u.identity_flags & 1 != 0).then_some(FactionId(u.faction_id)),
                domain: if u.identity_flags & 2 != 0 {
                    match LocomotionDomain::from_u8(u.locomotion_domain) {
                        Some(d) => Some(d),
                        None => return NemesisStatus::InvalidArgument,
                    }
                } else {
                    None
                },
            });
        }
    }

    if inp.despawns_len > 0 {
        if inp.despawns.is_null() {
            return NemesisStatus::NullPointer;
        }
        // SAFETY: `despawns` is non-null with `despawns_len` initialized elements.
        let despawns = unsafe { slice::from_raw_parts(inp.despawns, inp.despawns_len as usize) };
        step_in
            .despawns
            .extend(despawns.iter().map(|&raw| EntityId::from_raw(raw)));
    }

    if inp.obstacle_deltas_len > 0 {
        if inp.obstacle_deltas.is_null() {
            return NemesisStatus::NullPointer;
        }
        // SAFETY: `obstacle_deltas` is non-null with `obstacle_deltas_len` initialized elements.
        let deltas =
            unsafe { slice::from_raw_parts(inp.obstacle_deltas, inp.obstacle_deltas_len as usize) };
        for d in deltas {
            match d.op {
                0 => step_in.obstacle_deltas.push(ObstacleDelta::Upsert {
                    id: ObstacleId(d.obstacle_id),
                    bounds: Aabb::new(d.bounds_min.into(), d.bounds_max.into()),
                    blocks_sight: d.blocks_sight != 0,
                    blocks_movement: d.blocks_movement != 0,
                }),
                1 => step_in
                    .obstacle_deltas
                    .push(ObstacleDelta::Remove(ObstacleId(d.obstacle_id))),
                _ => return NemesisStatus::InvalidArgument,
            }
        }
    }

    if inp.events_len > 0 {
        if inp.events.is_null() {
            return NemesisStatus::NullPointer;
        }
        // SAFETY: `events` is non-null with `events_len` initialized elements.
        let events = unsafe { slice::from_raw_parts(inp.events, inp.events_len as usize) };
        for ev in events {
            match ev.kind {
                0 => step_in.events.push(WorldEvent::DamageTaken {
                    victim: EntityId::from_raw(ev.primary_entity_raw),
                    attacker: (ev.has_secondary_id != 0)
                        .then(|| EntityId::from_raw(ev.secondary_entity_raw)),
                    amount: ev.value,
                    impact_pos: ev.position.into(),
                }),
                1 => step_in.events.push(WorldEvent::SoundEmitted {
                    source: (ev.has_secondary_id != 0)
                        .then(|| EntityId::from_raw(ev.primary_entity_raw)),
                    position: ev.position.into(),
                    loudness: ev.value,
                }),
                2 => step_in.events.push(WorldEvent::ZoneControlChanged {
                    zone: ZoneId(ev.zone_id),
                    owner: (ev.has_secondary_id != 0).then_some(FactionId(ev.faction_id)),
                }),
                _ => return NemesisStatus::InvalidArgument,
            }
        }
    }

    let out = w.runtime.step(&step_in, &mut w.manager);

    w.last_commands.clear();
    w.last_commands
        .extend(out.commands.iter().map(NemesisAgentCommand::from));

    // SAFETY: Caller guarantees `out_output` is non-null and writable.
    unsafe {
        *out_output = NemesisStepOutput {
            tick: out.tick.0,
            state_hash: out.state_hash,
            commands: w.last_commands.as_ptr(),
            commands_len: w.last_commands.len() as u32,
            _pad: 0,
        };
    }

    NemesisStatus::Ok
}

#[cfg(test)]
mod tests {
    use core::ptr;

    use super::*;

    #[test]
    fn c_abi_matches_native_rust_state_hash_bit_for_bit() {
        let bounds_min = NemesisVec3 {
            x: -20.0,
            y: -20.0,
            z: 0.0,
        };
        let bounds_max = NemesisVec3 {
            x: 20.0,
            y: 20.0,
            z: 5.0,
        };
        let cfg = NemesisWorldConfig {
            abi_version: nemesis_abi_version(),
            struct_size: core::mem::size_of::<NemesisWorldConfig>() as u32,
            seed: 4242,
            bounds_min,
            bounds_max,
            nav_cell_size: 1.0,
            agent_radius: 0.5,
            plane_z: 1.0,
            replan_budget_per_tick: 8,
            provides_spatial_proxy: 1,
            supports_dynamic_obstacles: 1,
            record_replay: 0,
            _reserved: 0,
        };

        let mut world: *mut NemesisWorld = ptr::null_mut();
        // SAFETY: Valid stack pointers.
        let status = unsafe { nemesis_world_create(&cfg, &mut world) };
        assert_eq!(status, NemesisStatus::Ok);
        assert!(!world.is_null());

        let goal = NemesisVec3 {
            x: 10.0,
            y: 0.0,
            z: 1.0,
        };
        // SAFETY: Valid world pointer.
        assert_eq!(
            unsafe { nemesis_world_set_objective(world, 0, goal) },
            NemesisStatus::Ok
        );

        let spawn = NemesisEntitySpawn {
            entity_id_raw: EntityId::new(0, 0).to_raw(),
            faction_id: 1,
            locomotion_domain: LocomotionDomain::Foot as u8,
            autonomous: 1,
            position: NemesisVec3 {
                x: -10.0,
                y: 0.0,
                z: 1.0,
            },
            yaw_rad: 0.0,
            pitch_rad: 0.0,
            velocity: NemesisVec3::default(),
            health: 100.0,
            max_health: 100.0,
            flags: EntityStateFlags::ALIVE.0,
        };
        let step_in = NemesisStepInput {
            struct_size: core::mem::size_of::<NemesisStepInput>() as u32,
            _pad: 0,
            tick: 1,
            dt_seconds: 1.0 / 30.0,
            spawns_len: 1,
            spawns: &spawn,
            updates_len: 0,
            _pad2: 0,
            updates: ptr::null(),
            despawns_len: 0,
            _pad3: 0,
            despawns: ptr::null(),
            obstacle_deltas_len: 0,
            _pad4: 0,
            obstacle_deltas: ptr::null(),
            events_len: 0,
            _pad5: 0,
            events: ptr::null(),
        };
        let mut ffi_out = NemesisStepOutput {
            tick: 0,
            state_hash: 0,
            commands: ptr::null(),
            commands_len: 0,
            _pad: 0,
        };
        // SAFETY: Valid pointers and arrays.
        assert_eq!(
            unsafe { nemesis_world_step(world, &step_in, &mut ffi_out) },
            NemesisStatus::Ok
        );
        assert_eq!(ffi_out.commands_len, 1);

        // Run identical step via native Rust and compare state hash bit-for-bit.
        let mut native_rt = NemesisRuntime::new(RuntimeConfig {
            seed: WorldSeed(4242),
            capabilities: HostCapabilities::default(),
            replan_budget: WorkBudget {
                max_items_per_tick: 8,
            },
            record_replay: false,
        });
        let mut native_mgr = TacticalAgentManager::new(
            Aabb::new(bounds_min.into(), bounds_max.into()),
            1.0,
            0.5,
            1.0,
            SensorConfig::default(),
            TelemetryMask::NONE,
        );
        native_mgr.set_objective(0, goal.into());
        let mut native_in = WorldStepInput::empty(Tick(1), 1.0 / 30.0);
        native_in.spawns.push(EntitySpawn {
            entity_id: EntityId::new(0, 0),
            faction: FactionId(1),
            domain: LocomotionDomain::Foot,
            transform: Transform::from_position(Vec3::new(-10.0, 0.0, 1.0)),
            velocity: Vec3::ZERO,
            health: 100.0,
            max_health: 100.0,
            flags: EntityStateFlags::ALIVE,
            autonomous: true,
        });
        let native_out = native_rt.step(&native_in, &mut native_mgr);

        assert_eq!(ffi_out.state_hash, native_out.state_hash);

        // SAFETY: Destroys valid handle once.
        unsafe { nemesis_world_destroy(world) };
    }

    #[test]
    fn c_abi_rejects_mismatched_version_and_null_pointers() {
        let mut world: *mut NemesisWorld = ptr::null_mut();
        // SAFETY: Testing null rejection.
        assert_eq!(
            unsafe { nemesis_world_create(ptr::null(), &mut world) },
            NemesisStatus::NullPointer
        );

        let bad_cfg = NemesisWorldConfig {
            abi_version: 0xFFFF_0000,
            struct_size: core::mem::size_of::<NemesisWorldConfig>() as u32,
            seed: 1,
            bounds_min: NemesisVec3::default(),
            bounds_max: NemesisVec3 {
                x: 10.0,
                y: 10.0,
                z: 5.0,
            },
            nav_cell_size: 1.0,
            agent_radius: 0.5,
            plane_z: 1.0,
            replan_budget_per_tick: 4,
            provides_spatial_proxy: 1,
            supports_dynamic_obstacles: 1,
            record_replay: 0,
            _reserved: 0,
        };
        // SAFETY: Testing version rejection.
        assert_eq!(
            unsafe { nemesis_world_create(&bad_cfg, &mut world) },
            NemesisStatus::IncompatibleAbiVersion
        );
        assert!(world.is_null());
    }

    #[test]
    fn c_abi_supports_squads_events_memory_persistence_and_replay_export() {
        let cfg = NemesisWorldConfig {
            abi_version: nemesis_abi_version(),
            struct_size: core::mem::size_of::<NemesisWorldConfig>() as u32,
            seed: 99,
            bounds_min: NemesisVec3 {
                x: -20.0,
                y: -20.0,
                z: 0.0,
            },
            bounds_max: NemesisVec3 {
                x: 20.0,
                y: 20.0,
                z: 5.0,
            },
            nav_cell_size: 1.0,
            agent_radius: 0.5,
            plane_z: 1.0,
            replan_budget_per_tick: 8,
            provides_spatial_proxy: 1,
            supports_dynamic_obstacles: 1,
            record_replay: 1,
            _reserved: 0,
        };

        let mut world: *mut NemesisWorld = ptr::null_mut();
        // SAFETY: Valid stack pointers.
        assert_eq!(
            unsafe { nemesis_world_create(&cfg, &mut world) },
            NemesisStatus::Ok
        );

        let mut squad_id: u64 = 0;
        // SAFETY: Valid pointers.
        assert_eq!(
            unsafe { nemesis_world_create_squad(world, 1, &mut squad_id) },
            NemesisStatus::Ok
        );
        // SAFETY: Valid pointer.
        assert_eq!(
            unsafe { nemesis_world_assign_squad(world, 0, squad_id) },
            NemesisStatus::Ok
        );

        let spawn = NemesisEntitySpawn {
            entity_id_raw: EntityId::new(0, 0).to_raw(),
            faction_id: 1,
            locomotion_domain: LocomotionDomain::Foot as u8,
            autonomous: 1,
            position: NemesisVec3 {
                x: 0.0,
                y: 0.0,
                z: 1.0,
            },
            yaw_rad: 0.0,
            pitch_rad: 0.0,
            velocity: NemesisVec3::default(),
            health: 100.0,
            max_health: 100.0,
            flags: EntityStateFlags::ALIVE.0,
        };
        let dmg_ev = NemesisWorldEvent {
            kind: 0, // DamageTaken
            has_secondary_id: 0,
            faction_id: 0,
            zone_id: 0,
            primary_entity_raw: EntityId::new(0, 0).to_raw(),
            secondary_entity_raw: 0,
            position: NemesisVec3 {
                x: 0.0,
                y: 0.0,
                z: 1.0,
            },
            value: 50.0,
        };
        let step_in = NemesisStepInput {
            struct_size: core::mem::size_of::<NemesisStepInput>() as u32,
            _pad: 0,
            tick: 1,
            dt_seconds: 1.0 / 30.0,
            spawns_len: 1,
            spawns: &spawn,
            updates_len: 0,
            _pad2: 0,
            updates: ptr::null(),
            despawns_len: 0,
            _pad3: 0,
            despawns: ptr::null(),
            obstacle_deltas_len: 0,
            _pad4: 0,
            obstacle_deltas: ptr::null(),
            events_len: 1,
            _pad5: 0,
            events: &dmg_ev,
        };
        let mut out = NemesisStepOutput {
            tick: 0,
            state_hash: 0,
            commands: ptr::null(),
            commands_len: 0,
            _pad: 0,
        };
        // SAFETY: Valid pointers.
        assert_eq!(
            unsafe { nemesis_world_step(world, &step_in, &mut out) },
            NemesisStatus::Ok
        );

        let mut mem_ptr: *const u8 = ptr::null();
        let mut mem_len: u32 = 0;
        // SAFETY: Valid pointers.
        assert_eq!(
            unsafe { nemesis_world_export_memory(world, 1, &mut mem_ptr, &mut mem_len) },
            NemesisStatus::Ok
        );
        assert!(mem_len > 26);

        // Copy exported memory and import into a second world cleanly.
        // SAFETY: `mem_ptr` is valid for `mem_len` bytes until next export/destroy.
        let mem_copy = unsafe { slice::from_raw_parts(mem_ptr, mem_len as usize) }.to_vec();
        // SAFETY: Valid pointer and slice.
        assert_eq!(
            unsafe {
                nemesis_world_import_memory(world, 1, mem_copy.as_ptr(), mem_copy.len() as u32)
            },
            NemesisStatus::Ok
        );

        let mut rep_ptr: *const u8 = ptr::null();
        let mut rep_len: u32 = 0;
        // SAFETY: Valid pointers.
        assert_eq!(
            unsafe { nemesis_world_export_replay(world, &mut rep_ptr, &mut rep_len) },
            NemesisStatus::Ok
        );
        assert!(rep_len > 16);

        // SAFETY: Destroys valid handle once.
        unsafe { nemesis_world_destroy(world) };
    }

    #[test]
    fn c_abi_phase8_3d_navmesh_echelons_and_debug_draw() {
        let cfg = NemesisWorldConfig {
            abi_version: nemesis_abi_version(),
            struct_size: core::mem::size_of::<NemesisWorldConfig>() as u32,
            seed: 808,
            bounds_min: NemesisVec3 {
                x: -30.0,
                y: -30.0,
                z: -1.0,
            },
            bounds_max: NemesisVec3 {
                x: 30.0,
                y: 30.0,
                z: 10.0,
            },
            nav_cell_size: 1.0,
            agent_radius: 0.5,
            plane_z: 0.0,
            replan_budget_per_tick: 8,
            provides_spatial_proxy: 1,
            supports_dynamic_obstacles: 1,
            record_replay: 0,
            _reserved: 0,
        };

        let mut world: *mut NemesisWorld = ptr::null_mut();
        // SAFETY: Valid pointers.
        assert_eq!(
            unsafe { nemesis_world_create(&cfg, &mut world) },
            NemesisStatus::Ok
        );

        // Upload a 2-polygon 3D NavMesh connected across a portal.
        let poly1 = [
            NemesisVec3 {
                x: -20.0,
                y: -5.0,
                z: 0.0,
            },
            NemesisVec3 {
                x: 0.0,
                y: -5.0,
                z: 0.0,
            },
            NemesisVec3 {
                x: 0.0,
                y: 5.0,
                z: 0.0,
            },
            NemesisVec3 {
                x: -20.0,
                y: 5.0,
                z: 0.0,
            },
        ];
        let poly2 = [
            NemesisVec3 {
                x: 0.0,
                y: -5.0,
                z: 0.0,
            },
            NemesisVec3 {
                x: 20.0,
                y: -5.0,
                z: 0.0,
            },
            NemesisVec3 {
                x: 20.0,
                y: 5.0,
                z: 0.0,
            },
            NemesisVec3 {
                x: 0.0,
                y: 5.0,
                z: 0.0,
            },
        ];
        // SAFETY: Valid pointers and vertex arrays.
        assert_eq!(
            unsafe {
                nemesis_world_navmesh_add_poly(world, 1, poly1.as_ptr(), 4, PolyFlags::WALKABLE.0)
            },
            NemesisStatus::Ok
        );
        // SAFETY: Valid pointers and vertex arrays.
        assert_eq!(
            unsafe {
                nemesis_world_navmesh_add_poly(world, 2, poly2.as_ptr(), 4, PolyFlags::WALKABLE.0)
            },
            NemesisStatus::Ok
        );
        // SAFETY: Valid pointer.
        assert_eq!(
            unsafe {
                nemesis_world_navmesh_connect(
                    world,
                    1,
                    2,
                    NemesisVec3 {
                        x: 0.0,
                        y: 0.0,
                        z: 0.0,
                    },
                    1.0,
                )
            },
            NemesisStatus::Ok
        );

        // Build Commander -> Platoon -> Squad -> Agent hierarchy + ZoneObjective + DebugDraw.
        let mut cmd_id = 0u64;
        let mut plt_id = 0u64;
        let mut sq_id = 0u64;
        // SAFETY: Valid pointers.
        assert_eq!(
            unsafe { nemesis_world_create_commander(world, 1, &mut cmd_id) },
            NemesisStatus::Ok
        );
        // SAFETY: Valid pointers.
        assert_eq!(
            unsafe { nemesis_world_create_platoon(world, 1, cmd_id, &mut plt_id) },
            NemesisStatus::Ok
        );
        // SAFETY: Valid pointers.
        assert_eq!(
            unsafe { nemesis_world_create_squad_under(world, 1, plt_id, &mut sq_id) },
            NemesisStatus::Ok
        );
        // SAFETY: Valid pointer.
        assert_eq!(
            unsafe { nemesis_world_assign_squad(world, 0, sq_id) },
            NemesisStatus::Ok
        );
        // SAFETY: Valid pointer.
        assert_eq!(
            unsafe {
                nemesis_world_upsert_zone(
                    world,
                    1,
                    NemesisVec3 {
                        x: 15.0,
                        y: 0.0,
                        z: 0.0,
                    },
                    0,
                    0,
                    1.0,
                    0,
                )
            },
            NemesisStatus::Ok
        );
        // SAFETY: Valid pointer.
        assert_eq!(
            unsafe {
                nemesis_world_set_objective(
                    world,
                    0,
                    NemesisVec3 {
                        x: 15.0,
                        y: 0.0,
                        z: 0.0,
                    },
                )
            },
            NemesisStatus::Ok
        );
        // SAFETY: Valid pointer.
        assert_eq!(
            unsafe { nemesis_world_set_debug_draw(world, 1) },
            NemesisStatus::Ok
        );

        let spawn = NemesisEntitySpawn {
            entity_id_raw: EntityId::new(0, 0).to_raw(),
            faction_id: 1,
            locomotion_domain: LocomotionDomain::Foot as u8,
            autonomous: 1,
            position: NemesisVec3 {
                x: -10.0,
                y: 0.0,
                z: 0.0,
            },
            yaw_rad: 0.0,
            pitch_rad: 0.0,
            velocity: NemesisVec3::default(),
            health: 100.0,
            max_health: 100.0,
            flags: EntityStateFlags::ALIVE.0,
        };
        let step_in = NemesisStepInput {
            struct_size: core::mem::size_of::<NemesisStepInput>() as u32,
            _pad: 0,
            tick: 1,
            dt_seconds: 1.0 / 30.0,
            spawns_len: 1,
            spawns: &spawn,
            updates_len: 0,
            _pad2: 0,
            updates: ptr::null(),
            despawns_len: 0,
            _pad3: 0,
            despawns: ptr::null(),
            obstacle_deltas_len: 0,
            _pad4: 0,
            obstacle_deltas: ptr::null(),
            events_len: 0,
            _pad5: 0,
            events: ptr::null(),
        };
        let mut out = NemesisStepOutput {
            tick: 0,
            state_hash: 0,
            commands: ptr::null(),
            commands_len: 0,
            _pad: 0,
        };
        // SAFETY: Valid pointers.
        assert_eq!(
            unsafe { nemesis_world_step(world, &step_in, &mut out) },
            NemesisStatus::Ok
        );
        assert_eq!(out.commands_len, 1);

        let mut lines: *const NemesisDebugLine = ptr::null();
        let mut lines_len = 0u32;
        let mut spheres: *const NemesisDebugSphere = ptr::null();
        let mut spheres_len = 0u32;
        // SAFETY: Valid pointers.
        assert_eq!(
            unsafe {
                nemesis_world_get_debug_draw(
                    world,
                    &mut lines,
                    &mut lines_len,
                    &mut spheres,
                    &mut spheres_len,
                )
            },
            NemesisStatus::Ok
        );
        assert!(lines_len >= 1, "expected at least one debug goal line");

        // Disable polygon 2 dynamically and verify clean status.
        // SAFETY: Valid pointer.
        assert_eq!(
            unsafe { nemesis_world_navmesh_set_flags(world, 2, PolyFlags::DISABLED.0) },
            NemesisStatus::Ok
        );

        // SAFETY: Destroys valid handle once.
        unsafe { nemesis_world_destroy(world) };
    }

    #[test]
    fn c_abi_reports_mode_state_and_clears_it() {
        let cfg = NemesisWorldConfig {
            abi_version: nemesis_abi_version(),
            struct_size: core::mem::size_of::<NemesisWorldConfig>() as u32,
            seed: 7,
            bounds_min: NemesisVec3 {
                x: -20.0,
                y: -20.0,
                z: 0.0,
            },
            bounds_max: NemesisVec3 {
                x: 20.0,
                y: 20.0,
                z: 5.0,
            },
            nav_cell_size: 1.0,
            agent_radius: 0.5,
            plane_z: 1.0,
            replan_budget_per_tick: 8,
            provides_spatial_proxy: 1,
            supports_dynamic_obstacles: 1,
            record_replay: 0,
            _reserved: 0,
        };
        let mut world: *mut NemesisWorld = ptr::null_mut();
        // SAFETY: Valid stack pointers.
        assert_eq!(
            unsafe { nemesis_world_create(&cfg, &mut world) },
            NemesisStatus::Ok
        );
        let name = b"Rush";
        // SAFETY: Valid pointers; `name` holds `name.len()` bytes.
        unsafe {
            assert_eq!(
                nemesis_world_set_mode_name(world, name.as_ptr(), name.len() as u32),
                NemesisStatus::Ok
            );
            assert_eq!(
                nemesis_world_set_team_score(world, 1, 45, 75, -1),
                NemesisStatus::Ok
            );
            assert_eq!(
                nemesis_world_set_round_state(world, -1.0, 3),
                NemesisStatus::Ok
            );
            assert_eq!(
                nemesis_world_set_objective_charge(world, 4, 1),
                NemesisStatus::Ok
            );
            assert_eq!(
                nemesis_world_set_objective_charge(world, 4, 9),
                NemesisStatus::InvalidArgument
            );
        }
        // SAFETY: Valid pointer, read-only borrow.
        let m = unsafe { (*world).manager.mode_state().cloned() };
        let m = m.unwrap_or_default();
        assert_eq!(m.mode, "Rush");
        assert_eq!(m.time_left_s, None);
        assert_eq!(m.objectives_remaining, Some(3));
        assert_eq!(m.charge(ZoneId(4)), ChargeState::Armed);
        let t = m.team(FactionId(1)).copied().unwrap_or_default();
        assert_eq!(
            (t.tickets, t.tickets_max, t.flags_held),
            (Some(45), Some(75), None)
        );
        // SAFETY: Valid pointer.
        unsafe {
            assert_eq!(nemesis_world_clear_mode_state(world), NemesisStatus::Ok);
            assert!((*world).manager.mode_state().is_none());
            nemesis_world_destroy(world);
        }
    }
}
