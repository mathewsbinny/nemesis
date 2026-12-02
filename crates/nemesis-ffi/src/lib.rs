//! `nemesis-ffi`: Versioned `extern "C"` ABI boundary for Nemesis.
//!
//! All `unsafe` code in the Nemesis workspace is strictly isolated to this crate and documented
//! with `// SAFETY:` invariants. Host engines exchange batched `#[repr(C)]` POD arrays in a single
//! `nemesis_world_step` call per tick rather than chatty per-entity virtual callbacks.

use core::slice;

use nemesis_ai::{SensorConfig, TacticalAgentManager, TelemetryMask};
use nemesis_core::{NemesisRuntime, RuntimeConfig, WorkBudget};
use nemesis_proto::{
    Aabb, AgentCommand, CURRENT_PROTOCOL_VERSION, CommandNodeId, EntityId, EntitySpawn,
    EntityStateFlags, EntityUpdate, FactionId, HostCapabilities, LocomotionDomain, ObstacleDelta,
    ObstacleId, ProtocolVersion, Tick, Transform, Vec3, WorldSeed, WorldStepInput,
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
}

/// Orthogonal agent command emitted in `NemesisStepOutput`.
#[repr(C)]
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct NemesisAgentCommand {
    pub agent_id_raw: u64,
    pub entity_id_raw: u64,
    pub move_dir: NemesisVec3,
    pub desired_speed: f32,
    pub aim_dir: NemesisVec3,
    pub action_flags: u32,
}

impl From<&AgentCommand> for NemesisAgentCommand {
    fn from(c: &AgentCommand) -> Self {
        Self {
            agent_id_raw: c.agent_id.to_raw(),
            entity_id_raw: c.entity_id.to_raw(),
            move_dir: c.move_dir.into(),
            desired_speed: c.desired_speed,
            aim_dir: c.aim_dir.into(),
            action_flags: c.actions.0,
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

/// Opaque handle owning a `NemesisRuntime` + `TacticalAgentManager` + reusable FFI output buffer.
#[derive(Debug)]
pub struct NemesisWorld {
    runtime: NemesisRuntime,
    manager: TacticalAgentManager,
    last_commands: Vec<NemesisAgentCommand>,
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
        let deltas = unsafe {
            slice::from_raw_parts(inp.obstacle_deltas, inp.obstacle_deltas_len as usize)
        };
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
}
