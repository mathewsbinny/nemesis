/*
 * Nemesis C ABI Header (Protocol 0.5; take abi_version from nemesis_abi_version())
 * Engine-agnostic autonomous intelligence and orchestration framework.
 * Coordinate convention: Right-handed, Z-up, meters.
 */

#ifndef NEMESIS_H
#define NEMESIS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct NemesisWorld NemesisWorld;

typedef enum NemesisStatus {
    NEMESIS_OK = 0,
    NEMESIS_ERR_NULL_POINTER = -1,
    NEMESIS_ERR_INCOMPATIBLE_ABI_VERSION = -2,
    NEMESIS_ERR_INVALID_STRUCT_SIZE = -3,
    NEMESIS_ERR_INVALID_ARGUMENT = -4
} NemesisStatus;

typedef struct NemesisVec3 {
    float x;
    float y;
    float z;
} NemesisVec3;

typedef struct NemesisWorldConfig {
    uint32_t abi_version;
    uint32_t struct_size;
    uint64_t seed;
    NemesisVec3 bounds_min;
    NemesisVec3 bounds_max;
    float nav_cell_size;
    float agent_radius;
    float plane_z;
    uint32_t replan_budget_per_tick;
    uint8_t provides_spatial_proxy;
    uint8_t supports_dynamic_obstacles;
    uint8_t record_replay;
    uint8_t _reserved;
} NemesisWorldConfig;

typedef struct NemesisEntitySpawn {
    uint64_t entity_id_raw;
    uint16_t faction_id;
    uint8_t locomotion_domain;
    uint8_t autonomous;
    NemesisVec3 position;
    float yaw_rad;
    float pitch_rad;
    NemesisVec3 velocity;
    float health;
    float max_health;
    uint32_t flags;
} NemesisEntitySpawn;

typedef struct NemesisEntityUpdate {
    uint64_t entity_id_raw;
    NemesisVec3 position;
    float yaw_rad;
    float pitch_rad;
    NemesisVec3 velocity;
    float health;
    uint32_t flags;
    uint16_t faction_id;        /* protocol 0.5: the side now, if identity_flags bit 0 */
    uint8_t locomotion_domain;  /* protocol 0.5: the domain now, if identity_flags bit 1 */
    uint8_t identity_flags;     /* 0 keeps both */
} NemesisEntityUpdate;

typedef struct NemesisObstacleDelta {
    uint32_t obstacle_id;
    uint8_t op; /* 0 = Upsert, 1 = Remove */
    uint8_t blocks_sight;
    uint8_t blocks_movement;
    uint8_t _reserved;
    NemesisVec3 bounds_min;
    NemesisVec3 bounds_max;
} NemesisObstacleDelta;

typedef struct NemesisWorldEvent {
    uint8_t kind; /* 0 = DamageTaken, 1 = SoundEmitted, 2 = ZoneControlChanged */
    uint8_t has_secondary_id;
    uint16_t faction_id;
    uint32_t zone_id;
    uint64_t primary_entity_raw;
    uint64_t secondary_entity_raw;
    NemesisVec3 position;
    float value;
} NemesisWorldEvent;

typedef struct NemesisStepInput {
    uint32_t struct_size;
    uint32_t _pad;
    uint64_t tick;
    float dt_seconds;
    uint32_t spawns_len;
    const NemesisEntitySpawn* spawns;
    uint32_t updates_len;
    uint32_t _pad2;
    const NemesisEntityUpdate* updates;
    uint32_t despawns_len;
    uint32_t _pad3;
    const uint64_t* despawns;
    uint32_t obstacle_deltas_len;
    uint32_t _pad4;
    const NemesisObstacleDelta* obstacle_deltas;
    uint32_t events_len;
    uint32_t _pad5;
    const NemesisWorldEvent* events;
} NemesisStepInput;

typedef struct NemesisAgentCommand {
    uint64_t agent_id_raw;
    uint64_t entity_id_raw;
    NemesisVec3 move_dir;
    float desired_speed;
    NemesisVec3 aim_dir;
    uint32_t action_flags;
    uint8_t intent;         /* 0=Idle,1=MoveTo,2=TakeCover,3=Engage,4=Suppress,5=Flank,6=Assault,7=Board,8=Dismount,9=Support */
    uint8_t seat_op;        /* 0=None, 1=Mount, 2=Dismount */
    uint8_t preferred_seat;
    uint8_t desired_slot;   /* 0xFF = keep current slot */
    NemesisVec3 intent_target_pos;
    uint64_t intent_target_entity_raw;
    uint64_t seat_vehicle_entity_raw;
    float vehicle_throttle;
    float vehicle_steer;
    float vehicle_brake;
    float vehicle_pitch;
    float vehicle_roll;
    float vehicle_yaw_rate;
    float vehicle_collective;
    uint32_t _pad;
} NemesisAgentCommand;

typedef struct NemesisStepOutput {
    uint64_t tick;
    uint64_t state_hash;
    const NemesisAgentCommand* commands;
    uint32_t commands_len;
    uint32_t _pad;
} NemesisStepOutput;

typedef struct NemesisDebugLine {
    NemesisVec3 start;
    NemesisVec3 end;
    uint32_t color_rgba;
} NemesisDebugLine;

typedef struct NemesisDebugSphere {
    NemesisVec3 center;
    float radius;
    uint32_t color_rgba;
} NemesisDebugSphere;

uint32_t nemesis_abi_version(void);

NemesisStatus nemesis_world_create(
    const NemesisWorldConfig* config,
    NemesisWorld** out_world
);

void nemesis_world_destroy(NemesisWorld* world);

NemesisStatus nemesis_world_set_objective(
    NemesisWorld* world,
    uint32_t agent_index,
    NemesisVec3 objective
);

NemesisStatus nemesis_world_set_skill_tier(
    NemesisWorld* world,
    uint32_t agent_index,
    uint8_t skill_tier /* 0=Recruit, 1=Regular, 2=Veteran, 3=Elite */
);

NemesisStatus nemesis_world_create_squad(
    NemesisWorld* world,
    uint16_t faction_id,
    uint64_t* out_squad_id
);

NemesisStatus nemesis_world_assign_squad(
    NemesisWorld* world,
    uint32_t agent_index,
    uint64_t squad_id_raw
);

NemesisStatus nemesis_world_create_commander(
    NemesisWorld* world,
    uint16_t faction_id,
    uint64_t* out_commander_id
);

NemesisStatus nemesis_world_create_platoon(
    NemesisWorld* world,
    uint16_t faction_id,
    uint64_t parent_commander_id, /* UINT64_MAX for none */
    uint64_t* out_platoon_id
);

NemesisStatus nemesis_world_create_squad_under(
    NemesisWorld* world,
    uint16_t faction_id,
    uint64_t parent_id, /* UINT64_MAX for none */
    uint64_t* out_squad_id
);

NemesisStatus nemesis_world_upsert_zone(
    NemesisWorld* world,
    uint32_t zone_id,
    NemesisVec3 position,
    uint8_t has_owner,
    uint16_t owner_faction,
    float strategic_value,
    uint8_t contested
);

NemesisStatus nemesis_world_navmesh_add_poly(
    NemesisWorld* world,
    uint32_t poly_id,
    const NemesisVec3* vertices,
    uint32_t vertices_len,
    uint32_t flags
);

NemesisStatus nemesis_world_navmesh_connect(
    NemesisWorld* world,
    uint32_t poly_a,
    uint32_t poly_b,
    NemesisVec3 portal_midpoint,
    float cost_multiplier
);

NemesisStatus nemesis_world_navmesh_set_flags(
    NemesisWorld* world,
    uint32_t poly_id,
    uint32_t flags
);

NemesisStatus nemesis_world_set_debug_draw(
    NemesisWorld* world,
    uint8_t enabled
);

NemesisStatus nemesis_world_get_debug_draw(
    NemesisWorld* world,
    const NemesisDebugLine** out_lines,
    uint32_t* out_lines_len,
    const NemesisDebugSphere** out_spheres,
    uint32_t* out_spheres_len
);

NemesisStatus nemesis_world_export_memory(
    NemesisWorld* world,
    uint16_t faction_id,
    const uint8_t** out_ptr,
    uint32_t* out_len
);

NemesisStatus nemesis_world_import_memory(
    NemesisWorld* world,
    uint16_t faction_id,
    const uint8_t* data,
    uint32_t len
);

NemesisStatus nemesis_world_export_replay(
    NemesisWorld* world,
    const uint8_t** out_ptr,
    uint32_t* out_len
);

NemesisStatus nemesis_world_step(
    NemesisWorld* world,
    const NemesisStepInput* input,
    NemesisStepOutput* out_output
);

#ifdef __cplusplus
}
#endif

#endif /* NEMESIS_H */
