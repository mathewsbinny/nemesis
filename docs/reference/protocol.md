---
title: Protocol reference
type: reference
audience: developer
status: current
owner: proto
last-reviewed: 2026-12-12
applies-to: protocol 0.5
---
# Protocol reference

The data a host and Nemesis exchange each tick, as defined in `nemesis-proto` (`crates/nemesis-proto/src/protocol.rs`)
and exported over the C ABI by `nemesis-ffi`. The current version is **0.5** (`CURRENT_PROTOCOL_VERSION`). For the
steps to connect a host, see [Integrate a host](../how-to/integrate-a-host.md). For the version rules, see
[decision 0003](../decisions/0003-protocol-versioning.md).

Coordinates are right-handed, Z up, in metres. Hosts convert at their boundary.

## Versions

| Version | Adds | Compatibility |
|---|---|---|
| 0.1 | the first contract | |
| 0.2 | `WorldEvent::Nav` (replay tag 3): recorded navigation-world events | a 0.1 reader rejects a 0.2 stream only if it carries a `Nav` event |
| 0.3 | entity flags `SPRINTING` (bit 5), `FIRING` (bit 6), `SPOTTED` (bit 7) | older readers ignore unknown flag bits |
| 0.4 | action flags `FIRE_COUNTERMEASURE` (bit 16), `GEAR_UP` (bit 17), `MELEE` (bit 18) | `AgentCommand`s are not recorded in replays, so 0.3 and 0.4 readers decode each other's streams; a host that tests only the action bits it knows ignores bits 16-18 |
| 0.5 | `EntityUpdate::faction` and `EntityUpdate::domain`: an entity's side and domain on every update (`None` keeps them) | a replay frame carrying them ends in tag 2, which a 0.4 reader refuses cleanly |

- Side changes: an observed entity (a human) changes side in place on its update. An autonomous agent is bound to
  its side at registration (command node, squad, objective): re-add it on a side change.
- A replay reader accepts any minor version of its own major version and rejects another major version
  (`ReplayError::IncompatibleVersion`).
- `crates/nemesis-proto/tests/wire_contract.rs` pins every flag value, the replay header and a whole-stream FNV-1a
  hash. [CHANGELOG.md](../../CHANGELOG.md) lists each version's changes.

## Host capabilities
`HostCapabilities`, given when the runtime is created and stored in every replay header.

| Field | Default | Meaning |
|---|---|---|
| `protocol_version` | 0.5 | the version the host speaks |
| `provides_spatial_proxy` | `true` | the host sends obstacle geometry (`ObstacleDelta`) for Nemesis's own line-of-sight queries |
| `supports_host_raycasts` | `false` | the host answers deferred `SpatialQueryRequest`s on the next tick |
| `supports_dynamic_obstacles` | `true` | obstacles change during the match |
| `supports_vehicles` | `false` | the host exposes vehicle seats |

## Host to Nemesis: `WorldStepInput`

| Field | Type | Meaning |
|---|---|---|
| `tick` | `Tick` | the step number |
| `dt_seconds` | `f32` | the fixed step length |
| `spawns` | `Vec<EntitySpawn>` | new entities: id, faction, `LocomotionDomain`, transform, velocity, health, max health, flags, `autonomous` (Nemesis drives it) |
| `updates` | `Vec<EntityUpdate>` | id, transform, velocity, health, flags; `faction` and `domain` (0.5, `None` keeps them) |
| `despawns` | `Vec<EntityId>` | entities gone |
| `obstacle_deltas` | `Vec<ObstacleDelta>` | `Upsert { id, bounds, blocks_sight, blocks_movement }` or `Remove(id)` |
| `events` | `Vec<WorldEvent>` | see below |
| `query_responses` | `Vec<SpatialQueryResponse>` | answers to last tick's requests: `request_id`, `clear_line_of_sight`, `hit_distance` |

### `WorldEvent`

| Variant | Replay tag | Fields |
|---|---|---|
| `DamageTaken` | 0 | victim, attacker (optional), amount, impact position |
| `SoundEmitted` | 1 | source (optional), position, loudness |
| `ZoneControlChanged` | 2 | zone, owner (optional) |
| `Nav(NavEventRecord)` | 3 | `kind: u16` and a little-endian payload (0.2) |

`NavEventRecord` kinds below `0x8000` are defined by `nemesis-nav` (`nemesis_nav::nav_event_kind`):

| Kind | Name |
|---|---|
| 1 | `PART_STATE` |
| 2 | `OBJECT_COLLAPSED` |
| 3 | `LINK_STATE` |
| 4 | `BLOCKER_CYLINDER` |
| 5 | `BLOCKER_REMOVE` |
| 6 | `SEAT_OCCUPANCY` |
| 7 | `VEHICLE_GONE` |
| `0x8000` and up | the navigation backend's own |

### `EntityStateFlags`

| Bit | Flag | Since |
|---|---|---|
| 0 | `ALIVE` | 0.1 |
| 1 | `INCAPACITATED` | 0.1 |
| 2 | `CROUCHED` | 0.1 |
| 3 | `PRONE` | 0.1 |
| 4 | `IN_VEHICLE` | 0.1 |
| 5 | `SPRINTING` | 0.3 |
| 6 | `FIRING` | 0.3 |
| 7 | `SPOTTED` | 0.3 |

### `LocomotionDomain`

`Foot` (0), `Wheeled` (1), `Tracked` (2), `Amphibious` (3), `RotaryAir` (4), `FixedWingAir` (5), `Naval` (6),
`Stationary` (7).

## Nemesis to host: `WorldStepOutput`

| Field | Meaning |
|---|---|
| `tick` | the step just run |
| `commands` | one `AgentCommand` per active agent, in `AgentId` order |
| `query_requests` | `SpatialQueryRequest { request_id, from, to }` for the host to answer next tick |
| `state_hash` | FNV-1a hash of the runtime state after the step, for replay and test checks |

The runtime does not issue spatial query requests yet: `query_requests` is always empty, so a host gives line of
sight through the spatial proxy (`ObstacleDelta`) or a `NavWorld`.

### `AgentCommand`

| Field | Meaning |
|---|---|
| `agent_id`, `entity_id` | who the command is for |
| `move_dir`, `desired_speed` | normalised movement direction, speed in m/s |
| `aim_dir` | normalised aim direction |
| `actions` | `ActionFlags` (below) |
| `intent`, `intent_target_pos`, `intent_target_entity` | `HighLevelIntent` and its target, for hosts that drive their own behaviours |
| `vehicle_controls` | `VehicleControlAxes`: throttle, steer, pitch, roll, yaw rate and collective in `[-1, 1]`, brake in `[0, 1]` |
| `seat_command` | `None`, `Mount { vehicle_entity, preferred_seat }` (0 driver or pilot, 1 gunner, 2 and up passengers) or `Dismount` |
| `desired_slot` | a weapon or equipment slot, or `None` to keep the current one |

`HighLevelIntent`: `Idle` (0), `MoveTo` (1), `TakeCover` (2), `Engage` (3), `Suppress` (4), `Flank` (5),
`AssaultObjective` (6), `BoardVehicle` (7), `DismountVehicle` (8), `SupportAlly` (9).

### `ActionFlags`

| Bit | Flag | Since |
|---|---|---|
| 0 | `FIRE_PRIMARY` | 0.1 |
| 1 | `FIRE_SECONDARY` | 0.1 |
| 2 | `RELOAD` | 0.1 |
| 3 | `CROUCH` | 0.1 |
| 4 | `SPRINT` | 0.1 |
| 5 | `INTERACT` | 0.1 |
| 6 | `JUMP` | 0.1 |
| 7 | `PRONE` | 0.1 |
| 8 | `USE_GADGET` | 0.1 |
| 9 | `THROW_ORDNANCE` | 0.1 |
| 10 | `HEAL_OR_REVIVE` | 0.1 |
| 11 | `REPAIR` | 0.1 |
| 12 | `RESUPPLY` | 0.1 |
| 13 | `SPOT_TARGET` | 0.1 |
| 14 | `DEPLOY_CHUTE` | 0.1 |
| 15 | `ZOOM` | 0.1 |
| 16 | `FIRE_COUNTERMEASURE`: the seat's countermeasure weapon | 0.4 |
| 17 | `GEAR_UP`: an aeroplane's landing gear held up | 0.4 |
| 18 | `MELEE`: a melee swing, for example to breach a barrier the agent is stuck on | 0.4 |

## Replay file (`.nemreplay`)
Little-endian, written by `ReplayFile::encode` and read by `ReplayFile::decode` (`crates/nemesis-proto/src/replay.rs`).

| Part | Content |
|---|---|
| magic | `NEMR` |
| header | protocol major and minor (`u16` each), the world seed, the host capabilities |
| frames | per tick: the `WorldStepInput` and an optional expected state hash |

Agent commands are not recorded: a replay is re-run through the runtime, which must reproduce every recorded hash.

## C ABI (`nemesis-ffi`)
The library builds as `rlib`, `cdylib` and `staticlib`. The header is
[`crates/nemesis-ffi/include/nemesis.h`](../../crates/nemesis-ffi/include/nemesis.h).

- `NemesisWorldConfig::abi_version` must equal `nemesis_abi_version()`, which is `(major << 16) | minor` of the
  protocol version (`0x0000_0005` for 0.5). Take it from the library; never hard-code it. A mismatch returns
  `NEMESIS_ERR_INCOMPATIBLE_ABI_VERSION`; a wrong `struct_size` returns `NEMESIS_ERR_INVALID_STRUCT_SIZE`.
- Status codes: `NEMESIS_OK` (0), `NEMESIS_ERR_NULL_POINTER` (-1), `NEMESIS_ERR_INCOMPATIBLE_ABI_VERSION` (-2),
  `NEMESIS_ERR_INVALID_STRUCT_SIZE` (-3), `NEMESIS_ERR_INVALID_ARGUMENT` (-4).

| Function | Purpose |
|---|---|
| `nemesis_abi_version` | the ABI version to put in the config |
| `nemesis_world_create`, `nemesis_world_destroy` | the world's lifetime |
| `nemesis_world_step` | one tick: batched `NemesisStepInput` in, `NemesisStepOutput` out |
| `nemesis_world_set_objective`, `nemesis_world_set_skill_tier` | per-agent objective and skill |
| `nemesis_world_create_squad`, `nemesis_world_assign_squad` | flat squads |
| `nemesis_world_create_commander`, `nemesis_world_create_platoon`, `nemesis_world_create_squad_under`, `nemesis_world_upsert_zone` | the command hierarchy and its objectives |
| `nemesis_world_set_mode_name`, `nemesis_world_set_team_score`, `nemesis_world_set_round_state`, `nemesis_world_set_objective_charge`, `nemesis_world_clear_mode_state` | the game mode's public state (negative values mean unknown; charge 0 none, 1 armed, 2 destroyed) |
| `nemesis_world_navmesh_add_poly`, `nemesis_world_navmesh_connect`, `nemesis_world_navmesh_set_flags` | a polygon navmesh built from the host |
| `nemesis_world_set_debug_draw`, `nemesis_world_get_debug_draw` | debug lines and spheres |
| `nemesis_world_export_memory`, `nemesis_world_import_memory` | the tactical memory, kept across matches |
| `nemesis_world_export_replay` | the recorded `.nemreplay` |

The five mode-state functions are exported by the library but not yet declared in `nemesis.h`; a C host declares
them itself from `crates/nemesis-ffi/src/lib.rs`.

## Rust host extensions
A Rust host that links `nemesis-ai` drives `TacticalAgentManager` (`crates/nemesis-ai/src/combat.rs`) directly and
can give it more than the wire protocol carries:

| Call | What it gives |
|---|---|
| `set_nav_world(Box<dyn NavWorld>)` | the host's own navigation (below) |
| `set_concealment(Option<ConcealmentGrid>)` | the level's ground cover and foliage |
| `set_seat_eye(entity, Option<SeatEye>)` | a seat's gun or camera position and facing |
| `set_weapon_reading(agent, Option<WeaponReading>)` | the game's magazine and reserve counts |
| `set_perch_role(agent, PerchRole)` | a sniper, machine-gun or anti-tank role for perch use |
| `set_mode_state(Option<ModeState>)` | the mode's public state: team scores, time left, objective charges, objectives remaining |
| `team_plan(faction)` | reads the commander's latest `TeamPlan` |

### `NavWorld` (`crates/nemesis-nav/src/world.rs`)
- Required: `is_traversable` and `find_path`. Every other method has a default that reports "unsupported", so any
  `NavBackend` is a valid world through `BackendWorld`.
- Optional: `capabilities`, `nearest`, `raycast`, `posture_at` (the lowest posture a place leaves room for:
  `NavPosture::Crouch` / `Prone` under a low ceiling; a bot on foot takes it there and ahead on its way, at least
  0.8 m and as far as it moves in 0.25 s plus 0.4 m, not on a jump; default `Stand`), `plan` (multimodal legs: foot, swim, parachute, ground, boat,
  helicopter, plane), `refine_leg`, `check_plan`, `release_plan`, `reserve_seat`, `release_seat`, `observe`,
  `apply_event`, `version`, and the tactical queries `cover`, `visible`, `exposure`, `perches`, `perch_valid`,
  `lanes` and `avoid`.
- `nemesis_ai::LegExecutor` walks a plan leg by leg and replans when the world's `version` moves, a check fails, the
  goal moves or progress stops.
- `nemesis_nav::conformance` (feature `conformance`, for dev-dependencies) is the test suite every `NavWorld` must
  pass.
