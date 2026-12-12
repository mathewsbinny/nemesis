# Engine & Game Integration Model

> **Document Status**: Proposed Architecture (Phase 0 — Pre-Implementation)
> This document defines how external games, engines, and simulations integrate with Nemesis without coupling Nemesis to any specific engine SDK or runtime.

---

## 1. Integration Philosophy

Nemesis treats every host—whether a custom Rust game, an Unreal/Unity/Godot/idTech/Frostbite-class engine, a legacy C++ mod, or Nemesis's own headless simulator—as an **Adapter** implementing a standardized, versioned contract.

Key rules:
1. **No Engine SDKs in Nemesis**: Host-specific glue lives outside the Nemesis core (in game-side plugins or dedicated external adapter repositories).
2. **Snapshot-In / Command-Out**: Communication happens at clean tick boundaries via batched, serializable data structures rather than chatty per-entity virtual callbacks.
3. **Explicit Capability Negotiation**: Hosts declare what they support; Nemesis degrades gracefully when optional capabilities are absent.
4. **Versioned Contracts**: All protocol schemas and C ABI structs carry explicit major/minor version headers.

---

## 2. Standardized Interface Contracts

The `nemesis-proto` crate defines the canonical data contracts exchanged across the integration boundary:

### 2.1 Capability Manifest (Handshake)
On initialization, the host adapter registers a `HostCapabilities` manifest declaring:
- **Coordinate System & Units**: Adapters normalize coordinates into Nemesis's canonical right-handed metric frame at the boundary.
- **Spatial & Navigation Proxy (Preferred)**: Whether the host exports or streams a lightweight spatial proxy (navmesh tiles, simplified static/dynamic occlusion volumes, terrain heightfield) to Nemesis for **0-tick local LOS, cover, and pathfinding queries**, plus incremental destruction/obstacle delta events.
- **Host-Delegated Spatial Queries (Fallback)**: When an adapter cannot export geometry (e.g., early integration bring-up or closed-box engines), whether the host can answer batched LOS raycasts, sphere overlaps, or path queries asynchronously on the next tick.
- **Control Granularity**: Whether the host accepts high-level intents (`MoveTo(pos)`, `Engage(entity)`) or low-level motor inputs (`MoveDir`, `LookAngles`, `ActionFlags`).
- **Domain Features**: Support for vehicles, multi-crew seats, destructible terrain, dynamic obstacles, audio events, or environmental visibility (fog, smoke, day/night).

### 2.2 Host -> Nemesis (Observations & Events)
Each tick (or on change), the host submits a `WorldStepInput`:
- **`Tick` & `DeltaTime`**: Authoritative simulation step and elapsed time.
- **Entity Deltas**: Spawned, updated, and despawned entities (`EntityId`, transform, velocity, bounding volume, faction, health/status flags, capability profile ID, parent/vehicle attachment).
- **Game Events**: Discrete occurrences such as `DamageTaken`, `SoundEmitted`, `ProjectileFired`, `ObjectiveStateChanged`, `ZoneControlChanged`, `ObstacleModified`, `VoiceOrRadioMessage`.
- **Query Responses**: Answers to batched spatial/LOS/path queries requested by Nemesis on the previous tick.
- **Environment State**: Global or zoned conditions (visibility range, weather, lighting, hazards).

### 2.3 Nemesis -> Host (Commands & Queries)
After stepping, Nemesis returns a `WorldStepOutput`:
- **Agent Commands**: Ordered per-agent command structs supporting both:
  - *Low-level motor commands*: movement vector, stance, aim target/direction, action/fire/interact flags, vehicle throttle/steer/turret inputs.
  - *High-level intent commands* (for engines with built-in animation/locomotion controllers): `NavigateTo`, `TakeCoverAt`, `AimAt`, `UseAbility`, `BoardVehicle`.
- **Spatial Query Requests**: Batched LOS raycasts or nav queries for the host to resolve before the next tick (used when Nemesis does not hold local collision/nav geometry).
- **Debug Draw Primitives** *(Optional)*: Lines, spheres, labels, and path polylines for live in-engine visualization.
- **Telemetry Stream** *(Optional)*: Structured decision traces and metrics.

### 2.4 Navigation Worlds (`NavWorld`, protocol 0.2)
Hosts with their own navigation (a navmesh library, an engine's native planner) plug it in as a `nemesis_nav::NavWorld`; `TacticalAgentManager::set_nav_world` takes it as a `Box<dyn NavWorld>`. Without one the manager moves agents exactly as before (`NavBackend` / grid paths).
- **Required**: `is_traversable` and `find_path` (single domain, priced by a `CostOverlay`). Everything else has a default that reports "unsupported", so a waypoint graph is a valid world (`BackendWorld<B: NavBackend>` wraps any `NavBackend`; `WorldAsBackend` goes the other way).
- **Multimodal plans**: `plan` returns legs (`NavLeg`: foot, swim, parachute, ground, boat, heli, plane), each with its vehicle, seat and role, points (with ladder / jump / drop / breach / door actions) and the transitions between them (board, dismount, beach, dock, take off, land, parachute, swim). Legs may arrive unrefined (`refine_leg` fills them in when the agent reaches them); `check_plan` says when a plan no longer holds (world changed, vehicle gone or moved, seat taken, reservation lost); seats are reserved through the world (`reserve_seat` / `release_seat`).
- **Execution**: `nemesis_ai::LegExecutor` walks a plan leg by leg, emitting locomotion, `SeatCommand::Mount` / `Dismount`, vehicle axes, `JUMP`, `INTERACT` and `DEPLOY_CHUTE`, and replans when the world's `version` moves, a check fails, the goal moves or progress stops. The host reports seating through `EntityStateFlags::IN_VEHICLE` and keeps a seated soldier's transform on its vehicle.
- **Tactics** (optional, by `capabilities`): cover, line of sight, exposure, perches by role (sniper, machine gun, anti-tank) and lanes from a spawn area to an objective. The manager uses them for perch use (`set_perch_role`: one bot per perch, relocation when compromised, occupied, destroyed or after hits; the world's perches seed the faction's learned perches) and for anti-mobbing (approach slots per squad and objective, a lane per slot, a crowding overlay over routes already taken, seeded per-agent jitter; `NavTuning`). With a world, local separation is one-way (an agent gives way only to allies of lower entity index), so two allies cannot hold each other off a door.
- **Costs**: the manager prices plans with `TacticalOverlay` (threats from each agent's beliefs per mode and radius, learned death zones, crowding, distance from the assigned lane, jitter), in per mille of the time spent at a point. Helicopter legs pay 1000 per threat by default; `set_nav_tuning` changes every weight.
- **Events**: navigation changes travel in `WorldStepInput::events` as `WorldEvent::Nav(NavEventRecord)` (part states, collapses, doors and links, cylinder blockers, seat occupancy, vehicles gone; kinds 0x8000 and up are the host's own). The manager applies them to its world each tick and passes the vehicles' poses to `observe`, so a replay alone reproduces the navigation world.

### 2.5 Mode State (round BOT-35, optional)
The theatre commander can read the game mode's state. Everything in it must be information every player sees (HUD, scoreboard); it is optional and backward compatible, so a host that sends none gets the commander's Normal posture.
- **Rust**: `TacticalAgentManager::set_mode_state(Option<ModeState>)` (or `mode_state_mut()` to edit in place). `ModeState` holds the mode's name, a `TeamScore` per team (tickets, starting tickets, flags held; each `Option`), `time_left_s`, an `ObjectiveState` per zone (`ChargeState::None` / `Armed` / `Destroyed`) and `objectives_remaining` (the attackers' objectives left in the match; `Some(1)` is the last). Zones are the ids passed to `upsert_zone_objective`.
- **C ABI**: `nemesis_world_set_mode_name`, `nemesis_world_set_team_score` (negative = unknown), `nemesis_world_set_round_state` (time left, objectives remaining; negative = unknown), `nemesis_world_set_objective_charge` (0 none, 1 armed, 2 destroyed) and `nemesis_world_clear_mode_state`.
- **Reading the plan**: `TacticalAgentManager::team_plan(faction)` returns the latest `TeamPlan` (posture, per-objective enemy estimate, need and committed strength, and each unit's task with its priority, risk and rules of engagement); `commander_config_mut()` changes the allocation settings. A destroyed objective invalidates the squad orders on it.

---

## 3. Supported Integration Topologies

Nemesis is designed to support four integration modes using the same underlying `nemesis-proto` contract:

```mermaid
flowchart LR
    subgraph M1["1. Native Rust"]
        RHost["Rust Game / Sim"] <-->|"Direct Crate API"| RCore["nemesis-core"]
    end

    subgraph M2["2. In-Process C ABI"]
        CHost["C / C++ / C# Engine"] <-->|"extern C (.dll/.so)"| FFI["nemesis-ffi"] --> RCore2["nemesis-core"]
    end

    subgraph M3["3. Out-of-Process IPC"]
        EHost["Game Process"] <-->|"Shared Memory / Local Socket"| IPC["nemesis-ipc Daemon"] --> RCore3["nemesis-core"]
    end

    subgraph M4["4. Headless Sim"]
        Sim["nemesis-sim"] <-->|"Direct Crate API"| RCore4["nemesis-core"]
    end
```

### 3.1 Native Rust Integration (Zero Overhead)
- **Target**: Rust games, Bevy/custom engines, and `nemesis-sim`.
- **Mechanism**: Direct workspace/crate dependency on `nemesis-core`, `nemesis-ai`, and `nemesis-nav`.
- **Pros**: Zero marshaling cost, full type safety, direct access to traits and custom evaluators.

### 3.2 In-Process C ABI Plugin (`nemesis-ffi`)
- **Target**: C++, C, C# (Unity/Godot), Unreal Engine plugins, legacy FPS mods (similar to Omni-bot's DLL model, but with a stable C ABI instead of C++ virtual classes).
- **Mechanism**: Nemesis compiles to a dynamic (`.dll`/`.so`/`.dylib`) or static library exposing a minimal, versioned `extern "C"` API:
  - `nemesis_abi_version()`
  - `nemesis_world_create(config, capabilities) -> *mut NemesisWorld`
  - `nemesis_world_destroy(world)`
  - `nemesis_world_step(world, input_buf, input_len, output_buf_out, output_len_out) -> NemesisStatus`
- **Data Marshaling**: Rather than hundreds of fine-grained FFI calls per tick, host and core exchange compact, versioned flat buffers (or `#[repr(C)]` POD arrays) in a single call per tick. This minimizes FFI boundary crossings and simplifies bindings in C++, C#, Python, or Zig.

### 3.3 Out-of-Process Integration (`nemesis-ipc`, Future)
- **Target**: Closed-source games with injected/external bridges, multi-process server architectures, or environments where crash isolation or independent language runtimes are desired.
- **Mechanism**:
  - **Shared-Memory Ring Buffers** for high-frequency, low-latency observation/command exchange on the same machine.
  - **Local Sockets / Named Pipes** for control-plane handshakes, live debugging, and cross-process telemetry streaming.
- **Note**: Async I/O and framing live strictly in `nemesis-ipc`; the core simulation engine remains synchronous.

### 3.4 Headless Standalone Simulation (`nemesis-sim`)
- **Target**: AI development, CI regression testing, tactical/strategic balancing, and benchmarking without any game engine.

---

## 4. Handling Diverse Engine Capabilities

Not every game engine exposes the same primitives. Nemesis handles asymmetry explicitly:

| Capability | Optimal Integration (Owned Proxy) | Host-Delegated / Minimal Fallback |
| :--- | :--- | :--- |
| **Navigation** | Host loads/streams NavMesh/Waypoint tiles into `nemesis-nav` with dynamic tile invalidation. | Host answers deferred path queries, or Nemesis uses local steering + obstacle avoidance. |
| **Line of Sight** | Host exports simplified occlusion/terrain proxy for **0-tick local raycasts** inside Nemesis. | Host answers batched LOS raycasts (1-tick latency), or Nemesis approximates occlusion from entity/obstacle bounds. |
| **Concealment** (BOT-17) | Host gives the level's ground cover (`ConcealmentGrid`: ~1 m cells of ground height, grass height, density, grass view distance; foliage volumes) and the human's grass setting (`GrassView`); entity flags `CROUCHED` / `PRONE`, `SPRINTING`, `FIRING`, `SPOTTED` (protocol 0.3) sharpen it. | No grid: no grass anywhere; stance and cues from Nemesis's own agents' commands and velocities only. |
| **Cover / Tactics** | Derived in 0-tick directly from the owned spatial proxy + optional tagged cover hints. | Inferred dynamically from observed obstacle bounds relative to threat vectors. |
| **Vehicles** | Host exposes seat slots and vehicle kinematics; modeled via sparse components + local `CommandNode`. | Treated as standard entities with locomotion capability profiles; crew logic disabled. |
| **Dynamic Destruction** | Host emits `ObstacleModified` / occlusion & nav-tile delta events updating the spatial proxy. | Static navigation assumption; stuck-detection triggers local rerouting. |

---

## 5. Versioning & Compatibility Strategy

- **Protocol Versioning**: `nemesis-proto` uses `(major, minor)` protocol versions.
  - Minor versions may only add optional fields or new enum variants with safe defaults.
  - Major versions indicate breaking wire/ABI changes and are rejected cleanly during handshake.
  - History: 0.1 the first protocol; 0.2 adds `WorldEvent::Nav` (replay tag 3); 0.3 adds the entity flags `SPRINTING`,
    `FIRING`, `SPOTTED` (bits 5-7); 0.4 adds the action flags `FIRE_COUNTERMEASURE`, `GEAR_UP`, `MELEE` (bits 16-18);
    0.5 adds `EntityUpdate::faction` and `::domain` (side and domain on every update; `None` keeps them; a replay
    frame carrying them ends in tag 2, which a 0.4 reader refuses cleanly). Replays recorded with 0.1 still decode; a
    host that tests only the action bits it knows ignores newer ones (`crates/nemesis-proto/tests/wire_contract.rs`,
    `CHANGELOG.md`).
  - Side changes: an observed entity (a human) changes side in place on its update. An autonomous agent is bound to
    its side at registration (command node, squad, objective): re-add it on a side change.
- **C ABI Stability**: `nemesis-ffi` exports explicit struct sizes and ABI version checks on creation to prevent silent memory corruption from mismatched headers and binaries.

---

## 6. Open Questions
- **Wire Format for Batched FFI/IPC**: Should batched tick payloads use `#[repr(C)]` flat arrays (zero-copy, trivial in C/C++), a zero-copy schema format (e.g., FlatBuffers / `rkyv`), or a compact binary codec (`postcard` / `bincode`)? Trade-off: `#[repr(C)]` is simplest for C/C++ in-process FFI, while a schema-versioned format is safer for out-of-process IPC and long-lived replay files. We may use `#[repr(C)]` POD slices for FFI and a versioned binary schema for IPC/replays.
- **Coordinate System Normalization**: Should Nemesis require adapters to convert to a single canonical coordinate frame (right-handed, Z-up or Y-up, meters) at the boundary, or support configurable axis transforms inside the core? Recommendation: **Convert at the adapter boundary** so core math and spatial algorithms remain simple and bug-free.
