---
title: Integrate a host
type: how-to
audience: developer
status: current
owner: ffi
last-reviewed: 2026-12-12
---
# Integrate a host

Connect a game, engine or simulator to Nemesis so that Nemesis drives some of its characters. The host stays in
charge of the world: it sends what happened each tick and applies the commands Nemesis returns. The fields are listed
in the [protocol reference](../reference/protocol.md).

## Prerequisites
- The host can run a fixed step (or can map its frame to one) and knows each character's position, velocity,
  health, faction and stance.
- For a Rust host: Rust 1.100.0 (`rust-toolchain.toml`). For any other language: a C ABI and the
  `nemesis_ffi` library built for the host's target (`x86_64` or `i686`).
- You have read the [behaviour rules](../reference/behaviour.md#1-behaviour-rules): a host must give bots only what a
  human in their seat could know.

## Steps

### 1. Add the dependency
- **Rust:** depend on the crates by git revision, so a build is reproducible:

  ```toml
  [dependencies]
  nemesis-proto = { git = "https://github.com/<owner>/nemesis", rev = "<commit>" }
  nemesis-core = { git = "https://github.com/<owner>/nemesis", rev = "<commit>" }
  nemesis-ai = { git = "https://github.com/<owner>/nemesis", rev = "<commit>" }
  ```

- **C, C++ or C#:** build `nemesis-ffi` (`cargo build --release -p nemesis-ffi`, adding `--target` for 32-bit),
  link the `cdylib` or `staticlib`, and include `crates/nemesis-ffi/include/nemesis.h`.

### 2. Convert at the boundary
Convert positions and directions to Nemesis's frame (right-handed, Z up, metres) when you send them, and back when you
apply commands. Nothing inside Nemesis converts axes.

### 3. Create the world
- **Rust:** create a `NemesisRuntime` with a `RuntimeConfig` (seed, `HostCapabilities`, replan budget, whether to
  record a replay), and a `TacticalAgentManager` (`nemesis_ai::combat`) with the level bounds, grid cell size,
  agent radius, ground height, `SensorConfig` and `TelemetryMask`. The manager is the controller the runtime calls
  for each agent.
- **C ABI:** fill a `NemesisWorldConfig`. Set `abi_version` to `nemesis_abi_version()` and `struct_size` to
  `sizeof(NemesisWorldConfig)`, then call `nemesis_world_create`. Check the returned `NemesisStatus`.

### 4. Describe the level
Give Nemesis the level once, then its changes:
- obstacles as `ObstacleDelta`s (with `provides_spatial_proxy`), or answers to its `SpatialQueryRequest`s (with
  `supports_host_raycasts`);
- navigation: a `NavWorld` (Rust, `set_nav_world`) or a polygon navmesh (C ABI, `nemesis_world_navmesh_*`). Without
  either, agents use Nemesis's own grid;
- objectives (`nemesis_world_upsert_zone`), and the command hierarchy: a commander per team, squads, and which agent
  is in which squad.

### 5. Step every tick
1. Build a `WorldStepInput` (C: `NemesisStepInput`): this tick's spawns (with `autonomous` set for the characters
   Nemesis drives), updates, despawns, obstacle changes and events.
2. Call `runtime.step(&input, &mut manager)` (C: `nemesis_world_step`).
3. Apply each `AgentCommand` to its character: movement, aim, `ActionFlags`, seat commands and vehicle axes. Map the
   action bits your game supports and ignore the others.
4. Send the game's mode state when it changes (scores, time left, objective charges) and only what every player
   sees.

### 6. Keep what bots learned (optional)
At the end of a match, export the tactical memory (`nemesis_world_export_memory`, or `TacticalMemory::encode`) and
import it at the start of the next match on the same level.

## Check
- Record a replay (`record_replay`), export it (`nemesis_world_export_replay`, or `runtime.export_replay()`) and check
  that `nemesis_sim::verify_replay` reproduces every tick's hash without the game. A mismatch means the host sent
  something it did not record, or read a clock or a random source outside the input.
- Inspect it with the replay inspector:

  ```powershell
  cargo run --release -p nemesis-sim --bin nemesis-inspect -- match.nemreplay
  ```

- If the host implements `NavWorld`, run the `nemesis_nav::conformance` suite in its tests (feature `conformance`).
