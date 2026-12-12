---
title: Architecture
type: explanation
audience: developer
status: current
owner: workspace
last-reviewed: 2026-12-12
---
# Architecture

Nemesis is a deterministic, snapshot-in, command-out core. A host (a game, an engine or the headless simulator) sends
what happened in a tick; Nemesis decides for every agent it drives and returns one command each. Nothing in the core
calls back into the host during a tick, reads a clock or draws an unseeded random number, so any run can be replayed
from its inputs.

```mermaid
flowchart LR
    Host["Host: game, engine or nemesis-sim"] -->|"WorldStepInput"| Runtime["nemesis-core: NemesisRuntime"]
    Runtime -->|"decide() per agent"| AI["nemesis-ai: TacticalAgentManager"]
    AI --> Nav["nemesis-nav: NavWorld / NavBackend"]
    Runtime -->|"WorldStepOutput"| Host
    FFI["nemesis-ffi: C ABI"] --- Runtime
```

## The crates
Six crates, with no third-party dependencies.

| Crate | Holds | Depends on |
|---|---|---|
| `nemesis-proto` | the wire contract: ids, math, `WorldStepInput` / `WorldStepOutput`, `HostCapabilities`, the `.nemreplay` codec | nothing |
| `nemesis-core` | `NemesisRuntime` and its tick pipeline, sparse-set component tables, the spatial proxy, the budgeted scheduler, seeded RNG streams (SplitMix64 + Xoshiro256++), agent lifecycle and LOD tiers | `nemesis-proto` |
| `nemesis-nav` | `NavBackend` (grid, waypoint graph, polygon navmesh), A*, path smoothing and the funnel, steering and stuck detection, the multi-domain `NavWorld` contract and its conformance suite | `nemesis-proto`, `nemesis-core` |
| `nemesis-ai` | perception and concealment, the decision engine, combat and aim, the command graph, squads and game squads, the theatre commander, vehicles and domain controllers, learning, telemetry; `TacticalAgentManager` ties them together | `nemesis-proto`, `nemesis-core`, `nemesis-nav` |
| `nemesis-sim` | the headless `SimArena`, `run_scenario`, `verify_replay`, and the `nemesis-inspect` and `nemesis-bench` tools | `nemesis-proto`, `nemesis-core` (tests add `nemesis-nav`, `nemesis-ai`) |
| `nemesis-ffi` | the versioned C ABI (`rlib`, `cdylib`, `staticlib`) and `include/nemesis.h` | every crate except `nemesis-sim` |

The workspace forbids `unsafe` code; only `nemesis-ffi` allows it, and each `unsafe` block there carries a
`// SAFETY:` comment.

## One tick
`NemesisRuntime::step` (`crates/nemesis-core/src/runtime.rs`) runs fixed phases in order:

1. **Ingest:** apply the host's spawns, updates, despawns, obstacle changes and events to the world tables and the
   spatial proxy.
2. **Lifecycle:** move agents between spawned, active, suspended, incapacitated and despawned from the observed flags
   and health.
3. **Schedule:** the round-robin scheduler picks which agents get an expensive replan this tick
   (`WorkBudget::max_items_per_tick`), so many agents never replan on the same tick.
4. **Decide:** the controller's `begin_tick` runs once, then `decide` runs for each active agent in `AgentId` order,
   with that agent's own RNG stream and a read-only `WorldView`.
5. **Commit:** commands are collected in `AgentId` order.
6. **Hash and record:** an FNV-1a hash of the state is computed and, when recording, the tick's input and hash are
   appended to the replay.

`step_parallel` runs phase 4 on scoped threads with a `SyncAgentController` and merges the results in `AgentId`
order; its hashes equal those of the single-threaded `step` (tested at 500 agents).

## Where the intelligence sits
The runtime knows nothing about soldiers. The behaviour lives in the controller, normally
`nemesis_ai::combat::TacticalAgentManager`, which implements `AgentController`. Its layers are described in
[AI layers](ai-layers.md) and its required behaviour in the [behaviour reference](../reference/behaviour.md).

Navigation is pluggable. With a host's `NavWorld` (for example a navmesh library with vehicles, seats and tactical
queries) the manager plans through it and walks the plans with the leg executor. Without one, it uses a polygon
`NavMesh` built through the C ABI, or a grid it builds from the spatial proxy.

## Determinism
- Time advances only in ticks.
- Every random draw comes from a stream seeded from the world seed and the agent, so adding an agent does not change
  another agent's draws.
- Iteration that affects state uses ordered collections or dense ids, never hash-map order.
- Results are bit-identical on one platform. The recorded hashes in `crates/nemesis-sim/tests/goldens/` are for
  Windows, where x86_64 and i686 agree. CI runs the tests on 64-bit Linux and 32-bit Windows.

See [simulation and replay](simulation-and-replay.md) for how this is tested.

## Not built
- An out-of-process transport (shared memory or sockets): no host needs one yet.
- Host-answered spatial queries: the protocol carries them, but the runtime never issues a request.
- A graphical replay viewer: `nemesis-inspect` prints summaries and JSON lines.
