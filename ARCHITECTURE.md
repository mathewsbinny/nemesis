# System Architecture

> **Document Status**: Proposed Architecture (Phase 0 — Pre-Implementation)
> This document defines the proposed architectural boundaries, execution model, data flow, and planned Rust workspace layout for Nemesis. No crates described below have been implemented yet.

---

## 1. High-Level Architecture

Nemesis is structured as a **deterministic, snapshot-driven autonomous intelligence core** surrounded by optional **simulation**, **tooling**, and **engine adapter** layers.

```mermaid
flowchart TB
    subgraph Host["External Host (Any Game Engine / Simulator / Test Harness)"]
        EngineState["Host World State & Physics"]
        Adapter["Engine Adapter (Native Rust / C ABI / IPC)"]
    end

    subgraph Core["Nemesis Core Runtime (Synchronous, Deterministic)"]
        Ingest["1. Observation & Event Ingestion"]
        World["World Model & Spatial Index"]
        Perception["2. Perception & Belief Update"]
        Command["3. Hierarchical Command (Strategic -> Platoon -> Squad)"]
        Decision["4. Individual Decision-Making (BT / Utility / HFSM)"]
        Tactics["Tactical & Combat Reasoning"]
        Nav["5. Navigation & Locomotion Planning"]
        Emit["6. Command & Intent Emission"]
    end

    subgraph Support["Headless & Observability"]
        Sim["Headless Synthetic Simulator"]
        Telemetry["Telemetry & Replay Recorder"]
    end

    EngineState <--> Adapter
    Adapter -->|"WorldDelta + Events"| Ingest
    Ingest --> World
    World --> Perception
    Perception --> Command
    Command -->|"Orders & Constraints"| Decision
    Perception --> Decision
    Decision <--> Tactics
    Decision --> Nav
    Nav --> Emit
    Emit -->|"AgentCommands + Queries"| Adapter
    Sim -.->|"Implements Host Contract"| Ingest
    Emit -.-> Sim
    Core -.->|"Structured Trace Events"| Telemetry
```

---

## 2. Core Architectural Domains & Boundary Decisions

The prompt identifies 15 candidate domains. Splitting all 15 into separate crates prematurely would create heavy boilerplate, circular dependency pressure, and slow iteration. Instead, Nemesis groups cohesive domains into **internal modules within a small number of well-scoped crates**.

### Proposed Domain-to-Crate Mapping

| Proposed Crate | Domains Covered | Rationale |
| :--- | :--- | :--- |
| **`nemesis-core`** | Core runtime & agent lifecycle, World state & entity representation, Perception & sensory systems, Environmental awareness, Deterministic scheduler & RNG, Telemetry hooks | Tightly coupled data structures (generational IDs, entity tables, spatial queries, belief maps, tick loop). Keeping these together enables cache-friendly data-oriented storage without FFI/trait overhead. |
| **`nemesis-nav`** | Navigation graphs/meshes, Pathfinding (A*, corridor smoothing), Local steering & obstacle avoidance, Multi-domain locomotion (infantry, wheeled/tracked, air, naval) | Navigation has distinct algorithmic and geometric concerns and may pull in specialized math/spatial crates. Separating it allows hosts to swap in engine-native navigation cleanly. |
| **`nemesis-ai`** | Behavior & decision-making (Utility, BT, HFSM), Combat intelligence & threat assessment, Tactical reasoning (cover, flanking, suppression), Squad coordination, Strategic command & orchestration, Vehicle & combined-arms intelligence | All reasoning layers share common abstractions (blackboards/beliefs, evaluators, orders, reports, intent). Keeping individual, tactical, squad, and strategic reasoning in one crate with internal modules avoids artificial walls between echelons while keeping each layer optional. |
| **`nemesis-proto`** | Adapter contracts, Observation/Command/Event schemas, Capability negotiation manifests, Versioned serialization & replay formats | Pure data definitions and traits with minimal dependencies. Shared by `nemesis-core`, `nemesis-ffi`, `nemesis-sim`, and external adapters. |
| **`nemesis-sim`** | Headless simulation engine, Synthetic environments (2D/3D arenas, terrain, cover, simple kinematics/combat), Deterministic scenario runner, Assertions & regression harnesses, Benchmarking fixtures | Provides a zero-engine development and CI verification environment. Depends on `nemesis-core`, `nemesis-nav`, `nemesis-ai`, `nemesis-proto`. |
| **`nemesis-ffi`** | C ABI (`extern "C"`) bindings, Opaque handle management, Batched binary/struct marshaling, Header generation (`cbindgen`) | Isolates `unsafe` code and C ABI stability guarantees away from pure Rust crates. |
| **`nemesis-ipc`** *(Deferred until Phase 4+)* | Out-of-process transport (shared memory ring buffers, local sockets/named pipes), Async I/O bridge outside the core loop | Only introduced when an out-of-process integration requires it; never linked into the synchronous core. |

> **Design Note on Microcrates**: In Phase 1, the workspace starts with only `nemesis-proto`, `nemesis-core`, and `nemesis-sim`. `nemesis-nav`, `nemesis-ai`, and `nemesis-ffi` are added in subsequent phases as real code demands them.

---

## 3. Core Abstractions

### 3.1 Identity & Handles
All runtime objects are referenced via lightweight, `Copy`, generational 64-bit handles (`EntityId`, `AgentId`, `CommandNodeId`, `FactionId`, `OrderId`, `ZoneId`).
- Prevents dangling references across ticks when entities are destroyed and slots are reused.
- Enables deterministic ordering and dense array indexing.

### 3.2 Minimal Sparse-Set Component Storage
Rather than a monolithic `Agent` struct bloated with dozens of `Option<T>` fields for every possible capability, `nemesis-core` uses lightweight, internal **typed sparse-set component tables** (`ComponentTable<T>` indexed by `EntityId`):
- Heterogeneous entities—infantry, armored vehicles, aircraft, stationary emplacements, drones, or abstract objectives—only allocate storage for the components they actually possess (`Transform`, `Kinematics`, `SensorSuite`, `WeaponLoadout`, `CrewSlots`, `CommandNode`, `BeliefState`).
- Provides cache-friendly iteration and clean combined-arms composition without pulling in a heavy full-featured game-engine ECS.

### 3.3 World State & Owned Spatial Proxy
Nemesis separates **Ground Truth (Observed World)** from **Perceived State (Belief World)**:
- **Observed World**: The latest authoritative entity/event deltas provided by the host adapter (transforms, velocities, health/status, faction, dynamic obstacles, objectives, environmental conditions).
- **Owned Spatial Proxy**: To enable **0-tick local spatial queries** (line-of-sight, cover evaluation, flanking corridors) without stalling host physics threads or incurring multi-tick round-trip latency, `nemesis-core`/`nemesis-nav` can hold a lightweight, engine-agnostic spatial proxy (navmesh tiles + simplified static/dynamic occlusion/collision bounds + terrain heightfield) populated via one-time load and incremental obstacle/destruction deltas. Host-delegated raycasts remain supported as an explicit fallback when an adapter cannot export geometry.
- **Belief World**: Per-agent and per-`CommandNode` scoped memory of detected contacts, last-known positions, confidence scores, decay timers, and inferred threats.

### 3.4 Agent Lifecycle
Every autonomous agent follows an explicit state machine:

```
Unregistered -> Spawned -> Active -> [Suspended / Incapacitated] -> Despawned
```

1. **Spawned**: Adapter registers entity and capability components; Nemesis allocates agent state, attaches decision brain and optional `CommandNode` membership, and initializes deterministic RNG stream derived from `(world_seed, agent_id)`.
2. **Active**: Participates in fixed-timestep tick phases (perception -> command -> decision -> locomotion -> command emission).
3. **Suspended / Incapacitated**: Retains identity and command slot (e.g., downed, stunned, boarding a vehicle, or LOD-throttled) without emitting active combat/movement commands.
4. **Despawned**: Cleanly releases claimed objectives/cover slots, notifies parent `CommandNode` of loss (triggering succession if needed), and frees runtime storage.

---

## 4. Execution Model & Technical Direction

### 4.1 Synchronous Deterministic Core & Budgeted Multi-Rate Scheduling
- **No `async` in the core**: Async runtimes add scheduling nondeterminism, lifetime friction, and overhead that provide no benefit to CPU-bound simulation ticks.
- **Fixed-timestep ticks**: The host calls `runtime.step(dt_ticks, &observations)`.
- **Deterministic Staggered / Budgeted Multi-Rate Scheduling**: Different intelligence horizons run at different cadences (steering every tick, tactical reasoning every few ticks, strategic assessment every few seconds). To avoid "thundering herd" frame-time spikes when many units or commanders replan on the same tick, expensive operations (long-range pathfinding, cover searches, influence map diffusion, higher-echelon replanning) are governed by **fixed per-tick work budgets** using deterministic round-robin/priority queues. Inter-echelon orders and reports use deterministic tick-stamped queues so delivery timing is always reproducible.

### 4.2 Phase-Based Pipeline & Parallelism
Each tick executes in deterministic, non-overlapping phases:

1. **Ingest Phase (Sequential)**: Apply host world deltas, events, dynamic geometry/obstacle updates, and any fallback spatial query responses; update spatial indices.
2. **Perception Phase (Parallelizable per Agent)**: Update sensory memory, threat scoring, and contact confidence from immutable world snapshots and the owned spatial proxy.
3. **Command Phase (Top-Down by Command Graph Depth)**: Budgeted `CommandNode` updates process tick-stamped reports and emit orders/constraints to subordinate nodes.
4. **Decision Phase (Parallelizable per Agent)**: Agents evaluate their unified Utility + Hierarchical Task brains (or custom `Brain` implementations) against their belief state and active orders, producing intents across orthogonal channels.
5. **Navigation & Motor Phase (Parallelizable per Agent)**: Compute budgeted path requests, local steering, aim/engagement intents, and vehicle control inputs.
6. **Commit & Emit Phase (Sequential)**: Resolve resource contentions (e.g., two agents claiming the same cover point), flush telemetry/replay records, and emit ordered `AgentCommand` batches to the host.

**Determinism under parallelism**: Parallel phases (2, 4, 5) read immutable snapshots and write only to agent-private output buffers. Phase 6 merges outputs in deterministic `AgentId` order. Parallel execution (e.g., via `rayon`) is an opt-in feature flag; single-threaded execution is always supported and must produce bit-identical results.

### 4.3 Memory & Performance Strategy
- **Sparse-set component tables**: Store hot per-entity data in dense contiguous arrays indexed by slot to optimize spatial queries and perception sweeps.
- **Zero-allocation hot loops**: Reuse scratch buffers and query arenas across ticks.
- **LOD (Level of Detail) Tiers**: Support configurable AI fidelity tiers (Full Tactical, Simplified, Abstract/Strategic-Only) so distant forces remain simulated without burning per-tick tactical CPU.

---

## 5. Planned Rust Workspace Structure

> **Note**: This structure is a **proposed blueprint**, not yet materialized on disk. Crates will be created incrementally as their corresponding roadmap phases begin.

```text
nemesis/
├── Cargo.toml                 # Workspace manifest, shared lints & dependency versions
├── README.md
├── ARCHITECTURE.md
├── DESIGN_PRINCIPLES.md
├── AI_ARCHITECTURE.md
├── INTEGRATION.md
├── SIMULATION.md
├── ROADMAP.md
├── CONTRIBUTING.md
├── RESEARCH/
│   └── OMNI_BOT.md
├── docs/                      # Future ADRs (Architecture Decision Records) & specs
├── crates/
│   ├── nemesis-proto/         # Versioned schemas, IDs, adapter traits, replay format
│   ├── nemesis-core/          # Runtime, world model, spatial index, perception, scheduler
│   ├── nemesis-nav/           # Navigation backends, pathfinding, steering, multi-domain movement
│   ├── nemesis-ai/            # Decision paradigms, combat, tactics, squads, strategic command
│   ├── nemesis-sim/           # Headless simulator, synthetic worlds, scenario test runner, benches
│   ├── nemesis-ffi/           # C ABI dynamic/static library & generated C headers
│   └── nemesis-ipc/           # (Future) Out-of-process shared-memory / socket transport
└── examples/                  # Small standalone headless examples (e.g., duel, squad_flank)
```

---

## 6. Key Architectural Trade-Offs & Open Questions

| Decision | Chosen Approach | Trade-Off / Risk |
| :--- | :--- | :--- |
| **Owned Spatial Proxy vs. Host Raycasts** | Owned lightweight spatial/occlusion proxy (0-tick local queries) + host-delegated fallback | Requires host adapters to export/stream simplified nav/occlusion geometry for full tactical fidelity, but eliminates 1-tick query stalls and guarantees headless parity and safe parallelism. |
| **Holonic Command Graph vs. Fixed Echelons** | Recursive `CommandNode` contract with configurable echelon policies | Slightly more abstract upfront than hardcoded Squad/Platoon structs, but cleanly handles cross-attached assets, multi-crew vehicles, ad-hoc task forces, and non-military genres. |
| **Unified Decision Engine vs. 4 Paradigms** | First-party Utility + Hierarchical Task model (+ open `Brain` trait) | Avoids maintaining 4 redundant runtimes/telemetry formats while keeping extensibility open for custom Rust brains. |
| **Sparse-Set Component Tables** | Lightweight internal `ComponentTable<T>` | Adds minor indirection compared to a flat struct, but prevents fat `Option<T>` bloat across combined-arms entities. |
| **Crate Granularity** | 5–6 cohesive crates (starting with 3) | Slightly larger compile units than 15 microcrates, but avoids orphan-rule friction and premature API freezing. |
| **Open Question: Scripting** | Defer embedded scripting until core Rust + data-driven configs are proven. | Map/mission authors may eventually want dynamic triggers; if needed, a sandboxed runtime (Lua/WASM) can be added as an optional crate later. |
