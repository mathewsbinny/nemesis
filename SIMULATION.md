# Simulation, Determinism, Testing & Replay

> **Document Status**: Proposed Architecture (Phase 0 — Pre-Implementation)
> Testing and headless simulation are foundational capabilities in Nemesis, not afterthoughts. Developers must be able to build, debug, benchmark, and verify agents, squads, and commanders without ever launching a game engine.

---

## 1. Headless Simulation (`nemesis-sim`)

`nemesis-sim` is a lightweight, deterministic, engine-independent world simulator that implements the exact same `nemesis-proto` host contract as a real game engine.

### Capabilities (Planned)
- **Synthetic Environments**:
  - Open arenas, grid/obstacle courses, urban/building cover layouts, choke points, and multi-objective theatre maps defined in declarative scenario files (e.g., TOML/RON/JSON).
  - Simple 2D and 2.5D/3D continuous physics (kinematic movement, collision bounds, line-of-sight raycasting against AABBs/polygons, ballistic projectiles or hitscan combat).
  - Configurable entity archetypes (infantry, light/heavy vehicles, aerial units) with customizable sensors, speeds, health, and weapons.
  - Dynamic environmental events (smoke/occlusion zones, destructible cover, shifting capture zones, reinforcement waves).
- **Fast-Forward Execution**: Because there is no rendering or real-time sleep, simulations can run at thousands of ticks per second, enabling rapid iteration and Monte Carlo statistical evaluation across many seeds.

---

## 2. Determinism Architecture

Determinism is enforced structurally across `nemesis-core`, `nemesis-nav`, `nemesis-ai`, and `nemesis-sim`:

1. **Fixed Simulation Timestep**: All math and timers advance in discrete integer ticks (`Tick(u64)`) with a fixed `dt` per tick. Wall-clock time is never read inside simulation logic.
2. **Deterministic Seeded PRNG**:
   - Every simulation run starts with a root `WorldSeed(u64)`.
   - Each subsystem and agent derives an independent deterministic PRNG stream (e.g., splitmix/PCG/ChaCha seeded from `(WorldSeed, DomainTag, AgentId)`), ensuring that adding or removing one agent does not perturb the random sequence of unrelated agents.
3. **Deterministic Ordering**:
   - Entity, agent, squad, and order iterations always proceed in ascending handle/ID order.
   - Nondeterministic hash maps (`std::collections::HashMap` with default `RandomState`) are prohibited for any iteration that affects simulation state.
4. **Floating-Point Discipline**:
   - Standard IEEE-754 `f32`/`f64` with deterministic reduction order guarantees **same-platform bit-exact determinism** (sufficient for CI, replay, and local debugging).
   - Cross-platform bit-exact determinism (e.g., x86_64 vs. ARM64 with FMA differences) is noted as a future hardening goal if lockstep networking is ever required, rather than forcing fixed-point math prematurely.
5. **Determinism Verification Test**: CI will run identical scenarios twice (including single-threaded vs. parallel-phase execution) and assert identical final state hashes and command logs.

---

## 3. Multi-Level Testing Strategy

Nemesis's test pyramid spans five levels, all executable headlessly via `cargo test`:

| Level | Scope | Example Assertions |
| :--- | :--- | :--- |
| **1. Unit Tests** | Pure math, spatial indices, belief decay, utility curves, BT nodes, pathfinding | A* finds optimal path; belief confidence decays to 0 after timeout; cover scorer ranks shielded tile higher than exposed tile. |
| **2. Individual Behavior Scenarios** | Single agent or 1v1 duels in synthetic arenas | Agent navigates around obstacle to waypoint; agent takes cover when suppressed; agent reloads when ammo depleted and threat occluded. |
| **3. Squad Coordination Scenarios** | 1–2 squads (4–16 agents) executing tactical drills | Squad executes fix-and-flank against fortified position; squad leader succession occurs within N ticks of leader incapacitation; agents do not stack on identical cover slots. |
| **4. Strategic & Combined-Arms Scenarios** | Multi-squad forces + vehicles + objectives | Commander reallocates reserve squad to undefended objective; anti-armor unit prioritizes vehicle over distant infantry; force adapts when primary route is blocked. |
| **5. Property, Fuzz & Scale Benchmarks** | Randomized seeds, edge cases, high agent counts | Zero panics across 100 seeds; deterministic hash match; tick latency stays within budget at 100, 500, and 1,000+ agents. |

### Scenario Harness Design
A scenario test defines:
- **Setup**: Map geometry, initial entities/factions, AI brains/command hierarchy, and seed.
- **Triggers** *(Optional)*: Timed world mutations (e.g., "at tick 200, destroy bridge obstacle" or "at tick 300, spawn flanking squad").
- **Invariants** (checked every tick): e.g., no NaN transforms, no agents stuck outside bounds, no invalid commands.
- **Outcome Assertions** (checked at end or within tick budget): e.g., objective captured, casualty ratio within bounds, order completed.

---

## 4. Telemetry & Decision Introspection

Understanding *why* an autonomous agent made a decision is the hardest part of AI development. Nemesis treats observability as a core feature:

- **Zero-Cost When Disabled**: Telemetry recording is controlled by runtime/per-agent filter masks (inspired by Omni-bot's `debugbot <name> <subsystem>`). When disabled, no trace structs are allocated.
- **Structured Trace Events**:
  - `PerceptionTrace`: Contacts detected, lost, or promoted to threats.
  - `DecisionTrace`: Utility scores for all candidate actions, BT active node path, HFSM state transitions.
  - `CommandTrace`: Orders issued, accepted, rejected, or completed across echelons.
  - `NavigationTrace`: Path requests, computed waypoints, local steering forces, stuck events.
- **Consumption**: Traces can be:
  - Dumped as structured logs (JSONL) in headless test failures.
  - Embedded into replay files for frame-by-frame post-mortem inspection.
  - Streamed live to an in-engine debug overlay or external visual debugger.

---

## 5. Replay Format & Visualization

### Replay Architecture
Because Nemesis is snapshot-in / command-out and deterministic, a replay file only needs to record:
1. **Header**: Protocol version, `WorldSeed`, initial scenario/map metadata, capability manifest.
2. **Tick Stream**: Sequence of `WorldStepInput` deltas (and optionally `WorldStepOutput` hashes for divergence detection).
3. **Optional Telemetry Track**: Embedded decision traces for visual debugging without re-running instrumentation.

**Benefits**:
- **Bug Reproduction**: A bug observed inside a live game engine can be exported as a compact `.nemreplay` file and replayed headlessly inside `nemesis-sim` with full debugger access—without needing the original game installed.
- **Regression Diffing**: Replaying a recorded game session against a new AI version highlights exact ticks where decisions diverged.

### Visualization (Future Tooling)
A lightweight standalone 2D/3D replay viewer (built later, e.g., as a separate desktop/web viewer consuming `.nemreplay` + telemetry streams) can render:
- Entity positions, vision cones, and perceived belief ghosts (comparing ground truth vs. what an agent actually believes).
- Active paths, influence map heatmaps, and cover scores.
- Command hierarchy lines (who ordered whom to do what).
- Per-tick timeline scrubbing and decision score breakdown for any selected agent.

---

## 6. Benchmarking Strategy
Performance benchmarks (using `criterion` or custom headless harness) will track:
- **Tick time (p50 / p95 / p99)** across 10, 50, 100, 500, and 1,000+ active agents.
- **Memory footprint** per agent and per squad.
- **Subsystem breakdown**: Perception vs. Command vs. Decision vs. Navigation.
- **Scaling efficiency**: Single-threaded vs. parallel-phase speedup.
