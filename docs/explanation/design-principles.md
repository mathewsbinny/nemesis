# Design Principles

> **Document Status**: Architectural Foundation (Phase 0)

These principles govern every architectural decision, API boundary, and implementation trade-off in Nemesis. When two engineering options conflict, these principles provide the tie-breaking criteria.

---

## 1. Absolute Engine & Game Independence
Nemesis must never depend on any specific game, engine SDK, asset format, or external project.
- Core crates must compile and pass their entire test suite with zero external game binaries or engine libraries.
- Game-specific concepts (e.g., a particular title's weapon list, map triggers, or vehicle physics) belong strictly in external adapters or data configurations, never in the core.
- Both friendly and adversarial agents are modeled symmetrically through faction/team abstractions rather than hardcoded "player vs. enemy" assumptions.

## 2. Determinism First
Given identical initial state, configuration, seed, and sequence of world observations, Nemesis must produce identical decisions and outputs.
- All randomness flows through explicit, deterministic, seeded RNG streams (never thread-local or OS entropy in the simulation loop).
- Iteration order over entities, agents, and orders must never depend on hash randomization (`HashMap` iteration order is forbidden in deterministic logic; use sorted collections, `BTreeMap`, or dense generational indices).
- Time advances strictly via explicit fixed-step simulation ticks (`Tick` / `SimTime`), never wall-clock `Instant::now()`.
- Multi-threading, when introduced, must use deterministic phase barriers and deterministic reduction order.

## 3. Explicit Contracts Over Implicit Coupling
All boundaries—between subsystems, between command echelons, and between Nemesis and host engines—are defined by explicit, versioned data contracts.
- **Snapshot-in, Command-out**: Host engines feed structured world observations and events into Nemesis; Nemesis returns structured intent and action commands. Avoid mid-tick synchronous callbacks into host code.
- **Capability Negotiation**: Adapters declare what they can observe and execute (e.g., line-of-sight queries, navmesh access, vehicle controls). Nemesis adapts gracefully rather than assuming every host provides identical primitives.
- **No Omniscient Shortcuts**: Agents reason over their own belief state and received reports, not raw ground-truth world state, unless explicitly configured for a god-view strategic layer or debug mode.

## 4. Progressive Complexity (Pay Only for What You Use)
Nemesis must be equally natural for a simple single-agent simulation and a large-scale combined-arms battlefield.
- Every organizational echelon above the individual agent (Squad, Platoon, Strategic Commander) is optional.
- Every agent capability (locomotion, combat, sensors, vehicle operation) is opt-in and composable.
- A minimal integration should require only a small core loop: register entities, push observations, step the runtime, read commands.

## 5. Data-Oriented Pragmatism
Design core data structures for cache locality, predictable allocation, and clean ownership without sacrificing readability.
- Prefer generational handles (`EntityId`, `AgentId`, `OrderId`) and dense struct-of-arrays or arena storage over deep pointer graphs, `Rc<RefCell<...>>`, or trait-object soup.
- Avoid per-tick heap allocations in hot loops; reuse scratch buffers and arenas across ticks.
- Keep the core synchronous. Do not introduce `async`/Tokio into the deterministic simulation loop; reserve async I/O strictly for out-of-process transport adapters or external tooling.

## 6. Testability & Observability as Foundation
If a behavior cannot be tested headlessly and inspected deterministically, it is not finished.
- Every subsystem must be testable in isolation and inside the headless synthetic simulator.
- Decision-making systems must emit structured, optional trace/telemetry events explaining *why* an agent selected a goal, target, path, or order.
- Replay recording is designed into the input/output boundary from day one rather than bolted on later.

## 7. Avoid Premature Fragmentation and Speculative Abstractions
- Do not split the repository into dozens of microcrates before boundaries are proven by real usage. Start with a small, cohesive workspace and extract crates only when compilation boundaries, FFI needs, or reuse demands warrant it.
- Do not create empty modules, placeholder traits, or unimplemented stubs just to make the architecture look complete.
- Never claim a capability is implemented when it is only proposed. Keep design docs, roadmaps, and verified code strictly separated.

## 8. Safe, Boring, Maintainable Rust
- Prefer safe Rust across the entire core. Restrict `unsafe` to the C ABI boundary (`nemesis-ffi`) and rigorously audited low-level shared-memory transport layers.
- Minimize third-party dependencies in core crates; every dependency must justify its compile-time, audit, and maintenance cost.
- Public APIs should be small, strongly typed (newtypes for IDs, units, angles, ticks), and documented with invariants.
