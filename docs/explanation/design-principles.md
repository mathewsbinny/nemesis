---
title: Design principles
type: explanation
audience: developer
status: current
owner: workspace
last-reviewed: 2026-12-12
---
# Design principles

These principles decide trade-offs in Nemesis. When two designs conflict, the one that keeps more of them wins.

## 1. Engine and game independence
Nemesis depends on no game, engine SDK, asset format or outside project
([decision 0002](../decisions/0002-engine-agnostic-scope.md)).
- The crates build and pass every test with no game binary or engine library present.
- A title's weapons, triggers and vehicle physics belong in the host or in data the host passes, never in the core.
- Friendly and enemy agents are modelled the same way, through factions, with no "player versus enemy" assumption.

## 2. Determinism first
The same initial state, configuration, seed and inputs give the same decisions and outputs.
- Randomness comes only from seeded streams, never from the thread or the operating system.
- Iteration that affects state never depends on hash order; use sorted collections or dense ids.
- Time advances only in fixed ticks, never by reading the clock.
- Parallel phases merge their results in a fixed order.

## 3. Explicit contracts
Boundaries between subsystems, between command echelons and between Nemesis and a host are explicit, versioned data
([decision 0003](../decisions/0003-protocol-versioning.md)).
- **Snapshot in, command out:** the host sends observations and events, Nemesis returns commands. Nothing calls back
  into the host during a tick.
- **Capabilities:** a host declares what it provides, and Nemesis does without what is missing.
- **No omniscient shortcuts:** agents reason over their own beliefs and the reports they receive, never over the
  true world state ([decision 0004](../decisions/0004-bots-never-omniscient-never-perfect.md)).

## 4. Pay only for what you use
- Every echelon above the individual agent (squad, platoon, commander) is optional.
- Every capability (locomotion domains, sensors, vehicles) is opt-in.
- A minimal host registers entities, sends observations, steps the runtime and reads commands.

## 5. Data-oriented pragmatism
- Generational handles and dense tables instead of pointer graphs, `Rc<RefCell<...>>` or trait-object webs.
- No per-tick allocation in hot loops where scratch buffers can be reused.
- A synchronous core: no `async` runtime in the simulation loop.

## 6. Testable and observable
A behaviour that cannot be tested headless and inspected deterministically is not finished.
- Every subsystem is testable alone and inside `nemesis-sim`.
- Decisions can emit structured traces that say why an agent chose a goal, target, path or order.
- Replays are part of the input boundary, not an add-on.

## 7. No speculative abstraction
- Crates are split only when a real boundary needs it (the C ABI, reuse, build time).
- No empty modules, placeholder traits or stubs to make the design look complete.
- Docs say what is built; anything not built is marked planned.

## 8. Safe, plain Rust
- No `unsafe` outside `nemesis-ffi`, the C ABI boundary.
- No third-party dependencies unless their cost in build time, audit and maintenance is justified.
- Small, strongly typed public APIs (newtypes for ids, ticks and units) with their invariants documented.

## Prior art: Omni-bot
Nemesis took its first architectural idea from [Omni-bot](https://github.com/jswigart/omni-bot), a bot framework for
several first-person shooters: a reusable AI core in its own library, joined to each game by a thin
game-specific interface. A study of its design led to these choices.

**Adopted:**
- a thin adapter and a thick core: perception, reasoning, navigation and coordination live in the reusable core;
- separate subsystems for perception and memory, target selection, decisions and motor control;
- concerns that run at the same time (moving while engaging while keeping formation) with priority-based
  pre-emption, which became the orthogonal output channels;
- live introspection per subsystem, which became structured telemetry.

**Diverged:**
- snapshot in, command out, instead of mid-tick callbacks into the game, so the core runs headless, replays and
  parallelises;
- a versioned C ABI instead of C++ virtual interfaces across the library boundary;
- composable capabilities instead of a built-in "soldier with a gun" type;
- scoped beliefs and explicit reports instead of a global blackboard, which would leak information between agents and
  teams;
- typed Rust and data instead of an embedded scripting language for core tactics, so the logic can be tested and
  refactored.

**Added, because Omni-bot does not cover it:** a command hierarchy from squad to theatre commander, headless
simulation with deterministic tests, combined arms across locomotion domains, and data layouts for high agent counts.
