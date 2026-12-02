# Research: Omni-bot Architectural Study

> **Document Status**: Architectural Research (Phase 0)
> **Subject**: [Omni-bot](https://github.com/jswigart/omni-bot) by jswigart
> **Purpose**: Extract proven architectural patterns, identify structural limitations, and define where Nemesis should adopt, adapt, or diverge from Omni-bot.

---

## 1. Epistemic Classification

To maintain engineering rigor, this document distinguishes three levels of evidence:

- **[Verified / Documented]**: Capabilities, class names, file formats, and behaviors corroborated by Omni-bot's public repository structure, derivative engine integrations (e.g., *ET: Legacy*, *Return to Castle Wolfenstein*, *Wolfenstein: Enemy Territory*), and official/community documentation.
- **[Architectural Inference]**: Structural properties and trade-offs inferred from Omni-bot's documented architecture and C++ DLL integration model where direct line-by-line source auditing was not performed.
- **[Assumption / Open Question]**: Areas requiring direct source inspection if deeper implementation-level comparison is ever needed.

---

## 2. Executive Summary

Omni-bot succeeded where most game-specific bot mods failed: it remained reusable across multiple multiplayer FPS titles (*Wolfenstein: Enemy Territory*, *Return to Castle Wolfenstein*, *Doom 3*, *Quake 4*, *Half-Life 2*, and others) for well over a decade.

Its primary architectural breakthrough was **inverting the traditional bot ownership model**: instead of embedding all AI logic directly into a game's source tree, Omni-bot placed the generalized AI runtime in a dynamically loaded shared library (`.dll` / `.so`) and isolated game-specific knowledge into a thin engine-side interface layer plus data-driven map/script files.

However, Omni-bot's architecture reflects its origins as a C++ multiplayer FPS bot framework built around synchronous server ticks, manually authored waypoints, and map-scripted objectives. Nemesis should preserve Omni-bot's core decoupling philosophy while fundamentally redesigning its execution model, world abstraction, navigation, hierarchical command structure, and testability.

---

## 3. Architectural Breakdown of Omni-bot

### 3.1 Core Runtime & Dynamic Library Boundary
- **[Verified / Documented]**: Omni-bot compiles its core AI runtime into a standalone shared library loaded dynamically by the host game server or mod.
- **[Verified / Documented]**: Communication across the host/core boundary is mediated by:
  - `IEngineInterface`: the host-provided abstraction for engine queries and actions (line-of-sight traces, entity positions/states, server commands, chat, debug drawing).
  - `IGame` / `IGameManager`: game-specific ruleset modules inside Omni-bot that model team structures, classes, weapons, and game events for a particular title.
  - `Client`: the per-bot runtime instance representing a player slot, holding its sensory memory, targeting, steering, weapon state, and state machine.
- **[Architectural Inference]**: Because `IEngineInterface` is a C++ virtual interface / ABI boundary, maintaining binary compatibility across compilers, platforms, and engine forks requires strict ABI discipline and often forces rebuilding or pinning toolchains.

### 3.2 Agent Lifecycle & Execution Loop
- **[Verified / Documented]**: Bots are tied to host game player slots (`Client` instances) created, updated, and destroyed in lockstep with host game server frames.
- **[Verified / Documented]**: On each update tick, the host passes entity/event updates into Omni-bot, Omni-bot steps its active bot state machines and subsystems, and produces player-like control outputs (movement vectors, view angles, button presses).
- **[Architectural Inference]**: Execution is fundamentally synchronous and coupled to the host server's main thread and frame rate, with bots issuing synchronous engine callbacks (e.g., raycasts/traces via `IEngineInterface`) mid-tick. This makes deterministic replay, headless execution, and multi-threaded scaling difficult.

### 3.3 Perception & Sensory Systems
- **[Verified / Documented]**: `SensoryMemory` maintains per-bot memory of perceived entities (enemies, teammates, projectiles, items) over time, supporting line-of-sight tracking, reaction delays, and memory decay when targets leave view.
- **[Verified / Documented]**: Separate specialized subsystems (`TargetingSystem`, `Aimer`, `WeaponSystem`, `SteeringSystem`) process sensory records into target selection, aim smoothing, weapon selection/firing, and local movement.
- **[Architectural Inference]**: Decoupling perception (`SensoryMemory`) from target selection (`TargetingSystem`) and motor execution (`Aimer`, `SteeringSystem`) is a strong modular pattern that avoids monolithic "do everything" bot scripts. However, its data model is heavily oriented around FPS infantry (view cones, aim angles, weapon slots, ammo).

### 3.4 Behavior & Decision-Making
- **[Verified / Documented]**: Omni-bot combines two complementary mechanisms:
  1. **Hierarchical Composite State Machines (`StateMachine`)**: Built from `State` nodes with a standard lifecycle (`GetPriority()`, `Enter()`, `Update()`, `Exit()`), composed using combinators such as `StatePrioritized`, `StateSimultaneous`, and `StateFirstAvailable`.
  2. **Goal-Oriented Map Objectives (`GoalManager` & `MapGoals`)**: Map-level objectives (e.g., plant dynamite, escort vehicle, capture flag, defend area) are registered and scored by bots based on team, class, role, distance, and priority.
- **[Verified / Documented]**: `GetPriority()` is evaluated frequently to allow reactive preemption (e.g., interrupting a navigation goal to engage an immediate threat or revive a teammate) while `StateSimultaneous` allows orthogonal behaviors (such as aiming/shooting while moving) to run concurrently.
- **[Architectural Inference]**: The combination of priority-scored states with simultaneous orthogonal layers (movement vs. combat vs. high-level goal) is remarkably effective for real-time action games. Its weakness is that complex multi-step plans or utility curves often bleed into imperative scripting rather than composable, inspectable decision structures.

### 3.5 Navigation Abstractions
- **[Verified / Documented]**: Historically, Omni-bot relied primarily on manually or semi-automatically authored **waypoint graphs** (`.way` files) consisting of nodes, directed/undirected edges, and semantic flags (`door`, `ladder`, `jumplow`, `blockable`, etc.) navigated via A*.
- **[Verified / Documented]**: Later development introduced **Recast & Detour** navmesh support (`PathPlannerRecast` / `PathPlannerNavMesh`) to support continuous 3D navigation meshes and dynamic geometry.
- **[Architectural Inference]**: Supporting multiple navigation backends behind a path-planner abstraction (`PathPlannerBase`) is a valuable design. However, relying on hand-authored waypoints and per-map routing tables creates a massive content-authoring bottleneck for large or dynamic worlds.

### 3.6 Squad, Team Coordination & Shared State
- **[Verified / Documented]**: Omni-bot provides a global `BlackBoard` (`BlackBoard.cpp`) for sharing key-value and structured data across bots and subsystems.
- **[Verified / Documented]**: Team coordination is largely achieved indirectly through `GoalManager` (limiting how many bots claim a `MapGoal`, filtering by class/role), map-specific scripts that dynamically enable/disable goals on game triggers, and game-specific wrappers (such as *Enemy Territory*'s `FireTeam` mechanics).
- **[Architectural Inference]**: Omni-bot does **not** have a first-class, engine-agnostic hierarchical command architecture (Squad Leader -> Platoon -> Strategic Commander). What appears to be "team strategy" is typically emergent from well-authored per-map GameMonkey scripts reacting to hardcoded map triggers.

### 3.7 Scripting & Extension
- **[Verified / Documented]**: Omni-bot embeds **GameMonkey Script (`.gm`)** for map triggers, custom `ScriptGoal` definitions, weapon/class tuning, and dynamic goal prioritization without recompiling the core DLL.
- **[Architectural Inference]**: Hot-reloadable scripting was essential for community map support. However, GameMonkey is now an obscure, legacy scripting language with limited tooling, static analysis, or ecosystem support. Moreover, putting core tactical logic into untyped scripts makes automated testing and refactoring fragile.

### 3.8 Debugging, Telemetry & Testing
- **[Verified / Documented]**: Omni-bot includes strong live in-game inspection tools: console commands (`bot show_bb`, `bot debugbot <name> <subsystem>`, `bot script_debug`, `bot debugtriggers`) and visual world overlays (`DebugWindow` / `RenderOverlay` / `RenderBuffer`).
- **[Architectural Inference]**: Debugging is strongly coupled to a running host game. There is no documented standalone headless simulator, deterministic scenario test runner, or structured offline replay/telemetry pipeline for validating AI changes in CI without launching a game engine.

---

## 4. Comparative Matrix: Omni-bot vs. Nemesis

| Dimension | Omni-bot | Nemesis (Proposed) |
| :--- | :--- | :--- |
| **Core Separation** | External C++ DLL + thin game-side `IEngineInterface` | Engine-agnostic Rust core + versioned C ABI / IPC / native Rust adapters |
| **Domain Assumptions** | FPS-centric (`Client`, `Aimer`, `WeaponSystem`, classes) | Genre-agnostic entities with composable capability traits (infantry, vehicle, aircraft, generic) |
| **Execution Model** | Synchronous, single-threaded, mid-tick engine callbacks | Fixed-timestep deterministic core; snapshot-in / command-out; phase-parallelizable |
| **Decision Architecture** | Priority-based hierarchical FSM + `MapGoals` + `.gm` scripts | Pluggable decision paradigms (Utility, BT, HFSM, GOAP) with orthogonal execution layers |
| **Command Hierarchy** | Emergent via `GoalManager` + map scripts + game-specific `FireTeam` | First-class optional echelons (Individual, Squad, Platoon, Strategic Commander) with explicit orders/reports |
| **Navigation** | Waypoint graphs (`.way`) + Recast navmesh (`PathPlannerRecast`) | Pluggable navigation backends (NavMesh, Waypoint Graph, Grid, 3D Air/Sea) behind uniform spatial query traits |
| **Shared State** | Global mutable `BlackBoard` | Scoped belief states (Agent, Squad, Force) with explicit information-sharing latency and fog-of-war |
| **Testing & Simulation** | Live in-game debugging commands & overlays | Headless deterministic simulator, synthetic worlds, scenario tests, replay & telemetry |
| **Extensibility** | Embedded GameMonkey scripting (`.gm`) | Data-driven Rust traits + declarative configs; optional sandboxed scripting (e.g., Lua/WASM) only if justified later |

---

## 5. Architectural Lessons for Nemesis

### What to Adopt
1. **Thin Adapter / Thick Core**: Keep game-specific code minimal and push perception, reasoning, navigation, and coordination into the reusable core.
2. **Orthogonal Subsystems**: Maintain clean separation between perception/memory, target/threat evaluation, high-level decision-making, and low-level motor/steering execution.
3. **Simultaneous + Prioritized Execution**: Allow agents to execute independent concerns concurrently (e.g., maneuvering while engaging a threat while maintaining squad formation) while supporting clean priority-based preemption.
4. **First-Class Live Introspection**: Omni-bot's per-subsystem debug toggles (`move`, `sensory`, `target`, `planner`, `steer`) set a high bar for inspectability. Nemesis should elevate this into structured telemetry events usable both in-engine and in standalone viewers.

### Where to Diverge
1. **Snapshot-In / Command-Out Instead of Mid-Tick Callbacks**: Avoid synchronous callbacks into the host engine during AI reasoning. Push world observations and query results across the boundary in batched, deterministic phases so the core can run headless, replayable, and multi-threaded.
2. **Stable C ABI & Versioned Schemas Instead of C++ Virtual Interfaces**: Never expose C++ vtables or Rust-specific ABI layouts across dynamic library boundaries.
3. **Composable Capabilities Instead of FPS-Hardcoded Types**: Do not bake "human FPS soldier with gun" into the core `Agent` struct. Model locomotion, sensors, actuators, and armaments as optional capabilities.
4. **Scoped Belief States Instead of Omniscient Global Blackboards**: A global blackboard leaks omniscient information between agents and teams. Nemesis should model per-agent perception and explicit inter-agent/echelon reporting so fog-of-war, realism, and adversarial symmetry work naturally.

### Gaps Omni-bot Does Not Adequately Address
1. **Multi-Echelon Command & Strategic Orchestration**: True squad leaders, tactical reserve management, combined-arms tasking, and autonomous theatre/battlefield commanders.
2. **Headless Simulation & Automated CI Verification**: Running thousands of deterministic ticks and behavioral regression tests without a game executable.
3. **Combined-Arms & Multi-Domain Locomotion**: Coordinating infantry, armored vehicles, artillery, and aircraft with fundamentally different kinematics, sensors, and navigation domains.
4. **High Agent-Count Scalability**: Data-oriented memory layouts and parallelizable update phases for hundreds or thousands of simultaneous autonomous entities.

---

## 6. Open Questions
- If Nemesis eventually adds an embedded scripting layer for map/mission designers, should it target a standardized sandboxed runtime (e.g., Lua/Luau or WebAssembly) rather than a bespoke language, or remain purely data-driven (RON/JSON/TOML behavior graphs) in the core?
- How much of Recast/Detour-style navmesh generation belongs inside Nemesis versus delegating mesh baking to offline tools or host engines and only consuming standardized navigation data at runtime?
