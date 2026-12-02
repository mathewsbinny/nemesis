# Development Roadmap

> **Document Status**: Proposed Plan (Phase 0 — Pre-Implementation)
> Milestones are ordered by architectural dependency. Each phase must meet its exit criteria—including automated headless tests—before advancing.

---

## Phase 0: Architectural Foundation *(Complete)*
**Goal**: Establish vision, research baseline, architectural boundaries, and engineering conventions before writing runtime code.

- [x] Repository inspection and Omni-bot architectural research ([RESEARCH/OMNI_BOT.md](RESEARCH/OMNI_BOT.md)).
- [x] Author core documentation suite (`README`, `ARCHITECTURE`, `DESIGN_PRINCIPLES`, `AI_ARCHITECTURE`, `INTEGRATION`, `SIMULATION`, `ROADMAP`, `CONTRIBUTING`).
- [x] Review and ratify architectural trade-offs and optimal upgrades (owned spatial proxy, holonic command graph, unified Utility + Hierarchical Task engine, sparse-set storage, budgeted multi-rate scheduling).

**Exit Criteria**: Architectural foundation reviewed and agreed upon; Phase 1 scope frozen. *(Met)*

---

## Phase 1: Deterministic Core & Headless Simulator *(Complete)*
**Goal**: Build the minimal, rock-solid foundation: schemas, sparse-set world storage, deterministic budgeted scheduler, spatial proxy primitives, and synthetic test harness.

**Implemented Crates**: `nemesis-proto`, `nemesis-core`, `nemesis-sim`

- [x] Generational handles (`EntityId`, `AgentId`, `CommandNodeId`, `FactionId`, `OrderId`) and canonical right-handed Z-up metric math primitives.
- [x] `WorldStepInput` / `WorldStepOutput` and `HostCapabilities` contracts.
- [x] Minimal internal sparse-set `ComponentTable<T>` storage for heterogeneous entity composition.
- [x] Deterministic fixed-timestep, staggered/budgeted multi-rate scheduler and per-agent seeded RNG streams (SplitMix64 + Xoshiro256++).
- [x] Owned lightweight spatial proxy (`SpatialProxy`) supporting 0-tick local LOS/movement raycasts and dynamic obstacle deltas.
- [x] Agent lifecycle management (`Spawned -> Active -> Suspended / Incapacitated -> Despawned`).
- [x] Minimal `nemesis-sim` synthetic arena with kinematics, collision, scheduled triggers, and deterministic hash verification tests.
- [x] Binary `.nemreplay` recorder, codec, and standalone replay verifier.

**Exit Criteria**: Headless scenarios run deterministically across repeated executions; replay reproduction verified without host simulator. *(Met)*

---

## Phase 2: Individual Autonomy, Perception & Navigation *(Complete)*
**Goal**: Make individual agents genuinely capable of perceiving, navigating, and acting autonomously.

**Implemented Crates Added**: `nemesis-nav`, `nemesis-ai`

- [x] **Perception**: Sensory channels (visual FOV + 0-tick `SpatialProxy` LOS, auditory `SoundEmitted`, tactile `DamageTaken`), per-agent `BeliefState`, contact memory decay, and threat scoring.
- [x] **Navigation (`nemesis-nav`)**:
  - Pluggable `NavBackend` trait (`NavGrid2D` with dynamic destruction rebuild + deterministic A*, and semantic `WaypointGraph` with foot/vehicle/ladder flags).
  - Path smoothing, `PathFollower`, local steering, and stuck detection.
- [x] **Decision-Making (`nemesis-ai`)**:
  - Open `Brain` trait + orthogonal output channels (Locomotion, Aim, Engagement).
  - Unified first-party **Utility-Scored Hierarchical Task** runtime (`UtilityArbitrator` with hysteresis + `TaskNode` `Sequence`/`Selector`/`Action`).
  - Tactical combat & cover reasoning (`find_cover_position`, `TacticalAgentManager`).
- [x] **Telemetry**: Zero-cost-when-disabled `TelemetryMask` and structured `AgentTraceEvent` logging.
- [x] **Verification**: Headless obstacle-navigation, non-omniscient auditory investigation, and 1v1 tactical cover/combat duel tests with bit-exact `.nemreplay` reproduction.

**Exit Criteria**: Autonomous individual agents navigate complex synthetic layouts, perceive threats realistically without omniscience, take cover, and resolve duels deterministically with full decision telemetry. *(Met)*

---

## Phase 3: Tactical Reasoning & Recursive Command Graph (Squad Level)
**Goal**: Elevate agents from isolated individuals to cohesive tactical units using the recursive `CommandNode` foundation.

- Spatial tactical queries over the owned spatial proxy (cover evaluation, firing lanes, flanking routes).
- Lightweight 2D/3D influence maps (threat, friendly presence, control) with budgeted incremental updates.
- Recursive `CommandNode` abstraction, tick-stamped `Order` / `Report` queues, and scoped `SituationPicture`.
- Squad-level policy module: role allocation, coordinated maneuvers (fix-and-flank, bounding overwatch, synchronized objective assault, cover-slot deconfliction), and automatic leader succession.
- Headless squad-vs-squad scenario test suite.

**Exit Criteria**: Coordinated squads measurably outperform uncoordinated individual agents in standardized synthetic tactical scenarios.

---

## Phase 4: Integration Boundary & C ABI
**Goal**: Prove Nemesis's engine independence by stabilizing the external integration boundary.

**Planned Crates Added**: `nemesis-ffi` (and `nemesis-ipc` if out-of-process transport is prioritized)

- Versioned `extern "C"` API with batched tick payloads and generated C headers (`cbindgen`).
- Capability negotiation and graceful degradation paths (e.g., host-delegated LOS queries vs. local geometry).
- Reference minimal C/C++ integration example (non-game-specific harness) verifying ABI safety, memory ownership, and error handling.
- Optional out-of-process shared-memory/socket adapter prototype (`nemesis-ipc`) if required by target consumers.

**Exit Criteria**: An external C/C++ test host drives Nemesis via the compiled shared library with deterministic results matching native Rust execution.

---

## Phase 5: Hierarchical Command & Combined Arms
**Goal**: Support large-scale multi-echelon orchestration and heterogeneous entity domains.

- Operational (Platoon/Company) coordinator managing multiple squads and tactical reserves.
- Strategic Commander assessing theatre-level objectives, force ratios, and dynamic battlefield shifts.
- Multi-domain locomotion & capability profiles (wheeled/tracked ground vehicles, aircraft, stationary emplacements).
- Multi-crew vehicle coordination (driver/gunner/commander/passenger workflows).
- AI LOD (Level of Detail) tiers for scaling distant forces.

**Exit Criteria**: Multi-squad, combined-arms synthetic theatre scenarios demonstrate adaptive objective prioritization, reserve deployment, and cross-domain cooperation.

---

## Phase 6: Scale, Parallelism & Visual Tooling
**Goal**: Optimize for production scale and developer ergonomics.

- Deterministic parallel phase execution (opt-in multi-threading verified bit-identical to single-threaded mode).
- Performance optimization and benchmarking suite at 100, 500, and 1,000+ agents.
- Standalone visual replay & telemetry inspector (timeline scrubbing, ground-truth vs. belief overlay, influence maps, command graph, utility score breakdown).
- Evaluation of optional sandboxed scripting or declarative behavior authoring formats based on real integration feedback.

**Exit Criteria**: Meets target tick-time budgets at high agent counts; replay inspector can load and visualize any `.nemreplay` file.
