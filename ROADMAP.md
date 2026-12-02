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

## Phase 3: Tactical Reasoning & Recursive Command Graph (Squad Level) *(Complete)*
**Goal**: Elevate agents from isolated individuals to cohesive tactical units using the recursive `CommandNode` foundation.

- [x] Spatial tactical queries over the owned spatial proxy (cover evaluation, flanking arcs).
- [x] Lightweight 2D spatial influence maps (`InfluenceMap2D`) tracking friendly presence, perceived enemy threat, and control.
- [x] Recursive `CommandNode` / `CommandGraph` abstraction, tick-stamped `Order` / `Report` queues, dynamic reparenting, and scoped `SituationPicture` (non-omniscient intel fusion).
- [x] Squad-level policy (`SquadPolicy`) implementing fix-and-flank (`SuppressArea` + `FlankTarget`), `CoverReservationTable` cover-slot deconfliction, and automatic leader succession on incapacitation.
- [x] Headless squad coordination test suite (`phase3_squad.rs`) with `.nemreplay` parity.

**Exit Criteria**: Coordinated squads share non-omniscient intel, deconflict cover, execute fix-and-flank orders, and survive leader incapacitation deterministically. *(Met)*

---

## Phase 4: Integration Boundary & C ABI *(Complete)*
**Goal**: Prove Nemesis's engine independence by stabilizing the external integration boundary.

**Implemented Crates Added**: `nemesis-ffi`

- [x] Versioned `extern "C"` API (`cdylib` / `staticlib`) with batched `#[repr(C)]` tick payloads, explicit ABI version & struct-size checks, and C header (`crates/nemesis-ffi/include/nemesis.h`).
- [x] All `unsafe` code strictly isolated to `nemesis-ffi` with `// SAFETY:` invariants while core crates maintain `unsafe_code = "forbid"`.
- [x] Cross-ABI verification tests confirming bit-identical state hashes between `extern "C"` calls and native Rust execution, plus ABI mismatch and null-pointer rejection.
- [ ] Optional out-of-process shared-memory/socket adapter (`nemesis-ipc`) deferred until a concrete out-of-process host requires it.

**Exit Criteria**: External C/C++ ABI drives Nemesis via the compiled library with deterministic results matching native Rust execution. *(Met)*

---

## Phase 5: Hierarchical Command & Combined Arms *(Complete)*
**Goal**: Support large-scale multi-echelon orchestration and heterogeneous entity domains.

- [x] Operational (`PlatoonPolicy`) coordinator managing multiple squads and automatically committing tactical reserves to active hotspots.
- [x] Strategic (`StrategicCommanderPolicy`) theatre commander assessing `ZoneObjective`s, ownership, contested status, and theatre influence maps.
- [x] Combined-arms `CapabilityProfile` (`ArmorClass`, `EffectorCaps`, `select_best_combined_arms_target`) matching effectors to appropriate targets (anti-armor vs. armor, anti-air vs. aircraft).
- [x] Multi-crew vehicle coordination (`VehicleCrewHolon`, `CrewSeatRole`) modeled as a local holonic `CommandNode` directing Driver and Gunner seats.
- [x] AI LOD tiers (`AiLodTier`: `FullTactical`, `Simplified`, `StrategicOnly`) in `nemesis-core`.

**Exit Criteria**: Multi-squad, combined-arms synthetic theatre scenarios demonstrate adaptive objective prioritization, reserve deployment, and cross-domain cooperation. *(Met)*

---

## Phase 6: Scale, Parallelism & Replay Inspection *(Complete)*
**Goal**: Optimize for production scale and developer ergonomics.

- [x] Deterministic parallel phase execution (`NemesisRuntime::step_parallel` + `SyncAgentController` via `std::thread::scope`) verified bit-identical to single-threaded mode at 500 agents.
- [x] Scale verification tests at 500 and 1,000 active agents (`phase6_scale.rs`).
- [x] Standalone `.nemreplay` inspector CLI (`nemesis-inspect`) supporting human-readable summaries and structured JSONL export.
- [ ] GUI/Web visual replay timeline viewer and optional sandboxed scripting remain future ecosystem extensions driven by real downstream integrations.

**Exit Criteria**: Parallel execution matches single-threaded hashes bit-for-bit at scale; replay inspector loads and summarizes `.nemreplay` files cleanly. *(Met)*

---

## Phase 7: Tactical Learning & Persistent Experience Memory *(Complete)*
**Goal**: Enable deterministic in-match and cross-match tactical learning without heavy ML runtime dependencies.

- [x] Cost-aware A* pathfinding (`NavGrid2D::find_path_with_cost`) in `nemesis-nav`.
- [x] Persistent spatial kill-zone memory (`TacticalMemory`) with versioned binary codec (`encode`/`decode`) integrated into `TacticalAgentManager` so agents learn from combat damage and detour around proven ambush zones within and across matches.
- [x] Deterministic online squad tactic learner (`TacticalBandit`, EMA + UCB1) and commander-level `OpponentModel` tracking recurring enemy pressure per zone.
- [x] C ABI squad orchestration hooks (`nemesis_world_create_squad`, `nemesis_world_assign_squad`) in `nemesis-ffi` and `nemesis.h`.
- [x] Headless cross-match learning tests (`phase7_learning.rs`).

**Exit Criteria**: Agents learn kill-zones from combat damage, persist memory across matches, and detour around learned ambush zones deterministically. *(Met)*

---

## Phase 8: Playtest-Ready C ABI & Live Debug Draw *(Complete)*
**Goal**: Expose full 3D navigation, multi-echelon theatre command, and live in-engine debug draw primitives across `nemesis-ffi` for immediate game-engine playtesting.

- [x] 3D polygon `NavMesh` backend (`nemesis-nav::NavMesh`) wired into `TacticalAgentManager` and exposed via `nemesis_world_navmesh_add_poly`, `nemesis_world_navmesh_connect`, and `nemesis_world_navmesh_set_flags`.
- [x] Full theatre hierarchy (`nemesis_world_create_commander`, `nemesis_world_create_platoon`, `nemesis_world_create_squad_under`, `nemesis_world_upsert_zone`) wired top-down with `OpponentModel` and `ZoneControlChanged` tracking.
- [x] Zero-cost-when-disabled `DebugDrawBuffer` (`DebugLine`, `DebugSphere`) exposed via `nemesis_world_set_debug_draw` and `nemesis_world_get_debug_draw` (`NemesisDebugLine`, `NemesisDebugSphere`) in `nemesis-ffi` and [nemesis.h](crates/nemesis-ffi/include/nemesis.h).
- [x] End-to-end C ABI verification test covering 3D NavMesh, Commander -> Platoon -> Squad hierarchy, zones, and live debug draw output.

**Exit Criteria**: External C/C++ game engines can drive full 3D multi-echelon AI with live debug overlays and persistent tactical learning through `nemesis.h`. *(Met)*

---

## Phase 9: Playtest-Feel Polish *(Complete)*
**Goal**: Eliminate robotic bot feel in live playtests with human-like motor aiming, anti-clumping steering, reload/suppression behaviors, and smooth 3D navmesh paths.

- [x] Human-like `Aimer` + `SkillTier` / `SkillProfile` (`Recruit`, `Regular`, `Veteran`, `Elite`) with reaction delay, angular slew-rate smoothing, velocity leading, and suppression-scaled deterministic RNG spread (exposed via `nemesis_world_set_skill_tier`).
- [x] `WeaponTracker` magazine/reload-in-cover (`ActionFlags::RELOAD`) and gunfire suppression tracking.
- [x] Deterministic local separation steering (`compute_separation`, `blend_steering`) preventing squadmate clumping.
- [x] 3D `NavMesh` Simple Stupid Funnel string-pulling (`connect_portal_edge`, `funnel_smooth`) eliminating portal-midpoint zigzagging.

**Exit Criteria**: Agents exhibit human-like reaction delays, smooth aiming, reload-in-cover, anti-clumping movement, and straight 3D navmesh corridors deterministically. *(Met)*

---

## Phase 10: Domain Controllers & 4-Layer Phoenix Learning *(Complete)*
**Goal**: Populate all specialized combined-arms control channels and complete all four per-map spatial learning layers.

- [x] Specialized engine-agnostic domain controllers (`nemesis-ai::domains`):
  - Fixed-wing 6-DOF bank-to-turn flight, stall guard, attack run, and low-HP Return-to-Base (`drive_fixed_wing`).
  - Rotary-wing (helicopter) altitude-band collective & orbit control (`drive_rotary_wing`).
  - Naval / landing-craft steering & shoreline beaching dismount (`drive_naval_craft`).
  - High-altitude aerial parachute deployment & glide steering (`evaluate_parachute_drop`).
  - Kit/support roles (`AgentRole`: `Medic` heal/revive, `Engineer` vehicle repair, `Support` resupply, `AntiArmor`) emitting `desired_slot` and support `ActionFlags`.
- [x] All 4 Phoenix-style per-map spatial learning layers persisted in version-2 `TacticalMemory` binary codec:
  1. Death zones (`danger`)
  2. Stuck spots & verified escapes (`stuck_escapes` + jump hint)
  3. Human route imitation (`human_routes` A\* cost discount)
  4. Overwatch perches (`perches`)

**Exit Criteria**: All domain controllers and all 4 spatial learning layers verified deterministically on both `x86_64` and `i686` targets. *(Met)*
