# Roadmap

What is built, and the open work in order. Each item is done when its headless `nemesis-sim` tests pass on `x86_64`
and `i686`. What each behaviour layer will do is specified in the
[behaviour reference](docs/reference/behaviour.md); this page tracks the engineering work.

## Done
- **Deterministic core and simulator:** generational ids, the `WorldStepInput` / `WorldStepOutput` contract,
  sparse-set storage, the budgeted scheduler, seeded RNG streams, the spatial proxy, agent lifecycle, `SimArena`, the
  `.nemreplay` codec and replay verification (`determinism.rs`).
- **Individual autonomy:** perception and belief decay, `NavBackend` (grid, waypoint graph), path following and
  steering, the `Brain` trait with the utility and task-tree engine, cover and combat, telemetry (`phase2_autonomy.rs`).
- **Squads:** influence maps, the recursive command graph with tick-stamped orders and reports, fix-and-flank, cover
  deconfliction, leader succession (`phase3_squad.rs`).
- **C ABI:** `nemesis-ffi` with version and struct-size checks and `nemesis.h`; the only crate allowed `unsafe`.
- **Combined arms and command:** platoon and theatre policies, capability profiles and target matching, vehicle crew
  holons, LOD tiers (`phase5_combined_arms.rs`).
- **Scale:** `step_parallel` bit-identical to single-threaded at 500 agents, 1,000-agent tests, `nemesis-inspect` and
  `nemesis-bench` (`phase6_scale.rs`).
- **Learning:** cost-aware A*, `TacticalMemory` (death zones, stuck escapes, human routes, perches), `TacticalBandit`,
  `OpponentModel`, C ABI memory export and import (`phase7_learning.rs`, `phase10_domains_and_phoenix_learning.rs`).
- **Playtest feel:** the 3D polygon `NavMesh` with funnel smoothing, the `Aimer` and skill tiers, reload in cover,
  separation steering, debug draw over the C ABI (`phase9_playtest_feel.rs`).
- **Domain controllers:** fixed-wing, helicopter, boat and parachute control; medic, engineer, support and anti-armour
  roles (`phase10_domains_and_phoenix_learning.rs`).
- **Navigation worlds:** the `NavWorld` contract (protocol 0.2), the leg executor, anti-mobbing, perch use and the
  conformance suite (`phase12_navworld.rs`).
- **Game squads:** the host's squads under one commander per team, leader-only orders, the request board
  (`phase13_game_squads.rs`).
- **Vehicle use:** stationary guns and rides (`phase14_vehicle_use.rs`).
- **Concealment and sight:** the detection meter, ground cover and foliage, concealment cues (protocol 0.3), seated
  sight (`phase15_concealment.rs`, `phase17_sight.rs`, `phase18_seated_sight.rs`).
- **Commander:** force-ratio allocation, the reserve, regroup, mode state and postures (`phase16_commander.rs`).
- **Fire discipline:** eye-to-body aim lines, raised sights, the game's magazine (`phase18_fire_discipline.rs`).
- **Protocol 0.4:** the action flags `FIRE_COUNTERMEASURE`, `GEAR_UP` and `MELEE`.
- **Simulator as a game stand-in (round SIM-1):** the `Terrain` hook, ballistic fire, stance and sprint kinematics,
  per-entity counters and the shared Conquest / Rush / Squad Deathmatch rules (`phase28_sim_world.rs`).
- **Bot regression gate (round NM-AAA-5):** vehicles with a hull, yaw and footprint, seats and ceilings in the
  simulator, a synthetic navigation world (`GridWorld`) with destructible parts, the scripted scenario suite and its
  per-round metrics report (`nemesis-regress`), and a control patch per past bot bug that makes its scenario fail
  (`regress/`, [how-to](docs/how-to/run-the-regression-gate.md)).

## Not planned until a host needs it
- An out-of-process transport (`nemesis-ipc`: shared memory or sockets).
- A graphical replay viewer, and embedded scripting.

## 11. Next: NavMesh Area Costs, Runtime Blocking & Human-Fairness Perception/Motor
**Goal**: Bring Nemesis's 3D `NavMesh`, perception, aiming, and stuck-recovery up to parity with battle-tested human-fairness standards while remaining 100% engine-agnostic.

### 11.1 3D `NavMesh` Area Costs & Runtime Blocking (`nemesis-nav`)
- [x] Add semantic area flags & traversal cost multipliers to `NavMesh` polygons (`FENCE` / breachable barrier at `4×` cost, `STEEP_SLOPE` at `3×` cost to avoid hillside sliding, `WATER` at `10×` cost).
- [x] Annotate `NavPath` waypoints with breach metadata (`breach_required: bool`) when a corridor crosses a `FENCE`-tagged polygon.
- [x] Add timed runtime polygon blocking (`block_area(pos, radius, duration_ticks)` / `unblock_area(pos, radius)`) so unbreakable barriers and live stuck spots dynamically penalize affected polygons without rebuilding the mesh.
- [ ] Support offline 0.2 m voxel / Recast-compatible 3D convex polygon mesh ingestion (consuming offline collision/terrain exports from external host toolchains without requiring in-game ray-sampling).

### 11.2 Obstacle Breaching on Stuck (`nemesis-proto`, `nemesis-nav`, `nemesis-ai`)
- [x] Add `ActionFlags::MELEE` (or breach action flag) to `nemesis-proto` so agents can trigger melee/breach swings across any host adapter.
- [ ] Trigger `MELEE` automatically when following a path across a `breach_required` (`FENCE`) waypoint. *(BOT-44: partial — melee fires at a breach waypoint once the agent is stuck there, not on every crossing.)*
- [x] Add a staged stuck-recovery ladder in `TacticalAgentManager`: (1) melee/breach forward if blocked by a low/destructible barrier -> (2) jump/lateral strafe escape (consulting `TacticalMemory` stuck-escapes) -> (3) call `NavMesh::block_area` and replan around the obstacle if breaching fails. *(BOT-44: in `LegExecutor`; stage 2 side-steps and jumps without consulting `TacticalMemory`.)*
- [x] Add headless scenario test in `nemesis-sim` verifying an agent breaches a destructible fence, or blocks & detours if the fence does not break.

### 11.3 Focused vs. Peripheral FOV & Continuous Visual Awareness (`nemesis-ai`)
- [ ] Extend `SensorConfig` with horizontal focused FOV (`~100°`), wider peripheral band (`~150°`), and vertical up/down FOV limits (zero vision behind the agent).
- [ ] Restrict peripheral band detection strictly to moving or firing targets (stationary crouched targets in peripheral vision are ignored).
- [x] Replace binary instant spotting with continuous per-contact `awareness` (`0.0 -> 1.0`) buildup rate scaled by distance, angular proximity to view center, target movement/sprinting/firing, and crouched posture penalty.
- [x] Decay `awareness` continuously when a target leaves LOS or FOV; require `awareness >= 1.0` before a contact is eligible for weapon engagement.

### 11.4 Hard Anti-Wallhack Awareness Caps (`nemesis-ai`)
- [x] Cap sound-only awareness strictly at `<= 0.75` (`HEAR_AWARENESS_CAP`) with distance-proportional positional noise — allows turning/investigating, **never** shooting from sound alone.
- [x] Cap teammate/squad callout awareness strictly at `<= 0.60` (`CALLOUT_AWARENESS_CAP`) — allows orienting/flanking, **never** blind-firing on radio reports alone.
- [x] Enforce memory-only contact rules: last-seen positions may drive looking, searching, flanking, or area ordnance/grenades, **never** direct-fire engagement without live LOS + `awareness >= 1.0`.
- [x] Add headless anti-wallhack regression tests verifying bots never fire at occluded, sound-only, callout-only, or memory-only contacts.

### 11.5 Turn-Swing Aim Error, Tracking Lag & Performance Profiles (`nemesis-ai`)
- [x] Upgrade `Aimer` with turn-swing error (`aim_swing` proportional to angular turn required on target acquisition), exponential settling (`aim_settle`) down to a hard non-zero `aim_floor`, hard `turn_rate` cap, and moving-target `track_lag` so bots cannot snap-180 or laser-track strafing players. *(BOT-20: `AimTraits` swing / settle / sway floor / track lag, per bot; plus recoil, flinch, opening-shot sway.)*
- [ ] Replace/extend discrete `SkillTier` with continuous `AgentPerformanceProfile` (`base_skill`, `combat_readiness`, deterministic bell-curve per-match `match_form`, bounded in-match momentum).
- [x] Enforce hard human-fairness ceilings (`effective_skill <= 0.92`, minimum reaction delay floor `>= 180 ms`, minimum angular sway floor) even at peak skill + peak match form. *(BOT-20: reaction floor 200 ms, `AimTraits::clamped`.)*
- [x] Add unit & headless tests verifying turn-swing error, tracking lag, and all anti-aimbot floors at max skill + max form. *(BOT-20: `motor.rs` tests, `nemesis-sim` phase23.)*

### 11.6 Host-Adapter Virtual Player Readiness (`nemesis-proto` / Downstream Host Guides)
- [ ] Document and validate the **Virtual Player (`is_ai = false`)** integration contract in [the protocol reference](docs/reference/protocol.md) (persistent match-lifetime player slots, native respawn/kit/vehicle/objective ownership, and cross-match persistent roster + `TacticalMemory` lifecycle).
- [ ] Verify clean `AgentCommand` coverage for native multiplayer player actions (infantry movement, 6-DOF vehicle/aircraft/boat axes, seat mount/dismount, melee breach, parachute, kit gadgets, objective interact) with zero reliance on engine-native campaign AI.

**Exit Criteria**: All 11.1–11.6 unit and headless `nemesis-sim` regression tests pass on `x86_64` and `i686` with zero clippy warnings.
