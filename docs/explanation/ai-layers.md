# AI Architecture

> **Document Status**: Proposed Architecture (Phase 0 — Pre-Implementation)
> This document describes the proposed intelligence layers of Nemesis: individual autonomy, pluggable decision-making, combat & tactical reasoning, combined-arms vehicle modeling, and optional hierarchical command structures.

---

## 1. Design Philosophy: Layered, Composable, Optional

Nemesis models intelligence as a **stack of loosely coupled layers**. Each layer operates at a different spatial and temporal horizon, consumes summarized information from below, and issues constrained intent downward.

Crucially, **every layer above Individual Autonomy is optional**:
- A simple arena shooter or roguelike uses only Layer 1 (Individual).
- A tactical co-op game uses Layers 1 + 2 (Individual + Squad).
- A large-scale combined-arms simulation can activate all four layers (Individual + Squad + Platoon/Company + Strategic Commander).

```mermaid
flowchart TD
    L4["Layer 4: Strategic Commander (Theatre / Map Horizon, Low Cadence)"]
    L3["Layer 3: Operational Coordinator — Platoon / Company (Sector Horizon)"]
    L2["Layer 2: Tactical Leader — Squad / Fireteam (Local Engagement Horizon)"]
    L1["Layer 1: Individual Agent (Immediate Survival & Execution, High Cadence)"]

    L4 -->|"Strategic Directives, Objectives, Force Allocation, ROE"| L3
    L3 -->|"Sector Missions, Axis of Advance, Fire Support Priority"| L2
    L2 -->|"Tactical Orders, Formation, Role Tasks, Target Priority"| L1

    L1 -.->|"Contact Reports, Status, Ammo/Health, Task Outcome"| L2
    L2 -.->|"Squad Readiness, Enemy Sightings, Sector Control"| L3
    L3 -.->|"Force Strength, Objective Progress, Support Requests"| L4
```

---

## 2. Layer 1: Individual Agent Intelligence

### 2.1 Perception & Belief State
Agents do not read raw ground truth directly. Instead, each agent maintains a **Belief State** updated during the Perception phase:
- **Sensory Channels**: Visual (FOV, range, occlusion, concealment/smoke/lighting), Auditory (gunfire, footsteps, engines, explosions with distance attenuation and directional uncertainty), Tactile/Damage (hit direction, suppression), and Communications (reports from teammates/command).
- **Memory Records**: Tracked contacts store `EntityId` (or anonymous track ID if unidentified), last-known position & velocity, timestamp, confidence `[0.0, 1.0]`, and classification (e.g., infantry, armor, aircraft, hazard).
- **Decay & Uncertainty**: Unobserved contacts decay in confidence and expand in positional uncertainty over time, naturally producing search, caution, and flanking behaviors.
- **Gradual sight and concealment** (`perception`, `concealment`; round BOT-17): a target in range, field of view and line of sight fills a detection meter per observer-target pair; it is a visible contact once the meter is full. The fill time grows with distance and the angle off the view centre (0.1 s at the centre up close: DICE's ready reaction time; a 15 degree central cone) and falls with the square of the target's exposure. Exposure is `1 - concealment`: grass at the target against its stance, grass under the ray on the last metres of the sight line, and foliage volumes on the line (opaque ones block, as DICE's AI vision ray stopped at every material without SeeThrough). Grass conceals only within the draw distance of the human's grass setting (`GrassView`: DICE's `floor(ViewDistance * scale / 16) * 16`, thinning from 0.2 of it), so hiding works the same both ways. Moving, sprinting, firing (an own agent's shot, gunfire heard, or the host's `FIRING` flag), a team spot and having just hit the observer cut the concealment. A detected target stays tracked down to a lower exposure and is lost after 1 s unseen (DICE's campaign AI value); its contact keeps the last-known position, which the agent suppresses for 3 s. Concealment also widens aim spread and lengthens the settle time before the first shot. The level's ground cover comes from the host (`TacticalAgentManager::set_concealment`, e.g. causeway's `CONC` layer); without it the meter still runs, with no grass.

### 2.2 Unified Decision-Making Architecture (+ Open `Brain` Trait)
Maintaining four separate first-party AI runtimes (Utility, BT, HFSM, GOAP) fragments telemetry, debugging, and squad-order integration. Instead, Nemesis exposes an open **`Brain` trait** (so integrators can plug in custom Rust logic or HFSMs if desired) while shipping **one unified, composable first-party decision model**:

- **Utility-Scored Hierarchical Execution**:
  1. **Utility Arbitration ("What")**: Continuous response curves with hysteresis score candidate intentions/tactics against the agent's `BeliefState`, `ActiveOrder`, and survival pressure (fluidly balancing combat, cover, healing/repair, and objective execution without rigid state-transition webs).
  2. **Hierarchical Task / Behavior Execution ("How")**: Once an intention is selected, a lightweight hierarchical task tree (BT / HTN-style sequences, selectors, preconditions, and reactive aborts) executes multi-step procedures (e.g., *move to cover -> peek -> engage -> reload*, or *approach vehicle -> mount gunner seat -> track armor*).
  3. **Orthogonal Channel Composition**: Independent concerns execute concurrently without clobbering one another.

This captures the best of Omni-bot's priority/simultaneous states, Utility AI's responsiveness, and BT/HTN's multi-step structure inside a single inspectable, serializable runtime.

### 2.3 Orthogonal Execution Channels (Simultaneous Concerns)
Inspired by Omni-bot's `StateSimultaneous`, an individual agent's output is decomposed into **orthogonal control channels** rather than a single monolithic action:
- **Locomotion Channel**: Move to position, follow path, take cover, sprint/crouch/prone, hold formation.
- **Orientation / Aim Channel**: Look at threat, scan sector, track moving target, lead ballistic trajectory.
- **Engagement / Actuator Channel**: Fire primary/secondary weapon, reload, throw utility, repair, heal, interact with objective.
- **Communication Channel**: Spot target, request support, acknowledge/report order status.

Arbitration within each channel uses priority + hysteresis to prevent oscillation (thrashing between two equally scored actions).

### 2.4 Combat & Threat Assessment
- **Threat Scoring**: Evaluates known contacts by lethality against the agent's capability profile (e.g., an anti-tank soldier is a high threat to an armored vehicle, low threat to a jet), distance, line-of-fire exposure, and current targeting state.
- **Weapon / Capability Matching**: Selects appropriate engagement tools based on range, target armor/domain class, ammunition conservation, and Rules of Engagement (ROE).
- **Suppression & Self-Preservation**: Tracks incoming fire density and health/morale; shifts utility weights toward seeking cover, breaking contact, or calling for fire support.

---

## 3. Spatial & Tactical Reasoning

Shared tactical analyzers operate on spatial data and belief states to answer questions needed by both individuals and leaders:

- **Tactical Point Queries (EQS-style)**: Generate and score candidate positions for cover (relative to known threats), firing lanes, overwatch, ambush, or rally points.
- **Influence Maps**: Low-resolution 2D/3D spatial grids tracking friendly presence, known enemy threat, recent casualties, and objective control. Updated incrementally on a low cadence for fast tactical queries.
- **Line-of-Fire & Exposure Analysis**: Evaluates whether a path segment or stance exposes the agent to known threat cones, enabling bounding overwatch and flanking route selection (biasing navigation costs by threat influence).

---

## 4. Recursive "Holonic" Command Graph

### 4.1 Core Principle: Uniform `CommandNode` Contract
Rather than hardcoding four rigid military layers (Squad, Platoon, Company, Commander), Nemesis models command as a **recursive, composable Command Graph** of `CommandNode`s (holons). Every node—whether an individual agent, a multi-crew vehicle, a fireteam, a squad, a combined-arms task force, or a theatre-level strategic commander—implements the exact same interface:

- **Receives `Orders` + `Constraints`** from a parent `CommandNode` (if any).
- **Maintains a scoped `SituationPicture`** (belief state aggregated at its own spatial and temporal horizon).
- **Tasks subordinate `CommandNode`s** (which may be leaf agents or child units) via mission-command orders.
- **Emits `Reports`** upward via deterministic tick-stamped queues.

This single recursive abstraction naturally supports:
- Standard military hierarchies (`Commander -> Platoon -> Squad -> Agent`).
- **Dynamic task forces & cross-attached assets** (e.g., temporarily attaching a helicopter or anti-armor team to a squad without rewriting hierarchy types).
- **Multi-crew vehicles** modeled as a local `CommandNode` (vehicle commander coordinating driver and gunner).
- **Simple environments** (leaf agents with no parent `CommandNode` at all).

### 4.2 Mission Command: Orders & Reports
Higher nodes do **not** micromanage individual agent inputs. Command flows downward as **Orders** containing:
- **Objective / Mission Type**: e.g., `Capture(ZoneId)`, `Defend(ZoneId)`, `Flank(Area)`, `Suppress(TargetArea)`, `Escort(EntityId)`, `Recon(Sector)`, `Resupply`, `HoldReserve`.
- **Intent, Priority & Acceptable Risk**: Why the order matters and how strongly it modulates subordinate utility curves vs. local self-preservation.
- **Constraints & ROE**: Hold fire, fire at will, sector boundaries, sync triggers.
- **Allocated Resources**: Assigned subordinate nodes, fire support tokens, or transport assets.

Information flows upward as **Reports**:
- **Contact Reports**: Aggregated enemy sightings with confidence and timestamps (enabling realistic, non-omniscient intelligence sharing).
- **Status Reports**: Unit strength, readiness, ammunition/fuel state, morale/suppression.
- **Order Progress**: `Accepted`, `InProgress`, `Blocked(Reason)`, `Completed`, `Failed(Reason)`.

### 4.3 Reusable Echelon Policies (Built on `CommandNode`)
"Squad", "Platoon", and "Strategic Commander" are implemented as **reusable policy modules** attached to `CommandNode`s at different scales:

- **Tactical / Squad Policy (2–12 subordinates, medium cadence)**: Dynamic role allocation (pointman, flanker, suppressor, medic/support, anti-armor), coordinated maneuvers (fix-and-flank, bounding overwatch, mutual cover, cover-slot deconfliction), shared squad tactical picture, and automatic leader succession if a physical leader is incapacitated.
- **Operational / Platoon Policy (multi-squad, lower cadence)**: Balances main effort vs. supporting effort, maintains a tactical reserve, deconflicts cross-squad fire support, and reassigns squads when flanks collapse.
- **Strategic / Theatre Policy (full-map horizon, low cadence)**: Evaluates global objective state, force ratios, reinforcement budgets, and theatre influence maps; orchestrates combined-arms allocation (infantry, armor, air, transport) and dynamically adapts to breakthroughs or stalled pushes.

---

## 5. Combined-Arms & Vehicle Intelligence

Nemesis avoids hardcoding "Soldier", "Tank", or "Helicopter" as core enums. Instead, entities expose **Capability Profiles**:
- **Locomotion Domain**: `Foot`, `Wheeled`, `Tracked`, `Amphibious`, `RotaryAir`, `FixedWingAir`, `Naval`, `Stationary`.
- **Kinematic Constraints**: Max speed, turn radius, climb/slope limits, minimum airspeed/altitude, braking distance.
- **Protection & Signature**: Armor profile, stealth/visibility, acoustic signature.
- **Crew & Transport**: Multi-seat roles (driver, gunner, commander, passenger) allowing individual agents to mount, operate, and dismount vehicles cleanly.
- **Effector Capabilities**: Direct fire, indirect/artillery, anti-air, anti-armor, repair, medical, reconnaissance/sensor-platform.

This allows the same tactical and strategic reasoning systems to coordinate an infantry squad, an armored column, and close air support—or completely different genres (e.g., space fleets or fantasy squads)—using capability matching rather than hardcoded unit types.

---

## 6. Open Questions
- **Command Authority vs. Local Survival**: How should the boundary between obeying a high-priority order (e.g., "assault now") and individual self-preservation (e.g., "duck behind cover from lethal fire") be parameterized? Proposed answer: Orders carry an explicit `Urgency` / `AcceptableRisk` parameter that modulates individual utility curves.
- **Multi-Crew Vehicle Control**: When multiple agents occupy a single vehicle (driver + gunner), should the vehicle be treated as a mini-squad with a vehicle commander issuing steering/targeting intents to crew agents, or as a composite agent? (Requires prototyping in Phase 5.)
