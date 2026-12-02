# Nemesis

> **Status: Phase 3 Complete (Core, Sim, Nav, Individual Autonomy & Squad Command)**
> Implemented and verified crates: `nemesis-proto`, `nemesis-core`, `nemesis-nav`, `nemesis-ai` (including spatial influence maps, recursive holonic `CommandGraph`, `SquadPolicy`, and `CoverReservationTable`), and `nemesis-sim` (zero external dependencies, `#![forbid(unsafe_code)]`). C ABI (`nemesis-ffi`), operational/strategic policies, and combined-arms vehicle crews remain **proposed / upcoming** per [ROADMAP.md](ROADMAP.md).
>
> **Repository**: `https://github.com/mathewsbinny/nemesis.git`

## Overview

**Nemesis** is an independent, open-source, engine-agnostic autonomous intelligence and orchestration framework written in Rust.

Its purpose is to provide reusable, deterministic, and testable infrastructure for building, simulating, and orchestrating autonomous agents across diverse game engines, genres, and simulation environments—from simple individual NPCs to multi-echelon, combined-arms tactical and strategic forces.

Nemesis supports both **friendly** and **adversarial** agents. It is a general autonomous agent and command-orchestration framework, not solely an enemy bot library.

## Vision

Autonomous AI in games and simulations is routinely rebuilt from scratch for every engine and title, tightly coupled to engine internals, difficult to test without launching a full game, and limited to isolated individual behaviors.

Nemesis takes initial architectural inspiration from [Omni-bot](https://github.com/jswigart/omni-bot) by jswigart—specifically its separation of a reusable AI core from thin, game-specific integration layers—while establishing a modern, engine-agnostic, simulation-first architecture designed for multi-year evolution.

Over time, Nemesis aims to support:

- **Individual autonomy**: perception, belief-state modeling, navigation, movement, combat, and threat assessment.
- **Multiple decision-making paradigms**: behavior trees, utility AI, hierarchical finite state machines (HFSMs), and goal-oriented planning behind common execution contracts.
- **Tactical & squad reasoning**: cover, flanking, suppression, formations, role allocation, and squad-leader coordination.
- **Hierarchical command & orchestration**: optional echelons from individual agents to squad leaders, platoon/company coordinators, and strategic commanders communicating via explicit orders, reports, intent, and constraints.
- **Combined-arms intelligence**: infantry, ground vehicles, aircraft, and domain-specific entity capabilities modeled through composable capability traits rather than hardcoded entity types.
- **Headless simulation & verification**: deterministic execution, synthetic test worlds, scenario harnesses, replay recording, decision telemetry, and benchmarking without requiring a game engine.
- **Standardized engine integration**: in-process Rust libraries, versioned C ABI plugins, and out-of-process IPC/shared-memory adapters with explicit capability negotiation.

## Goals

1. **Strict Engine Independence**: Zero dependencies on any specific game, engine SDK, asset pipeline, or external project. Any game or simulation should be able to integrate Nemesis via its public contracts.
2. **Determinism-First Core**: Fixed-timestep, reproducible execution with explicit RNG streams so bugs, tactical behaviors, and regressions can be replayed identically.
3. **Progressive Complexity**: A simple 2D top-down game or single-agent simulation must be able to use Nemesis without adopting squads, platoons, or strategic commanders.
4. **Testability as a First-Class Requirement**: Agents, squads, and commanders must be developable, debuggable, and benchmarkable in headless synthetic environments.
5. **Clear Separation of Concerns**: Well-defined boundaries between world representation, perception, decision-making, command hierarchy, navigation, simulation, and engine adaptation.
6. **Practical Performance**: Data-oriented layouts and phase-level parallelism where justified by profiling, capable of scaling to high agent counts without premature complexity.

## Non-Goals

- **Not a Game Engine**: Nemesis does not render graphics, simulate rigid-body physics, play audio, or manage game networking.
- **Not an Omni-bot Clone**: Nemesis learns from Omni-bot's successes and limitations (see [RESEARCH/OMNI_BOT.md](RESEARCH/OMNI_BOT.md)), but does not replicate its C++ ABI, waypoint-first assumptions, FPS-specific core types, or GameMonkey scripting layer.
- **Not Coupled to Any Single Game or Genre**: First-person shooters and military simulations are primary motivating use cases, but core abstractions must not hardcode a single game's weapons, classes, or rules.
- **Not a Distributed Cloud AI Service**: Nemesis does not require microservices, network clusters, or async runtimes in its core loop.
- **Not Speculative Vaporware**: Abstractions are introduced only when concrete requirements and tests justify them.

## Documentation Index

| Document | Description |
| :--- | :--- |
| [ARCHITECTURE.md](ARCHITECTURE.md) | Proposed system architecture, subsystem boundaries, execution model, and planned Rust workspace layout. |
| [DESIGN_PRINCIPLES.md](DESIGN_PRINCIPLES.md) | Core engineering and architectural principles governing Nemesis. |
| [AI_ARCHITECTURE.md](AI_ARCHITECTURE.md) | Individual, tactical, squad, combined-arms, and hierarchical strategic intelligence design. |
| [INTEGRATION.md](INTEGRATION.md) | Engine/game adapter model, capability negotiation, C ABI, and out-of-process protocols. |
| [SIMULATION.md](SIMULATION.md) | Headless simulation, determinism, synthetic environments, testing, telemetry, and replay. |
| [ROADMAP.md](ROADMAP.md) | Phased development plan, milestones, dependencies, and exit criteria. |
| [RESEARCH/OMNI_BOT.md](RESEARCH/OMNI_BOT.md) | Architectural study of Omni-bot and lessons for Nemesis. |
| [CONTRIBUTING.md](CONTRIBUTING.md) | Contribution conventions, engineering discipline, and design review process. |

## License

*To be determined before initial code release (permissive dual-license such as MIT / Apache-2.0 is standard in the Rust ecosystem).*
