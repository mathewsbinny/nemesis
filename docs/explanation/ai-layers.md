---
title: AI layers
type: explanation
audience: developer
status: current
owner: ai
last-reviewed: 2026-12-12
---
# AI layers

`nemesis-ai` models intelligence as a stack of layers. Each layer works at its own range and cadence, reads a summary
of the layer below and sends constrained intent down. Every layer above the individual agent is optional: a host
that creates no squads or commander gets individual agents only. This page explains how the layers are organised in
the code. What each layer must do, and what is still planned, is in the
[behaviour reference](../reference/behaviour.md).

```mermaid
flowchart TD
    C["Theatre commander (team plan, about once a second)"]
    P["Platoon (optional)"]
    S["Squad (roles, fix and flank)"]
    A["Individual agent (every tick)"]
    C -->|"orders: objective, priority, risk, rules of engagement"| P
    P --> S
    C --> S
    S -->|"orders and roles"| A
    A -.->|"reports: contacts, status, progress"| S
    S -.-> C
```

`TacticalAgentManager` (`combat.rs`) owns all of it. It is the `AgentController` the runtime calls, so one object holds
the agents' beliefs, the command graph, the learned memory and the navigation world.

## The individual agent

### Perception and belief (`perception.rs`, `concealment.rs`)
An agent never reads the true world. Each observer-target pair fills a detection meter limited by range, field of
view and line of sight; concealment from the level's ground cover and foliage slows it, and cues (moving, sprinting,
firing, being spotted) speed it up (`DetectionConfig`, `ConcealmentGrid`). What it detects goes into its
`BeliefState`: contacts with a last-known position and a confidence that decays when unseen. Sound and damage events
add contacts with less certainty.

### Decisions (`decision.rs`, `channels.rs`)
One first-party decision model, behind an open `Brain` trait so a host can plug in its own:
- **What:** a `UtilityArbitrator` scores candidate intentions against the belief state, the active order and the
  agent's own danger, with hysteresis so it does not flip between two close scores.
- **How:** a `TaskNode` tree (sequences, selectors, actions) carries out the chosen intention step by step.
- **Channels:** the output is split into independent channels (locomotion, aim, engagement, intent, vehicle, seat),
  so an agent can move, aim and fire at once without one concern overwriting another.

### Combat and aim (`combat.rs`, `motor.rs`)
Targets are chosen by threat. The `Aimer` adds reaction delay, a limited turn rate, lead and spread from the agent's
`SkillTier` or `AgentPerformanceProfile`, so aim is human-like rather than exact. Magazines, reloading in cover,
suppressive fire at lost contacts and fire discipline (sights raised past a range, the game's own magazine when the
host reports it) sit here.

### Movement (`legs.rs`, `perch.rs`, `spread.rs`; `nemesis-nav`)
With a host `NavWorld`, the `LegExecutor` walks multimodal plans leg by leg: on foot, swimming, by parachute, and in
ground vehicles, boats and aircraft. Perch use sends snipers, machine-gunners and anti-tank soldiers to vantage
points, one per perch. Anti-mobbing spreads a squad over approach slots and lanes and prices crowded routes higher
(`TacticalOverlay`, `NavTuning`), so bots do not all take one street.

## Tactical reasoning (`influence.rs`, `combat.rs`)
Cover search, flanking arcs and `InfluenceMap2D` (friendly presence, perceived threat, control) answer the questions
both agents and leaders ask: where is cover from this threat, which way round is safer.

## The command graph (`command.rs`)
Command is one recursive structure, not fixed military layers. Every `CommandNode` (an agent, a vehicle crew, a squad,
a platoon, the theatre commander) receives `Order`s from its parent, keeps a `SituationPicture` fused only from its
members' `Report`s, tasks its children and reports upward. Orders and reports travel through tick-stamped queues, so
their timing is deterministic. This lets a host attach a vehicle or a support team to a squad without new types.

## Squads (`squad.rs`, `game_squad.rs`)
`SquadPolicy` allocates roles, runs fix-and-flank (one element suppresses, another flanks), deconflicts cover slots
(`CoverReservationTable`) and replaces a fallen leader. Game squads (`GameSquad`) mirror the host's own squads under
each team's commander. Only a squad's own leader orders it, and a human leader's order overrides the team plan
([decision 0005](../decisions/0005-squad-command-authority.md)).

## The commander (`commander.rs`, `strategic.rs`)
One theatre commander per team builds a `TeamPlan`: it scores objectives, estimates the enemy at each only from what
its units reported, allocates squads by force ratio, keeps a reserve, regroups weakened units, and reads the game
mode's public state (scores, time, objective charges) to pick a `Posture`. `PlatoonPolicy` and
`StrategicCommanderPolicy` remain for hosts that build platoons explicitly. The commander is bound by the same
honesty rule as every bot ([decision 0004](../decisions/0004-bots-never-omniscient-never-perfect.md)).

## Vehicles and domains (`vehicles.rs`, `vehicle_use.rs`, `domains.rs`)
Entities are not typed as soldier, tank or aircraft. A `CapabilityProfile` describes armour and effectors, and target
selection matches effectors to targets (anti-armour against armour, anti-air against aircraft). A `VehicleCrewHolon`
coordinates a driver and a gunner as a small command node. Domain controllers fly fixed-wing aircraft and helicopters,
steer boats and parachutes, and drive kit roles (`AgentRole`: medic, engineer, support, anti-armour). Stationary guns
and rides between friendly bots are handled in `vehicle_use.rs`.

## Learning (`learning.rs`)
All learning is deterministic and has no machine-learning runtime:
- `TacticalMemory` keeps four per-map layers (death zones, stuck spots with their escapes, human routes, perches) in a
  versioned binary format the host can save between matches;
- `TacticalBandit` keeps the squad tactics that work (EMA and UCB1);
- `OpponentModel` tracks where the enemy keeps pressing, for the commander.

## Telemetry (`telemetry.rs`)
`TelemetryMask` selects which structured trace events to record per subsystem. With the mask off, nothing is
allocated.
