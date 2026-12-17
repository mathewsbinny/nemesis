---
title: Simulation and replay
type: explanation
audience: developer
status: current
owner: sim
last-reviewed: 2026-12-17
---
# Simulation and replay

Nemesis is developed without a game. Every behaviour is built and checked in a headless simulator, and every run can
be replayed from its inputs alone. This page explains how that works and why it can be trusted.

## The headless simulator (`nemesis-sim`)
`SimArena` (`crates/nemesis-sim/src/arena.rs`) is a small host that speaks the same protocol as a real game:
- it holds entities (faction, locomotion domain, transform, velocity, health, flags) and box obstacles that can block
  sight, movement or both;
- each tick it builds a `WorldStepInput`, and after the step it applies the commands: movement clamped to the arena
  and blocked by obstacles, aim, and simple hit-scan fire with a cooldown;
- `ScheduledTrigger`s change the world at a given tick (an obstacle removed, an event raised), so a test can break a
  bridge or fire a shot at a set time.

By default the arena is a flat box with that fixed fire model (45 m hit-scan in an 18 degree cone, 20 damage a hit),
which every scenario recorded before round SIM-1 still uses. Three models, each chosen when the arena is built, make
it closer to a game:
- **Terrain** (`with_terrain`, `terrain.rs`): a host's `Terrain` answers the ground height under a point, whether a
  line is clear of the ground and of solid cover, and which ground cover conceals soldiers. Foot entities stand on
  the ground; a move onto a point without ground, or up a step taller than the terrain allows, is refused. Lines of
  fire are tested against the terrain as well as the obstacles. `HeightGrid` is the synthetic terrain (heights on a
  grid, cells without ground, boxes of cover); a real level's host implements the trait over its own mesh.
- **Ballistic fire** (`with_combat(CombatModel::Ballistic(..))`, `combat.rs`): each entity carries a weapon (damage
  falloff, rate of fire, magazine and reload, hip and aimed spread, bloom). A round leaves along the aim, thrown off
  by the spread from a seeded stream, and hits only if it passes through the target's body as its stance shows it,
  on a clear line. So the chance to hit falls with range, aim error, stance and cover. A miss cracks past the soldier
  it was fired at (a sound there), which suppresses the soldiers near it.
- **Body kinematics** (`with_body`): the arena follows the agents' crouch, prone and sprint inputs after each
  stance's transition time, reports the stance reached (not the one asked for) in the flags, caps speed by stance,
  and sets `FIRING` for a moment after a round.

The arena counts each entity's rounds, hits, misses, near misses, kills, deaths, reloads, stance ticks and distance
(`AgentMetrics`) and records every kill, in every model; the counters are never part of the agents' input.

`rules.rs` holds the game's side of a match for scripted hosts, one implementation shared by every scenario and by
other hosts' simulations: Conquest (capture bars, ticket bleed), Rush (stages, the arm and defuse use test, the fuse,
attacker tickets), Squad Deathmatch (scores to a target) and respawns. `MatchRules::step` reads the arena's kills and
the agents' commands after each step, and `publish` tells the agents what every player's HUD shows.

`run_scenario` (`scenario.rs`) runs an arena and a runtime together for a number of ticks, checks every command for
non-finite values, and returns each tick's state hash and, on request, the replay.

There is no rendering and no real-time wait, so scenarios run far faster than a game.

## Why the results repeat
The runtime's rules (fixed ticks, seeded per-agent RNG streams, ordered iteration, a fixed merge order for parallel
work; see [architecture](architecture.md#determinism)) mean the same inputs give the same state. Each tick ends with
an FNV-1a hash of that state, so any difference shows up as a different number on the first tick it happens.

Results are bit-identical on one platform. Floating-point functions from the platform's C library may differ in the
last bit elsewhere, so the recorded hashes are for Windows, where the 64-bit and 32-bit builds agree; on other
systems the ratchet prints the value and does not compare it. CI runs the tests on 64-bit Linux and 32-bit Windows.

## Replays
A `.nemreplay` file records the header (protocol version, seed, host capabilities) and, for each tick, the input and
the expected state hash. It does not record the commands: `verify_replay` feeds the inputs to a fresh runtime with no
host at all and fails at the first tick whose hash differs. A bug seen in a game can therefore be exported, replayed
and debugged without the game installed. The format is in the [protocol reference](../reference/protocol.md#replay-file-nemreplay).

## How behaviour is tested
| Level | Where | Example |
|---|---|---|
| unit | each crate's `#[cfg(test)]` modules | A* finds the shortest path; belief confidence decays; utility hysteresis holds |
| wire contract | `crates/nemesis-proto/tests/wire_contract.rs`, `crates/nemesis-nav/tests/wire_contract.rs` | every flag value, replay header and a whole-stream hash are pinned |
| scenarios | `crates/nemesis-sim/tests/phase*.rs` | duels, fix and flank, combined arms, learning, game squads, vehicle use, concealment, the commander, sight, fire discipline, a Conquest match on a terrain with ballistic fire and respawns |
| determinism | `crates/nemesis-sim/tests/determinism.rs` | two runs with one seed give identical hashes; another seed differs; a replay reproduces every tick |
| scale | `crates/nemesis-sim/tests/phase6_scale.rs` | 500 and 1,000 agents; parallel and single-threaded hashes match |
| navigation contract | `nemesis_nav::conformance` | rules every `NavWorld` implementation must pass |

### The hash ratchet
Some scenarios compare their final hash with a value recorded in `crates/nemesis-sim/tests/goldens/<scenario>.txt`.
Any change in behaviour fails there first. To accept an intended change, re-record it with a reason, which is kept in
the file:

```powershell
$env:NEMESIS_BLESS_REASON = "<why the behaviour changed>"; cargo test -p nemesis-sim
```

## Inspection and measurement
- `nemesis-inspect <file.nemreplay> [--jsonl]` prints a replay's version, seed, frame count and totals, or one JSON
  line per tick.
- `nemesis-bench` measures p50, p95 and p99 tick times at 100, 500 and 1,000 agents on 1 and 4 threads, and fails if
  the two thread counts give different hashes.
- `TelemetryMask` turns on structured decision and perception traces per subsystem; with it off, nothing is
  recorded.
