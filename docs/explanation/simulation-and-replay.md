---
title: Simulation and replay
type: explanation
audience: developer
status: current
owner: sim
last-reviewed: 2026-12-12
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
| scenarios | `crates/nemesis-sim/tests/phase*.rs` | duels, fix and flank, combined arms, learning, game squads, vehicle use, concealment, the commander, sight, fire discipline |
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
