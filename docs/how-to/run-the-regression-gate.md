---
title: Run the regression gate
type: how-to
audience: developer
status: current
owner: sim
last-reviewed: 2026-12-18
---
# Run the regression gate

The bot regression gate checks every bot change against the bugs the live sessions found. It has three parts:

- **Scenarios:** scripted rounds on synthetic worlds in `nemesis-sim` (`crates/nemesis-sim/src/scenarios.rs`). They
  cover a stuck tank, a far objective reached by a ride, a refused seat, a low-ceiling M-COM, a stand point behind a
  thin wall, a stalled Rush, a defended M-COM, destruction at scale and others. They need no EA data.
- **Metrics report:** `nemesis-regress` runs every scenario and writes one JSON report.
- **Control runs:** `regress/run-controls.sh` proves that each past bug's scenario or test fails when its fix is
  switched off.

CI's `regress` job runs the scenarios and checks that the control patches still apply on every push. The `controls`
job runs the control runs themselves weekly, or on demand from the Actions tab.

## Run the scenarios

```sh
cargo run --release -p nemesis-sim --bin nemesis-regress -- --out regress-report.json
cargo run --release -p nemesis-sim --bin nemesis-regress -- --only defended_mcom,low_ceiling_mcom
```

Each scenario prints one of three results:

- `pass`: every check met.
- `FAIL`: a check of a fixed bug's scenario was missed. The gate exits non-zero.
- `open`: the scenario measures a bug that is not fixed yet. Its checks are the bar the fixing round must reach,
  and the gate does not fail on them.

`cargo test -p nemesis-sim --test regress_scenarios` runs the same scenarios as tests, one test per scenario.

## Read the metrics report

The report has the schema `nemesis-regress/1`. At the top it gives `scenarios`, `fixed`, `open` and `gate_failed`
(the ids of the failed fixed scenarios). Each entry in `outcomes` holds:

- `id`, `title`, `bugs` (the bug ids it guards), `status` (`fixed` or `open`), `pass` and `gate_fails`.
- `checks`: the gate itself. Each check has a `name`, the measured `value`, a `cmp` (`>=`, `<=` or `==`) and a
  `bound`.
- `rounds`: one per-round metrics record for each round the scenario played:
  - `seconds` and `ticks`.
  - `teams`, per team: kills, deaths, rounds fired, hits, hit rate, crouch and sprint shares, distance, stuck time
    and its longest run (asked to move, under 0.5 m in 3 s), idle time and its longest run, and aim snaps (yaw
    jumps over 2 rad in a tick).
  - `vehicles`, per vehicle: driven, stuck, blocked and airborne time, time a pilot sat grounded, distance,
    mounts, dismounts and refused mounts.
  - `nav`: the leg executors' counters (plans, the three replan causes, failures, deferred plans, mounts,
    dismounts, ride stalls, seats left off-plan, board timeouts).
  - `cover`: claims, arrivals, superseded claims and claims superseded on their first tick.
  - `objectives`: M-COM use claims, uses started and timeouts.
  - `world`: the synthetic world's counters (plans, searches, expansions, no-path and off-mesh answers, plan
    checks and failed checks, events, parts destroyed, boardings planned, deferred plans).
  - `ceiling_stops`: moves a ceiling refused because the bot stood too tall.
  - `step_us_p50`, `step_us_p99` and `step_us_max`: the time of one manager step, in microseconds.

## Run the control runs

`regress/bugs.tsv` lists every past bot bug: its repository, status, fix commits, the scenarios and tests that
must fail without the fix, and the command that runs them. `regress/controls/<repo>/<bug>.patch` switches the
fix off on the current code.

For each bug, the runner applies the patch and runs the command. It counts the run as `reproduced` only when a test
fails; a build error does not count. Then it takes the patch back off.

```sh
bash regress/run-controls.sh --check                     # do the patches still apply? (no build)
bash regress/run-controls.sh --repo nemesis --out controls.jsonl
CAUSEWAY_DIR=../causeway bash regress/run-controls.sh --repo causeway
BFO_DIR=../battlefield-opfor bash regress/run-controls.sh --bug BOT-37-flag-owner-stale
```

Give each repository's checkout through `NEMESIS_DIR` (this checkout by default), `CAUSEWAY_DIR` or `BFO_DIR`.
Give cargo a target folder of its own: every control run builds once.

The status `no-seam` marks a bug whose fix lives only in game-hook code that no test reaches. The runner skips it
and says so.

## Add a bug

1. Write a scenario in `scenarios.rs`, or a test next to the fix, that fails without the fix. Use the live
   numbers as bounds. Add the scenario to `all()` and to `tests/regress_scenarios.rs`.
2. Turn the fix off in a working copy with the smallest edit that does it, and save the edit:
   `git diff -- crates > regress/controls/<repo>/<bug>.patch`. Then restore the files.
3. Add the bug's row to `regress/bugs.tsv`, then run `run-controls.sh --bug <id>`. It must print `reproduced`.
4. When a later change to the fixed code breaks the patch, the check prints `STALE`. Make the patch again against
   the new code.
