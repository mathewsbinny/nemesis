---
title: Nemesis documentation
type: readme
audience: developer
status: current
owner: docs
last-reviewed: 2026-12-12
---
# Nemesis documentation

Every page, by type. Start with the tutorial if you are new.

## Tutorials
- [Getting started](tutorials/getting-started.md): build, test, run a two-agent scenario and read its replay.

## How-to guides
- [Integrate a host](how-to/integrate-a-host.md): connect a game, engine or simulator, in Rust or through the C ABI.
- [Run the regression gate](how-to/run-the-regression-gate.md): the bot scenarios, their metrics report and the
  control runs that prove each scenario catches its bug.

## Reference
- [Protocol](reference/protocol.md): what a host sends and receives, the versions, the replay file and the C ABI.
- [Bot behaviour](reference/behaviour.md): the rules every bot obeys, and what each layer does and will do.

## Explanation
- [Architecture](explanation/architecture.md): the crates, one tick, determinism.
- [AI layers](explanation/ai-layers.md): perception, decisions, squads, the commander, vehicles, learning.
- [Simulation and replay](explanation/simulation-and-replay.md): the headless simulator, replays and how behaviour is
  tested.
- [Design principles](explanation/design-principles.md): the rules that decide trade-offs, and the prior art.

## Decisions
- [Decision records](decisions/README.md): licence, scope, protocol versioning, and the bot behaviour rulings.

## Elsewhere in the repository
- [README](../README.md), [CONTRIBUTING](../CONTRIBUTING.md), [CHANGELOG](../CHANGELOG.md) (protocol versions) and
  [ROADMAP](../ROADMAP.md).
