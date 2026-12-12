---
title: 0002. Nemesis stays engine-agnostic, and game rules stay in the host
type: decision
audience: developer
status: accepted
owner: workspace
last-reviewed: 2026-12-12
decided: 2026-12-02
---
# 0002. Nemesis stays engine-agnostic, and game rules stay in the host

## Context
Bot AI is usually rebuilt for every engine and title, tied to that engine's internals and hard to test without the
game running. Nemesis was started to be reusable infrastructure instead: the same perception, decisions, command and
learning for any game, with the game joined by a thin adapter. Its first host is one game, and code that serves one
host drifts towards that host's rules unless a rule stops it.

## Decision
- The crates depend on no game, engine SDK, asset format or outside project, and build and test with none present.
- Everything game-specific (weapons, kits, modes, maps, vehicle physics, user-facing rules) lives in the host or in
  data the host passes in: a `NavWorld`, a concealment grid, a seat's eye, a weapon reading, the mode state.
- The protocol speaks in observations, events and commands. A host decides what they mean in its game.
- Docs in this repository describe Nemesis's behaviour in the same general terms. A host documents its own mapping.

## Consequences
- The headless simulator is a full host, so every behaviour is testable without a game.
- A new game needs only an adapter. Hosts that need more give it through optional, capability-gated interfaces.
- A feature one game needs is added in general form (for example `ActionFlags::GEAR_UP` for any aeroplane), or it
  stays in that game's host.
- Measurements from one game's live runs may motivate a change, but the change and its tests are stated in Nemesis's
  own terms.

## Alternatives considered
- Build the bots inside the first game's host: rejected. They could not be reused or tested headless.
- Bind to one engine's navigation or AI middleware: rejected, for the same reason; navigation is a pluggable
  `NavWorld` instead.
