# Nemesis

Nemesis is an engine-agnostic framework for autonomous agents in games and simulations, written in Rust. It drives
individual characters, squads and a team-level commander, friendly or hostile, through a deterministic
snapshot-in, command-out core: the host sends what happened each tick, Nemesis returns one command per agent, and
every run can be replayed exactly from its inputs.

## Features
- **Perception that a human could have:** line of sight, field of view, a detection meter slowed by concealment, and
  beliefs that decay. Bots never read the true world and never aim perfectly.
- **Decisions:** utility scoring with hysteresis, task trees, and independent output channels for moving, aiming,
  firing and seats; an open `Brain` trait for custom logic.
- **Command:** a recursive command graph of agents, squads, platoons and a theatre commander, with orders and reports;
  fix-and-flank squads; force-ratio allocation, reserves and regrouping; the game mode's public state.
- **Navigation:** grid, waypoint graph and polygon navmesh backends, or the host's own multi-domain `NavWorld` with
  vehicles, boats, aircraft, parachutes, perches and anti-mobbing.
- **Vehicles and roles:** crew coordination, fixed-wing, helicopter, boat and parachute control, medic, engineer,
  support and anti-armour roles.
- **Learning:** per-map memory of death zones, stuck escapes, human routes and perches, saved between matches; squad
  tactic and opponent models. No machine-learning runtime.
- **Headless simulation and replay:** a synthetic host, scenario tests with recorded state hashes, `.nemreplay`
  files, an inspector and a benchmark.
- **Integration:** a Rust API or a versioned C ABI (`cdylib` / `staticlib` with `nemesis.h`); CI tests 64-bit Linux and
  32-bit Windows builds.
- No third-party dependencies, and no `unsafe` code outside the C ABI crate.

## Quick start
```powershell
git clone https://github.com/<owner>/nemesis
cd nemesis
cargo test --locked --workspace
```
Then follow [Getting started](docs/tutorials/getting-started.md) to run your first scenario.

## Crates
| Crate | What |
|---|---|
| `nemesis-proto` | the versioned host contract and the replay format |
| `nemesis-core` | the deterministic runtime, storage, spatial proxy and scheduler |
| `nemesis-nav` | navigation backends, steering and the `NavWorld` contract |
| `nemesis-ai` | perception, decisions, combat, squads, the commander, vehicles, learning |
| `nemesis-sim` | the headless simulator, scenario runner, replay verifier, `nemesis-inspect`, `nemesis-bench` |
| `nemesis-ffi` | the C ABI |

## Documentation
The [documentation home](docs/README.md) lists every page. Start with:
- [Getting started](docs/tutorials/getting-started.md)
- [Integrate a host](docs/how-to/integrate-a-host.md)
- [Bot behaviour](docs/reference/behaviour.md)
- [Architecture](docs/explanation/architecture.md)

[CHANGELOG.md](CHANGELOG.md) lists the protocol versions (currently 0.4); [ROADMAP.md](ROADMAP.md) lists what is
built and what is next; [CONTRIBUTING.md](CONTRIBUTING.md) explains the checks.

## Acknowledgements
The split of a reusable AI core from thin game adapters follows [Omni-bot](https://github.com/jswigart/omni-bot);
Nemesis's code is its own ([prior art](docs/explanation/design-principles.md#prior-art-omni-bot)).

## Licence
MIT OR Apache-2.0, as declared in `Cargo.toml` ([decision 0001](docs/decisions/0001-mit-or-apache-2-licence.md)).
