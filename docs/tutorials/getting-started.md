---
title: Getting started
type: tutorial
audience: developer
status: current
owner: sim
last-reviewed: 2026-12-12
---
# Getting started

In this tutorial you build Nemesis, run its tests, write a small headless scenario with two agents, record it as a
replay and read the replay back. No game is needed. At the end you have a `first.nemreplay` file and have seen that
the same seed gives the same result.

## What you need
- Git and Rust. The repository's `rust-toolchain.toml` pins the toolchain (1.100.0); `rustup` installs it on the
  first build.
- About 1 GB of free disk space for the build.

## 1. Build and test
```powershell
git clone https://github.com/<owner>/nemesis
cd nemesis
cargo test --locked --workspace
```
Every test passes. The `nemesis-sim` tests run whole scenarios (duels, squads, commanders, vehicles) and compare
their final state hash with the values recorded in `crates/nemesis-sim/tests/goldens/`.

## 2. Create a scenario program
Next to the `nemesis` folder, create a new program:

```powershell
cd ..
cargo new nemesis-hello
```

Add the crates to `nemesis-hello/Cargo.toml`:

```toml
[dependencies]
nemesis-proto = { path = "../nemesis/crates/nemesis-proto" }
nemesis-core = { path = "../nemesis/crates/nemesis-core" }
nemesis-sim = { path = "../nemesis/crates/nemesis-sim" }
```

## 3. Write a controller
A controller decides what each agent does on each tick. This one walks every agent towards the centre of the arena.
Replace `nemesis-hello/src/main.rs` with:

```rust
use nemesis_core::{
    AgentController, AgentRecord, DeterministicRng, NemesisRuntime, RuntimeConfig, WorkBudget,
    WorldView,
};
use nemesis_proto::{
    Aabb, AgentCommand, FactionId, HostCapabilities, LocomotionDomain, Vec3, WorldSeed,
};
use nemesis_sim::{SimArena, run_scenario};

struct WalkToCentre;

impl AgentController for WalkToCentre {
    fn decide(
        &mut self,
        agent: &AgentRecord,
        _rng: &mut DeterministicRng,
        world: &WorldView<'_>,
        _is_budgeted_replan: bool,
    ) -> AgentCommand {
        let pos = world
            .components
            .transforms
            .get(agent.entity_id)
            .map_or(Vec3::ZERO, |t| t.position);
        let dir = (Vec3::new(0.0, 0.0, pos.z) - pos).normalize_or_zero();
        AgentCommand {
            move_dir: dir,
            desired_speed: 3.0,
            aim_dir: dir,
            ..AgentCommand::idle(agent.agent_id, agent.entity_id)
        }
    }
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    // A 100 m arena stepped at 30 Hz, with one agent on each side.
    let mut arena = SimArena::new(
        Aabb::new(Vec3::new(-50.0, -50.0, -1.0), Vec3::new(50.0, 50.0, 10.0)),
        1.0 / 30.0,
    );
    arena.spawn_entity(FactionId(1), LocomotionDomain::Foot, Vec3::new(-10.0, 0.0, 1.0), 100.0, true);
    arena.spawn_entity(FactionId(2), LocomotionDomain::Foot, Vec3::new(10.0, 0.0, 1.0), 100.0, true);

    let mut runtime = NemesisRuntime::new(RuntimeConfig {
        seed: WorldSeed(42),
        capabilities: HostCapabilities::default(),
        replan_budget: WorkBudget { max_items_per_tick: 2 },
        record_replay: true,
    });

    let report = run_scenario(&mut arena, &mut runtime, &mut WalkToCentre, 90, true)?;
    println!("ticks {}, final hash {:016x}", report.ticks_executed, report.final_state_hash);
    if let Some(replay) = report.replay {
        std::fs::write("first.nemreplay", replay.encode())?;
    }
    Ok(())
}
```

## 4. Run it twice
```powershell
cd nemesis-hello
cargo run
cargo run
```
Both runs print `ticks 90` and the same final hash. Change `WorldSeed(42)` to another value and the hash changes:
every random draw in Nemesis comes from the seed, never from the clock or the operating system.

## 5. Read the replay
```powershell
cargo run --release --manifest-path ../nemesis/Cargo.toml -p nemesis-sim --bin nemesis-inspect -- first.nemreplay
cargo run --release --manifest-path ../nemesis/Cargo.toml -p nemesis-sim --bin nemesis-inspect -- first.nemreplay --jsonl
```
The first command prints the protocol version, the seed (42) and the number of frames (90). The second prints one
JSON line per tick with its counts and recorded state hash.

## What you have learned
- A host (here `SimArena`) sends a `WorldStepInput` each tick, and Nemesis returns one command per agent.
- The run is deterministic: the replay holds only the inputs and the hashes, and re-running it must give the same
  hashes (`nemesis_sim::verify_replay`).

## Next steps
- Replace `WalkToCentre` with `nemesis_ai::combat::TacticalAgentManager`, which perceives, takes cover, fights and
  follows squad orders. The tests in `crates/nemesis-sim/tests/` show it in every scenario.
- [Integrate a host](../how-to/integrate-a-host.md): connect a real game.
- [Architecture](../explanation/architecture.md): how the crates fit together.
