//! Headless scale benchmark CLI measuring p50 / p95 / p99 tick latency at 100, 500, and 1,000
//! agents across single-threaded and 4-thread deterministic parallel execution.

use nemesis_proto::fmath::DetMath;
use std::time::Instant;

use nemesis_core::{
    AgentRecord, DeterministicRng, NemesisRuntime, RuntimeConfig, SyncAgentController, WorkBudget,
    WorldView,
};
use nemesis_proto::{
    Aabb, ActionFlags, AgentCommand, FactionId, LocomotionDomain, Tick, Vec3, WorldSeed,
};
use nemesis_sim::SimArena;

struct BenchController;

impl SyncAgentController for BenchController {
    fn decide(
        &self,
        agent: &AgentRecord,
        rng: &mut DeterministicRng,
        world: &WorldView<'_>,
        is_budgeted_replan: bool,
    ) -> AgentCommand {
        let my_pos = world
            .components
            .transforms
            .get(agent.entity_id)
            .map_or(Vec3::ZERO, |t| t.position);
        let angle = rng.range_f32(0.0, core::f32::consts::TAU);
        let dir = Vec3::new(angle.det_cos(), angle.det_sin(), 0.0);
        let clear = world
            .spatial
            .has_line_of_sight(my_pos, my_pos + dir.scale(20.0));

        AgentCommand {
            move_dir: dir,
            desired_speed: if is_budgeted_replan { 5.0 } else { 3.0 },
            aim_dir: dir,
            actions: if clear {
                ActionFlags::NONE
            } else {
                ActionFlags::CROUCH
            },
            ..AgentCommand::idle(agent.agent_id, agent.entity_id)
        }
    }
}

fn bench_config(agent_count: usize, threads: usize, ticks: u64) -> (u128, u128, u128, u64) {
    let mut arena = SimArena::new(
        Aabb::new(
            Vec3::new(-500.0, -500.0, -1.0),
            Vec3::new(500.0, 500.0, 20.0),
        ),
        1.0 / 30.0,
    );
    for i in 0..agent_count {
        let faction = FactionId((i % 2) as u16);
        let x = ((i % 40) as f32 - 20.0) * 10.0;
        let y = ((i / 40) as f32 - 12.0) * 10.0;
        arena.spawn_entity(
            faction,
            LocomotionDomain::Foot,
            Vec3::new(x, y, 1.0),
            100.0,
            true,
        );
    }

    let mut rt = NemesisRuntime::new(RuntimeConfig {
        seed: WorldSeed(2026),
        replan_budget: WorkBudget {
            max_items_per_tick: (agent_count / 8).max(16),
        },
        ..RuntimeConfig::default()
    });
    let ctrl = BenchController;
    let mut samples_us = Vec::with_capacity(ticks as usize);
    let mut last_hash = 0u64;

    for t in 1..=ticks {
        let input = arena.build_step_input(Tick(t));
        let start = Instant::now();
        let out = rt.step_parallel(&input, &ctrl, threads);
        let elapsed_us = start.elapsed().as_micros();
        samples_us.push(elapsed_us);
        last_hash = out.state_hash;
        arena.apply_step_output(&out);
    }

    samples_us.sort_unstable();
    let p50 = samples_us[samples_us.len() / 2];
    let p95 = samples_us[(samples_us.len() * 95) / 100];
    let p99 = samples_us[(samples_us.len() * 99) / 100];
    (p50, p95, p99, last_hash)
}

fn main() {
    println!("Nemesis Scale Benchmark (microseconds per NemesisRuntime::step_parallel tick)");
    println!(
        "{:<10} {:<10} {:<10} {:<10} {:<10} {:<18}",
        "Agents", "Threads", "p50(us)", "p95(us)", "p99(us)", "FinalHash"
    );
    for agents in [100usize, 500, 1000] {
        let (s50, s95, s99, sh) = bench_config(agents, 1, 50);
        println!(
            "{agents:<10} {:<10} {s50:<10} {s95:<10} {s99:<10} {sh:#018x}",
            1
        );
        let (p50, p95, p99, ph) = bench_config(agents, 4, 50);
        println!(
            "{agents:<10} {:<10} {p50:<10} {p95:<10} {p99:<10} {ph:#018x}",
            4
        );
        assert_eq!(
            sh, ph,
            "hash mismatch between 1 and 4 threads at {agents} agents"
        );
    }
}
