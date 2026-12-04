//! Phase 6 integration tests: deterministic parallel phase execution (1 thread vs. 4 threads
//! bit-exact parity) and 500–1,000 agent scale verification.

use nemesis_core::{
    AgentRecord, DeterministicRng, NemesisRuntime, RuntimeConfig, SyncAgentController, WorkBudget,
    WorldView,
};
use nemesis_proto::{
    Aabb, ActionFlags, AgentCommand, FactionId, HostCapabilities, LocomotionDomain, Tick, Vec3,
    WorldSeed,
};
use nemesis_sim::SimArena;

struct ParallelPatrolController;

impl SyncAgentController for ParallelPatrolController {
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
        let dir = Vec3::new(angle.cos(), angle.sin(), 0.0);
        let clear = world
            .spatial
            .has_line_of_sight(my_pos, my_pos + dir.scale(15.0));

        AgentCommand {
            move_dir: dir,
            desired_speed: if is_budgeted_replan { 5.0 } else { 2.5 },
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

fn build_large_arena(agent_count: usize) -> SimArena {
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
    arena
}

#[test]
fn parallel_execution_is_bit_identical_to_single_threaded_at_500_agents() {
    let run_with_threads = |threads: usize| -> Vec<u64> {
        let mut arena = build_large_arena(500);
        let mut rt = NemesisRuntime::new(RuntimeConfig {
            seed: WorldSeed(6060),
            capabilities: HostCapabilities::default(),
            replan_budget: WorkBudget {
                max_items_per_tick: 64,
            },
            record_replay: false,
        });
        let ctrl = ParallelPatrolController;
        let mut hashes = Vec::with_capacity(20);
        for t in 1..=20u64 {
            let input = arena.build_step_input(Tick(t));
            let out = rt.step_parallel(&input, &ctrl, threads);
            arena.apply_step_output(&out);
            hashes.push(out.state_hash);
        }
        hashes
    };

    let single = run_with_threads(1);
    let parallel_4 = run_with_threads(4);

    assert_eq!(single.len(), 20);
    assert_eq!(
        single, parallel_4,
        "4-thread parallel execution diverged from single-threaded execution"
    );
}

#[test]
fn thousand_agent_scale_smoke_test() {
    let mut arena = build_large_arena(1000);
    let mut rt = NemesisRuntime::new(RuntimeConfig {
        seed: WorldSeed(1000),
        replan_budget: WorkBudget {
            max_items_per_tick: 128,
        },
        ..RuntimeConfig::default()
    });
    let ctrl = ParallelPatrolController;

    for t in 1..=5u64 {
        let input = arena.build_step_input(Tick(t));
        let out = rt.step_parallel(&input, &ctrl, 4);
        assert_eq!(out.commands.len(), 1000);
        arena.apply_step_output(&out);
    }
}
