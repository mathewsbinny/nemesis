//! Phase 1 integration tests: determinism, replay reproduction, 0-tick spatial proxy,
//! and budgeted multi-rate scheduling.

use nemesis_core::{
    AgentController, AgentRecord, DeterministicRng, NemesisRuntime, RuntimeConfig, WorkBudget,
    WorldView,
};
use nemesis_proto::fmath::DetMath;
use nemesis_proto::{
    Aabb, ActionFlags, AgentCommand, FactionId, HostCapabilities, LocomotionDomain, ObstacleDelta,
    ObstacleId, ReplayFile, Tick, Vec3, WorldSeed,
};
use nemesis_sim::{ScheduledTrigger, SimArena, run_scenario, verify_replay};

mod ratchet;

/// Deterministic test controller that wanders using the agent's private RNG stream and checks
/// 0-tick line-of-sight to the nearest opposing entity via the owned SpatialProxy.
#[derive(Default)]
struct WanderAndSightController {
    los_sightings: Vec<(Tick, bool)>,
    budgeted_replans_per_tick: Vec<usize>,
    current_tick: Tick,
    current_tick_replans: usize,
}

impl AgentController for WanderAndSightController {
    fn decide(
        &mut self,
        agent: &AgentRecord,
        rng: &mut DeterministicRng,
        world: &WorldView<'_>,
        is_budgeted_replan: bool,
    ) -> AgentCommand {
        if world.tick != self.current_tick {
            if self.current_tick.0 > 0 {
                self.budgeted_replans_per_tick
                    .push(self.current_tick_replans);
            }
            self.current_tick = world.tick;
            self.current_tick_replans = 0;
        }
        if is_budgeted_replan {
            self.current_tick_replans += 1;
        }

        let my_pos = world
            .components
            .transforms
            .get(agent.entity_id)
            .map_or(Vec3::ZERO, |t| t.position);
        let my_faction = world
            .components
            .factions
            .get(agent.entity_id)
            .copied()
            .unwrap_or(FactionId(0));

        // Find first opposing entity and check 0-tick LOS via SpatialProxy.
        let mut saw_enemy = false;
        let mut aim_dir = Vec3::new(1.0, 0.0, 0.0);
        for (other_id, other_tf) in world.components.transforms.sorted_entries() {
            if other_id == agent.entity_id {
                continue;
            }
            let other_faction = world
                .components
                .factions
                .get(other_id)
                .copied()
                .unwrap_or(FactionId(0));
            if other_faction != my_faction {
                let clear = world.spatial.has_line_of_sight(my_pos, other_tf.position);
                if agent.agent_id.index() == 0 {
                    self.los_sightings.push((world.tick, clear));
                }
                if clear {
                    saw_enemy = true;
                    aim_dir = (other_tf.position - my_pos).normalize_or_zero();
                    break;
                }
            }
        }

        let angle = rng.range_f32(0.0, core::f32::consts::TAU);
        let move_dir = Vec3::new(angle.det_cos(), angle.det_sin(), 0.0);

        AgentCommand {
            move_dir,
            desired_speed: if is_budgeted_replan { 4.0 } else { 2.0 },
            aim_dir,
            actions: if saw_enemy {
                ActionFlags::FIRE_PRIMARY
            } else {
                ActionFlags::NONE
            },
            ..AgentCommand::idle(agent.agent_id, agent.entity_id)
        }
    }
}

fn build_two_agent_arena() -> SimArena {
    let mut arena = SimArena::new(
        Aabb::new(Vec3::new(-50.0, -50.0, -1.0), Vec3::new(50.0, 50.0, 10.0)),
        1.0 / 30.0,
    );
    arena.spawn_entity(
        FactionId(1),
        LocomotionDomain::Foot,
        Vec3::new(-10.0, 0.0, 1.0),
        100.0,
        true,
    );
    arena.spawn_entity(
        FactionId(2),
        LocomotionDomain::Foot,
        Vec3::new(10.0, 0.0, 1.0),
        100.0,
        true,
    );
    arena
}

#[test]
fn identical_seeds_produce_bit_exact_determinism() {
    let run_once = |seed: u64| {
        let mut arena = build_two_agent_arena();
        let mut runtime = NemesisRuntime::new(RuntimeConfig {
            seed: WorldSeed(seed),
            capabilities: HostCapabilities::default(),
            replan_budget: WorkBudget {
                max_items_per_tick: 1,
            },
            record_replay: false,
        });
        let mut ctrl = WanderAndSightController::default();
        run_scenario(&mut arena, &mut runtime, &mut ctrl, 120, false)
    };

    let r1 = run_once(42);
    let r2 = run_once(42);
    let r_other = run_once(43);

    assert!(r1.is_ok());
    assert!(r2.is_ok());
    assert!(r_other.is_ok());
    if let (Ok(rep1), Ok(rep2), Ok(rep_other)) = (r1, r2, r_other) {
        assert_eq!(rep1.tick_hashes, rep2.tick_hashes);
        assert_eq!(rep1.final_state_hash, rep2.final_state_hash);
        assert_ne!(rep1.final_state_hash, rep_other.final_state_hash);
        ratchet::check(
            "determinism_seed42",
            &format!("{:016x}", rep1.final_state_hash),
        );
    }
}

#[test]
fn replay_binary_roundtrip_reproduces_every_tick_without_arena() {
    let budget = WorkBudget {
        max_items_per_tick: 2,
    };
    let mut arena = build_two_agent_arena();
    let mut runtime = NemesisRuntime::new(RuntimeConfig {
        seed: WorldSeed(777),
        capabilities: HostCapabilities::default(),
        replan_budget: budget,
        record_replay: true,
    });
    let mut ctrl = WanderAndSightController::default();

    let report = run_scenario(&mut arena, &mut runtime, &mut ctrl, 60, true);
    assert!(report.is_ok());
    let Ok(report) = report else {
        return;
    };
    let Some(replay) = report.replay else {
        panic!("expected replay to be exported");
    };

    // Serialize to `.nemreplay` bytes and decode fresh.
    let encoded = replay.encode();
    let decoded = ReplayFile::decode(&encoded);
    assert!(decoded.is_ok());
    let Ok(decoded) = decoded else {
        return;
    };

    // Replay into a brand-new NemesisRuntime with NO SimArena at all.
    let mut replay_ctrl = WanderAndSightController::default();
    let outputs = verify_replay(&decoded, budget, &mut replay_ctrl);
    assert!(outputs.is_ok());
    if let Ok(outputs) = outputs {
        assert_eq!(outputs.len(), 60);
        let replayed_hashes: Vec<u64> = outputs.iter().map(|o| o.state_hash).collect();
        assert_eq!(replayed_hashes, report.tick_hashes);
    }
}

#[test]
fn dynamic_obstacle_destruction_updates_los_on_exact_tick() {
    let mut arena = SimArena::new(
        Aabb::new(Vec3::new(-50.0, -50.0, -1.0), Vec3::new(50.0, 50.0, 10.0)),
        1.0 / 30.0,
    );
    // Two stationary observers separated by a destructible wall.
    arena.spawn_entity(
        FactionId(1),
        LocomotionDomain::Stationary,
        Vec3::new(-10.0, 0.0, 1.0),
        100.0,
        true,
    );
    arena.spawn_entity(
        FactionId(2),
        LocomotionDomain::Stationary,
        Vec3::new(10.0, 0.0, 1.0),
        100.0,
        false,
    );
    arena.add_obstacle(
        ObstacleId(100),
        Aabb::new(Vec3::new(-1.0, -20.0, 0.0), Vec3::new(1.0, 20.0, 5.0)),
        true,
        true,
    );
    // Destroy the wall on tick 10.
    arena.add_trigger(ScheduledTrigger {
        tick: Tick(10),
        obstacle_deltas: vec![ObstacleDelta::Remove(ObstacleId(100))],
        events: Vec::new(),
    });

    let mut runtime = NemesisRuntime::new(RuntimeConfig {
        seed: WorldSeed(1),
        ..RuntimeConfig::default()
    });
    let mut ctrl = WanderAndSightController::default();

    let res = run_scenario(&mut arena, &mut runtime, &mut ctrl, 15, false);
    assert!(res.is_ok());

    // Ticks 1..=9 must be occluded; ticks 10..=15 must have clear 0-tick LOS.
    for (tick, clear) in &ctrl.los_sightings {
        if tick.0 < 10 {
            assert!(
                !clear,
                "expected occluded LOS before tick 10 (tick {})",
                tick.0
            );
        } else {
            assert!(
                *clear,
                "expected clear LOS on/after tick 10 (tick {})",
                tick.0
            );
        }
    }
}

#[test]
fn budgeted_scheduler_caps_work_per_tick_at_high_agent_count() {
    let mut arena = SimArena::new(
        Aabb::new(
            Vec3::new(-200.0, -200.0, -1.0),
            Vec3::new(200.0, 200.0, 10.0),
        ),
        1.0 / 30.0,
    );
    for i in 0..100 {
        let faction = FactionId((i % 2) as u16);
        let x = (i % 10) as f32 * 5.0;
        let y = (i / 10) as f32 * 5.0;
        arena.spawn_entity(
            faction,
            LocomotionDomain::Foot,
            Vec3::new(x, y, 1.0),
            100.0,
            true,
        );
    }

    let mut runtime = NemesisRuntime::new(RuntimeConfig {
        seed: WorldSeed(2026),
        replan_budget: WorkBudget {
            max_items_per_tick: 10,
        },
        ..RuntimeConfig::default()
    });
    let mut ctrl = WanderAndSightController::default();

    let res = run_scenario(&mut arena, &mut runtime, &mut ctrl, 25, false);
    assert!(res.is_ok());
    assert!(!ctrl.budgeted_replans_per_tick.is_empty());
    for &count in &ctrl.budgeted_replans_per_tick {
        assert_eq!(count, 10);
    }
}
