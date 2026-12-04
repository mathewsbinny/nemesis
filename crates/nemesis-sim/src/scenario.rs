//! Deterministic scenario execution, invariant checking, and standalone replay verification.

use core::fmt;

use nemesis_core::{AgentController, NemesisRuntime, RuntimeConfig};
use nemesis_proto::{ReplayFile, Tick, WorldStepOutput};

use crate::arena::SimArena;

/// Failure detected while running a scenario or verifying a replay.
#[derive(Clone, Eq, PartialEq, Debug)]
pub enum ScenarioError {
    NonFiniteCommand {
        tick: Tick,
    },
    ReplayHashMismatch {
        tick: Tick,
        expected: u64,
        actual: u64,
    },
}

impl fmt::Display for ScenarioError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NonFiniteCommand { tick } => {
                write!(f, "non-finite agent command emitted at tick {}", tick.0)
            }
            Self::ReplayHashMismatch {
                tick,
                expected,
                actual,
            } => write!(
                f,
                "replay divergence at tick {}: expected hash {expected:#018x}, got {actual:#018x}",
                tick.0
            ),
        }
    }
}

impl std::error::Error for ScenarioError {}

/// Summary of a completed headless scenario run.
#[derive(Clone, Debug)]
pub struct ScenarioReport {
    pub ticks_executed: u64,
    pub final_state_hash: u64,
    pub tick_hashes: Vec<u64>,
    pub replay: Option<ReplayFile>,
}

/// Runs a `SimArena` and `NemesisRuntime` together for `tick_count` fixed ticks.
pub fn run_scenario<C: AgentController>(
    arena: &mut SimArena,
    runtime: &mut NemesisRuntime,
    controller: &mut C,
    tick_count: u64,
    export_replay: bool,
) -> Result<ScenarioReport, ScenarioError> {
    let mut tick_hashes = Vec::with_capacity(tick_count as usize);
    let mut last_hash = 0u64;

    for step_idx in 1..=tick_count {
        let tick = Tick(step_idx);
        let input = arena.build_step_input(tick);
        let output = runtime.step(&input, controller);

        check_output_invariants(&output)?;
        arena.apply_step_output(&output);

        last_hash = output.state_hash;
        tick_hashes.push(last_hash);
    }

    Ok(ScenarioReport {
        ticks_executed: tick_count,
        final_state_hash: last_hash,
        tick_hashes,
        replay: export_replay.then(|| runtime.export_replay()),
    })
}

/// Replays a recorded `ReplayFile` into a fresh `NemesisRuntime` without any host simulator
/// and verifies that every tick's state hash matches the recorded expectation.
pub fn verify_replay<C: AgentController>(
    replay: &ReplayFile,
    replan_budget: nemesis_core::WorkBudget,
    controller: &mut C,
) -> Result<Vec<WorldStepOutput>, ScenarioError> {
    let mut runtime = NemesisRuntime::new(RuntimeConfig {
        seed: replay.header.seed,
        capabilities: replay.header.capabilities,
        replan_budget,
        record_replay: false,
    });

    let mut outputs = Vec::with_capacity(replay.frames.len());
    for frame in &replay.frames {
        let output = runtime.step(&frame.input, controller);
        check_output_invariants(&output)?;
        if let Some(expected) = frame.expected_state_hash
            && output.state_hash != expected
        {
            return Err(ScenarioError::ReplayHashMismatch {
                tick: frame.input.tick,
                expected,
                actual: output.state_hash,
            });
        }
        outputs.push(output);
    }

    Ok(outputs)
}

fn check_output_invariants(output: &WorldStepOutput) -> Result<(), ScenarioError> {
    for cmd in &output.commands {
        if !cmd.move_dir.is_finite()
            || !cmd.aim_dir.is_finite()
            || !cmd.desired_speed.is_finite()
            || !cmd.intent_target_pos.is_finite()
            || !cmd.vehicle_controls.is_finite()
        {
            return Err(ScenarioError::NonFiniteCommand { tick: output.tick });
        }
    }
    Ok(())
}
