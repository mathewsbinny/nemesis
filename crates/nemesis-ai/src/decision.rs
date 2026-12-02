//! Unified Utility-Scored Hierarchical Task execution engine (+ open `Brain` trait).

use nemesis_core::{AgentRecord, DeterministicRng, WorldView};

use crate::channels::AgentIntents;
use crate::perception::BeliefState;

/// Candidate intention evaluated by the Utility Arbitrator.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct UtilityScore<I: Copy + Eq> {
    pub intent: I,
    pub label: &'static str,
    pub score: f32,
}

/// Deterministic Utility Arbitrator with hysteresis to prevent action thrashing.
#[derive(Copy, Clone, Debug)]
pub struct UtilityArbitrator<I: Copy + Eq> {
    active: Option<I>,
    hysteresis_bonus: f32,
}

impl<I: Copy + Eq> UtilityArbitrator<I> {
    pub const fn new(hysteresis_bonus: f32) -> Self {
        Self {
            active: None,
            hysteresis_bonus,
        }
    }

    #[inline]
    pub const fn active(&self) -> Option<I> {
        self.active
    }

    /// Picks the highest-scoring candidate, applying `hysteresis_bonus` to the currently active
    /// intention. Ties break deterministically by slice order.
    pub fn select(&mut self, candidates: &[UtilityScore<I>]) -> Option<UtilityScore<I>> {
        let mut best: Option<(UtilityScore<I>, f32)> = None;
        for &cand in candidates {
            let bonus = if self.active == Some(cand.intent) {
                self.hysteresis_bonus
            } else {
                0.0
            };
            let effective = cand.score + bonus;
            let is_better = match best {
                Some((_, best_eff)) => effective > best_eff,
                None => true,
            };
            if is_better {
                best = Some((cand, effective));
            }
        }
        let chosen = best.map(|(c, _)| c);
        self.active = chosen.map(|c| c.intent);
        chosen
    }
}

/// Execution status of a hierarchical task node.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub enum TaskStatus {
    Running,
    Succeeded,
    Failed,
}

/// Lightweight composable hierarchical task node (BT/HTN-style execution for multi-step plans).
pub enum TaskNode<C> {
    /// Executes children in order until one returns `Running` or `Failed`.
    Sequence(Vec<TaskNode<C>>),
    /// Executes children in order until one returns `Running` or `Succeeded`.
    Selector(Vec<TaskNode<C>>),
    /// Leaf step operating on mutable execution context `C`.
    Action {
        name: &'static str,
        step: fn(&mut C) -> TaskStatus,
    },
}

impl<C> core::fmt::Debug for TaskNode<C> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Sequence(children) => f.debug_tuple("Sequence").field(children).finish(),
            Self::Selector(children) => f.debug_tuple("Selector").field(children).finish(),
            Self::Action { name, .. } => f.debug_struct("Action").field("name", name).finish(),
        }
    }
}

impl<C> TaskNode<C> {
    pub fn tick(&self, ctx: &mut C) -> TaskStatus {
        match self {
            Self::Sequence(children) => {
                for child in children {
                    match child.tick(ctx) {
                        TaskStatus::Succeeded => continue,
                        other => return other,
                    }
                }
                TaskStatus::Succeeded
            }
            Self::Selector(children) => {
                for child in children {
                    match child.tick(ctx) {
                        TaskStatus::Failed => continue,
                        other => return other,
                    }
                }
                TaskStatus::Failed
            }
            Self::Action { step, .. } => step(ctx),
        }
    }
}

/// Open trait for plugging custom Rust brains into Nemesis alongside the first-party model.
pub trait Brain {
    fn evaluate(
        &mut self,
        agent: &AgentRecord,
        belief: &BeliefState,
        rng: &mut DeterministicRng,
        world: &WorldView<'_>,
        is_budgeted_replan: bool,
    ) -> AgentIntents;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Copy, Clone, Eq, PartialEq, Debug)]
    enum Mode {
        Patrol,
        Combat,
    }

    #[test]
    fn utility_arbitrator_prevents_oscillation_via_hysteresis() {
        let mut arb = UtilityArbitrator::new(0.15);
        let first = arb.select(&[
            UtilityScore {
                intent: Mode::Patrol,
                label: "Patrol",
                score: 0.60,
            },
            UtilityScore {
                intent: Mode::Combat,
                label: "Combat",
                score: 0.55,
            },
        ]);
        assert_eq!(first.map(|c| c.intent), Some(Mode::Patrol));

        // Combat edges ahead by 0.10, which is within the 0.15 hysteresis band -> stay Patrol.
        let second = arb.select(&[
            UtilityScore {
                intent: Mode::Patrol,
                label: "Patrol",
                score: 0.60,
            },
            UtilityScore {
                intent: Mode::Combat,
                label: "Combat",
                score: 0.70,
            },
        ]);
        assert_eq!(second.map(|c| c.intent), Some(Mode::Patrol));

        // Combat surges decisively past hysteresis -> switch to Combat.
        let third = arb.select(&[
            UtilityScore {
                intent: Mode::Patrol,
                label: "Patrol",
                score: 0.60,
            },
            UtilityScore {
                intent: Mode::Combat,
                label: "Combat",
                score: 0.80,
            },
        ]);
        assert_eq!(third.map(|c| c.intent), Some(Mode::Combat));
    }
}
