//! Phase timers for benchmarks (round BOT-PERF-0).
//!
//! With the `prof` feature every [`scope`] adds its wall time to a process-wide counter for its [`Phase`]; without
//! it [`scope`] returns a zero-sized guard and the counters stay at zero, so the timers cost nothing in a game build
//! and never change a decision (they read the clock, never the simulation).
//!
//! The counters are inclusive: a scope inside another counts in both (see [`Phase`] for which ones nest).

/// The phases timed. `Step` encloses every other one.
#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(usize)]
pub enum Phase {
    /// One whole `NemesisRuntime::step`.
    Step = 0,
    /// Ingest and lifecycle (the runtime's phases 1-3).
    Ingest,
    /// The controller's per-tick work before the agents: commander, squads, the nav world's events.
    Command,
    /// One agent's `decide`, whole (encloses the agent phases below).
    Decide,
    /// The agent's belief update: sight, hearing, concealment, squad reports.
    Perception,
    /// Target choice by domain and class.
    Targeting,
    /// Cover: search, validate, claim, tick.
    Cover,
    /// Movement through the nav world, whole: perch, lane, overwatch, then the leg executor (encloses `Legs`).
    NavMove,
    /// The leg executor: route plans and steering on the nav world.
    Legs,
    /// The runtime's state hash.
    Hash,
    /// Route plans asked of the nav world (inside `Legs`).
    NavPlan,
    /// Leg refinements asked of the nav world (inside `Legs`).
    NavRefine,
    /// Plan checks asked of the nav world (inside `Legs`).
    NavCheck,
    /// The decision layer's plan cost overlay, called back by the planner (inside `NavPlan`).
    NavOverlay,
}

impl Phase {
    /// Every phase, in counter order.
    pub const ALL: [Phase; 14] = [
        Phase::Step,
        Phase::Ingest,
        Phase::Command,
        Phase::Decide,
        Phase::Perception,
        Phase::Targeting,
        Phase::Cover,
        Phase::NavMove,
        Phase::Legs,
        Phase::Hash,
        Phase::NavPlan,
        Phase::NavRefine,
        Phase::NavCheck,
        Phase::NavOverlay,
    ];

    /// The phase's name in reports.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Phase::Step => "step",
            Phase::Ingest => "ingest",
            Phase::Command => "command",
            Phase::Decide => "decide",
            Phase::Perception => "perception",
            Phase::Targeting => "targeting",
            Phase::Cover => "cover",
            Phase::NavMove => "nav_move",
            Phase::Legs => "legs",
            Phase::Hash => "hash",
            Phase::NavPlan => "nav_plan",
            Phase::NavRefine => "nav_refine",
            Phase::NavCheck => "nav_check",
            Phase::NavOverlay => "nav_overlay",
        }
    }
}

/// Whether the timers run (the `prof` feature).
pub const ENABLED: bool = cfg!(feature = "prof");

#[cfg(feature = "prof")]
mod imp {
    use super::Phase;
    use std::sync::atomic::{AtomicU64, Ordering};
    use std::time::Instant;

    static NANOS: [AtomicU64; Phase::ALL.len()] = [const { AtomicU64::new(0) }; Phase::ALL.len()];
    static CALLS: [AtomicU64; Phase::ALL.len()] = [const { AtomicU64::new(0) }; Phase::ALL.len()];
    static MAX: [AtomicU64; Phase::ALL.len()] = [const { AtomicU64::new(0) }; Phase::ALL.len()];

    /// A running timer; adds its time when dropped.
    #[derive(Debug)]
    #[must_use = "the phase is timed until the guard drops"]
    pub struct Scope {
        phase: Phase,
        start: Instant,
    }

    impl Drop for Scope {
        fn drop(&mut self) {
            let ns = u64::try_from(self.start.elapsed().as_nanos()).unwrap_or(u64::MAX);
            NANOS[self.phase as usize].fetch_add(ns, Ordering::Relaxed);
            CALLS[self.phase as usize].fetch_add(1, Ordering::Relaxed);
            MAX[self.phase as usize].fetch_max(ns, Ordering::Relaxed);
        }
    }

    pub fn scope(phase: Phase) -> Scope {
        Scope {
            phase,
            start: Instant::now(),
        }
    }

    pub fn take() -> [(u64, u64); Phase::ALL.len()] {
        let mut out = [(0, 0); Phase::ALL.len()];
        for (i, o) in out.iter_mut().enumerate() {
            *o = (
                NANOS[i].swap(0, Ordering::Relaxed),
                CALLS[i].swap(0, Ordering::Relaxed),
            );
        }
        out
    }

    pub fn take_max() -> [u64; Phase::ALL.len()] {
        let mut out = [0; Phase::ALL.len()];
        for (i, o) in out.iter_mut().enumerate() {
            *o = MAX[i].swap(0, Ordering::Relaxed);
        }
        out
    }
}

#[cfg(not(feature = "prof"))]
mod imp {
    use super::Phase;

    /// No timer (the `prof` feature is off).
    #[derive(Debug)]
    #[must_use = "the phase is timed until the guard drops"]
    pub struct Scope;

    /// Nothing to do; there so that ending a scope early (`drop(guard)`) reads the same with and without the
    /// feature.
    impl Drop for Scope {
        #[inline(always)]
        fn drop(&mut self) {}
    }

    #[inline(always)]
    pub fn scope(_phase: Phase) -> Scope {
        Scope
    }

    pub fn take() -> [(u64, u64); Phase::ALL.len()] {
        [(0, 0); Phase::ALL.len()]
    }

    pub fn take_max() -> [u64; Phase::ALL.len()] {
        [0; Phase::ALL.len()]
    }
}

pub use imp::Scope;

/// Times `phase` until the returned guard drops.
#[inline(always)]
pub fn scope(phase: Phase) -> Scope {
    imp::scope(phase)
}

/// Each phase's (nanoseconds, calls) since the last call, in [`Phase::ALL`] order; resets the counters. All zero
/// without the `prof` feature.
#[must_use]
pub fn take() -> [(u64, u64); Phase::ALL.len()] {
    imp::take()
}

/// Each phase's longest single scope (nanoseconds) since the last call, in [`Phase::ALL`] order; resets them.
#[must_use]
pub fn take_max() -> [u64; Phase::ALL.len()] {
    imp::take_max()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scopes_count_only_with_the_feature() {
        let _ = take();
        {
            let _s = scope(Phase::Legs);
        }
        let t = take();
        assert_eq!(t[Phase::Legs as usize].1, u64::from(ENABLED));
        assert_eq!(take()[Phase::Legs as usize], (0, 0));
    }
}
