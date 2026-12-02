//! Deterministic staggered / budgeted multi-rate scheduler.
//!
//! Prevents "thundering herd" frame-time spikes by capping the number of expensive tasks
//! (e.g., replans, pathfinds, tactical evaluations) executed per tick in deterministic order.

use std::collections::VecDeque;

use nemesis_proto::Tick;

/// Per-tick work budget configuration for a scheduled domain.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub struct WorkBudget {
    /// Maximum number of items processed in a single simulation tick.
    pub max_items_per_tick: usize,
}

impl Default for WorkBudget {
    fn default() -> Self {
        Self {
            max_items_per_tick: 16,
        }
    }
}

/// Deterministic round-robin budgeted scheduler for any `Copy + Eq` work key.
#[derive(Clone, Debug)]
pub struct BudgetedScheduler<K: Copy + Eq> {
    budget: WorkBudget,
    ring: VecDeque<K>,
    last_tick: Option<Tick>,
}

impl<K: Copy + Eq> BudgetedScheduler<K> {
    pub fn new(budget: WorkBudget) -> Self {
        Self {
            budget,
            ring: VecDeque::new(),
            last_tick: None,
        }
    }

    /// Registers a key into the staggered ring if not already present.
    pub fn register(&mut self, key: K) {
        if !self.ring.contains(&key) {
            self.ring.push_back(key);
        }
    }

    /// Unregisters a key from the ring.
    pub fn unregister(&mut self, key: K) {
        self.ring.retain(|existing| *existing != key);
    }

    /// Number of registered work items.
    #[inline]
    pub fn len(&self) -> usize {
        self.ring.len()
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.ring.is_empty()
    }

    /// Selects up to `budget.max_items_per_tick` items for `tick`, rotating them to the back
    /// so every item receives fair, deterministic, spike-free service.
    pub fn next_batch(&mut self, tick: Tick) -> Vec<K> {
        self.last_tick = Some(tick);
        let count = self.ring.len().min(self.budget.max_items_per_tick);
        let mut batch = Vec::with_capacity(count);
        for _ in 0..count {
            if let Some(item) = self.ring.pop_front() {
                batch.push(item);
                self.ring.push_back(item);
            }
        }
        batch
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn budgeted_scheduler_staggers_fairly() {
        let mut sched = BudgetedScheduler::new(WorkBudget {
            max_items_per_tick: 2,
        });
        for id in 1..=5u32 {
            sched.register(id);
        }

        assert_eq!(sched.next_batch(Tick(1)), vec![1, 2]);
        assert_eq!(sched.next_batch(Tick(2)), vec![3, 4]);
        assert_eq!(sched.next_batch(Tick(3)), vec![5, 1]);
        assert_eq!(sched.next_batch(Tick(4)), vec![2, 3]);
    }
}
