//! Perch use (round CW12; causeway docs/explanation/techniques.md 3.10.1): a sniper, machine-gunner or anti-tank bot
//! queries the navigation world's perches near the front, reserves one (one bot per perch), routes there,
//! holds it, and relocates when it is compromised (hit while holding), occupied by someone else, destroyed
//! under it, after a few hits dealt from it, or after holding it for a long time. The navigation world's
//! perches seed the faction's learned perches (`TacticalMemory`, Phoenix layer 4), whose scores then grow
//! where bots actually hit enemies from, so the choice adapts to each map's results.
//!
//! Deterministic: candidates are ordered by (score, id), reservations by perch id.

use std::collections::BTreeMap;

use nemesis_nav::{NavPerch, NavWorld, PerchQuery, PerchRole};
use nemesis_proto::{AgentId, FactionId, Tick, Vec3};

use crate::learning::TacticalMemory;

/// Perch tuning.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct PerchTuning {
    /// Perches within this plan distance of the agent are considered, metres.
    pub search_radius: f32,
    /// Penalty per metre of distance from the agent (score units).
    pub distance_penalty: f32,
    /// Bonus per point of learned perch score within 3 m (score units).
    pub learned_bonus: f32,
    /// Holding position within this distance, metres.
    pub hold_radius: f32,
    /// Relocate after dealing this many hits from the perch (0: never).
    pub relocate_after_hits: u32,
    /// Relocate after holding this long, ticks (0: never).
    pub max_hold_ticks: u64,
    /// A compromised perch is avoided for this long, ticks.
    pub blacklist_ticks: u64,
    /// Another entity this close to the perch occupies it, metres.
    pub occupied_radius: f32,
}

impl Default for PerchTuning {
    fn default() -> Self {
        Self {
            search_radius: 300.0,
            distance_penalty: 1.0,
            learned_bonus: 40.0,
            hold_radius: 1.5,
            relocate_after_hits: 3,
            max_hold_ticks: 0,
            blacklist_ticks: 1800,
            occupied_radius: 1.2,
        }
    }
}

/// Why an agent left its perch.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub enum RelocateReason {
    Compromised,
    Occupied,
    Destroyed,
    HitsDealt,
    HeldTooLong,
}

/// Perch reservations (one agent per perch).
#[derive(Clone, Default, Debug)]
pub struct PerchBoard {
    held: BTreeMap<u32, AgentId>,
}

impl PerchBoard {
    pub fn holder(&self, perch: u32) -> Option<AgentId> {
        self.held.get(&perch).copied()
    }

    /// Reserves `perch` for `agent`; `false` if another agent holds it.
    pub fn reserve(&mut self, perch: u32, agent: AgentId) -> bool {
        match self.held.get(&perch) {
            Some(&a) if a != agent => false,
            _ => {
                self.held.insert(perch, agent);
                true
            }
        }
    }

    pub fn release(&mut self, perch: u32, agent: AgentId) {
        if self.held.get(&perch) == Some(&agent) {
            self.held.remove(&perch);
        }
    }

    /// Releases every perch `agent` holds.
    pub fn release_agent(&mut self, agent: AgentId) {
        self.held.retain(|_, a| *a != agent);
    }

    pub fn len(&self) -> usize {
        self.held.len()
    }

    pub fn is_empty(&self) -> bool {
        self.held.is_empty()
    }
}

/// One agent's perch state.
#[derive(Clone, Default, Debug)]
pub struct PerchState {
    pub perch: Option<NavPerch>,
    pub arrived_at: Option<Tick>,
    pub hits_dealt: u32,
    pub relocations: u32,
    pub last_reason: Option<RelocateReason>,
    /// Hit while holding the perch (set by the manager from `DamageTaken`).
    pub compromised: bool,
    blacklist: Vec<(u32, Tick)>,
}

impl PerchState {
    /// Whether the agent is at its perch.
    pub fn holding(&self) -> bool {
        self.arrived_at.is_some()
    }

    /// Leaves the perch (releasing it); a compromised perch is avoided for a while.
    pub fn relocate(
        &mut self,
        board: &mut PerchBoard,
        agent: AgentId,
        reason: RelocateReason,
        now: Tick,
        tuning: &PerchTuning,
    ) {
        if let Some(p) = self.perch.take() {
            board.release(p.id, agent);
            self.blacklist
                .push((p.id, Tick(now.0 + tuning.blacklist_ticks)));
        }
        self.arrived_at = None;
        self.hits_dealt = 0;
        self.compromised = false;
        self.relocations += 1;
        self.last_reason = Some(reason);
    }

    fn blacklisted(&self, id: u32, now: Tick) -> bool {
        self.blacklist
            .iter()
            .any(|&(p, until)| p == id && now < until)
    }

    /// Picks, reserves and returns the best perch for `role` (keeping the current one while it is valid).
    #[allow(clippy::too_many_arguments)]
    pub fn choose(
        &mut self,
        nav: &dyn NavWorld,
        board: &mut PerchBoard,
        memory: Option<&TacticalMemory>,
        agent: AgentId,
        faction: FactionId,
        role: PerchRole,
        pos: Vec3,
        front: &[Vec3],
        now: Tick,
        tuning: &PerchTuning,
    ) -> Option<NavPerch> {
        self.blacklist.retain(|&(_, until)| now < until);
        if let Some(p) = self.perch {
            return Some(p);
        }
        let q = PerchQuery {
            center: Some(pos),
            radius: tuning.search_radius,
            role,
            faction,
            front: front.iter().map(|&p| (p, 1000)).collect(),
        };
        let mut cands = Vec::new();
        nav.perches(&q, &mut cands);
        let mut best: Option<(i64, u32, NavPerch)> = None;
        for c in cands {
            if self.blacklisted(c.id, now) || board.holder(c.id).is_some_and(|a| a != agent) {
                continue;
            }
            if !nav.perch_valid(c.id) {
                continue;
            }
            let dist = Vec3::new(c.pos.x - pos.x, c.pos.y - pos.y, 0.0).length();
            let learned = memory
                .and_then(|m| m.best_perch_near(c.pos, 3.0))
                .map_or(0.0, |r| r.score);
            let s =
                c.score as f32 + learned * tuning.learned_bonus - dist * tuning.distance_penalty;
            let key = (s * 10.0) as i64;
            if best.is_none_or(|(bk, bid, _)| key > bk || (key == bk && c.id < bid)) {
                best = Some((key, c.id, c));
            }
        }
        let (_, _, p) = best?;
        if board.reserve(p.id, agent) {
            self.perch = Some(p);
            self.arrived_at = None;
            Some(p)
        } else {
            None
        }
    }
}

/// Seeds a faction's learned perches from the navigation world's perches for every role (base score / 200,
/// 0.1-9.5 in `PerchRecord` units). Returns how many were recorded.
pub fn seed_perch_memory(
    nav: &dyn NavWorld,
    memory: &mut TacticalMemory,
    faction: FactionId,
) -> usize {
    let mut n = 0;
    for role in [
        PerchRole::Sniper,
        PerchRole::MachineGun,
        PerchRole::AntiTank,
    ] {
        let q = PerchQuery {
            center: None,
            radius: 0.0,
            role,
            faction,
            front: Vec::new(),
        };
        let mut out = Vec::new();
        nav.perches(&q, &mut out);
        for p in out {
            memory.record_perch(p.pos, (p.score as f32 / 200.0).clamp(0.1, 9.5));
            n += 1;
        }
    }
    n
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn board_holds_one_agent_per_perch() {
        let mut b = PerchBoard::default();
        let (a, c) = (AgentId::new(1, 0), AgentId::new(2, 0));
        assert!(b.reserve(5, a));
        assert!(b.reserve(5, a));
        assert!(!b.reserve(5, c));
        b.release(5, c);
        assert_eq!(b.holder(5), Some(a));
        b.release_agent(a);
        assert!(b.is_empty());
        assert!(b.reserve(5, c));
    }

    #[test]
    fn relocation_blacklists_and_releases() {
        let mut b = PerchBoard::default();
        let a = AgentId::new(1, 0);
        let mut s = PerchState {
            perch: Some(NavPerch {
                id: 9,
                pos: Vec3::ZERO,
                score: 900,
                height: 10.0,
                exposure: 1,
            }),
            ..PerchState::default()
        };
        assert!(b.reserve(9, a));
        let t = PerchTuning::default();
        s.relocate(&mut b, a, RelocateReason::Compromised, Tick(10), &t);
        assert!(b.is_empty());
        assert!(s.blacklisted(9, Tick(11)));
        assert!(!s.blacklisted(9, Tick(10 + t.blacklist_ticks)));
        assert_eq!(s.last_reason, Some(RelocateReason::Compromised));
    }
}
