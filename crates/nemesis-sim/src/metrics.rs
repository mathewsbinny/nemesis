//! Per-entity counters the arena keeps while it runs (round SIM-1), so scenarios measure what live sessions measure
//! (rounds, hits, kills, stance shares, distance) without re-deriving it from commands. Counting never changes the
//! simulation: the counters are not part of any input the agents see.

use nemesis_proto::{EntityId, FactionId, Tick};

/// One entity's counters.
#[derive(Copy, Clone, PartialEq, Default, Debug)]
pub struct AgentMetrics {
    pub rounds_fired: u32,
    /// Rounds that hit an enemy.
    pub hits: u32,
    /// Rounds that hit nobody.
    pub misses: u32,
    pub damage_dealt: f32,
    pub damage_taken: f32,
    pub kills: u32,
    pub deaths: u32,
    /// Rounds that cracked past this entity or into its cover without hitting it (ballistic model).
    pub near_misses: u32,
    pub reloads: u32,
    /// Ticks alive, and of those crouched, prone and sprinting (as the entity flags show it).
    pub ticks_alive: u32,
    pub ticks_crouched: u32,
    pub ticks_prone: u32,
    pub ticks_sprinting: u32,
    /// Stances reached (body kinematics).
    pub stance_changes: u32,
    /// Metres moved.
    pub distance_m: f32,
}

impl AgentMetrics {
    /// Share of the live ticks spent crouched.
    pub fn crouch_share(&self) -> f32 {
        share(self.ticks_crouched, self.ticks_alive)
    }

    pub fn prone_share(&self) -> f32 {
        share(self.ticks_prone, self.ticks_alive)
    }

    pub fn sprint_share(&self) -> f32 {
        share(self.ticks_sprinting, self.ticks_alive)
    }

    /// Hits over rounds fired.
    pub fn hit_rate(&self) -> f32 {
        share(self.hits, self.rounds_fired)
    }
}

fn share(n: u32, of: u32) -> f32 {
    if of == 0 { 0.0 } else { n as f32 / of as f32 }
}

/// A death, in the order the arena resolved it.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub struct Kill {
    pub tick: Tick,
    pub victim: EntityId,
    pub victim_faction: FactionId,
    pub attacker: Option<EntityId>,
    pub attacker_faction: Option<FactionId>,
}
