//! The bots' squad communications as events for the host (round BOT-11): spots, requests and their
//! acknowledgements.
//!
//! nemesis coordinates its bots internally whatever the host shows: a spot enters the team's shared spots, a
//! request goes on the team's [`crate::RequestBoard`], a claim sends a responder. These events only tell the host
//! what a player in the bot's seat would have said or marked, so the host can show it the game's way (a spot
//! marker, a request on the commo rose, its voice-over) or show nothing (an era whose original had no such UI, the
//! user's display choice, task BOT-14). Taking them or not never changes what the bots do.

use std::collections::BTreeMap;

use nemesis_proto::{AgentId, EntityId, FactionId};

use crate::game_squad::{MemberId, RequestId, RequestKind};

/// One communication a bot made.
#[derive(Copy, Clone, PartialEq, Debug)]
pub enum CommsEvent {
    /// The bot spotted an enemy it sees, which its team had not spotted within the spot window.
    Spot {
        agent: AgentId,
        faction: FactionId,
        target: EntityId,
    },
    /// The bot asked its team for something (a new request on the board, not a refresh).
    Request {
        faction: FactionId,
        id: RequestId,
        requester: MemberId,
        kind: RequestKind,
    },
    /// A bot claimed a request and is on its way ("let me heal", "let me give ammo", "let me repair", a ride).
    Ack {
        faction: FactionId,
        id: RequestId,
        responder: MemberId,
        requester: MemberId,
        kind: RequestKind,
    },
}

/// How often bots make communications.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct CommsTuning {
    /// The least time between two spots by one bot (seconds), as a player cannot spot every frame.
    pub spot_cooldown_s: f32,
    /// Most events kept between two [`crate::TacticalAgentManager::take_comms_events`] calls (oldest dropped).
    pub max_kept: usize,
}

impl Default for CommsTuning {
    fn default() -> Self {
        Self {
            spot_cooldown_s: 3.0,
            max_kept: 1024,
        }
    }
}

/// The manager's communications state: the events not yet taken and each bot's last spot.
#[derive(Clone, Debug, Default)]
pub struct CommsState {
    pub events: Vec<CommsEvent>,
    pub tuning: CommsTuning,
    /// When each agent (by index) last spotted, clock seconds.
    last_spot_s: BTreeMap<u32, f32>,
}

impl CommsState {
    /// Keeps `e`, dropping the oldest past [`CommsTuning::max_kept`].
    pub fn push(&mut self, e: CommsEvent) {
        let max = self.tuning.max_kept.max(1);
        if self.events.len() >= max {
            let drop = self.events.len() + 1 - max;
            self.events.drain(..drop);
        }
        self.events.push(e);
    }

    /// A bot spots `target`, which its team has not spotted within the spot window (the caller checks): an event
    /// unless the bot is still on its spot cooldown. Returns whether an event was made.
    pub fn note_spot(
        &mut self,
        agent: AgentId,
        faction: FactionId,
        target: EntityId,
        now_s: f32,
    ) -> bool {
        if self
            .last_spot_s
            .get(&agent.index())
            .is_some_and(|&t| now_s - t < self.tuning.spot_cooldown_s)
        {
            return false;
        }
        self.last_spot_s.insert(agent.index(), now_s);
        self.push(CommsEvent::Spot {
            agent,
            faction,
            target,
        });
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_tuning_spots_at_most_every_three_seconds() {
        let t = CommsTuning::default();
        assert!((t.spot_cooldown_s - 3.0).abs() < f32::EPSILON);
        assert!(t.max_kept >= 256);
    }

    #[test]
    fn a_bot_spots_once_per_cooldown_and_old_events_are_dropped_past_the_cap() {
        let mut c = CommsState {
            tuning: CommsTuning {
                spot_cooldown_s: 3.0,
                max_kept: 2,
            },
            ..CommsState::default()
        };
        let a = AgentId::new(1, 0);
        let f = FactionId(1);
        assert!(c.note_spot(a, f, EntityId::new(9, 0), 10.0));
        assert!(!c.note_spot(a, f, EntityId::new(8, 0), 12.0), "on cooldown");
        assert!(c.note_spot(AgentId::new(2, 0), f, EntityId::new(8, 0), 12.0));
        assert!(c.note_spot(a, f, EntityId::new(7, 0), 13.0));
        assert_eq!(c.events.len(), 2, "capped");
        assert_eq!(
            c.events[1],
            CommsEvent::Spot {
                agent: a,
                faction: f,
                target: EntityId::new(7, 0)
            }
        );
    }
}
