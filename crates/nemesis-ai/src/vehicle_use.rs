//! Vehicle use outside the navigation plan (round BOT-LIVE1): stationary guns and rides.
//!
//! - **Stationary guns** (emplacements: a one-seat gun the host reports, never planned through) are manned by a
//!   bot on foot that sees a threat in range, or whose objective is near the gun: the bot claims the gun (one
//!   claimant per gun), walks to it, mounts seat 0, and fires from it while threats keep coming; it leaves after
//!   `idle_release_s` without a contact. The host reports guns with their occupant: an occupied gun (a human or
//!   another bot) is never claimed, and a claim on a gun someone else took is dropped.
//! - **Rides** (the request board's `Ride`): a driver who claimed a ride request drives to the requester and waits
//!   there at most [`RIDE_WAIT_S`] for the requester to get in; the requester plans with the driver's vehicle as
//!   its only vehicle ([`crate::legs::LegExecutor::set_vehicle_hint`]).
//!
//! Deterministic: times are the manager's clock (seconds), no randomness.

use std::collections::BTreeMap;

use nemesis_proto::{AgentId, EntityId, FactionId, Vec3};

/// A stationary gun as the host reports it each tick.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct Emplacement {
    pub entity: EntityId,
    pub position: Vec3,
    /// The team allowed to use it (`None`: anyone).
    pub faction: Option<FactionId>,
    /// Who sits in it (`None`: free).
    pub occupant: Option<EntityId>,
    /// `false` when the game forbids bots the seat (DICE's per-seat AI flags) or the gun is destroyed.
    pub usable: bool,
}

/// Emplacement tuning.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct EmplacementTuning {
    /// A free gun this close (metres) may be claimed.
    pub man_radius_m: f32,
    /// The bot mounts within this distance of the gun (BFBC2's entry radius is about 2-3 m).
    pub mount_radius_m: f32,
    /// A threat within this distance of the gun makes it worth manning.
    pub threat_range_m: f32,
    /// An objective within this distance of the gun makes it worth manning without a threat.
    pub objective_range_m: f32,
    /// Seconds without a contact before the gunner leaves.
    pub idle_release_s: f32,
    /// Seconds a claim may take to reach and mount the gun.
    pub claim_ttl_s: f32,
}

impl Default for EmplacementTuning {
    fn default() -> Self {
        Self {
            man_radius_m: 25.0,
            mount_radius_m: 2.5,
            threat_range_m: 150.0,
            objective_range_m: 40.0,
            idle_release_s: 20.0,
            claim_ttl_s: 30.0,
        }
    }
}

/// What a bot does about a gun this tick.
#[derive(Copy, Clone, PartialEq, Debug)]
pub enum GunStep {
    /// Walk to the gun.
    Approach(Vec3),
    /// At the gun: get in (seat 0).
    Mount(EntityId),
    /// In the gun: aim and fire at the threat.
    Man(EntityId),
    /// Get out.
    Leave(EntityId),
}

/// The bot's situation for [`EmplacementBoard::step`].
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct GunSeeker {
    pub agent: AgentId,
    pub entity: EntityId,
    pub faction: FactionId,
    pub pos: Vec3,
    /// The vehicle the bot sits in, if any.
    pub seated_in: Option<EntityId>,
    /// The nearest known threat's position.
    pub threat: Option<Vec3>,
    /// The bot's objective (order, flag).
    pub objective: Option<Vec3>,
    /// The bot may take a gun now (on foot, no claimed request, not in a vehicle plan).
    pub free: bool,
}

#[derive(Copy, Clone, PartialEq, Debug)]
struct GunClaim {
    agent: AgentId,
    entity: EntityId,
    claimed_s: f32,
    last_contact_s: f32,
}

/// Counters for tests and telemetry.
#[derive(Copy, Clone, Eq, PartialEq, Default, Debug)]
pub struct EmplacementStats {
    pub claims: u32,
    pub mounts_asked: u32,
    pub manned_ticks: u32,
    pub leaves: u32,
    pub expired: u32,
}

/// The level's stationary guns and who claimed them.
#[derive(Clone, Debug, Default)]
pub struct EmplacementBoard {
    guns: BTreeMap<EntityId, Emplacement>,
    claims: BTreeMap<EntityId, GunClaim>,
    pub tuning: EmplacementTuning,
    pub stats: EmplacementStats,
}

impl EmplacementBoard {
    /// This tick's guns (replaces the list; claims on guns that are gone, unusable or taken by someone else go).
    pub fn set_guns(&mut self, guns: &[Emplacement]) {
        self.guns = guns.iter().map(|g| (g.entity, *g)).collect();
        let guns = &self.guns;
        self.claims.retain(|e, c| {
            guns.get(e)
                .is_some_and(|g| g.usable && g.occupant.is_none_or(|o| o == c.entity))
        });
    }

    /// The guns the host reported.
    pub fn guns(&self) -> impl Iterator<Item = &Emplacement> + '_ {
        self.guns.values()
    }

    /// The gun `agent` claimed.
    pub fn claim_of(&self, agent: AgentId) -> Option<EntityId> {
        self.claims
            .iter()
            .find(|(_, c)| c.agent == agent)
            .map(|(e, _)| *e)
    }

    /// Whether `vehicle` is one of the reported guns.
    pub fn is_gun(&self, vehicle: EntityId) -> bool {
        self.guns.contains_key(&vehicle)
    }

    /// Drops `agent`'s claim (it died, or left the gun).
    pub fn release(&mut self, agent: AgentId) {
        self.claims.retain(|_, c| c.agent != agent);
    }

    /// One bot's gun decision this tick (`None`: the gun board has nothing for it).
    pub fn step(&mut self, s: &GunSeeker, now_s: f32) -> Option<GunStep> {
        let t = self.tuning;
        let threat_near = |gun: Vec3| {
            s.threat
                .is_some_and(|p| p.distance(gun) <= t.threat_range_m)
        };
        // In a gun: man it while threats come, then leave.
        if let Some(v) = s.seated_in
            && let Some(g) = self.guns.get(&v).copied()
        {
            let c = self.claims.entry(v).or_insert(GunClaim {
                agent: s.agent,
                entity: s.entity,
                claimed_s: now_s,
                last_contact_s: now_s,
            });
            if c.agent != s.agent {
                return None;
            }
            if threat_near(g.position) {
                c.last_contact_s = now_s;
            }
            if now_s - c.last_contact_s > t.idle_release_s {
                self.claims.remove(&v);
                self.stats.leaves += 1;
                return Some(GunStep::Leave(v));
            }
            self.stats.manned_ticks += 1;
            return Some(GunStep::Man(v));
        }
        if s.seated_in.is_some() {
            self.release(s.agent);
            return None;
        }
        // A claim: reach and mount it, unless it took too long.
        if let Some(v) = self.claim_of(s.agent) {
            let (Some(g), Some(c)) = (self.guns.get(&v).copied(), self.claims.get(&v).copied())
            else {
                self.release(s.agent);
                return None;
            };
            if now_s - c.claimed_s > t.claim_ttl_s || !s.free {
                self.claims.remove(&v);
                self.stats.expired += 1;
                return None;
            }
            if s.pos.distance(g.position) <= t.mount_radius_m {
                self.stats.mounts_asked += 1;
                return Some(GunStep::Mount(v));
            }
            return Some(GunStep::Approach(g.position));
        }
        if !s.free {
            return None;
        }
        // A new claim: the nearest free friendly gun in reach that a threat or the objective makes worth it.
        let best = self
            .guns
            .values()
            .filter(|g| {
                g.usable
                    && g.occupant.is_none()
                    && g.faction.is_none_or(|f| f == s.faction)
                    && !self.claims.contains_key(&g.entity)
                    && s.pos.distance(g.position) <= t.man_radius_m
                    && (threat_near(g.position)
                        || s.objective
                            .is_some_and(|o| o.distance(g.position) <= t.objective_range_m))
            })
            .min_by(|a, b| {
                s.pos
                    .distance(a.position)
                    .total_cmp(&s.pos.distance(b.position))
                    .then_with(|| a.entity.cmp(&b.entity))
            })
            .copied()?;
        self.claims.insert(
            best.entity,
            GunClaim {
                agent: s.agent,
                entity: s.entity,
                claimed_s: now_s,
                last_contact_s: now_s,
            },
        );
        self.stats.claims += 1;
        if s.pos.distance(best.position) <= t.mount_radius_m {
            self.stats.mounts_asked += 1;
            Some(GunStep::Mount(best.entity))
        } else {
            Some(GunStep::Approach(best.position))
        }
    }
}

/// The longest a driver waits at a requester for it to get in, seconds.
pub const RIDE_WAIT_S: f32 = 8.0;
/// A driver this close to its requester (metres) stops and waits.
pub const RIDE_PICKUP_M: f32 = 25.0;

/// A driver's ride claim, as it stands this tick.
#[derive(Copy, Clone, PartialEq, Debug)]
pub enum RideDriverStep {
    /// Drive to the requester (the claim's goal).
    DriveTo(Vec3),
    /// Stopped at the requester, waiting for it to get in.
    Wait,
    /// The requester is in: the ride is done (request satisfied).
    Done,
    /// The requester did not get in within [`RIDE_WAIT_S`] (request released for another driver).
    GiveUp,
}

/// A driver's step on its ride claim: `waiting_since` is when it first stopped at the requester (kept by the
/// caller), `requester_in` whether the requester sits in the driver's vehicle.
pub fn ride_driver_step(
    driver_pos: Vec3,
    requester_pos: Vec3,
    requester_in: bool,
    waiting_since: Option<f32>,
    now_s: f32,
) -> RideDriverStep {
    if requester_in {
        return RideDriverStep::Done;
    }
    if let Some(t0) = waiting_since {
        if now_s - t0 > RIDE_WAIT_S {
            return RideDriverStep::GiveUp;
        }
        return RideDriverStep::Wait;
    }
    if driver_pos.distance(requester_pos) <= RIDE_PICKUP_M {
        RideDriverStep::Wait
    } else {
        RideDriverStep::DriveTo(requester_pos)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn gun(i: u32, x: f32, occupant: Option<u32>) -> Emplacement {
        Emplacement {
            entity: EntityId::new(0x1_0000 + i, 0),
            position: Vec3::new(x, 0.0, 0.0),
            faction: Some(FactionId(1)),
            occupant: occupant.map(|o| EntityId::new(o, 0)),
            usable: true,
        }
    }

    fn seeker(agent: u32, x: f32, threat: Option<f32>) -> GunSeeker {
        GunSeeker {
            agent: AgentId::new(agent, 0),
            entity: EntityId::new(agent, 0),
            faction: FactionId(1),
            pos: Vec3::new(x, 0.0, 0.0),
            seated_in: None,
            threat: threat.map(|t| Vec3::new(t, 0.0, 0.0)),
            objective: None,
            free: true,
        }
    }

    #[test]
    fn a_bot_with_a_threat_claims_the_nearest_free_gun_and_mounts_it_once_there() {
        let mut b = EmplacementBoard::default();
        b.set_guns(&[gun(1, 20.0, None), gun(2, 10.0, None)]);
        let s = seeker(1, 0.0, Some(80.0));
        assert_eq!(
            b.step(&s, 0.0),
            Some(GunStep::Approach(Vec3::new(10.0, 0.0, 0.0)))
        );
        assert_eq!(b.claim_of(s.agent), Some(EntityId::new(0x1_0002, 0)));
        let there = GunSeeker {
            pos: Vec3::new(9.0, 0.0, 0.0),
            ..s
        };
        assert_eq!(
            b.step(&there, 1.0),
            Some(GunStep::Mount(EntityId::new(0x1_0002, 0)))
        );
        // A second bot gets the other gun, not the claimed one.
        let s2 = seeker(2, 9.0, Some(80.0));
        assert_eq!(
            b.step(&s2, 1.0),
            Some(GunStep::Approach(Vec3::new(20.0, 0.0, 0.0)))
        );
    }

    #[test]
    fn no_threat_and_no_objective_near_means_no_gun() {
        let mut b = EmplacementBoard::default();
        b.set_guns(&[gun(1, 10.0, None)]);
        assert_eq!(b.step(&seeker(1, 0.0, None), 0.0), None);
        let with_obj = GunSeeker {
            objective: Some(Vec3::new(30.0, 0.0, 0.0)),
            ..seeker(1, 0.0, None)
        };
        assert!(matches!(b.step(&with_obj, 0.0), Some(GunStep::Approach(_))));
    }

    #[test]
    fn occupied_forbidden_and_enemy_guns_are_never_claimed() {
        let mut b = EmplacementBoard::default();
        let mut forbidden = gun(2, 5.0, None);
        forbidden.usable = false;
        let mut enemy = gun(3, 5.0, None);
        enemy.faction = Some(FactionId(2));
        b.set_guns(&[gun(1, 5.0, Some(7)), forbidden, enemy]);
        assert_eq!(b.step(&seeker(1, 0.0, Some(50.0)), 0.0), None);
    }

    #[test]
    fn a_gunner_mans_while_threats_come_and_leaves_after_the_idle_time() {
        let mut b = EmplacementBoard::default();
        b.set_guns(&[gun(1, 0.0, Some(1))]);
        let v = EntityId::new(0x1_0001, 0);
        let mut s = seeker(1, 0.0, Some(60.0));
        s.seated_in = Some(v);
        assert_eq!(b.step(&s, 0.0), Some(GunStep::Man(v)));
        s.threat = None;
        assert_eq!(b.step(&s, 15.0), Some(GunStep::Man(v)));
        assert_eq!(b.step(&s, 21.0), Some(GunStep::Leave(v)));
        assert_eq!(b.stats.leaves, 1);
    }

    #[test]
    fn a_claim_that_takes_too_long_or_that_someone_else_took_is_dropped() {
        let mut b = EmplacementBoard::default();
        b.set_guns(&[gun(1, 20.0, None)]);
        let s = seeker(1, 0.0, Some(50.0));
        assert!(b.step(&s, 0.0).is_some());
        assert_eq!(b.step(&s, 31.0), None);
        assert_eq!(b.stats.expired, 1);
        assert!(b.step(&s, 32.0).is_some());
        b.set_guns(&[gun(1, 20.0, Some(9))]);
        assert_eq!(b.claim_of(s.agent), None);
    }

    #[test]
    fn a_ride_driver_drives_to_the_requester_waits_and_gives_up_after_the_wait() {
        let d = Vec3::new(0.0, 0.0, 0.0);
        let far = Vec3::new(100.0, 0.0, 0.0);
        let near = Vec3::new(10.0, 0.0, 0.0);
        assert_eq!(
            ride_driver_step(d, far, false, None, 0.0),
            RideDriverStep::DriveTo(far)
        );
        assert_eq!(
            ride_driver_step(d, near, false, None, 0.0),
            RideDriverStep::Wait
        );
        assert_eq!(
            ride_driver_step(d, near, false, Some(0.0), 5.0),
            RideDriverStep::Wait
        );
        assert_eq!(
            ride_driver_step(d, near, false, Some(0.0), 9.0),
            RideDriverStep::GiveUp
        );
        assert_eq!(
            ride_driver_step(d, near, true, Some(0.0), 9.0),
            RideDriverStep::Done
        );
    }
}
