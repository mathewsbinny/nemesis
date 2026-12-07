//! The hunt planner (round BOT-12): the team plan of a mode without objectives (Squad Deathmatch).
//!
//! Each squad is sent either at a cluster of enemy contacts the team reported (the weakest or nearest one: a small
//! squad picks fights it can win and keeps out of third-party crossfire), or, with nothing reported, to sweep one of
//! the host's search points (places every player knows from the map: the squads' bases, the shared vehicle, the
//! middle), the one the team has not looked at for longest first. Nothing here reads a true enemy position: the
//! contacts are the team's own reports (behaviour rule 1), the search points are level data.
//!
//! Every order is an `Assault` on a synthetic zone id ([`HUNT_SEARCH_ZONE_BASE`] + point index,
//! [`HUNT_CONTACT_ZONE_BASE`] + the cluster's lowest entity index), so the game squads' hysteresis and commitment
//! work on it as on a flag.

use std::collections::BTreeMap;

use nemesis_proto::{FactionId, Vec3, ZoneId};

use crate::command::RulesOfEngagement;
use crate::commander::{ForceUnit, Posture, Tasking, TeamPlan, UnitTask, ZoneAssessment};
use crate::mode_profile::ModePhase;
use crate::perception::ContactRecord;

/// Zone ids of the search points: this base + the point's index.
pub const HUNT_SEARCH_ZONE_BASE: u32 = 900_000;
/// Zone ids of the contact clusters: this base + the cluster's lowest entity index.
pub const HUNT_CONTACT_ZONE_BASE: u32 = 1_000_000;

/// A place a squad may sweep when the team knows of no enemy (level data the host supplies).
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct SearchPoint {
    pub position: Vec3,
    /// How much a sweep there is worth (1: plain; the shared vehicle's spawn is worth more early on).
    pub weight: f32,
}

/// The hunt planner's settings (metres and seconds).
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct HuntConfig {
    /// Contacts within this distance of a squad are hunted (Normal phase).
    pub contact_radius_m: f32,
    /// Contacts within this distance of a cluster's first contact join it.
    pub cluster_m: f32,
    /// A cluster's cost grows by this many metres per soldier in it (prefer the weakest).
    pub size_cost_m: f32,
    /// A squad within this distance of a search point has swept it.
    pub visit_radius_m: f32,
    /// A search point not swept for this long is fully worth sweeping again.
    pub stale_s: f32,
    /// What a fully stale search point is worth, in metres of walking.
    pub stale_value_m: f32,
    /// What another squad of the team already heading to a search point costs, in metres.
    pub shared_cost_m: f32,
}

impl Default for HuntConfig {
    fn default() -> Self {
        Self {
            contact_radius_m: 300.0,
            cluster_m: 40.0,
            size_cost_m: 40.0,
            visit_radius_m: 25.0,
            stale_s: 120.0,
            stale_value_m: 250.0,
            shared_cost_m: 150.0,
        }
    }
}

/// Everything one hunt replan reads.
#[derive(Copy, Clone, Debug)]
pub struct HuntInput<'a> {
    pub faction: FactionId,
    /// The team's reported contacts (own-faction records are ignored).
    pub contacts: &'a [ContactRecord],
    pub units: &'a [ForceUnit],
    pub search: &'a [SearchPoint],
    /// When the team last swept each search point (clock seconds), by index.
    pub visits: &'a BTreeMap<usize, f32>,
    pub now_s: f32,
    pub phase: ModePhase,
}

/// A cluster of reported enemies.
#[derive(Copy, Clone, PartialEq, Debug)]
struct Cluster {
    id: u32,
    center: Vec3,
    strength: f32,
    count: usize,
}

fn flat(a: Vec3, b: Vec3) -> f32 {
    let dx = a.x - b.x;
    let dy = a.y - b.y;
    (dx * dx + dy * dy).sqrt()
}

fn clusters(faction: FactionId, contacts: &[ContactRecord], cluster_m: f32) -> Vec<Cluster> {
    let mut sorted: Vec<&ContactRecord> = contacts
        .iter()
        .filter(|c| c.faction != Some(faction))
        .collect();
    sorted.sort_by_key(|c| c.entity_id.index());
    let mut out: Vec<(Cluster, Vec3)> = Vec::new();
    for c in sorted {
        let conf = c.confidence.clamp(0.0, 1.0);
        match out
            .iter_mut()
            .find(|(_, first)| flat(*first, c.last_known_pos) <= cluster_m)
        {
            Some((cl, _)) => {
                let n = cl.count as f32;
                cl.center = (cl.center.scale(n) + c.last_known_pos).scale(1.0 / (n + 1.0));
                cl.count += 1;
                cl.strength += conf;
            }
            None => out.push((
                Cluster {
                    id: c.entity_id.index(),
                    center: c.last_known_pos,
                    strength: conf,
                    count: 1,
                },
                c.last_known_pos,
            )),
        }
    }
    out.into_iter().map(|(c, _)| c).collect()
}

/// Marks the search points each unit stands within `cfg.visit_radius_m` of as swept at `now_s`.
pub fn record_visits(
    visits: &mut BTreeMap<usize, f32>,
    search: &[SearchPoint],
    units: &[ForceUnit],
    now_s: f32,
    cfg: &HuntConfig,
) {
    for u in units {
        let Some(p) = u.position else { continue };
        for (i, s) in search.iter().enumerate() {
            if flat(p, s.position) <= cfg.visit_radius_m {
                visits.insert(i, now_s);
            }
        }
    }
}

/// The hunt plan: one task per unit (units in key order), every task an `Assault`.
pub fn plan_hunt(input: &HuntInput<'_>, cfg: &HuntConfig) -> TeamPlan {
    let mut plan = TeamPlan {
        faction: input.faction,
        posture: match input.phase {
            ModePhase::Normal => Posture::Normal,
            ModePhase::Pressed => Posture::Cautious,
            ModePhase::Leading => Posture::HoldLead,
            ModePhase::Desperate => Posture::AllIn,
        },
        ..TeamPlan::default()
    };
    let radius = match input.phase {
        ModePhase::Leading => cfg.contact_radius_m * 0.5,
        ModePhase::Desperate => cfg.contact_radius_m * 1.6,
        _ => cfg.contact_radius_m,
    };
    let (priority, risk) = match input.phase {
        ModePhase::Normal => (0.75, 0.45),
        ModePhase::Pressed => (0.7, 0.35),
        ModePhase::Leading => (0.65, 0.3),
        ModePhase::Desperate => (0.9, 0.7),
    };
    let found = clusters(input.faction, input.contacts, cfg.cluster_m);
    let mut units: Vec<&ForceUnit> = input.units.iter().collect();
    units.sort_by_key(|u| u.key);
    let mut taken: BTreeMap<usize, usize> = BTreeMap::new();
    for (n, u) in units.iter().enumerate() {
        // 1. A reported enemy cluster within reach: the cheapest (distance plus its strength).
        let hunt = u.position.and_then(|p| {
            found
                .iter()
                .map(|c| (c, flat(p, c.center)))
                .filter(|(_, d)| *d <= radius)
                .min_by(|a, b| {
                    (a.1 + cfg.size_cost_m * a.0.strength)
                        .total_cmp(&(b.1 + cfg.size_cost_m * b.0.strength))
                        .then_with(|| a.0.id.cmp(&b.0.id))
                })
                .map(|(c, _)| *c)
        });
        let (zone, position, score) = if let Some(c) = hunt {
            (
                ZoneId(HUNT_CONTACT_ZONE_BASE.saturating_add(c.id)),
                c.center,
                1.0,
            )
        } else if input.search.is_empty() {
            continue;
        } else {
            // 2. The stalest search point, less the walk and the points other squads already took.
            let pick = match u.position {
                Some(p) => input
                    .search
                    .iter()
                    .enumerate()
                    .map(|(i, s)| {
                        let age = input
                            .visits
                            .get(&i)
                            .map_or(cfg.stale_s, |t| (input.now_s - t).clamp(0.0, cfg.stale_s));
                        let walk = flat(p, s.position)
                            * if input.phase == ModePhase::Leading {
                                2.0
                            } else {
                                1.0
                            };
                        let shared = taken.get(&i).copied().unwrap_or(0) as f32 * cfg.shared_cost_m;
                        let value = cfg.stale_value_m * (age / cfg.stale_s.max(1e-3)) * s.weight
                            - walk
                            - shared;
                        (i, value)
                    })
                    .max_by(|a, b| a.1.total_cmp(&b.1).then_with(|| b.0.cmp(&a.0)))
                    .map_or(0, |(i, _)| i),
                None => n % input.search.len(),
            };
            *taken.entry(pick).or_default() += 1;
            let age = input.visits.get(&pick).map_or(1.0, |t| {
                ((input.now_s - t) / cfg.stale_s.max(1e-3)).clamp(0.0, 1.0)
            });
            (
                ZoneId(HUNT_SEARCH_ZONE_BASE + u32::try_from(pick).unwrap_or(0)),
                input.search[pick].position,
                0.4 + 0.4 * age,
            )
        };
        match plan.zones.iter_mut().find(|z| z.zone == zone) {
            Some(z) => z.committed += u.strength,
            None => plan.zones.push(ZoneAssessment {
                zone,
                score,
                enemy_estimate: hunt.map_or(0.0, |c| c.strength),
                need: 0.0,
                committed: u.strength,
                threatened: false,
            }),
        }
        plan.tasks.push(UnitTask {
            key: u.key,
            zone: Some(zone),
            position,
            tasking: Tasking::Assault,
            priority,
            acceptable_risk: risk,
            roe: RulesOfEngagement::WeaponsFree,
            urgent: false,
        });
    }
    plan.zones.sort_by(|a, b| {
        b.score
            .total_cmp(&a.score)
            .then_with(|| a.zone.cmp(&b.zone))
    });
    plan
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::perception::ContactSource;
    use nemesis_proto::{EntityId, Tick};

    fn unit(key: u32, x: f32, y: f32) -> ForceUnit {
        ForceUnit {
            key,
            position: Some(Vec3::new(x, y, 0.0)),
            strength: 4.0,
            full_strength: 4.0,
            contacts: 0,
            contact_centroid: None,
        }
    }

    fn contact(id: u32, team: u16, x: f32, y: f32) -> ContactRecord {
        ContactRecord {
            entity_id: EntityId::new(id, 0),
            faction: Some(FactionId(team)),
            last_known_pos: Vec3::new(x, y, 0.0),
            last_known_vel: Vec3::ZERO,
            last_sensed_tick: Tick(1),
            confidence: 1.0,
            currently_visible: false,
            source: ContactSource::Visual,
            threat_score: 0.5,
        }
    }

    fn points() -> Vec<SearchPoint> {
        [(0.0, 0.0), (200.0, 0.0), (0.0, 200.0), (200.0, 200.0)]
            .iter()
            .map(|&(x, y)| SearchPoint {
                position: Vec3::new(x, y, 0.0),
                weight: 1.0,
            })
            .collect()
    }

    #[test]
    fn with_nothing_reported_squads_sweep_the_stalest_points_apart() {
        let units = [unit(0, 10.0, 10.0), unit(1, 12.0, 8.0)];
        let search = points();
        let mut visits = BTreeMap::new();
        visits.insert(0usize, 95.0);
        let plan = plan_hunt(
            &HuntInput {
                faction: FactionId(1),
                contacts: &[],
                units: &units,
                search: &search,
                visits: &visits,
                now_s: 100.0,
                phase: ModePhase::Normal,
            },
            &HuntConfig::default(),
        );
        assert_eq!(plan.tasks.len(), 2);
        let zones: Vec<ZoneId> = plan.tasks.iter().filter_map(|t| t.zone).collect();
        assert!(
            !zones.contains(&ZoneId(HUNT_SEARCH_ZONE_BASE)),
            "just swept: {zones:?}"
        );
        assert_ne!(zones[0], zones[1], "two squads, two points");
        assert!(plan.tasks.iter().all(|t| t.tasking == Tasking::Assault));
    }

    #[test]
    fn reported_enemies_are_hunted_weakest_first_and_own_team_ignored() {
        let units = [unit(0, 0.0, 0.0)];
        // A lone enemy at 120 m and a three-strong cluster at 90 m; a teammate's record at 10 m.
        let contacts = [
            contact(5, 2, 120.0, 0.0),
            contact(7, 3, 0.0, 90.0),
            contact(8, 3, 5.0, 92.0),
            contact(9, 3, -4.0, 88.0),
            contact(3, 1, 10.0, 0.0),
        ];
        let plan = plan_hunt(
            &HuntInput {
                faction: FactionId(1),
                contacts: &contacts,
                units: &units,
                search: &points(),
                visits: &BTreeMap::new(),
                now_s: 0.0,
                phase: ModePhase::Normal,
            },
            &HuntConfig::default(),
        );
        assert_eq!(plan.tasks[0].zone, Some(ZoneId(HUNT_CONTACT_ZONE_BASE + 5)));
        assert!((plan.tasks[0].position.x - 120.0).abs() < 1e-3);
    }

    #[test]
    fn a_leading_squad_does_not_chase_far_and_visits_are_recorded() {
        let units = [unit(0, 0.0, 0.0)];
        let contacts = [contact(5, 2, 200.0, 0.0)];
        let input = HuntInput {
            faction: FactionId(1),
            contacts: &contacts,
            units: &units,
            search: &points(),
            visits: &BTreeMap::new(),
            now_s: 0.0,
            phase: ModePhase::Leading,
        };
        let plan = plan_hunt(&input, &HuntConfig::default());
        assert!(
            plan.tasks[0]
                .zone
                .is_some_and(|z| z.0 < HUNT_CONTACT_ZONE_BASE),
            "{plan:?}"
        );
        assert_eq!(plan.posture, Posture::HoldLead);
        let desperate = plan_hunt(
            &HuntInput {
                phase: ModePhase::Desperate,
                ..input
            },
            &HuntConfig::default(),
        );
        assert_eq!(
            desperate.tasks[0].zone,
            Some(ZoneId(HUNT_CONTACT_ZONE_BASE + 5))
        );
        let mut visits = BTreeMap::new();
        record_visits(&mut visits, &points(), &units, 42.0, &HuntConfig::default());
        assert_eq!(visits.get(&0), Some(&42.0));
        assert_eq!(visits.len(), 1);
    }
}
