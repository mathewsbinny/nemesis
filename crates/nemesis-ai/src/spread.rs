//! Anti-mobbing and the navigation cost overlay (round CW12; the design is causeway's docs/explanation/techniques.md
//! 3.10.1): bots must not mob together on one street.
//!
//! - **Objective slots** ([`ObjectiveSlots`]): each squad heading for an objective takes the next approach slot
//!   (direct, flank left, flank right, overwatch, then round again), dealt in the order squads first ask, so
//!   squads differ while the members of a squad stay together.
//! - **Lanes** ([`assign_lane`]): the slot picks one of the navigation world's baked lanes (3-4 distinct
//!   corridors from the spawn area to the objective): direct the cheapest, the flanks the leftmost and rightmost
//!   relative to the straight line, overwatch the direct lane but held short of the objective. Off-lane ground
//!   then costs more for that squad.
//! - **Crowding** ([`CrowdingMap`]): every plan stamps its foot route; ground on other squads' recent routes costs
//!   more for a while (exponential decay), so the next squad picks another street or doorway.
//! - **Jitter**: a small per-agent cost noise hashed from a seed drawn from the agent's deterministic RNG, so
//!   bots with the same start and goal still vary (replays stay exact).
//! - **Threats and death zones** ([`ThreatZone`], `TacticalMemory`): known threats price the ground (and the air)
//!   they cover per mode — a helicopter pays `heli` per mille per threat (1000 recommended, caller-set) — and the
//!   learned death zones add their penalty.
//!
//! [`TacticalOverlay`] composes all of these into a `nemesis_nav::CostOverlay`. Everything is deterministic:
//! `BTreeMap`s, integer cells, no clocks.

use nemesis_proto::fmath::DetMath;
use std::collections::BTreeMap;

use nemesis_nav::{CostOverlay, LegMode, NavLane};
use nemesis_proto::{Tick, Vec3};

use crate::learning::TacticalMemory;

/// An approach slot.
#[derive(Copy, Clone, Eq, PartialEq, Ord, PartialOrd, Hash, Debug)]
pub enum ApproachSlot {
    Direct,
    FlankLeft,
    FlankRight,
    Overwatch,
}

impl ApproachSlot {
    /// The slot dealt `n`-th (0-based) to squads heading for one objective.
    pub const fn nth(n: usize) -> Self {
        match n % 4 {
            0 => Self::Direct,
            1 => Self::FlankLeft,
            2 => Self::FlankRight,
            _ => Self::Overwatch,
        }
    }
}

/// Approach slots per objective, dealt in order of first request.
#[derive(Clone, Default, Debug)]
pub struct ObjectiveSlots {
    cell: f32,
    by_objective: BTreeMap<(i32, i32), Vec<u64>>,
}

impl ObjectiveSlots {
    /// Objectives closer than `cell` metres share slots.
    pub fn new(cell: f32) -> Self {
        Self {
            cell: cell.max(1.0),
            by_objective: BTreeMap::new(),
        }
    }

    /// The slot (and its deal index) of `owner` (a squad, or a lone agent) for `objective`.
    pub fn slot_for(&mut self, owner: u64, objective: Vec3) -> (ApproachSlot, usize) {
        let key = cell_of(objective, self.cell);
        let owners = self.by_objective.entry(key).or_default();
        let idx = match owners.iter().position(|&o| o == owner) {
            Some(i) => i,
            None => {
                owners.push(owner);
                owners.len() - 1
            }
        };
        (ApproachSlot::nth(idx), idx)
    }

    /// Owners assigned to `objective`, in deal order.
    pub fn owners(&self, objective: Vec3) -> &[u64] {
        self.by_objective
            .get(&cell_of(objective, self.cell))
            .map_or(&[], Vec::as_slice)
    }
}

fn cell_of(p: Vec3, cell: f32) -> (i32, i32) {
    ((p.x / cell).floor() as i32, (p.y / cell).floor() as i32)
}

/// A lane chosen for an approach slot: its points and where the squad stops on it.
#[derive(Clone, PartialEq, Debug)]
pub struct LaneChoice {
    pub lane_id: u32,
    pub points: Vec<Vec3>,
    /// The goal on this lane (the objective, or the overwatch hold point).
    pub goal: Vec3,
}

/// The lane for a slot among `lanes` (open lanes only; `None` when there are none): direct = cheapest,
/// flank left / right = the lanes with the largest mean offset to the left / right of the straight line from
/// `from` to `objective`, overwatch = the direct lane held at 70 % of its length. With two lanes the right flank
/// falls back to the other lane's neighbour, so two squads always differ when two lanes exist.
pub fn assign_lane(
    slot: ApproachSlot,
    deal: usize,
    lanes: &[NavLane],
    from: Vec3,
    objective: Vec3,
) -> Option<LaneChoice> {
    let open: Vec<&NavLane> = lanes
        .iter()
        .filter(|l| l.open && l.points.len() >= 2)
        .collect();
    if open.is_empty() {
        return None;
    }
    let axis = Vec3::new(objective.x - from.x, objective.y - from.y, 0.0).normalize_or_zero();
    let left = Vec3::new(-axis.y, axis.x, 0.0);
    // Mean signed lateral offset of each lane (positive = left of the axis).
    let mut sides: Vec<(i64, u8, usize)> = open
        .iter()
        .enumerate()
        .map(|(i, l)| {
            let n = l.points.len() as f32;
            let s: f32 = l.points.iter().map(|p| (*p - from).dot(left)).sum::<f32>() / n;
            ((s * 100.0) as i64, l.rank, i)
        })
        .collect();
    sides.sort_unstable();
    let direct = open
        .iter()
        .enumerate()
        .min_by_key(|(i, l)| (l.rank, *i))
        .map_or(0, |(i, _)| i);
    let pick = match slot {
        ApproachSlot::Direct | ApproachSlot::Overwatch => direct,
        ApproachSlot::FlankLeft => sides.last().map_or(direct, |s| s.2),
        ApproachSlot::FlankRight => sides.first().map_or(direct, |s| s.2),
    };
    // Rounds after the first deal spread over the lanes by deal index too.
    let pick = if deal >= 4 {
        (pick + deal / 4) % open.len()
    } else if open.len() == 2 && slot == ApproachSlot::FlankRight {
        1 - direct.min(1)
    } else {
        pick
    };
    let lane = open[pick];
    let goal = if slot == ApproachSlot::Overwatch {
        point_along(&lane.points, 0.7)
    } else {
        objective
    };
    Some(LaneChoice {
        lane_id: lane.id,
        points: lane.points.clone(),
        goal,
    })
}

/// The point at `frac` of a polyline's length.
pub fn point_along(points: &[Vec3], frac: f32) -> Vec3 {
    let total: f32 = points.windows(2).map(|w| w[0].distance(w[1])).sum();
    let mut left = total * frac.clamp(0.0, 1.0);
    for w in points.windows(2) {
        let l = w[0].distance(w[1]);
        if left <= l && l > 0.0 {
            return w[0] + (w[1] - w[0]).scale(left / l);
        }
        left -= l;
    }
    points.last().copied().unwrap_or(Vec3::ZERO)
}

/// Plan distance from `p` to a polyline.
pub fn distance_to_polyline(p: Vec3, points: &[Vec3]) -> f32 {
    let mut best = f32::MAX;
    for w in points.windows(2) {
        let (a, b) = (w[0], w[1]);
        let ab = Vec3::new(b.x - a.x, b.y - a.y, 0.0);
        let ap = Vec3::new(p.x - a.x, p.y - a.y, 0.0);
        let l2 = ab.length_sq();
        let t = if l2 > 1e-9 {
            (ap.dot(ab) / l2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let q = Vec3::new(a.x + ab.x * t, a.y + ab.y * t, 0.0);
        best = best.min(Vec3::new(p.x - q.x, p.y - q.y, 0.0).length());
    }
    if points.len() == 1 {
        best = Vec3::new(p.x - points[0].x, p.y - points[0].y, 0.0).length();
    }
    best
}

/// Stamps of one owner: plan cell -> (value, tick stamped).
type OwnerStamps = BTreeMap<(i32, i32), (f32, Tick)>;

/// Decaying route stamps per owner (squad or lone agent), on a plan grid.
#[derive(Clone, Debug)]
pub struct CrowdingMap {
    cell: f32,
    half_life_ticks: u32,
    stamps: BTreeMap<u64, OwnerStamps>,
}

impl CrowdingMap {
    pub fn new(cell: f32, half_life_ticks: u32) -> Self {
        Self {
            cell: cell.max(0.5),
            half_life_ticks: half_life_ticks.max(1),
            stamps: BTreeMap::new(),
        }
    }

    fn decayed(&self, v: f32, at: Tick, now: Tick) -> f32 {
        let age = now.0.saturating_sub(at.0) as f32;
        v * 0.5f32.det_powf(age / self.half_life_ticks as f32)
    }

    /// Stamps a route of `owner` (its points, densified to the cell size) with `weight`.
    pub fn stamp_route(&mut self, owner: u64, points: &[Vec3], weight: f32, now: Tick) {
        let mut cells: Vec<(i32, i32)> = Vec::new();
        for w in points.windows(2) {
            let l = w[0].distance(w[1]);
            let n = ((l / self.cell).ceil() as usize).max(1);
            for k in 0..=n {
                let p = w[0] + (w[1] - w[0]).scale(k as f32 / n as f32);
                cells.push(cell_of(p, self.cell));
            }
        }
        cells.sort_unstable();
        cells.dedup();
        let hl = self.half_life_ticks;
        let map = self.stamps.entry(owner).or_default();
        for c in cells {
            let e = map.entry(c).or_insert((0.0, now));
            let age = now.0.saturating_sub(e.1.0) as f32;
            e.0 = e.0 * 0.5f32.det_powf(age / hl as f32) + weight;
            e.1 = now;
        }
    }

    /// Crowding at `p` from every owner but `exclude`.
    pub fn value_at(&self, p: Vec3, now: Tick, exclude: Option<u64>) -> f32 {
        let c = cell_of(p, self.cell);
        let mut v = 0.0;
        for (owner, map) in &self.stamps {
            if Some(*owner) == exclude {
                continue;
            }
            if let Some(&(s, at)) = map.get(&c) {
                v += self.decayed(s, at, now);
            }
        }
        v
    }

    /// Drops stamps that decayed below `min`.
    pub fn prune(&mut self, now: Tick, min: f32) {
        let hl = self.half_life_ticks as f32;
        for map in self.stamps.values_mut() {
            map.retain(|_, (v, at)| {
                *v * 0.5f32.det_powf(now.0.saturating_sub(at.0) as f32 / hl) >= min
            });
        }
        self.stamps.retain(|_, m| !m.is_empty());
    }
}

/// A known threat as the overlay prices it.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct ThreatZone {
    pub pos: Vec3,
    /// Confidence / threat weight (0..1 scales the per-mode cost).
    pub weight: f32,
}

/// Caller-set weights of the overlay (per mille of the time spent at a point).
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct NavTuning {
    /// Per threat, per mode (`LegMode as usize`), at the threat; fades linearly to 0 at the mode's radius.
    /// Recommended: a helicopter 1000 per threat (caller-set; docs/03 3.8.1 CW9's danger term).
    pub threat_cost_pm: [u32; 7],
    /// Threat radius per mode, metres.
    pub threat_radius_m: [f32; 7],
    /// Per unit of learned death-zone penalty (`TacticalMemory::danger_penalty_at`), foot and ground modes.
    pub death_zone_pm: u32,
    /// Per crowding unit (one other squad's recent route), capped at 4 units.
    pub crowd_pm: u32,
    /// Off the assigned lane (beyond `lane_width_m`), full at twice the width.
    pub off_lane_pm: u32,
    pub lane_width_m: f32,
    /// Jitter amplitude (0..this per jitter cell).
    pub jitter_pm: u32,
    pub jitter_cell_m: f32,
    /// Crowding grid and half-life.
    pub crowd_cell_m: f32,
    pub crowd_half_life_ticks: u32,
}

impl Default for NavTuning {
    fn default() -> Self {
        Self {
            // foot, swim, parachute, ground, boat, heli, plane
            threat_cost_pm: [600, 600, 800, 400, 400, 1000, 500],
            threat_radius_m: [40.0, 40.0, 80.0, 60.0, 60.0, 150.0, 200.0],
            death_zone_pm: 60,
            crowd_pm: 250,
            off_lane_pm: 1500,
            lane_width_m: 6.0,
            jitter_pm: 120,
            jitter_cell_m: 8.0,
            crowd_cell_m: 4.0,
            crowd_half_life_ticks: 900,
        }
    }
}

/// The composed overlay for one agent's plan.
#[derive(Clone, Copy, Debug)]
pub struct TacticalOverlay<'a> {
    pub tuning: &'a NavTuning,
    pub now: Tick,
    pub lane: Option<&'a [Vec3]>,
    pub crowd: Option<(&'a CrowdingMap, Option<u64>)>,
    pub threats: &'a [ThreatZone],
    pub memory: Option<&'a TacticalMemory>,
    /// 0 = no jitter.
    pub jitter_seed: u64,
}

fn mix(mut x: u64) -> u64 {
    // SplitMix64 finaliser.
    x = x.wrapping_add(0x9E37_79B9_7F4A_7C15);
    x = (x ^ (x >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    x ^ (x >> 31)
}

impl CostOverlay for TacticalOverlay<'_> {
    fn cost_per_mille(&self, mode: LegMode, p: Vec3) -> u32 {
        let t = self.tuning;
        let m = mode as usize;
        let mut c = 0u64;
        for th in self.threats {
            let r = t.threat_radius_m[m];
            let d = if matches!(mode, LegMode::Heli | LegMode::Plane | LegMode::Parachute) {
                th.pos.distance(p)
            } else {
                Vec3::new(th.pos.x - p.x, th.pos.y - p.y, 0.0).length()
            };
            if d < r {
                let k = (1.0 - d / r) * th.weight.clamp(0.0, 1.0);
                c += (t.threat_cost_pm[m] as f32 * k) as u64;
            }
        }
        let ground = matches!(mode, LegMode::Foot | LegMode::Ground);
        if ground && let Some(mem) = self.memory {
            c += (mem.danger_penalty_at(p) * t.death_zone_pm as f32) as u64;
        }
        if mode == LegMode::Foot {
            if let Some((map, exclude)) = self.crowd {
                c += (map.value_at(p, self.now, exclude).min(4.0) * t.crowd_pm as f32) as u64;
            }
            if let Some(lane) = self.lane {
                let d = distance_to_polyline(p, lane);
                if d > t.lane_width_m {
                    let k = ((d - t.lane_width_m) / t.lane_width_m.max(0.1)).min(1.0);
                    c += (t.off_lane_pm as f32 * k) as u64;
                }
            }
            if self.jitter_seed != 0 && t.jitter_pm > 0 {
                let (cx, cy) = cell_of(p, t.jitter_cell_m.max(1.0));
                let h = mix(self.jitter_seed ^ mix(((cx as u32 as u64) << 32) | cy as u32 as u64));
                c += h % (u64::from(t.jitter_pm) + 1);
            }
        }
        c.min(u64::from(u32::MAX / 2)) as u32
    }
}

/// Route overlap of two polylines: the share of `a`'s length (sampled every `step` metres) within `width`
/// metres (plan) of `b`. Used to measure lane spread.
pub fn route_overlap(a: &[Vec3], b: &[Vec3], width: f32, step: f32) -> f32 {
    let mut n = 0u32;
    let mut near = 0u32;
    for w in a.windows(2) {
        let l = w[0].distance(w[1]);
        let k = ((l / step.max(0.1)).ceil() as usize).max(1);
        for i in 0..k {
            let p = w[0] + (w[1] - w[0]).scale(i as f32 / k as f32);
            n += 1;
            if distance_to_polyline(p, b) <= width {
                near += 1;
            }
        }
    }
    if n == 0 { 0.0 } else { near as f32 / n as f32 }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn lane(id: u32, rank: u8, y: f32) -> NavLane {
        NavLane {
            id,
            rank,
            points: vec![
                Vec3::new(0.0, 40.0, 0.0),
                Vec3::new(100.0, y, 0.0),
                Vec3::new(200.0, 40.0, 0.0),
            ],
            length: 200.0,
            overlap_pm: 0,
            open: true,
        }
    }

    #[test]
    fn slots_are_dealt_in_order_and_lanes_differ() {
        let mut s = ObjectiveSlots::new(10.0);
        let obj = Vec3::new(200.0, 40.0, 0.0);
        assert_eq!(s.slot_for(7, obj), (ApproachSlot::Direct, 0));
        assert_eq!(s.slot_for(3, obj), (ApproachSlot::FlankLeft, 1));
        assert_eq!(s.slot_for(7, obj), (ApproachSlot::Direct, 0));
        assert_eq!(s.slot_for(9, obj), (ApproachSlot::FlankRight, 2));
        assert_eq!(s.owners(obj), &[7, 3, 9]);
        let lanes = [lane(0, 0, 40.0), lane(1, 1, 70.0), lane(2, 2, 10.0)];
        let from = Vec3::new(0.0, 40.0, 0.0);
        let pick = |slot, deal| assign_lane(slot, deal, &lanes, from, obj).map(|c| c.lane_id);
        assert_eq!(pick(ApproachSlot::Direct, 0), Some(0));
        assert_eq!(pick(ApproachSlot::FlankLeft, 1), Some(1));
        assert_eq!(pick(ApproachSlot::FlankRight, 2), Some(2));
        let ow = assign_lane(ApproachSlot::Overwatch, 3, &lanes, from, obj);
        assert!(ow.is_some_and(|c| c.lane_id == 0 && c.goal.x < 150.0));
        // Two lanes: direct and the right flank still differ.
        let two = [lane(0, 0, 40.0), lane(1, 1, 70.0)];
        let a = assign_lane(ApproachSlot::Direct, 0, &two, from, obj).map(|c| c.lane_id);
        let b = assign_lane(ApproachSlot::FlankRight, 2, &two, from, obj).map(|c| c.lane_id);
        assert_ne!(a, b);
    }

    #[test]
    fn crowding_decays_and_excludes_its_owner() {
        let mut m = CrowdingMap::new(4.0, 100);
        let route = [Vec3::new(0.0, 0.0, 0.0), Vec3::new(20.0, 0.0, 0.0)];
        m.stamp_route(1, &route, 1.0, Tick(0));
        let p = Vec3::new(10.0, 1.0, 0.0);
        assert!((m.value_at(p, Tick(0), None) - 1.0).abs() < 1e-6);
        assert!((m.value_at(p, Tick(100), None) - 0.5).abs() < 1e-4);
        assert_eq!(m.value_at(p, Tick(0), Some(1)), 0.0);
        assert_eq!(m.value_at(Vec3::new(10.0, 30.0, 0.0), Tick(0), None), 0.0);
        m.prune(Tick(2000), 0.01);
        assert_eq!(m.value_at(p, Tick(2000), None), 0.0);
    }

    #[test]
    fn overlay_prices_threats_lanes_crowds_and_jitter_deterministically() {
        let tuning = NavTuning::default();
        let threats = [ThreatZone {
            pos: Vec3::new(0.0, 0.0, 50.0),
            weight: 1.0,
        }];
        let lane_pts = [Vec3::new(0.0, 0.0, 0.0), Vec3::new(100.0, 0.0, 0.0)];
        let o = TacticalOverlay {
            tuning: &tuning,
            now: Tick(0),
            lane: Some(&lane_pts),
            crowd: None,
            threats: &threats,
            memory: None,
            jitter_seed: 42,
        };
        // A helicopter at the threat pays the full 1000.
        assert_eq!(
            o.cost_per_mille(LegMode::Heli, Vec3::new(0.0, 0.0, 50.0)),
            1000
        );
        // Far from it, nothing.
        assert_eq!(
            o.cost_per_mille(LegMode::Heli, Vec3::new(500.0, 0.0, 50.0)),
            0
        );
        // On foot: off the lane costs more than on it.
        let on = o.cost_per_mille(LegMode::Foot, Vec3::new(60.0, 1.0, 0.0));
        let off = o.cost_per_mille(LegMode::Foot, Vec3::new(60.0, 30.0, 0.0));
        assert!(off >= on + 1000, "on {on} off {off}");
        // Jitter is a pure function of seed and cell.
        let j1 = o.cost_per_mille(LegMode::Foot, Vec3::new(61.0, 2.0, 0.0));
        assert_eq!(
            j1,
            o.cost_per_mille(LegMode::Foot, Vec3::new(61.0, 2.0, 0.0))
        );
        assert!(j1 <= tuning.jitter_pm);
    }

    #[test]
    fn overlap_measures_shared_routes() {
        let a = [Vec3::new(0.0, 0.0, 0.0), Vec3::new(100.0, 0.0, 0.0)];
        let b = [Vec3::new(0.0, 1.0, 0.0), Vec3::new(100.0, 1.0, 0.0)];
        let c = [Vec3::new(0.0, 50.0, 0.0), Vec3::new(100.0, 50.0, 0.0)];
        assert!(route_overlap(&a, &b, 3.0, 1.0) > 0.99);
        assert!(route_overlap(&a, &c, 3.0, 1.0) < 0.01);
    }
}
