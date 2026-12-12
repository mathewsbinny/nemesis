//! Overwatch for armed vehicles (round BOT-45b): a crew whose seat has a gun keeps its vehicle (the leg executor's
//! `keep_seat`), and a driver parked with nothing in sight moves to a vantage point instead of sitting there.
//!
//! MP_005 live (BOT-45 pass 1): a tank drove onto its flag among buildings and stood there for 27 minutes; its crew
//! saw a target in 1% of their samples. A player in that seat moves to where he can see the approaches.
//!
//! The choice uses only what a player could know: the navigation world's level data (vantage points, ground
//! the vehicle can reach, sight lines over the level's geometry, exposure) and the agent's own objective. It never
//! reads where an enemy is. Candidates:
//! - the navigation world's machine-gun vantage points near the objective, moved onto the vehicle's ground;
//! - points on two rings around the objective, moved onto the vehicle's ground.
//!
//! Each scores by how much of the objective and its surroundings it overlooks (sight lines from the gun's height),
//! less its exposure and its distance from the vehicle. Points tried lately are skipped, so a crew that keeps
//! seeing nothing works its way round the objective.
//!
//! Deterministic: candidates are ordered by (score, index).

use nemesis_nav::{NavPerch, NavWorld, PerchQuery, PerchRole};
use nemesis_proto::fmath::DetMath;
use nemesis_proto::{FactionId, LocomotionDomain, Tick, Vec3};

/// Overwatch tuning.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct OverwatchTuning {
    /// A stopped driver with nothing in sight this long moves on, seconds.
    pub idle_s: f32,
    /// Below this speed the vehicle counts as stopped, m/s.
    pub stopped_speed: f32,
    /// A new vantage is at least this far from the vehicle, metres (plan distance).
    pub min_move_m: f32,
    /// Rings around the objective, metres.
    pub rings_m: [f32; 2],
    /// Points per ring.
    pub ring_dirs: u32,
    /// Vantage points within this distance of the objective are considered, metres.
    pub perch_radius: f32,
    /// A candidate is moved onto the vehicle's ground from at most this far, metres.
    pub snap_m: f32,
    /// The gun's height over the ground for sight lines, metres.
    pub eye_m: f32,
    /// Points tried lately (skipped within `tried_m`).
    pub remember: usize,
    /// See `remember`, metres.
    pub tried_m: f32,
    /// Score per metre of distance from the vehicle.
    pub distance_penalty: f32,
    /// Score per unit of exposure (0..1).
    pub exposure_penalty: f32,
}

impl Default for OverwatchTuning {
    fn default() -> Self {
        Self {
            idle_s: 45.0,
            stopped_speed: 1.0,
            min_move_m: 25.0,
            rings_m: [35.0, 70.0],
            ring_dirs: 8,
            perch_radius: 120.0,
            snap_m: 12.0,
            eye_m: 2.5,
            remember: 4,
            tried_m: 15.0,
            distance_penalty: 0.02,
            exposure_penalty: 1.5,
        }
    }
}

/// One driver's overwatch state.
#[derive(Clone, Debug, Default)]
pub struct Overwatch {
    /// Stopped with nothing in sight since.
    idle_since: Option<Tick>,
    /// The vantage it drives to or holds.
    vantage: Option<Vec3>,
    /// Vantages it used lately (newest last).
    tried: Vec<Vec3>,
    /// Vantages chosen.
    pub moves: u32,
    /// Why the last tick did not move it on, for telemetry (round BOT-MODES-2): `unarmed`, `not_driver`,
    /// `no_ground`, `no_nav`, `seat_command`, `threat`, `moving`, `waiting`, `no_vantage`, or `vantage` once it
    /// chose one.
    pub why: &'static str,
}

/// What the overwatch sees this tick.
#[derive(Copy, Clone, Debug)]
pub struct OverwatchView {
    pub now: Tick,
    pub dt_s: f32,
    pub pos: Vec3,
    pub speed: f32,
    /// An enemy is in sight.
    pub threat_visible: bool,
    /// The agent's objective (the flag it holds or attacks).
    pub objective: Option<Vec3>,
    /// The vehicle's ground.
    pub domain: LocomotionDomain,
    pub faction: FactionId,
}

fn flat(a: Vec3, b: Vec3) -> f32 {
    Vec3::new(a.x - b.x, a.y - b.y, 0.0).length()
}

impl Overwatch {
    /// The vantage being held or driven to.
    pub const fn vantage(&self) -> Option<Vec3> {
        self.vantage
    }

    /// Forgets the vantage (the agent left the seat).
    pub fn reset(&mut self) {
        self.idle_since = None;
        self.vantage = None;
    }

    /// One tick for an armed driver: the goal to drive to, if the overwatch has one (else the decision layer's).
    pub fn step(
        &mut self,
        nw: &dyn NavWorld,
        v: &OverwatchView,
        t: &OverwatchTuning,
    ) -> Option<Vec3> {
        if v.threat_visible || v.speed > t.stopped_speed {
            self.why = if v.threat_visible { "threat" } else { "moving" };
            self.idle_since = None;
            return self.vantage;
        }
        let since = *self.idle_since.get_or_insert(v.now);
        let idle_ticks = (t.idle_s / v.dt_s.max(1e-3)).round() as u64;
        if v.now.0 < since.0 + idle_ticks {
            self.why = "waiting";
            return self.vantage;
        }
        self.idle_since = None;
        if let Some(p) = self.vantage {
            self.tried.push(p);
        } else {
            // The first move: where it parked is tried too.
            self.tried.push(v.pos);
        }
        let excess = self.tried.len().saturating_sub(t.remember);
        self.tried.drain(..excess);
        if let Some(p) = self.choose(nw, v, t) {
            self.vantage = Some(p);
            self.moves += 1;
            self.why = "vantage";
        } else {
            self.why = "no_vantage";
        }
        self.vantage
    }

    /// The best vantage around the objective (or around the vehicle without one).
    pub fn choose(
        &self,
        nw: &dyn NavWorld,
        v: &OverwatchView,
        t: &OverwatchTuning,
    ) -> Option<Vec3> {
        let center = v.objective.unwrap_or(v.pos);
        let mut cands: Vec<(Vec3, f32)> = Vec::new();
        if nw.capabilities().perches {
            let mut perches: Vec<NavPerch> = Vec::new();
            nw.perches(
                &PerchQuery {
                    center: Some(center),
                    radius: t.perch_radius,
                    role: PerchRole::MachineGun,
                    faction: v.faction,
                    front: v.objective.map(|o| (o, 1000)).into_iter().collect(),
                },
                &mut perches,
            );
            for p in perches.iter().take(16) {
                cands.push((p.pos, p.score as f32 / 1000.0));
            }
        }
        for (ri, &r) in t.rings_m.iter().enumerate() {
            for k in 0..t.ring_dirs.max(1) {
                // The outer ring is turned half a step so its points fall between the inner ring's.
                let a = (k as f32 + 0.5 * ri as f32) * std::f32::consts::TAU
                    / t.ring_dirs.max(1) as f32;
                cands.push((
                    Vec3::new(
                        center.x + r * a.det_cos(),
                        center.y + r * a.det_sin(),
                        center.z,
                    ),
                    0.0,
                ));
            }
        }
        // What a vantage should overlook: the objective and a ring of points around it.
        let mut watch = vec![center];
        for k in 0..8 {
            let a = k as f32 * std::f32::consts::TAU / 8.0;
            watch.push(Vec3::new(
                center.x + 25.0 * a.det_cos(),
                center.y + 25.0 * a.det_sin(),
                center.z,
            ));
        }
        let mut best: Option<(f32, usize, Vec3)> = None;
        for (i, &(c, bonus)) in cands.iter().enumerate() {
            let Some(g) = nw.nearest(c, v.domain, t.snap_m) else {
                continue;
            };
            if flat(g, v.pos) < t.min_move_m || self.tried.iter().any(|p| flat(*p, g) < t.tried_m) {
                continue;
            }
            let eye = g + Vec3::new(0.0, 0.0, t.eye_m);
            let seen = watch
                .iter()
                .filter(|w| nw.visible(eye, **w + Vec3::new(0.0, 0.0, 1.0)) != Some(false))
                .count() as f32;
            let exposure = nw.exposure(g).unwrap_or(0.0);
            let score =
                seen + bonus - t.exposure_penalty * exposure - t.distance_penalty * flat(g, v.pos);
            if best.is_none_or(|(s, _, _)| score > s) {
                best = Some((score, i, g));
            }
        }
        best.map(|b| b.2)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use nemesis_nav::{CostOverlay, NavCaps, NavPath};

    /// Flat open ground with a wall along x = 20 that blocks sight lines crossing it.
    #[derive(Debug)]
    struct Field;

    impl NavWorld for Field {
        fn is_traversable(&self, _p: Vec3, _d: LocomotionDomain) -> bool {
            true
        }
        fn find_path(
            &self,
            _s: Vec3,
            _g: Vec3,
            _d: LocomotionDomain,
            _c: &dyn CostOverlay,
        ) -> Option<NavPath> {
            None
        }
        fn capabilities(&self) -> NavCaps {
            NavCaps {
                visibility: true,
                ..NavCaps::default()
            }
        }
        fn nearest(&self, p: Vec3, _d: LocomotionDomain, _m: f32) -> Option<Vec3> {
            // The ground ends at y = -50: points beyond it are not drivable.
            (p.y > -50.0).then_some(Vec3::new(p.x, p.y, 0.0))
        }
        fn visible(&self, a: Vec3, b: Vec3) -> Option<bool> {
            Some((a.x - 20.0) * (b.x - 20.0) >= 0.0)
        }
    }

    fn view(now: u64, pos: Vec3, threat: bool) -> OverwatchView {
        OverwatchView {
            now: Tick(now),
            dt_s: 1.0 / 30.0,
            pos,
            speed: 0.0,
            threat_visible: threat,
            objective: Some(Vec3::ZERO),
            domain: LocomotionDomain::Tracked,
            faction: FactionId(1),
        }
    }

    #[test]
    fn a_parked_crew_that_sees_nothing_moves_to_a_vantage_over_its_objective() {
        let t = OverwatchTuning::default();
        let mut o = Overwatch::default();
        // Parked behind the wall (x = 30), its objective at the origin out of sight.
        let parked = Vec3::new(30.0, 0.0, 0.0);
        let idle = (t.idle_s * 30.0) as u64;
        assert_eq!(o.step(&Field, &view(1, parked, false), &t), None);
        assert_eq!(
            o.step(&Field, &view(idle - 5, parked, false), &t),
            None,
            "not idle long enough"
        );
        let Some(v) = o.step(&Field, &view(idle + 2, parked, false), &t) else {
            panic!("no vantage");
        };
        assert!(v.x < 20.0, "on the objective's side of the wall: {v:?}");
        assert!(v.y > -50.0, "on drivable ground: {v:?}");
        assert!(flat(v, parked) >= t.min_move_m);
        assert_eq!(o.moves, 1);
        // It keeps that goal; a target in sight resets the idle clock.
        assert_eq!(o.step(&Field, &view(idle + 3, v, true), &t), Some(v));
        assert_eq!(o.step(&Field, &view(2 * idle, v, false), &t), Some(v));
        // Idle there for a while again: the next one is elsewhere.
        let Some(w) = o.step(&Field, &view(3 * idle + 10, v, false), &t) else {
            panic!("no next vantage");
        };
        assert!(flat(w, v) >= t.tried_m, "{w:?} vs {v:?}");
        assert_eq!(o.moves, 2);
    }

    #[test]
    fn a_crew_in_a_fight_or_on_the_move_stays_on_its_plan() {
        let t = OverwatchTuning::default();
        let mut o = Overwatch::default();
        let p = Vec3::new(30.0, 0.0, 0.0);
        for k in 0..(4 * 30 * 60) {
            let mut v = view(k, p, k % 600 < 300);
            v.speed = if k % 1000 < 10 { 5.0 } else { 0.0 };
            assert_eq!(o.step(&Field, &v, &t), None, "tick {k}");
        }
    }
}
