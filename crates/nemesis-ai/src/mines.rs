//! Engineers lay AT mines on the routes enemy vehicles use (round BOT-TARGET-DOMAIN-2).
//!
//! DICE's AI never lays a mine: the AT mine's `AIData` is DICE's all-zero `WeaponData` (`951DAC94`), so where a bot
//! lays one is ours. What a mine is, is DICE's ([`crate::target_domain::AT_MINE`]): it goes off under a vehicle that
//! passes within 0.5 m at 5 m/s or more (`VehicleDetonationRadius`, `MinSpeedForMineActivation`), its blast reaches
//! 8 m (`BlastRadius`, so a second mine within it goes up with the first), a soldier has 6 down at once
//! (`MaxCount`) and throws each forward at 5 m/s (`InitialSpeed`) after a 0.5 s draw (`DeployTime`).
//!
//! So a team remembers where it **saw** enemy vehicles driving at mine speed or faster ([`RouteMemory`]: never
//! omniscient, only its soldiers' sightings), and an engineer with mines and nothing in sight walks to the most used
//! of those places near him that his team has not mined, and lays a stack across the track ([`MineLayer`]).

use std::collections::BTreeMap;

use nemesis_proto::{EntityId, Vec3};

use crate::target_domain::AT_MINE;

/// The route memory's cell, metres (ours).
pub const ROUTE_CELL_M: f32 = 6.0;
/// A cell is a route after this many sightings (ours): one pass is chance, two is a road.
pub const ROUTE_MIN_SIGHTINGS: u32 = 2;
/// One vehicle counts once per cell within this many seconds (ours: a tank crossing a cell is one pass).
pub const ROUTE_PASS_S: f32 = 10.0;
/// Sightings older than this are forgotten, seconds (ours).
pub const ROUTE_FORGET_S: f32 = 300.0;
/// An engineer looks for a route this far from himself at most, metres (ours).
pub const MINE_SEEK_M: f32 = 80.0;
/// Mines laid on one spot (ours, at most the kit's): a stack across the track.
pub const MINES_PER_SPOT: u32 = 3;
/// Across-track offsets of a spot's mines, metres (ours: the centre and both tracks of a 3.6 m wide tank).
pub const MINE_OFFSETS_M: [f32; 3] = [0.0, 1.5, -1.5];
/// A team's mined spot is remembered this long, seconds (ours); a new spot keeps DICE's blast radius from it.
pub const MINED_SPOT_MEMORY_S: f32 = 180.0;
/// An engineer gives a spot up after this long without laying a mine on it, seconds (ours).
pub const MINE_GIVE_UP_S: f32 = 40.0;
/// He throws from this far short of the mine's place, metres: 5 m/s forward from the hand of a crouched soldier
/// lands about 2 m out.
pub const MINE_THROW_M: f32 = 2.0;
/// Close enough to the throwing point, metres (ours).
pub const MINE_ARRIVE_M: f32 = 1.2;

#[derive(Clone, Debug, Default, PartialEq)]
struct RouteCell {
    count: u32,
    /// Sum of the sighted positions (their mean is the track).
    sum: Vec3,
    /// Sum of the sighted directions of travel.
    dir: Vec3,
    last_s: f32,
    last_entity: Option<EntityId>,
}

/// Where one team saw enemy vehicles driving fast enough to set a mine off.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct RouteMemory {
    cells: BTreeMap<(i32, i32), RouteCell>,
    /// Spots the team mined, and when (clock seconds).
    mined: Vec<(Vec3, f32)>,
}

/// One route place to mine.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct RouteSpot {
    /// The mean sighted position: the track.
    pub pos: Vec3,
    /// The flat direction of travel (unit; zero when unknown).
    pub dir: Vec3,
    pub sightings: u32,
}

fn cell_of(p: Vec3) -> (i32, i32) {
    (
        (p.x / ROUTE_CELL_M).floor() as i32,
        (p.y / ROUTE_CELL_M).floor() as i32,
    )
}

impl RouteMemory {
    /// A sighting of an enemy ground vehicle at `pos` moving at `vel` (clock `now_s`). Slower than DICE's
    /// `MinSpeedForMineActivation` it is no mine traffic and is not kept.
    pub fn observe(&mut self, entity: EntityId, pos: Vec3, vel: Vec3, now_s: f32) {
        let flat = Vec3::new(vel.x, vel.y, 0.0);
        if flat.length() < AT_MINE.activation_speed_mps {
            return;
        }
        let c = self.cells.entry(cell_of(pos)).or_default();
        if c.last_entity == Some(entity) && now_s - c.last_s < ROUTE_PASS_S && now_s >= c.last_s {
            c.last_s = now_s;
            return;
        }
        c.count += 1;
        c.sum = c.sum + pos;
        c.dir = c.dir + flat.normalize_or_zero();
        c.last_s = now_s;
        c.last_entity = Some(entity);
    }

    /// The team laid mines at `pos`.
    pub fn note_mined(&mut self, pos: Vec3, now_s: f32) {
        self.mined.push((pos, now_s));
    }

    /// Forgets old sightings and old mined spots.
    pub fn expire(&mut self, now_s: f32) {
        self.cells.retain(|_, c| now_s - c.last_s <= ROUTE_FORGET_S);
        self.mined.retain(|(_, t)| now_s - t <= MINED_SPOT_MEMORY_S);
    }

    /// Whether the team has mined within DICE's blast radius of `pos`.
    #[must_use]
    pub fn mined_near(&self, pos: Vec3) -> bool {
        self.mined
            .iter()
            .any(|(p, _)| flat_dist(*p, pos) <= AT_MINE.blast_radius_m)
    }

    /// The route spot an engineer at `from` should mine: the most used cell within [`MINE_SEEK_M`] (nearer first on
    /// a tie of use per distance), seen at least [`ROUTE_MIN_SIGHTINGS`] times, not mined nor `taken` (another
    /// engineer's), and `reachable`.
    pub fn best_spot(
        &self,
        from: Vec3,
        taken: &[Vec3],
        reachable: impl Fn(Vec3) -> bool,
    ) -> Option<RouteSpot> {
        let mut best: Option<(f32, RouteSpot)> = None;
        for c in self.cells.values() {
            if c.count < ROUTE_MIN_SIGHTINGS {
                continue;
            }
            let pos = c.sum.scale(1.0 / c.count as f32);
            let d = flat_dist(from, pos);
            if d > MINE_SEEK_M
                || self.mined_near(pos)
                || taken
                    .iter()
                    .any(|t| flat_dist(*t, pos) <= AT_MINE.blast_radius_m)
                || !reachable(pos)
            {
                continue;
            }
            let score = c.count as f32 / (1.0 + d / 20.0);
            if best.is_none_or(|b| score > b.0) {
                best = Some((
                    score,
                    RouteSpot {
                        pos,
                        dir: Vec3::new(c.dir.x, c.dir.y, 0.0).normalize_or_zero(),
                        sightings: c.count,
                    },
                ));
            }
        }
        best.map(|b| b.1)
    }

    /// Cells seen as routes (tests, telemetry).
    #[must_use]
    pub fn route_cells(&self) -> usize {
        self.cells
            .values()
            .filter(|c| c.count >= ROUTE_MIN_SIGHTINGS)
            .count()
    }
}

fn flat_dist(a: Vec3, b: Vec3) -> f32 {
    Vec3::new(a.x - b.x, a.y - b.y, 0.0).length()
}

/// What an engineer laying mines does this tick.
#[derive(Copy, Clone, Debug, PartialEq)]
pub enum MineStep {
    /// Walk to the throwing point.
    Approach(Vec3),
    /// At the throwing point: mines in hand, face `at` (the mine's place), throw when `throw` is set.
    Lay { at: Vec3, throw: bool },
}

/// One engineer's mine laying.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MineLayer {
    spot: Option<RouteSpot>,
    since_s: f32,
    /// Mines laid on the current spot.
    on_spot: u32,
    /// Mines this soldier has down (DICE's `MaxCount` caps it); reset when he dies.
    pub down: u32,
    /// The mine was asked for in hand since (clock seconds).
    drawn_s: Option<f32>,
    next_throw_s: f32,
    /// Mines laid in all (telemetry).
    pub laid: u32,
}

/// What the engineer knows this tick.
#[derive(Copy, Clone, Debug)]
pub struct MineView {
    pub now_s: f32,
    pub pos: Vec3,
    /// Mines left in the kit (the host's reading).
    pub mines_left: u32,
    /// Free to lay: on foot, nothing in sight, no support task or objective use, not badly hurt.
    pub free: bool,
}

impl MineLayer {
    /// The spot being mined.
    #[must_use]
    pub fn spot(&self) -> Option<RouteSpot> {
        self.spot
    }

    /// The soldier died: his mines in the game are his no more for `MaxCount`, and his plan ends.
    pub fn reset_life(&mut self) {
        self.spot = None;
        self.on_spot = 0;
        self.down = 0;
        self.drawn_s = None;
    }

    fn drop_spot(&mut self) {
        self.spot = None;
        self.on_spot = 0;
        self.drawn_s = None;
    }

    /// One tick. `pick` chooses a new spot when there is none. Returns the step and, when a mine is thrown, the
    /// spot it went on (for the team's memory).
    pub fn step(
        &mut self,
        v: &MineView,
        pick: impl FnOnce() -> Option<RouteSpot>,
    ) -> (Option<MineStep>, Option<Vec3>) {
        if !v.free || v.mines_left == 0 || self.down >= AT_MINE.max_deployed {
            self.drawn_s = None;
            if v.mines_left == 0 || self.down >= AT_MINE.max_deployed {
                self.drop_spot();
            }
            return (None, None);
        }
        if self.spot.is_none() {
            self.spot = pick();
            self.since_s = v.now_s;
            self.on_spot = 0;
            self.drawn_s = None;
        }
        let Some(spot) = self.spot else {
            return (None, None);
        };
        if v.now_s - self.since_s > MINE_GIVE_UP_S {
            self.drop_spot();
            return (None, None);
        }
        // The mine's place: across the track by the stack's offset.
        let across = Vec3::new(-spot.dir.y, spot.dir.x, 0.0);
        let k = (self.on_spot as usize) % MINE_OFFSETS_M.len();
        let at = spot.pos + across.scale(MINE_OFFSETS_M[k]);
        let to = Vec3::new(at.x - v.pos.x, at.y - v.pos.y, 0.0);
        let throw_from = if to.length() > 1e-3 {
            at - to.normalize_or_zero().scale(MINE_THROW_M)
        } else {
            at - Vec3::new(MINE_THROW_M, 0.0, 0.0)
        };
        let off = Vec3::new(throw_from.x - v.pos.x, throw_from.y - v.pos.y, 0.0).length();
        if off > MINE_ARRIVE_M && self.drawn_s.is_none() {
            return (Some(MineStep::Approach(throw_from)), None);
        }
        let drawn = *self.drawn_s.get_or_insert(v.now_s);
        let throw = v.now_s - drawn >= AT_MINE.deploy_s && v.now_s >= self.next_throw_s;
        let mut laid = None;
        if throw {
            self.on_spot += 1;
            self.down += 1;
            self.laid += 1;
            self.since_s = v.now_s;
            // The next throw waits for the next mine to come up.
            self.next_throw_s = v.now_s + AT_MINE.deploy_s;
            laid = Some(spot.pos);
            // `mines_left` is the count before this throw: the last one ends the stack too.
            if self.on_spot >= MINES_PER_SPOT || v.mines_left <= 1 {
                self.spot = None;
                self.on_spot = 0;
                self.drawn_s = None;
            }
        }
        (Some(MineStep::Lay { at, throw }), laid)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn e(i: u32) -> EntityId {
        EntityId::new(i, 0)
    }

    #[test]
    fn a_route_needs_two_passes_at_mine_speed() {
        let mut m = RouteMemory::default();
        let p = Vec3::new(10.0, 10.0, 0.0);
        // Too slow for a mine (DICE: 5 m/s).
        m.observe(e(1), p, Vec3::new(3.0, 0.0, 0.0), 0.0);
        m.observe(e(2), p, Vec3::new(3.0, 0.0, 0.0), 1.0);
        assert_eq!(m.route_cells(), 0);
        // One vehicle crossing the cell counts once.
        m.observe(e(1), p, Vec3::new(8.0, 0.0, 0.0), 2.0);
        m.observe(e(1), p, Vec3::new(8.0, 0.0, 0.0), 2.5);
        assert_eq!(m.route_cells(), 0);
        m.observe(e(1), p, Vec3::new(8.0, 0.0, 0.0), 20.0);
        assert_eq!(m.route_cells(), 1);
        let Some(s) = m.best_spot(Vec3::new(30.0, 10.0, 0.0), &[], |_| true) else {
            panic!("a spot on the route");
        };
        assert!((s.pos - p).length() < 1e-3 && (s.dir.x - 1.0).abs() < 1e-3);
        // Mined: no spot within the blast radius until the memory fades.
        m.note_mined(p, 21.0);
        assert!(m.best_spot(Vec3::ZERO, &[], |_| true).is_none());
        m.expire(21.0 + MINED_SPOT_MEMORY_S + 1.0);
        assert!(
            m.best_spot(Vec3::ZERO, &[], |_| true).is_some(),
            "mined memory faded"
        );
    }

    #[test]
    fn an_engineer_walks_to_the_spot_and_lays_a_stack_across_the_track() {
        let spot = RouteSpot {
            pos: Vec3::new(20.0, 0.0, 0.0),
            dir: Vec3::new(0.0, 1.0, 0.0),
            sightings: 3,
        };
        let mut l = MineLayer::default();
        let mut v = MineView {
            now_s: 0.0,
            pos: Vec3::ZERO,
            mines_left: 4,
            free: true,
        };
        let (s, _) = l.step(&v, || Some(spot));
        let Some(MineStep::Approach(p)) = s else {
            panic!("approach first: {s:?}");
        };
        assert!((p.x - 18.0).abs() < 1e-3, "{p:?}");
        v.pos = p;
        let mut thrown = 0;
        for i in 0..40 {
            v.now_s = 1.0 + i as f32 * 0.1;
            let (s, laid) = l.step(&v, || None);
            if laid.is_some() {
                thrown += 1;
                v.mines_left -= 1;
            }
            if s.is_none() {
                break;
            }
        }
        assert_eq!(thrown, MINES_PER_SPOT, "a stack of three");
        assert_eq!(l.down, 3);
        // Nothing in sight is a condition: a threat stops it at once.
        v.free = false;
        assert_eq!(l.step(&v, || Some(spot)).0, None);
    }

    #[test]
    fn dice_max_count_caps_the_mines_down() {
        let spot = RouteSpot {
            pos: Vec3::new(1.0, 0.0, 0.0),
            dir: Vec3::ZERO,
            sightings: 2,
        };
        let mut l = MineLayer {
            down: AT_MINE.max_deployed,
            ..MineLayer::default()
        };
        let v = MineView {
            now_s: 0.0,
            pos: Vec3::ZERO,
            mines_left: 3,
            free: true,
        };
        assert_eq!(l.step(&v, || Some(spot)).0, None);
        l.reset_life();
        assert!(l.step(&v, || Some(spot)).0.is_some());
    }
}
