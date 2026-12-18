//! The arena's ground (round SIM-1): a host-supplied [`Terrain`] answers where the ground is, whether a line between
//! two points is clear (sight and fire: hills, walls, cover), and which ground cover conceals a soldier.
//!
//! Without a terrain the arena is the flat box it always was: positions are clamped to its bounds only and lines are
//! blocked by its obstacles only, so every scenario recorded before the hook existed runs bit-for-bit as before.
//!
//! With a terrain, a foot entity stands on the ground: every move is snapped to [`Terrain::ground_z`] under its new
//! position, and a move onto a point without ground (off the walkable area) or up a step taller than
//! [`Terrain::max_step_m`] is refused. Lines of fire are tested against [`Terrain::line_clear`] as well as the
//! obstacles. A real level's host (a navigation mesh and its collision) implements the trait; [`HeightGrid`] is the
//! synthetic one for scenarios.

use core::fmt::Debug;

use nemesis_ai::ConcealmentGrid;
use nemesis_proto::Vec3;

/// The ground and line queries a host answers for the arena. Implementations must be deterministic (the same
/// answer for the same arguments on every platform).
pub trait Terrain: Debug + Send + Sync {
    /// The walkable ground's height under `(x, y)`, or `None` where there is none (a wall, water, off the mesh).
    fn ground_z(&self, x: f32, y: f32) -> Option<f32>;

    /// The tallest rise (metres) a foot entity takes in one step; taller moves are refused.
    fn max_step_m(&self) -> f32 {
        0.6
    }

    /// Whether the straight line from `from` to `to` is clear of the ground and of solid cover (sight and fire).
    fn line_clear(&self, from: Vec3, to: Vec3) -> bool;

    /// The ground cover (grass, low foliage) that conceals soldiers, as the agents' concealment model reads it;
    /// `None` without any.
    fn concealment(&self) -> Option<ConcealmentGrid> {
        None
    }
}

/// A synthetic terrain: a regular grid of ground heights (bilinear between samples), with cells that have no ground,
/// and boxes of solid cover (walls, sandbags) that block lines but are not ground.
#[derive(Clone, Debug)]
pub struct HeightGrid {
    origin: [f32; 2],
    cell_m: f32,
    nx: usize,
    ny: usize,
    /// Row-major heights (`y * nx + x`); NaN marks a sample without ground.
    heights: Vec<f32>,
    cover: Vec<(Vec3, Vec3)>,
    concealment: Option<ConcealmentGrid>,
    max_step_m: f32,
    /// Spacing (metres) of the samples taken along a line against the ground.
    line_step_m: f32,
}

impl HeightGrid {
    /// A flat grid at height `z`: `nx` by `ny` samples `cell_m` apart from `origin` (its lowest x and y).
    pub fn flat(origin: [f32; 2], cell_m: f32, nx: usize, ny: usize, z: f32) -> Self {
        let nx = nx.max(2);
        let ny = ny.max(2);
        Self {
            origin,
            cell_m: cell_m.max(0.01),
            nx,
            ny,
            heights: vec![z; nx * ny],
            cover: Vec::new(),
            concealment: None,
            max_step_m: 0.6,
            line_step_m: 0.5,
        }
    }

    /// Sets every sample from `f(x, y)` at the sample's world position (NaN: no ground there).
    #[must_use]
    pub fn with_heights(mut self, f: impl Fn(f32, f32) -> f32) -> Self {
        for j in 0..self.ny {
            for i in 0..self.nx {
                let x = self.origin[0] + i as f32 * self.cell_m;
                let y = self.origin[1] + j as f32 * self.cell_m;
                self.heights[j * self.nx + i] = f(x, y);
            }
        }
        self
    }

    /// Adds a box of solid cover (blocks lines; not walkable ground, not an obstacle the agents are told about).
    #[must_use]
    pub fn with_cover(mut self, min: Vec3, max: Vec3) -> Self {
        self.cover.push((min, max));
        self
    }

    /// Sets the ground cover the terrain reports.
    #[must_use]
    pub fn with_concealment(mut self, grid: ConcealmentGrid) -> Self {
        self.concealment = Some(grid);
        self
    }

    /// Sets the tallest step a foot entity takes.
    #[must_use]
    pub fn with_max_step(mut self, metres: f32) -> Self {
        self.max_step_m = metres;
        self
    }

    fn sample(&self, i: usize, j: usize) -> f32 {
        self.heights[j.min(self.ny - 1) * self.nx + i.min(self.nx - 1)]
    }

    fn inside_cover(&self, p: Vec3) -> bool {
        self.cover.iter().any(|(lo, hi)| {
            p.x >= lo.x && p.x <= hi.x && p.y >= lo.y && p.y <= hi.y && p.z >= lo.z && p.z <= hi.z
        })
    }
}

impl Terrain for HeightGrid {
    fn ground_z(&self, x: f32, y: f32) -> Option<f32> {
        let fx = (x - self.origin[0]) / self.cell_m;
        let fy = (y - self.origin[1]) / self.cell_m;
        let max_x = (self.nx - 1) as f32;
        let max_y = (self.ny - 1) as f32;
        if !(0.0..=max_x).contains(&fx) || !(0.0..=max_y).contains(&fy) {
            return None;
        }
        let i = (fx.floor() as usize).min(self.nx - 2);
        let j = (fy.floor() as usize).min(self.ny - 2);
        let tx = fx - i as f32;
        let ty = fy - j as f32;
        let h00 = self.sample(i, j);
        let h10 = self.sample(i + 1, j);
        let h01 = self.sample(i, j + 1);
        let h11 = self.sample(i + 1, j + 1);
        if !(h00.is_finite() && h10.is_finite() && h01.is_finite() && h11.is_finite()) {
            return None;
        }
        let a = h00 + (h10 - h00) * tx;
        let b = h01 + (h11 - h01) * tx;
        Some(a + (b - a) * ty)
    }

    fn max_step_m(&self) -> f32 {
        self.max_step_m
    }

    fn line_clear(&self, from: Vec3, to: Vec3) -> bool {
        let d = to - from;
        let len = d.length();
        let steps = ((len / self.line_step_m).floor() as u32).max(1);
        // The ends themselves stand on (or in) the ground: only the samples between them are tested.
        for k in 1..steps {
            let t = k as f32 / steps as f32;
            let p = from + d.scale(t);
            if let Some(g) = self.ground_z(p.x, p.y)
                && p.z < g
            {
                return false;
            }
            if self.inside_cover(p) {
                return false;
            }
        }
        true
    }

    fn concealment(&self) -> Option<ConcealmentGrid> {
        self.concealment.clone()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_ridge_blocks_the_line_over_it_and_the_ground_is_bilinear() {
        // A 4 m ridge along x = 0 on flat ground.
        let g = HeightGrid::flat([-20.0, -20.0], 1.0, 41, 41, 0.0)
            .with_heights(|x, _| if x.abs() < 1.5 { 4.0 } else { 0.0 });
        assert_eq!(g.ground_z(-10.0, 0.0), Some(0.0));
        assert_eq!(g.ground_z(0.0, 0.0), Some(4.0));
        let half = g.ground_z(-1.75, 3.0).unwrap_or(f32::NAN);
        assert!((half - 1.0).abs() < 1e-5, "{half}");
        let a = Vec3::new(-10.0, 0.0, 1.6);
        let b = Vec3::new(10.0, 0.0, 1.6);
        assert!(!g.line_clear(a, b), "the ridge is in the way");
        assert!(g.line_clear(a, Vec3::new(-5.0, 0.0, 1.6)));
        assert!(g.line_clear(a + Vec3::new(0.0, 0.0, 5.0), b + Vec3::new(0.0, 0.0, 5.0)));
        assert_eq!(g.ground_z(30.0, 0.0), None, "off the grid: no ground");
    }

    #[test]
    fn cover_blocks_low_lines_and_not_high_ones() {
        let g = HeightGrid::flat([-20.0, -20.0], 1.0, 41, 41, 0.0)
            .with_cover(Vec3::new(-0.5, -3.0, 0.0), Vec3::new(0.5, 3.0, 1.0));
        let shooter = Vec3::new(-15.0, 0.0, 1.6);
        assert!(
            !g.line_clear(shooter, Vec3::new(2.0, 0.0, 0.8)),
            "crouched behind the wall"
        );
        assert!(
            g.line_clear(shooter, Vec3::new(2.0, 0.0, 1.5)),
            "standing: the chest shows"
        );
    }

    #[test]
    fn cells_without_ground_have_none() {
        let g = HeightGrid::flat([0.0, 0.0], 2.0, 11, 11, 1.0)
            .with_heights(|x, _| if x > 10.5 { f32::NAN } else { 1.0 });
        assert_eq!(g.ground_z(4.0, 4.0), Some(1.0));
        assert_eq!(g.ground_z(11.0, 4.0), None);
    }
}
