//! Ground cover and foliage concealment (round BOT-17): what a human would see of a soldier in grass, so bots
//! cannot see through it either.
//!
//! - [`ConcealmentGrid`]: a level's ground cover in about 1 m cells (ground height, grass top above the ground,
//!   density, the grass layer's view distance) plus foliage volumes without collision. A navigation baker
//!   (causeway's `CONC` layer) or a test fills it; Nemesis never reads files.
//! - [`GrassView`]: the human's grass settings (view-distance and density scale), from the host. Grass conceals
//!   only where the human's renderer draws it, so hiding works the same both ways.
//! - [`concealment`]: how hidden one target is from one observer this tick, `0` (in the open) to `1` (unseen).
//!
//! DICE (BFBC2 PC, private notes `bot-17-foliage-visibility`): terrain grass has no physics and never blocks DICE's
//! own AI sight; only materials without the SeeThrough flag (bushes, branches, trunks) stop the AI's vision ray.
//! The renderer draws grass out to `floor(ViewDistance * scale / 16) * 16` metres (16 m undergrowth cells; scale
//! 0.5 Low, 1.0 Medium / High, at most 2.0) and thins it linearly from `0.2 * D` to `D`; Low also halves density
//! per axis. Nemesis follows the user's design (bots see grass as the human does) and takes DICE's renderer rules
//! for where that grass is drawn; opaque foliage volumes follow DICE's vision ray (they block sight).

use nemesis_proto::fmath::DetMath;
use std::collections::BTreeMap;

use nemesis_proto::Vec3;

/// Cells per tile side.
pub const COVER_TILE: i32 = 32;
/// DICE's undergrowth cell size, metres: grass draw distances are whole multiples of it.
pub const UNDERGROWTH_CELL_M: f32 = 16.0;
/// DICE's `PoplessDistanceRatio`: grass starts thinning at this share of its draw distance.
pub const POPLESS_DISTANCE_RATIO: f32 = 0.2;
/// The most common DICE grass `ViewDistance` (metres at scale 1.0), used for cells that carry none.
pub const DEFAULT_GRASS_VIEW_DISTANCE_M: f32 = 55.0;
/// Volume buckets, metres.
const BUCKET_M: f32 = 32.0;

/// Ground cover at one cell.
#[derive(Copy, Clone, PartialEq, Debug, Default)]
pub struct GroundCover {
    /// Ground height, metres.
    pub ground_z: f32,
    /// Grass top above the ground, metres.
    pub height: f32,
    /// Coverage in `[0, 1]` (how much of the cell's area the grass fills, at full density).
    pub density: f32,
    /// The grass layer's DICE `ViewDistance`, metres at scale 1.0 (`0` = unknown).
    pub view_distance: f32,
}

/// A stored cell: 8 bytes.
#[derive(Copy, Clone, PartialEq, Eq, Debug, Default)]
struct Cell {
    ground_z_bits: u32,
    height_cm: u8,
    density: u8,
    view_distance_m: u8,
    present: bool,
}

impl Cell {
    fn of(c: GroundCover) -> Self {
        Self {
            ground_z_bits: c.ground_z.to_bits(),
            height_cm: (c.height * 100.0).round().clamp(0.0, 255.0) as u8,
            density: (c.density * 255.0).round().clamp(0.0, 255.0) as u8,
            view_distance_m: c.view_distance.round().clamp(0.0, 255.0) as u8,
            present: true,
        }
    }

    fn cover(self) -> Option<GroundCover> {
        self.present.then(|| GroundCover {
            ground_z: f32::from_bits(self.ground_z_bits),
            height: f32::from(self.height_cm) / 100.0,
            density: f32::from(self.density) / 255.0,
            view_distance: f32::from(self.view_distance_m),
        })
    }
}

/// A foliage volume without collision: a vertical cylinder.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct FoliageVolume {
    /// Centre of the base, metres.
    pub base: Vec3,
    /// Radius, metres.
    pub radius: f32,
    /// Height above the base, metres.
    pub height: f32,
    /// Optical density per metre of sight line inside it (`1 - exp(-density * metres)` hidden).
    pub density: f32,
    /// Blocks sight completely (DICE: a physics part whose material lacks SeeThrough).
    pub opaque: bool,
}

impl FoliageVolume {
    /// Length of the segment `[a, b]` inside the cylinder.
    fn chord(&self, a: Vec3, b: Vec3) -> f32 {
        let (dx, dy, dz) = (b.x - a.x, b.y - a.y, b.z - a.z);
        let (ox, oy) = (a.x - self.base.x, a.y - self.base.y);
        let (mut t0, mut t1) = (0.0f32, 1.0f32);
        let qa = dx * dx + dy * dy;
        let qc = ox * ox + oy * oy - self.radius * self.radius;
        if qa < 1e-9 {
            if qc > 0.0 {
                return 0.0;
            }
        } else {
            let qb = 2.0 * (ox * dx + oy * dy);
            let disc = qb * qb - 4.0 * qa * qc;
            if disc <= 0.0 {
                return 0.0;
            }
            let s = disc.sqrt();
            t0 = t0.max((-qb - s) / (2.0 * qa));
            t1 = t1.min((-qb + s) / (2.0 * qa));
        }
        // Clip to the slab base.z .. base.z + height.
        let (z0, z1) = (self.base.z, self.base.z + self.height);
        if dz.abs() < 1e-9 {
            if a.z < z0 || a.z > z1 {
                return 0.0;
            }
        } else {
            let (mut s0, mut s1) = ((z0 - a.z) / dz, (z1 - a.z) / dz);
            if s0 > s1 {
                std::mem::swap(&mut s0, &mut s1);
            }
            t0 = t0.max(s0);
            t1 = t1.min(s1);
        }
        if t1 <= t0 {
            return 0.0;
        }
        (t1 - t0) * (dx * dx + dy * dy + dz * dz).sqrt()
    }
}

/// A level's ground cover (sparse 32 x 32 tiles of cells) and foliage volumes. Deterministic: ordered maps only.
#[derive(Clone, Debug, PartialEq)]
pub struct ConcealmentGrid {
    origin: [f32; 2],
    cell: f32,
    tiles: BTreeMap<(i32, i32), Vec<Cell>>,
    volumes: Vec<FoliageVolume>,
    buckets: BTreeMap<(i32, i32), Vec<u32>>,
}

impl ConcealmentGrid {
    /// An empty grid: cell (i, j) covers `origin + [i, i + 1) * cell` by `origin + [j, j + 1) * cell`.
    pub fn new(origin: [f32; 2], cell: f32) -> Self {
        Self {
            origin,
            cell: if cell.is_finite() && cell > 0.0 {
                cell
            } else {
                1.0
            },
            tiles: BTreeMap::new(),
            volumes: Vec::new(),
            buckets: BTreeMap::new(),
        }
    }

    /// Cell size, metres.
    #[inline]
    pub fn cell(&self) -> f32 {
        self.cell
    }

    /// The grid origin, metres.
    #[inline]
    pub fn origin(&self) -> [f32; 2] {
        self.origin
    }

    /// Cells holding ground cover.
    pub fn cell_count(&self) -> usize {
        self.tiles
            .values()
            .map(|t| t.iter().filter(|c| c.present).count())
            .sum()
    }

    /// Foliage volumes.
    pub fn volumes(&self) -> &[FoliageVolume] {
        &self.volumes
    }

    /// Sets cell (i, j).
    pub fn set(&mut self, i: i32, j: i32, cover: GroundCover) {
        let key = (i.div_euclid(COVER_TILE), j.div_euclid(COVER_TILE));
        let tile = self
            .tiles
            .entry(key)
            .or_insert_with(|| vec![Cell::default(); (COVER_TILE * COVER_TILE) as usize]);
        let k = (j.rem_euclid(COVER_TILE) * COVER_TILE + i.rem_euclid(COVER_TILE)) as usize;
        tile[k] = Cell::of(cover);
    }

    /// Sets every cell whose centre lies in the rectangle `[x0, x1] x [y0, y1]` (tests, synthetic levels).
    pub fn fill_rect(&mut self, x0: f32, y0: f32, x1: f32, y1: f32, cover: GroundCover) {
        let i0 = ((x0 - self.origin[0]) / self.cell - 0.5).ceil() as i32;
        let i1 = ((x1 - self.origin[0]) / self.cell - 0.5).floor() as i32;
        let j0 = ((y0 - self.origin[1]) / self.cell - 0.5).ceil() as i32;
        let j1 = ((y1 - self.origin[1]) / self.cell - 0.5).floor() as i32;
        for j in j0..=j1 {
            for i in i0..=i1 {
                self.set(i, j, cover);
            }
        }
    }

    /// Adds a foliage volume.
    pub fn add_volume(&mut self, v: FoliageVolume) {
        let id = self.volumes.len() as u32;
        let (bx0, by0) = bucket(v.base.x - v.radius, v.base.y - v.radius);
        let (bx1, by1) = bucket(v.base.x + v.radius, v.base.y + v.radius);
        for by in by0..=by1 {
            for bx in bx0..=bx1 {
                self.buckets.entry((bx, by)).or_default().push(id);
            }
        }
        self.volumes.push(v);
    }

    /// The ground cover of the cell holding (x, y), if any.
    pub fn cover_at(&self, x: f32, y: f32) -> Option<GroundCover> {
        if !(x.is_finite() && y.is_finite()) {
            return None;
        }
        let i = ((x - self.origin[0]) / self.cell).floor() as i32;
        let j = ((y - self.origin[1]) / self.cell).floor() as i32;
        let tile = self
            .tiles
            .get(&(i.div_euclid(COVER_TILE), j.div_euclid(COVER_TILE)))?;
        tile[(j.rem_euclid(COVER_TILE) * COVER_TILE + i.rem_euclid(COVER_TILE)) as usize].cover()
    }

    /// Foliage volumes along `[a, b]`: (optical depth, any opaque volume crossed).
    pub fn foliage_along(&self, a: Vec3, b: Vec3) -> (f32, bool) {
        if self.volumes.is_empty() {
            return (0.0, false);
        }
        let (bx0, by0) = bucket(a.x.min(b.x), a.y.min(b.y));
        let (bx1, by1) = bucket(a.x.max(b.x), a.y.max(b.y));
        let mut seen: Vec<u32> = Vec::new();
        for by in by0..=by1 {
            for bx in bx0..=bx1 {
                if let Some(ids) = self.buckets.get(&(bx, by)) {
                    seen.extend_from_slice(ids);
                }
            }
        }
        seen.sort_unstable();
        seen.dedup();
        let mut depth = 0.0;
        for id in seen {
            let v = &self.volumes[id as usize];
            let len = v.chord(a, b);
            if len > 0.0 {
                if v.opaque {
                    return (f32::INFINITY, true);
                }
                depth += v.density.max(0.0) * len;
            }
        }
        (depth, false)
    }
}

fn bucket(x: f32, y: f32) -> (i32, i32) {
    (
        (x / BUCKET_M).floor().clamp(-1.0e6, 1.0e6) as i32,
        (y / BUCKET_M).floor().clamp(-1.0e6, 1.0e6) as i32,
    )
}

/// The human's grass settings, as the host reads them (DICE `Undergrowth` quality, GFX-04's Enhanced).
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct GrassView {
    /// DICE `ViewDistanceScale` (Low 0.5, Medium / High 1.0; DICE's maximum 2.0; Enhanced may set more).
    pub view_distance_scale: f32,
    /// DICE `DensityScale` per axis (Low 0.5, else 1.0): coverage scales with its square.
    pub density_scale: f32,
    /// A host cap on the draw distance, metres (`None`: no cap).
    pub max_distance_m: Option<f32>,
}

impl Default for GrassView {
    /// DICE's Medium / High undergrowth.
    fn default() -> Self {
        Self {
            view_distance_scale: 1.0,
            density_scale: 1.0,
            max_distance_m: None,
        }
    }
}

impl GrassView {
    /// DICE's Low / Medium / High undergrowth setting (`0`, `1`, `2`; anything else is High).
    pub fn dice_quality(level: u8) -> Self {
        let s = if level == 0 { 0.5 } else { 1.0 };
        Self {
            view_distance_scale: s,
            density_scale: s,
            max_distance_m: None,
        }
    }

    /// The draw distance of grass whose layer has `view_distance` (metres at scale 1.0): DICE's
    /// `floor(ViewDistance * scale / 16) * 16`, capped by the host.
    pub fn draw_distance(&self, view_distance: f32) -> f32 {
        let vd = if view_distance > 0.0 {
            view_distance
        } else {
            DEFAULT_GRASS_VIEW_DISTANCE_M
        };
        let d = (vd * self.view_distance_scale.max(0.0) / UNDERGROWTH_CELL_M).floor()
            * UNDERGROWTH_CELL_M;
        match self.max_distance_m {
            Some(m) if m.is_finite() => d.min(m.max(0.0)),
            _ => d,
        }
    }

    /// How much of the grass is drawn at `dist` from the viewer (`1` near, thinning linearly from
    /// `0.2 * D` to `D`, `0` beyond).
    pub fn fade(&self, view_distance: f32, dist: f32) -> f32 {
        let d = self.draw_distance(view_distance);
        if d <= 0.0 || dist >= d {
            return 0.0;
        }
        let start = POPLESS_DISTANCE_RATIO * d;
        if dist <= start {
            1.0
        } else {
            ((d - dist) / (d - start)).clamp(0.0, 1.0)
        }
    }

    /// Coverage multiplier of the density setting.
    pub fn density_factor(&self) -> f32 {
        let s = self.density_scale.clamp(0.0, 1.0);
        s * s
    }
}

/// The parts of one concealment estimate (for tests and debug probes).
#[derive(Copy, Clone, PartialEq, Debug, Default)]
pub struct ConcealmentParts {
    /// Grass at the target against its stance.
    pub at_target: f32,
    /// Grass along the last metres of the sight line.
    pub along_line: f32,
    /// Foliage volumes on the sight line.
    pub foliage: f32,
    /// The combination, before cues.
    pub total: f32,
    /// An opaque volume blocks the line.
    pub blocked: bool,
}

/// The geometry of one sight line.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct SightLine {
    /// The observer's eye.
    pub eye: Vec3,
    /// The target's feet.
    pub feet: Vec3,
    /// The target's visible height (its stance), metres.
    pub body_height: f32,
}

/// How hidden a target is: grass at the target against its body height, grass on the last `line_m` metres of the
/// sight line under the ray, and foliage volumes on the line, each faded by the human's grass view at that
/// distance. Pure and deterministic.
pub fn concealment(
    grid: &ConcealmentGrid,
    view: &GrassView,
    line: SightLine,
    line_m: f32,
    line_k: f32,
) -> ConcealmentParts {
    let mut out = ConcealmentParts::default();
    let h = line.body_height.max(0.05);
    let centre = Vec3::new(line.feet.x, line.feet.y, line.feet.z + 0.5 * h);
    let (depth, blocked) = grid.foliage_along(line.eye, centre);
    if blocked {
        out.blocked = true;
        out.foliage = 1.0;
        out.total = 1.0;
        return out;
    }
    out.foliage = 1.0 - (-depth).det_exp();
    let dist = Vec3::new(line.eye.x - line.feet.x, line.eye.y - line.feet.y, 0.0).length();
    let dens = view.density_factor();
    if let Some(c) = grid.cover_at(line.feet.x, line.feet.y) {
        let fade = view.fade(c.view_distance, dist);
        let top = c.ground_z + c.height;
        let hidden = ((top - line.feet.z) / h).clamp(0.0, 1.0);
        out.at_target = (c.density * dens * fade * hidden).clamp(0.0, 1.0);
    }
    // March back from the target towards the eye over the last metres; a sample counts where the ray runs below
    // the grass top there.
    let span = line_m.min(dist).max(0.0);
    let step = 0.5f32;
    let n = (span / step).floor() as i32;
    let mut acc = 0.0f32;
    if dist > 1e-3 {
        for k in 1..=n {
            let s = k as f32 * step;
            let t = 1.0 - s / dist;
            let p = Vec3::new(
                line.eye.x + (centre.x - line.eye.x) * t,
                line.eye.y + (centre.y - line.eye.y) * t,
                line.eye.z + (centre.z - line.eye.z) * t,
            );
            if let Some(c) = grid.cover_at(p.x, p.y)
                && p.z < c.ground_z + c.height
            {
                let fade = view.fade(c.view_distance, dist - s);
                acc += c.density * dens * fade * step;
            }
        }
    }
    out.along_line = 1.0 - (-line_k.max(0.0) * acc).det_exp();
    out.total = 1.0 - (1.0 - out.at_target) * (1.0 - out.along_line) * (1.0 - out.foliage);
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn grass(h: f32, d: f32) -> GroundCover {
        GroundCover {
            ground_z: 0.0,
            height: h,
            density: d,
            view_distance: 55.0,
        }
    }

    #[test]
    fn dice_draw_distances() {
        let med = GrassView::dice_quality(2);
        let low = GrassView::dice_quality(0);
        // ViewDistance 55: 48 m Medium / High, 16 m Low; 90: 80 / 32; 18: 16 / 0.
        assert_eq!(med.draw_distance(55.0), 48.0);
        assert_eq!(low.draw_distance(55.0), 16.0);
        assert_eq!(med.draw_distance(90.0), 80.0);
        assert_eq!(low.draw_distance(90.0), 32.0);
        assert_eq!(med.draw_distance(18.0), 16.0);
        assert_eq!(low.draw_distance(18.0), 0.0);
        assert_eq!(low.density_factor(), 0.25);
        // Fade: full to 0.2 D, then linear.
        assert_eq!(med.fade(55.0, 9.0), 1.0);
        assert!((med.fade(55.0, 28.8) - 0.5).abs() < 1e-4);
        assert_eq!(med.fade(55.0, 48.0), 0.0);
        let capped = GrassView {
            max_distance_m: Some(30.0),
            ..GrassView::default()
        };
        assert_eq!(capped.draw_distance(55.0), 30.0);
    }

    #[test]
    fn grid_cells_and_tiles() {
        let mut g = ConcealmentGrid::new([-100.0, -100.0], 1.0);
        g.fill_rect(-5.0, -5.0, 5.0, 5.0, grass(0.8, 1.0));
        assert_eq!(g.cell_count(), 100);
        assert!(g.cover_at(0.0, 0.0).is_some());
        assert!(g.cover_at(4.9, -4.9).is_some());
        assert!(g.cover_at(5.1, 0.0).is_none());
        let c = g.cover_at(1.0, 1.0);
        assert_eq!(c.map(|c| c.height), Some(0.8));
        assert_eq!(c.map(|c| c.density), Some(1.0));
    }

    #[test]
    fn prone_in_tall_grass_is_hidden_standing_is_not() {
        let mut g = ConcealmentGrid::new([-100.0, -100.0], 1.0);
        g.fill_rect(10.0, -5.0, 40.0, 5.0, grass(0.75, 1.0));
        let v = GrassView::default();
        let eye = Vec3::new(0.0, 0.0, 1.6);
        let feet = Vec3::new(25.0, 0.0, 0.0);
        let prone = concealment(
            &g,
            &v,
            SightLine {
                eye,
                feet,
                body_height: 0.45,
            },
            8.0,
            0.45,
        );
        let standing = concealment(
            &g,
            &v,
            SightLine {
                eye,
                feet,
                body_height: 1.8,
            },
            8.0,
            0.45,
        );
        assert!(prone.total > 0.9, "{prone:?}");
        assert!(standing.total < 0.6, "{standing:?}");
        // Beyond the draw distance (48 m) the grass at the target is not drawn; only the faded edge of the drawn
        // grass in front of it remains.
        let far = concealment(
            &g,
            &v,
            SightLine {
                eye: Vec3::new(-30.0, 0.0, 1.6),
                feet,
                body_height: 0.45,
            },
            8.0,
            0.45,
        );
        assert_eq!(far.at_target, 0.0, "{far:?}");
        assert!(far.total < 0.05, "{far:?}");
    }

    #[test]
    fn foliage_volumes() {
        let mut g = ConcealmentGrid::new([0.0, 0.0], 1.0);
        g.add_volume(FoliageVolume {
            base: Vec3::new(10.0, 0.0, 0.0),
            radius: 1.0,
            height: 3.0,
            density: 1.0,
            opaque: false,
        });
        let (d, b) = g.foliage_along(Vec3::new(0.0, 0.0, 1.0), Vec3::new(20.0, 0.0, 1.0));
        assert!(!b);
        assert!((d - 2.0).abs() < 1e-4, "{d}");
        let (d, _) = g.foliage_along(Vec3::new(0.0, 5.0, 1.0), Vec3::new(20.0, 5.0, 1.0));
        assert_eq!(d, 0.0);
        g.add_volume(FoliageVolume {
            base: Vec3::new(5.0, 0.0, 0.0),
            radius: 0.5,
            height: 2.0,
            density: 0.0,
            opaque: true,
        });
        assert!(
            g.foliage_along(Vec3::new(0.0, 0.0, 1.0), Vec3::new(20.0, 0.0, 1.0))
                .1
        );
        // Over the top of the opaque bush.
        assert!(
            !g.foliage_along(Vec3::new(0.0, 0.0, 2.5), Vec3::new(20.0, 0.0, 2.5))
                .1
        );
    }
}
