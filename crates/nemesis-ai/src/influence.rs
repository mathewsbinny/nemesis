//! Lightweight deterministic 2D spatial influence map for threat, presence, and flanking queries.

use nemesis_nav::NavBackend;
use nemesis_proto::fmath::DetMath;
use nemesis_proto::{Aabb, LocomotionDomain, Vec3};

/// Low-resolution 2D spatial grid tracking friendly presence and perceived enemy threat.
#[derive(Clone, Debug)]
pub struct InfluenceMap2D {
    origin_x: f32,
    origin_y: f32,
    cell_size: f32,
    width: usize,
    height: usize,
    friendly: Vec<f32>,
    threat: Vec<f32>,
}

impl InfluenceMap2D {
    pub fn new(bounds: Aabb, cell_size: f32) -> Self {
        let width = (((bounds.max.x - bounds.min.x) / cell_size).ceil().max(1.0)) as usize;
        let height = (((bounds.max.y - bounds.min.y) / cell_size).ceil().max(1.0)) as usize;
        let len = width * height;
        Self {
            origin_x: bounds.min.x,
            origin_y: bounds.min.y,
            cell_size,
            width,
            height,
            friendly: vec![0.0; len],
            threat: vec![0.0; len],
        }
    }

    /// Decays all influence values multiplicatively (`factor` in `[0.0, 1.0]`).
    pub fn decay(&mut self, factor: f32) {
        let f = factor.clamp(0.0, 1.0);
        for v in &mut self.friendly {
            *v *= f;
        }
        for v in &mut self.threat {
            *v *= f;
        }
    }

    /// Clears all cells to zero.
    pub fn clear(&mut self) {
        self.friendly.fill(0.0);
        self.threat.fill(0.0);
    }

    /// Stamps radial influence with linear falloff onto the friendly or threat layer.
    pub fn stamp(&mut self, pos: Vec3, radius: f32, strength: f32, is_threat: bool) {
        let r_cells = (radius / self.cell_size).ceil() as isize;
        let Some((cx, cy)) = self.world_to_cell(pos) else {
            return;
        };
        let (origin_x, origin_y, cell_size, width, height) = (
            self.origin_x,
            self.origin_y,
            self.cell_size,
            self.width,
            self.height,
        );
        let layer = if is_threat {
            &mut self.threat
        } else {
            &mut self.friendly
        };

        for dy in -r_cells..=r_cells {
            for dx in -r_cells..=r_cells {
                let nx = cx as isize + dx;
                let ny = cy as isize + dy;
                if nx < 0 || ny < 0 {
                    continue;
                }
                let (ux, uy) = (nx as usize, ny as usize);
                if ux >= width || uy >= height {
                    continue;
                }
                let cell_pos = Vec3::new(
                    origin_x + (ux as f32 + 0.5) * cell_size,
                    origin_y + (uy as f32 + 0.5) * cell_size,
                    pos.z,
                );
                let dist = cell_pos.distance(pos);
                if dist <= radius {
                    let falloff = 1.0 - (dist / radius.max(1e-4));
                    layer[uy * width + ux] += strength * falloff;
                }
            }
        }
    }

    #[inline]
    pub fn sample_threat(&self, pos: Vec3) -> f32 {
        self.world_to_cell(pos)
            .map_or(0.0, |(x, y)| self.threat[y * self.width + x])
    }

    #[inline]
    pub fn sample_friendly(&self, pos: Vec3) -> f32 {
        self.world_to_cell(pos)
            .map_or(0.0, |(x, y)| self.friendly[y * self.width + x])
    }

    /// Net territorial control (`friendly - threat`).
    #[inline]
    pub fn sample_control(&self, pos: Vec3) -> f32 {
        self.sample_friendly(pos) - self.sample_threat(pos)
    }

    /// Finds a traversable flanking position on a lateral arc around `threat_pos`, preferring
    /// low enemy-threat influence cells and reasonable travel distance from `origin`.
    pub fn find_flank_position(
        &self,
        origin: Vec3,
        threat_pos: Vec3,
        flank_radius: f32,
        side_sign: f32,
        nav: &dyn NavBackend,
        domain: LocomotionDomain,
    ) -> Option<Vec3> {
        let to_origin = origin - threat_pos;
        let base_angle = to_origin.y.det_atan2(to_origin.x);
        // Evaluate lateral flank angles (70, 95, 120 degrees) on the requested side first, then fallback.
        let sign = if side_sign >= 0.0 { 1.0 } else { -1.0 };
        let offsets_deg: [f32; 6] = [
            sign * 75.0,
            sign * 100.0,
            sign * 125.0,
            -sign * 75.0,
            -sign * 100.0,
            -sign * 125.0,
        ];

        let mut best: Option<(Vec3, f32)> = None;
        for deg in offsets_deg {
            let ang = base_angle + deg.to_radians();
            let cand = Vec3::new(
                threat_pos.x + ang.det_cos() * flank_radius,
                threat_pos.y + ang.det_sin() * flank_radius,
                origin.z,
            );
            if !nav.is_traversable(cand, domain) {
                continue;
            }
            let threat_val = self.sample_threat(cand);
            let dist_cost = origin.distance(cand) * 0.02;
            let score = -threat_val - dist_cost;
            let better = match best {
                Some((_, best_score)) => score > best_score,
                None => true,
            };
            if better {
                best = Some((cand, score));
            }
        }

        best.map(|(p, _)| p)
    }

    fn world_to_cell(&self, pos: Vec3) -> Option<(usize, usize)> {
        let gx = ((pos.x - self.origin_x) / self.cell_size).floor() as isize;
        let gy = ((pos.y - self.origin_y) / self.cell_size).floor() as isize;
        if gx < 0 || gy < 0 {
            return None;
        }
        let (ux, uy) = (gx as usize, gy as usize);
        if ux < self.width && uy < self.height {
            Some((ux, uy))
        } else {
            None
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn influence_map_stamps_and_decays_deterministically() {
        let bounds = Aabb::new(Vec3::new(-20.0, -20.0, 0.0), Vec3::new(20.0, 20.0, 5.0));
        let mut map = InfluenceMap2D::new(bounds, 2.0);
        let p = Vec3::new(0.0, 0.0, 1.0);
        map.stamp(p, 6.0, 1.0, true);
        let peak = map.sample_threat(p);
        assert!(peak > 0.5);
        assert!(map.sample_control(p) < 0.0);

        map.decay(0.5);
        assert!((map.sample_threat(p) - peak * 0.5).abs() < 1e-4);
    }
}
