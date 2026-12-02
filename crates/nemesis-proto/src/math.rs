//! Canonical math primitives for Nemesis.
//!
//! **Coordinate Convention**: Right-handed, Z-up, metric (meters).
//! Host adapters are responsible for normalizing coordinates at the integration boundary.

use core::ops::{Add, Sub};

use crate::ids::ObstacleId;

/// 3D vector in canonical right-handed Z-up metric space.
#[derive(Copy, Clone, PartialEq, Default, Debug)]
pub struct Vec3 {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

impl Vec3 {
    pub const ZERO: Self = Self {
        x: 0.0,
        y: 0.0,
        z: 0.0,
    };

    #[inline]
    pub const fn new(x: f32, y: f32, z: f32) -> Self {
        Self { x, y, z }
    }

    #[inline]
    pub fn scale(self, s: f32) -> Self {
        Self::new(self.x * s, self.y * s, self.z * s)
    }

    #[inline]
    pub fn dot(self, rhs: Self) -> f32 {
        self.x * rhs.x + self.y * rhs.y + self.z * rhs.z
    }

    #[inline]
    pub fn length_sq(self) -> f32 {
        self.dot(self)
    }

    #[inline]
    pub fn length(self) -> f32 {
        self.length_sq().sqrt()
    }

    #[inline]
    pub fn distance_sq(self, other: Self) -> f32 {
        (self - other).length_sq()
    }

    #[inline]
    pub fn distance(self, other: Self) -> f32 {
        self.distance_sq(other).sqrt()
    }

    /// Returns a unit vector, or `Vec3::ZERO` if length is below `1e-6`.
    #[inline]
    pub fn normalize_or_zero(self) -> Self {
        let len = self.length();
        if len > 1e-6 {
            self.scale(1.0 / len)
        } else {
            Self::ZERO
        }
    }

    /// Returns `true` if all components are finite (no NaN or infinity).
    #[inline]
    pub fn is_finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite() && self.z.is_finite()
    }
}

impl Add for Vec3 {
    type Output = Self;

    #[inline]
    fn add(self, rhs: Self) -> Self {
        Self::new(self.x + rhs.x, self.y + rhs.y, self.z + rhs.z)
    }
}

impl Sub for Vec3 {
    type Output = Self;

    #[inline]
    fn sub(self, rhs: Self) -> Self {
        Self::new(self.x - rhs.x, self.y - rhs.y, self.z - rhs.z)
    }
}

/// Entity spatial transform in canonical Z-up metric coordinates.
#[derive(Copy, Clone, PartialEq, Default, Debug)]
pub struct Transform {
    pub position: Vec3,
    /// Horizontal heading in radians (0 = +X, pi/2 = +Y).
    pub yaw_rad: f32,
    /// Vertical pitch in radians.
    pub pitch_rad: f32,
}

impl Transform {
    #[inline]
    pub const fn from_position(position: Vec3) -> Self {
        Self {
            position,
            yaw_rad: 0.0,
            pitch_rad: 0.0,
        }
    }

    #[inline]
    pub fn is_finite(self) -> bool {
        self.position.is_finite() && self.yaw_rad.is_finite() && self.pitch_rad.is_finite()
    }
}

/// Axis-aligned bounding box.
#[derive(Copy, Clone, PartialEq, Default, Debug)]
pub struct Aabb {
    pub min: Vec3,
    pub max: Vec3,
}

impl Aabb {
    #[inline]
    pub fn new(min: Vec3, max: Vec3) -> Self {
        Self {
            min: Vec3::new(min.x.min(max.x), min.y.min(max.y), min.z.min(max.z)),
            max: Vec3::new(min.x.max(max.x), min.y.max(max.y), min.z.max(max.z)),
        }
    }

    #[inline]
    pub fn contains_point(self, p: Vec3) -> bool {
        p.x >= self.min.x
            && p.x <= self.max.x
            && p.y >= self.min.y
            && p.y <= self.max.y
            && p.z >= self.min.z
            && p.z <= self.max.z
    }

    #[inline]
    pub fn intersects_aabb(self, other: Self) -> bool {
        self.min.x <= other.max.x
            && self.max.x >= other.min.x
            && self.min.y <= other.max.y
            && self.max.y >= other.min.y
            && self.min.z <= other.max.z
            && self.max.z >= other.min.z
    }

    /// Slab ray-AABB intersection. Returns hit distance `t` in `[0.0, ray.max_dist]`.
    pub fn intersect_ray(self, ray: Ray) -> Option<f32> {
        let mut tmin: f32 = 0.0;
        let mut tmax: f32 = ray.max_dist;

        let axes = [
            (ray.origin.x, ray.dir.x, self.min.x, self.max.x),
            (ray.origin.y, ray.dir.y, self.min.y, self.max.y),
            (ray.origin.z, ray.dir.z, self.min.z, self.max.z),
        ];

        for (origin, dir, bmin, bmax) in axes {
            if dir.abs() < 1e-8 {
                if origin < bmin || origin > bmax {
                    return None;
                }
            } else {
                let inv_d = 1.0 / dir;
                let mut t1 = (bmin - origin) * inv_d;
                let mut t2 = (bmax - origin) * inv_d;
                if t1 > t2 {
                    core::mem::swap(&mut t1, &mut t2);
                }
                tmin = tmin.max(t1);
                tmax = tmax.min(t2);
                if tmin > tmax {
                    return None;
                }
            }
        }

        if tmin >= 0.0 && tmin <= ray.max_dist {
            Some(tmin)
        } else {
            None
        }
    }
}

/// Directed ray segment for spatial queries.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct Ray {
    pub origin: Vec3,
    /// Unit direction vector.
    pub dir: Vec3,
    pub max_dist: f32,
}

impl Ray {
    /// Builds a ray from `start` toward `end`. Returns `None` if `start` and `end` coincide.
    pub fn from_segment(start: Vec3, end: Vec3) -> Option<Self> {
        let delta = end - start;
        let dist = delta.length();
        if dist <= 1e-6 {
            None
        } else {
            Some(Self {
                origin: start,
                dir: delta.scale(1.0 / dist),
                max_dist: dist,
            })
        }
    }
}

/// Result of a ray intersection against an obstacle in the spatial proxy.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct RayHit {
    pub obstacle: ObstacleId,
    pub distance: f32,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ray_aabb_hit_and_miss() {
        let box_wall = Aabb::new(Vec3::new(4.0, -2.0, 0.0), Vec3::new(6.0, 2.0, 3.0));
        let hit_ray = Ray::from_segment(Vec3::new(0.0, 0.0, 1.0), Vec3::new(10.0, 0.0, 1.0));
        let hit_t = hit_ray.and_then(|r| box_wall.intersect_ray(r));
        assert!(hit_t.is_some());
        if let Some(t) = hit_t {
            assert!((t - 4.0).abs() < 1e-4);
        }

        let miss_ray = Ray::from_segment(Vec3::new(0.0, 5.0, 1.0), Vec3::new(10.0, 5.0, 1.0));
        let miss_t = miss_ray.and_then(|r| box_wall.intersect_ray(r));
        assert!(miss_t.is_none());
    }
}
