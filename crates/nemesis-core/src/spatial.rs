//! Owned lightweight spatial proxy for 0-tick local LOS, occlusion, and proximity queries.

use std::collections::BTreeMap;

use nemesis_proto::{Aabb, EntityId, ObstacleDelta, ObstacleId, Ray, RayHit, Transform, Vec3};

use crate::storage::ComponentTable;

/// A static or dynamic volume tracked inside Nemesis's spatial proxy.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct ObstacleVolume {
    pub id: ObstacleId,
    pub bounds: Aabb,
    pub blocks_sight: bool,
    pub blocks_movement: bool,
}

/// Owned, deterministic spatial proxy supporting 0-tick local raycasts and radius queries.
///
/// Uses `BTreeMap<ObstacleId, ObstacleVolume>` to guarantee deterministic iteration order.
#[derive(Clone, Default, Debug)]
pub struct SpatialProxy {
    obstacles: BTreeMap<ObstacleId, ObstacleVolume>,
}

impl SpatialProxy {
    pub fn new() -> Self {
        Self::default()
    }

    /// Applies a single static or dynamic obstacle delta (e.g., cover spawned or destroyed).
    pub fn apply_delta(&mut self, delta: &ObstacleDelta) {
        match *delta {
            ObstacleDelta::Upsert {
                id,
                bounds,
                blocks_sight,
                blocks_movement,
            } => {
                self.obstacles.insert(
                    id,
                    ObstacleVolume {
                        id,
                        bounds,
                        blocks_sight,
                        blocks_movement,
                    },
                );
            }
            ObstacleDelta::Remove(id) => {
                self.obstacles.remove(&id);
            }
        }
    }

    /// Returns all tracked obstacles in deterministic `ObstacleId` order.
    pub fn obstacles(&self) -> impl Iterator<Item = &ObstacleVolume> {
        self.obstacles.values()
    }

    /// Number of tracked obstacles.
    #[inline]
    pub fn obstacle_count(&self) -> usize {
        self.obstacles.len()
    }

    /// 0-tick local raycast against sight-blocking obstacles. Returns the closest hit.
    pub fn raycast_sight(&self, from: Vec3, to: Vec3) -> Option<RayHit> {
        let ray = Ray::from_segment(from, to)?;
        let mut closest: Option<RayHit> = None;

        for obs in self.obstacles.values() {
            if !obs.blocks_sight {
                continue;
            }
            if let Some(dist) = obs.bounds.intersect_ray(ray) {
                let is_closer = match closest {
                    Some(prev) => dist < prev.distance,
                    None => true,
                };
                if is_closer {
                    closest = Some(RayHit {
                        obstacle: obs.id,
                        distance: dist,
                    });
                }
            }
        }

        closest
    }

    /// Returns `true` if no sight-blocking obstacle intersects the segment `[from, to]`.
    #[inline]
    pub fn has_line_of_sight(&self, from: Vec3, to: Vec3) -> bool {
        self.raycast_sight(from, to).is_none()
    }

    /// 0-tick local raycast against movement-blocking obstacles.
    pub fn raycast_movement(&self, from: Vec3, to: Vec3) -> Option<RayHit> {
        let ray = Ray::from_segment(from, to)?;
        let mut closest: Option<RayHit> = None;

        for obs in self.obstacles.values() {
            if !obs.blocks_movement {
                continue;
            }
            if let Some(dist) = obs.bounds.intersect_ray(ray) {
                let is_closer = match closest {
                    Some(prev) => dist < prev.distance,
                    None => true,
                };
                if is_closer {
                    closest = Some(RayHit {
                        obstacle: obs.id,
                        distance: dist,
                    });
                }
            }
        }

        closest
    }

    /// Returns all entities within `radius` of `center`, sorted deterministically by `EntityId`.
    pub fn entities_within_radius(
        &self,
        transforms: &ComponentTable<Transform>,
        center: Vec3,
        radius: f32,
    ) -> Vec<(EntityId, f32)> {
        let radius_sq = radius * radius;
        let mut hits = Vec::new();
        for (id, tf) in transforms.iter() {
            let d_sq = tf.position.distance_sq(center);
            if d_sq <= radius_sq {
                hits.push((id, d_sq.sqrt()));
            }
        }
        hits.sort_unstable_by_key(|(id, _)| *id);
        hits
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dynamic_obstacle_updates_los_in_zero_ticks() {
        let mut proxy = SpatialProxy::new();
        let a = Vec3::new(0.0, 0.0, 1.0);
        let b = Vec3::new(10.0, 0.0, 1.0);

        assert!(proxy.has_line_of_sight(a, b));

        proxy.apply_delta(&ObstacleDelta::Upsert {
            id: ObstacleId(1),
            bounds: Aabb::new(Vec3::new(4.0, -2.0, 0.0), Vec3::new(6.0, 2.0, 3.0)),
            blocks_sight: true,
            blocks_movement: true,
        });
        assert!(!proxy.has_line_of_sight(a, b));

        proxy.apply_delta(&ObstacleDelta::Remove(ObstacleId(1)));
        assert!(proxy.has_line_of_sight(a, b));
    }
}
