//! Synthetic level fixtures (round NM-AAA-5): one description builds both the arena's physical world (obstacles,
//! ceilings, raised floors) and the agents' [`GridWorld`], so what the bots plan on and what stops them agree. No EA
//! data: every scenario the CI gate runs stands on one of these.

use std::collections::BTreeMap;
use std::sync::Arc;

use nemesis_nav::{NavEvent, NavPosture};
use nemesis_proto::{Aabb, ObstacleId, Vec3, WorldEvent};

use crate::arena::SimArena;
use crate::gridworld::{GridWorld, PartEffect, PartKey};
use crate::terrain::HeightGrid;

#[derive(Clone, PartialEq, Debug)]
struct Wall {
    x0: f32,
    y0: f32,
    x1: f32,
    y1: f32,
    height: f32,
    part: Option<PartKey>,
}

/// A synthetic level.
#[derive(Clone, PartialEq, Debug)]
pub struct Layout {
    pub min: [f32; 2],
    pub max: [f32; 2],
    pub cell: f32,
    pub floor_z: f32,
    walls: Vec<Wall>,
    ceilings: Vec<([f32; 4], NavPosture)>,
    floors: Vec<([f32; 4], f32)>,
    water: Vec<[f32; 4]>,
}

/// What [`Layout::build`] gives: the arena, the agents' world, and each destructible part's obstacles.
#[derive(Debug)]
pub struct Built {
    pub arena: SimArena,
    pub world: GridWorld,
    pub parts: BTreeMap<PartKey, Vec<ObstacleId>>,
}

impl Layout {
    /// An open level over `min..max` (plan), `cell` metres per grid cell, the floor at `floor_z`.
    pub fn new(min: [f32; 2], max: [f32; 2], cell: f32, floor_z: f32) -> Self {
        Self {
            min,
            max,
            cell,
            floor_z,
            walls: Vec::new(),
            ceilings: Vec::new(),
            floors: Vec::new(),
            water: Vec::new(),
        }
    }

    /// A wall over the rectangle (plan), `height` metres tall.
    pub fn wall(&mut self, x0: f32, y0: f32, x1: f32, y1: f32, height: f32) -> &mut Self {
        self.walls.push(Wall {
            x0: x0.min(x1),
            y0: y0.min(y1),
            x1: x0.max(x1),
            y1: y0.max(y1),
            height,
            part: None,
        });
        self
    }

    /// A destructible wall (a part that breaks open).
    pub fn part_wall(
        &mut self,
        x0: f32,
        y0: f32,
        x1: f32,
        y1: f32,
        height: f32,
        part: PartKey,
    ) -> &mut Self {
        self.walls.push(Wall {
            x0: x0.min(x1),
            y0: y0.min(y1),
            x1: x0.max(x1),
            y1: y0.max(y1),
            height,
            part: Some(part),
        });
        self
    }

    /// A low ceiling over the rectangle.
    pub fn ceiling(
        &mut self,
        x0: f32,
        y0: f32,
        x1: f32,
        y1: f32,
        posture: NavPosture,
    ) -> &mut Self {
        self.ceilings
            .push(([x0.min(x1), y0.min(y1), x0.max(x1), y0.max(y1)], posture));
        self
    }

    /// The floor over the rectangle at `z` (a platform, a storey, a ramp's step).
    pub fn floor(&mut self, x0: f32, y0: f32, x1: f32, y1: f32, z: f32) -> &mut Self {
        self.floors
            .push(([x0.min(x1), y0.min(y1), x0.max(x1), y0.max(y1)], z));
        self
    }

    /// A ramp along x from `x0` (at the base floor) to `x1` (at `z`), `y0..y1` wide, in steps no taller than 0.3 m.
    pub fn ramp_x(&mut self, x0: f32, x1: f32, y0: f32, y1: f32, z: f32) -> &mut Self {
        let n = ((z - self.floor_z).abs() / 0.3).ceil().max(1.0) as usize;
        let step = (x1 - x0) / n as f32;
        for k in 0..n {
            let a = x0 + step * k as f32;
            let zz = self.floor_z + (z - self.floor_z) * (k + 1) as f32 / n as f32;
            self.floor(a, y0, a + step, y1, zz);
        }
        self
    }

    /// Water over the rectangle.
    pub fn water(&mut self, x0: f32, y0: f32, x1: f32, y1: f32) -> &mut Self {
        self.water
            .push([x0.min(x1), y0.min(y1), x0.max(x1), y0.max(y1)]);
        self
    }

    fn floor_at(&self, x: f32, y: f32) -> f32 {
        let mut z = self.floor_z;
        for (r, fz) in &self.floors {
            if x >= r[0] && x <= r[2] && y >= r[1] && y <= r[3] {
                z = *fz;
            }
        }
        z
    }

    /// The arena (fixed step `dt`) and the agents' world.
    pub fn build(&self, dt: f32) -> Built {
        let bounds = Aabb::new(
            Vec3::new(self.min[0], self.min[1], self.floor_z - 50.0),
            Vec3::new(self.max[0], self.max[1], self.floor_z + 200.0),
        );
        let mut arena = SimArena::new(bounds, dt);
        let nx = ((self.max[0] - self.min[0]) / self.cell).ceil() as usize;
        let ny = ((self.max[1] - self.min[1]) / self.cell).ceil() as usize;
        let mut world = GridWorld::open(self.min, self.cell, nx, ny, self.floor_z);
        if !self.floors.is_empty() {
            let me = self.clone();
            let grid = HeightGrid::flat(self.min, self.cell, nx + 1, ny + 1, self.floor_z)
                .with_heights(move |x, y| me.floor_at(x, y))
                .with_max_step(0.45);
            arena = arena.with_terrain(Arc::new(grid));
            for (r, z) in &self.floors {
                world.set_floor(
                    Aabb::new(Vec3::new(r[0], r[1], -1e9), Vec3::new(r[2], r[3], 1e9)),
                    *z,
                );
            }
        }
        let mut parts: BTreeMap<PartKey, Vec<ObstacleId>> = BTreeMap::new();
        for (k, w) in self.walls.iter().enumerate() {
            let z0 = self.floor_at((w.x0 + w.x1) * 0.5, (w.y0 + w.y1) * 0.5);
            let bx = Aabb::new(
                Vec3::new(w.x0, w.y0, z0 - 0.1),
                Vec3::new(w.x1, w.y1, z0 + w.height),
            );
            let id = ObstacleId(k as u32 + 1);
            arena.add_obstacle(id, bx, true, true);
            let plan = Aabb::new(Vec3::new(w.x0, w.y0, -1e9), Vec3::new(w.x1, w.y1, 1e9));
            world.add_wall(plan, w.height, w.part.map(|p| (p, PartEffect::Breaks)));
            if let Some(p) = w.part {
                parts.entry(p).or_default().push(id);
            }
        }
        for (r, posture) in &self.ceilings {
            let z0 = self.floor_at((r[0] + r[2]) * 0.5, (r[1] + r[3]) * 0.5);
            arena.add_ceiling(
                Aabb::new(
                    Vec3::new(r[0], r[1], z0 - 1.0),
                    Vec3::new(r[2], r[3], z0 + 3.0),
                ),
                *posture,
            );
            world.add_ceiling(
                Aabb::new(Vec3::new(r[0], r[1], -1e9), Vec3::new(r[2], r[3], 1e9)),
                *posture,
            );
        }
        for r in &self.water {
            world.add_water(Aabb::new(
                Vec3::new(r[0], r[1], -1e9),
                Vec3::new(r[2], r[3], 1e9),
            ));
        }
        Built {
            arena,
            world,
            parts,
        }
    }
}

/// Destroys a part in the arena: its obstacles go, and the host's `PartState` event reaches the agents next tick.
pub fn destroy_part(
    arena: &mut SimArena,
    parts: &BTreeMap<PartKey, Vec<ObstacleId>>,
    key: PartKey,
) {
    if let Some(ids) = parts.get(&key) {
        for id in ids {
            arena.remove_obstacle(*id);
        }
    }
    arena.queue_event(WorldEvent::Nav(
        NavEvent::PartState {
            object: key.0,
            part: key.1,
            state: 1,
        }
        .to_record(),
    ));
}
