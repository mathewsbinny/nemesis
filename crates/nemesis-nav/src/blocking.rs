//! Area costs and timed runtime blocking (ROADMAP 11.1, round BOT-44).
//!
//! - **Area costs**: semantic polygon flags price traversal without forbidding it: a breachable barrier
//!   ([`FENCE_COST`], 4x), a steep slope a soldier would slide down ([`STEEP_SLOPE_COST`], 3x), water waded or
//!   driven through by a land domain ([`WATER_COST`], 10x).
//! - **Runtime blocks** ([`AreaBlocks`]): circles that penalise the ground under them until a tick, so an unbreakable
//!   barrier or a live stuck spot is routed around without rebuilding any mesh. `NavMesh` prices its polygons with
//!   them; nemesis-ai's planning overlay prices any `NavWorld`'s plans with them (a per-point cost, so a backend
//!   with its own mesh needs no change).

use nemesis_proto::Vec3;

/// Traversal cost multiplier of a breachable barrier (ROADMAP 11.1: `FENCE` at 4x).
pub const FENCE_COST: f32 = 4.0;
/// Traversal cost multiplier of a steep slope (ROADMAP 11.1: `STEEP_SLOPE` at 3x, against sliding down hillsides).
pub const STEEP_SLOPE_COST: f32 = 3.0;
/// Traversal cost multiplier of water for a land domain (ROADMAP 11.1: `WATER` at 10x).
pub const WATER_COST: f32 = 10.0;
/// Traversal cost multiplier inside a runtime block [E]: the roadmap asks for a penalty, not a wall (a block that
/// covers the only way must still route), so a blocked area costs as much as a long detour.
pub const BLOCKED_COST: f32 = 25.0;

/// One timed block.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct AreaBlock {
    pub center: Vec3,
    pub radius: f32,
    /// The tick the block lapses at (exclusive).
    pub until: u64,
}

/// Timed runtime blocks (see the module documentation). Deterministic: blocks keep their insertion order.
#[derive(Clone, PartialEq, Default, Debug)]
pub struct AreaBlocks {
    blocks: Vec<AreaBlock>,
    now: u64,
    /// Moves whenever a block is added, removed or lapses (plans priced before may be stale).
    version: u64,
}

impl AreaBlocks {
    pub fn new() -> Self {
        Self::default()
    }

    /// Advances the clock to `now` and drops the blocks that lapsed; true if any did.
    pub fn set_now(&mut self, now: u64) -> bool {
        self.now = self.now.max(now);
        let before = self.blocks.len();
        let t = self.now;
        self.blocks.retain(|b| b.until > t);
        let lapsed = self.blocks.len() != before;
        if lapsed {
            self.version += 1;
        }
        lapsed
    }

    pub fn now(&self) -> u64 {
        self.now
    }

    /// Blocks a circle (plan) of `radius` metres around `pos` for `duration_ticks` from now. A block whose centre is
    /// within the new one's radius is replaced (extended), so repeated stuck reports at one spot do not pile up.
    pub fn block_area(&mut self, pos: Vec3, radius: f32, duration_ticks: u64) {
        let radius = radius.max(0.1);
        let until = self.now.saturating_add(duration_ticks.max(1));
        if let Some(b) = self
            .blocks
            .iter_mut()
            .find(|b| plan_distance(b.center, pos) <= radius.max(b.radius))
        {
            b.center = pos;
            b.radius = b.radius.max(radius);
            b.until = b.until.max(until);
        } else {
            self.blocks.push(AreaBlock {
                center: pos,
                radius,
                until,
            });
        }
        self.version += 1;
    }

    /// Lifts every block whose centre lies within `radius` metres (plan) of `pos`; returns how many.
    pub fn unblock_area(&mut self, pos: Vec3, radius: f32) -> usize {
        let before = self.blocks.len();
        self.blocks
            .retain(|b| plan_distance(b.center, pos) > radius.max(0.0));
        let n = before - self.blocks.len();
        if n > 0 {
            self.version += 1;
        }
        n
    }

    /// Whether a point lies in a live block.
    pub fn is_blocked(&self, p: Vec3) -> bool {
        self.blocks
            .iter()
            .any(|b| b.until > self.now && plan_distance(b.center, p) <= b.radius)
    }

    /// The cost multiplier at a point: [`BLOCKED_COST`] inside a live block, else 1.
    pub fn cost_at(&self, p: Vec3) -> f32 {
        if self.is_blocked(p) {
            BLOCKED_COST
        } else {
            1.0
        }
    }

    /// The live blocks.
    pub fn blocks(&self) -> &[AreaBlock] {
        &self.blocks
    }

    pub fn is_empty(&self) -> bool {
        self.blocks.is_empty()
    }

    pub fn version(&self) -> u64 {
        self.version
    }
}

#[inline]
fn plan_distance(a: Vec3, b: Vec3) -> f32 {
    Vec3::new(a.x - b.x, a.y - b.y, 0.0).length()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn blocks_lapse_and_merge() {
        let mut b = AreaBlocks::new();
        b.set_now(10);
        b.block_area(Vec3::new(5.0, 5.0, 0.0), 2.0, 30);
        assert!(b.is_blocked(Vec3::new(6.0, 5.0, 3.0)));
        assert!(!b.is_blocked(Vec3::new(8.0, 5.0, 0.0)));
        assert_eq!(b.cost_at(Vec3::new(5.0, 5.0, 0.0)), BLOCKED_COST);
        // A second report at the same spot extends the first instead of stacking.
        b.block_area(Vec3::new(5.5, 5.0, 0.0), 1.0, 60);
        assert_eq!(b.blocks().len(), 1);
        assert_eq!(b.blocks()[0].until, 70);
        assert!(!b.set_now(69));
        assert!(b.set_now(70));
        assert!(b.is_empty());
    }

    #[test]
    fn unblock_lifts_only_nearby_blocks() {
        let mut b = AreaBlocks::new();
        b.block_area(Vec3::new(0.0, 0.0, 0.0), 1.0, 100);
        b.block_area(Vec3::new(20.0, 0.0, 0.0), 1.0, 100);
        let v = b.version();
        assert_eq!(b.unblock_area(Vec3::new(0.5, 0.0, 0.0), 1.0), 1);
        assert!(b.version() > v);
        assert_eq!(b.blocks().len(), 1);
        assert_eq!(b.unblock_area(Vec3::new(0.0, 0.0, 0.0), 1.0), 0);
    }
}
