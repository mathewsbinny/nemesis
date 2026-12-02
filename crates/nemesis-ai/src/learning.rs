//! Deterministic tactical learning: persistent spatial kill-zone memory (`TacticalMemory`),
//! online squad tactic adaptation (`TacticalBandit`), and commander-level `OpponentModel`.

use core::fmt;
use std::collections::BTreeMap;

use nemesis_proto::{Aabb, Vec3, ZoneId};

const MEMORY_MAGIC: [u8; 4] = *b"NEMM";
const MEMORY_VERSION: u16 = 1;

/// Error returned while decoding a persisted `TacticalMemory` snapshot.
#[derive(Clone, Eq, PartialEq, Debug)]
pub enum MemoryError {
    InvalidMagic,
    UnsupportedVersion(u16),
    UnexpectedEof,
    DimensionMismatch,
}

impl fmt::Display for MemoryError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidMagic => write!(f, "invalid tactical memory magic header"),
            Self::UnsupportedVersion(v) => write!(f, "unsupported tactical memory version {v}"),
            Self::UnexpectedEof => write!(f, "unexpected end of tactical memory buffer"),
            Self::DimensionMismatch => write!(f, "tactical memory grid dimensions mismatch"),
        }
    }
}

impl std::error::Error for MemoryError {}

/// Persistent spatial experience memory recording kill-zones, ambush sites, and safe passages.
///
/// Feeds deterministic traversal penalties into `NavGrid2D::find_path_with_cost` so agents learn
/// to avoid proven death traps both within a match and across matches via `encode` / `decode`.
#[derive(Clone, PartialEq, Debug)]
pub struct TacticalMemory {
    origin_x: f32,
    origin_y: f32,
    cell_size: f32,
    width: usize,
    height: usize,
    /// Learned per-cell danger score in `[0.0, 20.0]`.
    danger: Vec<f32>,
}

impl TacticalMemory {
    pub fn new(bounds: Aabb, cell_size: f32) -> Self {
        let width = (((bounds.max.x - bounds.min.x) / cell_size).ceil().max(1.0)) as usize;
        let height = (((bounds.max.y - bounds.min.y) / cell_size).ceil().max(1.0)) as usize;
        Self {
            origin_x: bounds.min.x,
            origin_y: bounds.min.y,
            cell_size,
            width,
            height,
            danger: vec![0.0; width * height],
        }
    }

    /// Records a combat casualty or heavy ambush at `pos`, raising learned danger in `radius`.
    pub fn record_danger(&mut self, pos: Vec3, radius: f32, severity: f32) {
        let r_cells = (radius / self.cell_size).ceil() as isize;
        let Some((cx, cy)) = self.world_to_cell(pos) else {
            return;
        };
        for dy in -r_cells..=r_cells {
            for dx in -r_cells..=r_cells {
                let nx = cx as isize + dx;
                let ny = cy as isize + dy;
                if nx < 0 || ny < 0 {
                    continue;
                }
                let (ux, uy) = (nx as usize, ny as usize);
                if ux >= self.width || uy >= self.height {
                    continue;
                }
                let center = Vec3::new(
                    self.origin_x + (ux as f32 + 0.5) * self.cell_size,
                    self.origin_y + (uy as f32 + 0.5) * self.cell_size,
                    pos.z,
                );
                let dist = center.distance(pos);
                if dist <= radius {
                    let falloff = 1.0 - (dist / radius.max(1e-4));
                    let idx = uy * self.width + ux;
                    self.danger[idx] = (self.danger[idx] + severity * falloff).clamp(0.0, 20.0);
                }
            }
        }
    }

    /// Gently reduces learned danger when an agent traverses `pos` without taking fire.
    pub fn record_safe_passage(&mut self, pos: Vec3, relief: f32) {
        if let Some((x, y)) = self.world_to_cell(pos) {
            let idx = y * self.width + x;
            self.danger[idx] = (self.danger[idx] - relief.max(0.0)).max(0.0);
        }
    }

    /// Returns the learned pathfinding cost penalty at `pos`.
    #[inline]
    pub fn danger_penalty_at(&self, pos: Vec3) -> f32 {
        self.world_to_cell(pos)
            .map_or(0.0, |(x, y)| self.danger[y * self.width + x])
    }

    /// Encodes the learned spatial memory into a compact versioned binary buffer for persistence.
    pub fn encode(&self) -> Vec<u8> {
        let mut out = Vec::with_capacity(26 + self.danger.len() * 4);
        out.extend_from_slice(&MEMORY_MAGIC);
        out.extend_from_slice(&MEMORY_VERSION.to_le_bytes());
        out.extend_from_slice(&self.origin_x.to_bits().to_le_bytes());
        out.extend_from_slice(&self.origin_y.to_bits().to_le_bytes());
        out.extend_from_slice(&self.cell_size.to_bits().to_le_bytes());
        out.extend_from_slice(&(self.width as u32).to_le_bytes());
        out.extend_from_slice(&(self.height as u32).to_le_bytes());
        for &v in &self.danger {
            out.extend_from_slice(&v.to_bits().to_le_bytes());
        }
        out
    }

    /// Decodes a persisted `TacticalMemory` binary buffer.
    pub fn decode(data: &[u8]) -> Result<Self, MemoryError> {
        if data.len() < 26 {
            return Err(MemoryError::UnexpectedEof);
        }
        if data[0..4] != MEMORY_MAGIC {
            return Err(MemoryError::InvalidMagic);
        }
        let version = u16::from_le_bytes([data[4], data[5]]);
        if version != MEMORY_VERSION {
            return Err(MemoryError::UnsupportedVersion(version));
        }
        let origin_x = f32::from_bits(u32::from_le_bytes([data[6], data[7], data[8], data[9]]));
        let origin_y = f32::from_bits(u32::from_le_bytes([data[10], data[11], data[12], data[13]]));
        let cell_size =
            f32::from_bits(u32::from_le_bytes([data[14], data[15], data[16], data[17]]));
        let width = u32::from_le_bytes([data[18], data[19], data[20], data[21]]) as usize;
        let height = u32::from_le_bytes([data[22], data[23], data[24], data[25]]) as usize;

        let expected_cells = width
            .checked_mul(height)
            .ok_or(MemoryError::DimensionMismatch)?;
        let expected_len = 26 + expected_cells * 4;
        if data.len() < expected_len {
            return Err(MemoryError::UnexpectedEof);
        }

        let mut danger = Vec::with_capacity(expected_cells);
        let mut pos = 26;
        for _ in 0..expected_cells {
            let val = f32::from_bits(u32::from_le_bytes([
                data[pos],
                data[pos + 1],
                data[pos + 2],
                data[pos + 3],
            ]));
            danger.push(val);
            pos += 4;
        }

        Ok(Self {
            origin_x,
            origin_y,
            cell_size,
            width,
            height,
            danger,
        })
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

/// High-level squad tactical plays evaluated by `TacticalBandit`.
#[derive(Copy, Clone, Eq, PartialEq, Ord, PartialOrd, Hash, Debug)]
pub enum TacticalPlay {
    FlankLeft,
    FlankRight,
    FrontalSuppress,
    CautiousAdvance,
}

#[derive(Copy, Clone, Debug)]
struct ArmStats {
    ema_reward: f32,
    attempts: u32,
}

/// Deterministic online multi-armed bandit (EMA + UCB1) for adapting squad tactics based on
/// observed engagement outcomes.
#[derive(Clone, Debug)]
pub struct TacticalBandit {
    alpha: f32,
    exploration: f32,
    total_attempts: u32,
    arms: BTreeMap<TacticalPlay, ArmStats>,
}

impl Default for TacticalBandit {
    fn default() -> Self {
        Self::new(0.35, 0.25)
    }
}

impl TacticalBandit {
    pub fn new(alpha: f32, exploration: f32) -> Self {
        let mut arms = BTreeMap::new();
        for play in [
            TacticalPlay::FlankLeft,
            TacticalPlay::FlankRight,
            TacticalPlay::FrontalSuppress,
            TacticalPlay::CautiousAdvance,
        ] {
            arms.insert(
                play,
                ArmStats {
                    ema_reward: 0.5,
                    attempts: 0,
                },
            );
        }
        Self {
            alpha: alpha.clamp(0.05, 1.0),
            exploration: exploration.max(0.0),
            total_attempts: 0,
            arms,
        }
    }

    /// Updates the learned value of `play` with an observed outcome reward in `[0.0, 1.0]`.
    pub fn record_outcome(&mut self, play: TacticalPlay, reward: f32) {
        let r = reward.clamp(0.0, 1.0);
        self.total_attempts += 1;
        let entry = self.arms.entry(play).or_insert(ArmStats {
            ema_reward: 0.5,
            attempts: 0,
        });
        entry.attempts += 1;
        entry.ema_reward = (1.0 - self.alpha) * entry.ema_reward + self.alpha * r;
    }

    /// Selects the highest-scoring play using deterministic UCB1 exploration + EMA exploitation.
    pub fn select_play(&self) -> TacticalPlay {
        let ln_total = ((self.total_attempts as f32) + 1.0).ln().max(0.0);
        let mut best: Option<(TacticalPlay, f32)> = None;
        for (&play, stats) in &self.arms {
            let bonus = self.exploration * (ln_total / ((stats.attempts as f32) + 1.0)).sqrt();
            let score = stats.ema_reward + bonus;
            let better = match best {
                Some((_, best_s)) => score > best_s,
                None => true,
            };
            if better {
                best = Some((play, score));
            }
        }
        best.map_or(TacticalPlay::FlankLeft, |(p, _)| p)
    }

    /// Returns the preferred flank side sign (`+1.0` for left, `-1.0` for right).
    pub fn preferred_flank_sign(&self) -> f32 {
        let left = self
            .arms
            .get(&TacticalPlay::FlankLeft)
            .map_or(0.5, |s| s.ema_reward);
        let right = self
            .arms
            .get(&TacticalPlay::FlankRight)
            .map_or(0.5, |s| s.ema_reward);
        if left >= right { 1.0 } else { -1.0 }
    }
}

/// Commander-level opponent pattern tracker recording recurring enemy pressure per objective zone.
#[derive(Clone, Default, Debug)]
pub struct OpponentModel {
    zone_pressure: BTreeMap<ZoneId, f32>,
}

impl OpponentModel {
    pub fn new() -> Self {
        Self::default()
    }

    /// Records observed enemy pressure/activity at `zone` using exponential smoothing.
    pub fn record_enemy_activity(&mut self, zone: ZoneId, intensity: f32) {
        let entry = self.zone_pressure.entry(zone).or_insert(0.0);
        *entry = (0.7 * *entry + 0.3 * intensity.max(0.0)).clamp(0.0, 5.0);
    }

    /// Returns learned expected enemy pressure at `zone` for proactive commander defense.
    #[inline]
    pub fn expected_pressure(&self, zone: ZoneId) -> f32 {
        self.zone_pressure.get(&zone).copied().unwrap_or(0.0)
    }

    /// Returns the zone the opponent has pressured most consistently.
    pub fn most_targeted_zone(&self) -> Option<ZoneId> {
        let mut best: Option<(ZoneId, f32)> = None;
        for (&z, &p) in &self.zone_pressure {
            let better = match best {
                Some((_, best_p)) => p > best_p,
                None => true,
            };
            if better {
                best = Some((z, p));
            }
        }
        best.map(|(z, _)| z)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tactical_memory_roundtrips_binary_persistence() {
        let bounds = Aabb::new(Vec3::new(-20.0, -20.0, 0.0), Vec3::new(20.0, 20.0, 5.0));
        let mut mem = TacticalMemory::new(bounds, 2.0);
        mem.record_danger(Vec3::new(0.0, 0.0, 1.0), 4.0, 8.0);
        assert!(mem.danger_penalty_at(Vec3::new(0.0, 0.0, 1.0)) > 4.0);

        let bytes = mem.encode();
        let decoded = TacticalMemory::decode(&bytes);
        assert_eq!(decoded, Ok(mem));
    }

    #[test]
    fn tactical_bandit_adapts_away_from_failing_flank() {
        let mut bandit = TacticalBandit::new(0.4, 0.1);
        for _ in 0..5 {
            bandit.record_outcome(TacticalPlay::FlankLeft, 0.05);
            bandit.record_outcome(TacticalPlay::FlankRight, 0.95);
        }
        assert_eq!(bandit.select_play(), TacticalPlay::FlankRight);
        assert!(bandit.preferred_flank_sign() < 0.0);
    }
}
