//! Deterministic tactical learning: persistent spatial kill-zone memory (`TacticalMemory`),
//! online squad tactic adaptation (`TacticalBandit`), and commander-level `OpponentModel`.

use core::fmt;
use nemesis_proto::fmath::DetMath;
use std::collections::BTreeMap;

use nemesis_proto::{Aabb, Vec3, ZoneId};

const MEMORY_MAGIC: [u8; 4] = *b"NEMM";
const MEMORY_VERSION: u16 = 2;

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

/// Learned stuck-spot escape record (Phoenix Layer 2).
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct StuckEscapeRecord {
    pub position: Vec3,
    pub escape_dir: Vec3,
    pub jump_required: bool,
    pub encounters: u32,
}

/// Learned vantage/overwatch perch record (Phoenix Layer 4).
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct PerchRecord {
    pub position: Vec3,
    pub score: f32,
    pub uses: u32,
}

/// Persistent 4-layer Phoenix-style spatial experience memory:
/// 1. **Death Zones**: per-cell learned danger penalty (`danger`).
/// 2. **Stuck Spots & Escapes**: learned escape vectors + jump hints (`stuck_escapes`).
/// 3. **Human Routes**: observed human traversal heatmap discounting A* cost (`human_routes`).
/// 4. **Perches**: proven elevated/covered overwatch vantage points (`perches`).
///
/// Feeds deterministic traversal costs and tactical hints both within and across matches via
/// `encode` / `decode`.
#[derive(Clone, PartialEq, Debug)]
pub struct TacticalMemory {
    origin_x: f32,
    origin_y: f32,
    cell_size: f32,
    width: usize,
    height: usize,
    /// Layer 1: Learned per-cell danger score in `[0.0, 20.0]`.
    danger: Vec<f32>,
    /// Layer 3: Observed human route traversal heat in `[0.0, 5.0]`.
    human_routes: Vec<f32>,
    /// Layer 2: Learned stuck spots and their verified escape directions.
    stuck_escapes: Vec<StuckEscapeRecord>,
    /// Layer 4: Learned high-value overwatch perches.
    perches: Vec<PerchRecord>,
}

impl TacticalMemory {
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
            danger: vec![0.0; len],
            human_routes: vec![0.0; len],
            stuck_escapes: Vec::new(),
            perches: Vec::new(),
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

    /// Returns the net learned pathfinding cost adjustment at `pos`:
    /// adds death-zone danger penalty and subtracts a bounded discount for proven human routes.
    #[inline]
    pub fn danger_penalty_at(&self, pos: Vec3) -> f32 {
        self.world_to_cell(pos).map_or(0.0, |(x, y)| {
            let idx = y * self.width + x;
            let danger = self.danger[idx];
            let human_discount = (self.human_routes[idx] * 0.15).min(0.45);
            (danger - human_discount).max(0.0)
        })
    }

    /// Layer 3: Records an observed human (non-autonomous) traversal at `pos`.
    pub fn record_human_route(&mut self, pos: Vec3, weight: f32) {
        if let Some((x, y)) = self.world_to_cell(pos) {
            let idx = y * self.width + x;
            self.human_routes[idx] = (self.human_routes[idx] + weight.max(0.0)).min(5.0);
        }
    }

    /// Returns the learned human-route heat at `pos` in `[0.0, 5.0]`.
    #[inline]
    pub fn human_route_heat_at(&self, pos: Vec3) -> f32 {
        self.world_to_cell(pos)
            .map_or(0.0, |(x, y)| self.human_routes[y * self.width + x])
    }

    /// Layer 2: Records a stuck spot and its verified escape direction + jump hint.
    pub fn record_stuck_escape(&mut self, pos: Vec3, escape_dir: Vec3, jump_required: bool) {
        let dir = escape_dir.normalize_or_zero();
        if let Some(existing) = self
            .stuck_escapes
            .iter_mut()
            .find(|r| r.position.distance(pos) < 2.0)
        {
            existing.escape_dir = dir;
            existing.jump_required |= jump_required;
            existing.encounters += 1;
        } else if self.stuck_escapes.len() < 256 {
            self.stuck_escapes.push(StuckEscapeRecord {
                position: pos,
                escape_dir: dir,
                jump_required,
                encounters: 1,
            });
        }
    }

    /// Queries whether `pos` is near a known stuck spot and returns its learned escape hint.
    pub fn query_stuck_escape(&self, pos: Vec3, radius: f32) -> Option<StuckEscapeRecord> {
        let mut best: Option<(StuckEscapeRecord, f32)> = None;
        for &rec in &self.stuck_escapes {
            let d = rec.position.distance(pos);
            if d <= radius && best.is_none_or(|(_, bd)| d < bd) {
                best = Some((rec, d));
            }
        }
        best.map(|(r, _)| r)
    }

    /// Layer 4: Records a successful overwatch/vantage perch position.
    pub fn record_perch(&mut self, pos: Vec3, reward: f32) {
        if let Some(existing) = self
            .perches
            .iter_mut()
            .find(|p| p.position.distance(pos) < 3.0)
        {
            existing.score = (existing.score + reward.max(0.0)).min(20.0);
            existing.uses += 1;
        } else if self.perches.len() < 256 {
            self.perches.push(PerchRecord {
                position: pos,
                score: reward.clamp(0.1, 20.0),
                uses: 1,
            });
        }
    }

    /// Returns the highest-scoring learned perch within `search_radius` of `origin`.
    pub fn best_perch_near(&self, origin: Vec3, search_radius: f32) -> Option<PerchRecord> {
        let mut best: Option<PerchRecord> = None;
        for &p in &self.perches {
            if origin.distance(p.position) <= search_radius
                && best.is_none_or(|b| p.score > b.score)
            {
                best = Some(p);
            }
        }
        best
    }

    /// Encodes all 4 Phoenix learning layers into a compact versioned binary buffer.
    pub fn encode(&self) -> Vec<u8> {
        let mut out = Vec::with_capacity(
            34 + self.danger.len() * 8 + self.stuck_escapes.len() * 29 + self.perches.len() * 20,
        );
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
        for &v in &self.human_routes {
            out.extend_from_slice(&v.to_bits().to_le_bytes());
        }
        out.extend_from_slice(&(self.stuck_escapes.len() as u32).to_le_bytes());
        for s in &self.stuck_escapes {
            for f in [
                s.position.x,
                s.position.y,
                s.position.z,
                s.escape_dir.x,
                s.escape_dir.y,
                s.escape_dir.z,
            ] {
                out.extend_from_slice(&f.to_bits().to_le_bytes());
            }
            out.push(u8::from(s.jump_required));
            out.extend_from_slice(&s.encounters.to_le_bytes());
        }
        out.extend_from_slice(&(self.perches.len() as u32).to_le_bytes());
        for p in &self.perches {
            for f in [p.position.x, p.position.y, p.position.z, p.score] {
                out.extend_from_slice(&f.to_bits().to_le_bytes());
            }
            out.extend_from_slice(&p.uses.to_le_bytes());
        }
        out
    }

    /// Decodes a persisted 4-layer `TacticalMemory` binary buffer.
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

        let mut pos = 6usize;
        let read_u32 = |pos: &mut usize| -> Result<u32, MemoryError> {
            if *pos + 4 > data.len() {
                return Err(MemoryError::UnexpectedEof);
            }
            let v =
                u32::from_le_bytes([data[*pos], data[*pos + 1], data[*pos + 2], data[*pos + 3]]);
            *pos += 4;
            Ok(v)
        };
        let read_f32 =
            |pos: &mut usize| -> Result<f32, MemoryError> { Ok(f32::from_bits(read_u32(pos)?)) };

        let origin_x = read_f32(&mut pos)?;
        let origin_y = read_f32(&mut pos)?;
        let cell_size = read_f32(&mut pos)?;
        let width = read_u32(&mut pos)? as usize;
        let height = read_u32(&mut pos)? as usize;

        let expected_cells = width
            .checked_mul(height)
            .ok_or(MemoryError::DimensionMismatch)?;

        let mut danger = Vec::with_capacity(expected_cells);
        for _ in 0..expected_cells {
            danger.push(read_f32(&mut pos)?);
        }
        let mut human_routes = Vec::with_capacity(expected_cells);
        for _ in 0..expected_cells {
            human_routes.push(read_f32(&mut pos)?);
        }

        let stuck_len = read_u32(&mut pos)? as usize;
        let mut stuck_escapes = Vec::with_capacity(stuck_len.min(256));
        for _ in 0..stuck_len {
            let px = read_f32(&mut pos)?;
            let py = read_f32(&mut pos)?;
            let pz = read_f32(&mut pos)?;
            let dx = read_f32(&mut pos)?;
            let dy = read_f32(&mut pos)?;
            let dz = read_f32(&mut pos)?;
            if pos >= data.len() {
                return Err(MemoryError::UnexpectedEof);
            }
            let jump_required = data[pos] != 0;
            pos += 1;
            let encounters = read_u32(&mut pos)?;
            stuck_escapes.push(StuckEscapeRecord {
                position: Vec3::new(px, py, pz),
                escape_dir: Vec3::new(dx, dy, dz),
                jump_required,
                encounters,
            });
        }

        let perch_len = read_u32(&mut pos)? as usize;
        let mut perches = Vec::with_capacity(perch_len.min(256));
        for _ in 0..perch_len {
            let px = read_f32(&mut pos)?;
            let py = read_f32(&mut pos)?;
            let pz = read_f32(&mut pos)?;
            let score = read_f32(&mut pos)?;
            let uses = read_u32(&mut pos)?;
            perches.push(PerchRecord {
                position: Vec3::new(px, py, pz),
                score,
                uses,
            });
        }

        Ok(Self {
            origin_x,
            origin_y,
            cell_size,
            width,
            height,
            danger,
            human_routes,
            stuck_escapes,
            perches,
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
        let ln_total = ((self.total_attempts as f32) + 1.0).det_ln().max(0.0);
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
