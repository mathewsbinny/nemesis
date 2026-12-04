//! Non-omniscient per-agent perception and decaying belief state.

use std::collections::BTreeMap;

use nemesis_core::WorldView;
use nemesis_proto::{EntityId, EntityStateFlags, FactionId, Tick, Vec3, WorldEvent};

/// Sensory capabilities of an individual agent.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct SensorConfig {
    /// Maximum visual detection range in meters.
    pub vision_range: f32,
    /// Cosine of the half-FOV angle (e.g., `0.0` = 180 deg FOV, `-1.0` = 360 deg).
    pub vision_cos_half_fov: f32,
    /// Maximum auditory detection range in meters (scaled by sound loudness).
    pub hearing_range: f32,
    /// Number of ticks before an unobserved contact decays to zero confidence.
    pub memory_decay_ticks: u64,
}

impl Default for SensorConfig {
    fn default() -> Self {
        Self {
            vision_range: 60.0,
            vision_cos_half_fov: 0.25, // ~151 deg total horizontal FOV
            hearing_range: 45.0,
            memory_decay_ticks: 150, // 5 seconds at 30 Hz
        }
    }
}

/// How a contact was most recently sensed.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub enum ContactSource {
    Visual,
    Auditory,
    Damage,
    Report,
}

/// Single perceived contact stored in an agent's `BeliefState`.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct ContactRecord {
    pub entity_id: EntityId,
    pub faction: Option<FactionId>,
    pub last_known_pos: Vec3,
    pub last_known_vel: Vec3,
    pub last_sensed_tick: Tick,
    pub confidence: f32,
    pub currently_visible: bool,
    pub source: ContactSource,
    pub threat_score: f32,
}

/// Per-agent belief state: tracks only sensed or reported contacts, never raw ground truth.
#[derive(Clone, Default, Debug)]
pub struct BeliefState {
    contacts: BTreeMap<EntityId, ContactRecord>,
    last_damaged_tick: Option<Tick>,
    last_damage_from: Option<Vec3>,
}

impl BeliefState {
    pub fn new() -> Self {
        Self::default()
    }

    /// Updates this agent's belief state from visual, auditory, and damage stimuli.
    pub fn update(
        &mut self,
        self_entity: EntityId,
        self_faction: FactionId,
        sensor: &SensorConfig,
        world: &WorldView<'_>,
    ) {
        let Some(self_tf) = world.components.transforms.get(self_entity) else {
            return;
        };
        let my_pos = self_tf.position;
        let forward = Vec3::new(self_tf.yaw_rad.cos(), self_tf.yaw_rad.sin(), 0.0);

        // 1. Decay existing contacts and reset visibility flags.
        let mut expired = Vec::new();
        for (&id, rec) in &mut self.contacts {
            rec.currently_visible = false;
            let age = world.tick.0.saturating_sub(rec.last_sensed_tick.0);
            if age >= sensor.memory_decay_ticks {
                expired.push(id);
            } else if age > 0 {
                let frac = 1.0 - (age as f32 / sensor.memory_decay_ticks as f32);
                rec.confidence = rec.confidence.min(frac.clamp(0.0, 1.0));
            }
        }
        for id in expired {
            self.contacts.remove(&id);
        }

        // 2. Visual sweep using 0-tick local SpatialProxy LOS + FOV + range.
        for (other_id, other_tf) in world.components.transforms.sorted_entries() {
            if other_id == self_entity {
                continue;
            }
            let flags = world
                .components
                .flags
                .get(other_id)
                .copied()
                .unwrap_or(EntityStateFlags::NONE);
            if !flags.contains(EntityStateFlags::ALIVE) {
                self.contacts.remove(&other_id);
                continue;
            }
            let other_faction = world.components.factions.get(other_id).copied();
            // Allies and entities of no side (an empty vehicle, a spectator) are not contacts.
            if !self_faction.hostile_to(other_faction) {
                continue;
            }

            let delta = other_tf.position - my_pos;
            let dist = delta.length();
            if dist > sensor.vision_range || dist < 1e-4 {
                continue;
            }

            let dir = delta.scale(1.0 / dist);
            let flat_dir = Vec3::new(dir.x, dir.y, 0.0).normalize_or_zero();
            if flat_dir.dot(forward) < sensor.vision_cos_half_fov {
                continue;
            }

            if world.spatial.has_line_of_sight(my_pos, other_tf.position) {
                let vel = world
                    .components
                    .velocities
                    .get(other_id)
                    .copied()
                    .unwrap_or(Vec3::ZERO);
                let threat = compute_threat_score(dist, 1.0, true, sensor.vision_range);
                self.contacts.insert(
                    other_id,
                    ContactRecord {
                        entity_id: other_id,
                        faction: other_faction,
                        last_known_pos: other_tf.position,
                        last_known_vel: vel,
                        last_sensed_tick: world.tick,
                        confidence: 1.0,
                        currently_visible: true,
                        source: ContactSource::Visual,
                        threat_score: threat,
                    },
                );
            }
        }

        // 3. Auditory and tactile/damage events.
        for event in world.events {
            match *event {
                WorldEvent::SoundEmitted {
                    source,
                    position,
                    loudness,
                } => {
                    let Some(src_id) = source else {
                        continue;
                    };
                    if src_id == self_entity {
                        continue;
                    }
                    if !self_faction.hostile_to(world.components.factions.get(src_id).copied()) {
                        continue;
                    }
                    let dist = my_pos.distance(position);
                    if dist <= sensor.hearing_range * loudness.max(0.1) {
                        let entry = self.contacts.entry(src_id).or_insert(ContactRecord {
                            entity_id: src_id,
                            faction: world.components.factions.get(src_id).copied(),
                            last_known_pos: position,
                            last_known_vel: Vec3::ZERO,
                            last_sensed_tick: world.tick,
                            confidence: 0.65,
                            currently_visible: false,
                            source: ContactSource::Auditory,
                            threat_score: 0.0,
                        });
                        if !entry.currently_visible {
                            entry.last_known_pos = position;
                            entry.last_sensed_tick = world.tick;
                            entry.confidence = entry.confidence.max(0.65);
                            entry.source = ContactSource::Auditory;
                        }
                    }
                }
                WorldEvent::DamageTaken {
                    victim,
                    attacker,
                    impact_pos,
                    ..
                } if victim == self_entity => {
                    self.last_damaged_tick = Some(world.tick);
                    self.last_damage_from = Some(impact_pos);
                    if let Some(att_id) = attacker {
                        let att_pos = world
                            .components
                            .transforms
                            .get(att_id)
                            .map_or(impact_pos, |t| t.position);
                        let entry = self.contacts.entry(att_id).or_insert(ContactRecord {
                            entity_id: att_id,
                            faction: world.components.factions.get(att_id).copied(),
                            last_known_pos: att_pos,
                            last_known_vel: Vec3::ZERO,
                            last_sensed_tick: world.tick,
                            confidence: 0.85,
                            currently_visible: false,
                            source: ContactSource::Damage,
                            threat_score: 0.0,
                        });
                        entry.last_known_pos = att_pos;
                        entry.last_sensed_tick = world.tick;
                        entry.confidence = entry.confidence.max(0.85);
                        if !entry.currently_visible {
                            entry.source = ContactSource::Damage;
                        }
                    }
                }
                _ => {}
            }
        }

        // 4. Refresh threat scores for all retained contacts.
        for rec in self.contacts.values_mut() {
            let dist = my_pos.distance(rec.last_known_pos);
            rec.threat_score = compute_threat_score(
                dist,
                rec.confidence,
                rec.currently_visible,
                sensor.vision_range,
            );
        }
    }

    /// Ingests a contact shared via squad/echelon radio report without overriding live visuals.
    pub fn ingest_report(&mut self, mut rec: ContactRecord, current_tick: Tick) {
        rec.currently_visible = false;
        rec.source = ContactSource::Report;
        rec.confidence = (rec.confidence * 0.85).clamp(0.1, 0.9);
        if rec.last_sensed_tick.0 == 0 {
            rec.last_sensed_tick = current_tick;
        }
        match self.contacts.get_mut(&rec.entity_id) {
            Some(existing) if existing.currently_visible => {}
            Some(existing) => {
                if rec.last_sensed_tick > existing.last_sensed_tick
                    || rec.confidence > existing.confidence
                {
                    *existing = rec;
                }
            }
            None => {
                self.contacts.insert(rec.entity_id, rec);
            }
        }
    }

    /// Returns the highest-threat contact, tie-breaking deterministically by `EntityId`.
    pub fn primary_threat(&self) -> Option<&ContactRecord> {
        let mut best: Option<&ContactRecord> = None;
        for rec in self.contacts.values() {
            let is_better = match best {
                Some(b) => rec.threat_score > b.threat_score,
                None => true,
            };
            if is_better {
                best = Some(rec);
            }
        }
        best
    }

    /// Returns `true` if the agent took damage within the last `window_ticks`.
    pub fn recently_damaged(&self, current_tick: Tick, window_ticks: u64) -> bool {
        self.last_damaged_tick
            .is_some_and(|t| current_tick.0.saturating_sub(t.0) <= window_ticks)
    }

    #[inline]
    pub fn contacts(&self) -> impl Iterator<Item = &ContactRecord> {
        self.contacts.values()
    }

    #[inline]
    pub fn contact_count(&self) -> usize {
        self.contacts.len()
    }
}

fn compute_threat_score(dist: f32, confidence: f32, visible: bool, max_range: f32) -> f32 {
    let proximity = (1.0 - (dist / max_range.max(1.0))).clamp(0.05, 1.0);
    let vis_mult = if visible { 1.5 } else { 0.8 };
    (proximity * confidence * vis_mult).clamp(0.0, 1.5)
}
