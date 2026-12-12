//! Compact, versioned binary `.nemreplay` recording and decoding.

use core::fmt;

use crate::ids::{EntityId, FactionId, ObstacleId, Tick, WorldSeed, ZoneId};
use crate::math::{Aabb, Transform, Vec3};
use crate::protocol::{
    CURRENT_PROTOCOL_VERSION, EntitySpawn, EntityStateFlags, EntityUpdate, HostCapabilities,
    LocomotionDomain, NavEventRecord, ObstacleDelta, ProtocolVersion, SpatialQueryResponse,
    WorldEvent, WorldStepInput,
};

const REPLAY_MAGIC: [u8; 4] = *b"NEMR";

/// The first protocol whose frames may carry the updates' sides and domains (frame tag 2).
const IDENTITY_UPDATES: ProtocolVersion = ProtocolVersion { major: 0, minor: 5 };
const UPDATE_HAS_FACTION: u8 = 1 << 0;
const UPDATE_HAS_DOMAIN: u8 = 1 << 1;

/// Error returned while decoding a `.nemreplay` binary stream.
#[derive(Clone, Eq, PartialEq, Debug)]
pub enum ReplayError {
    InvalidMagic,
    IncompatibleVersion {
        expected: ProtocolVersion,
        found: ProtocolVersion,
    },
    UnexpectedEof,
    InvalidTag {
        context: &'static str,
        tag: u8,
    },
}

impl fmt::Display for ReplayError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidMagic => write!(f, "invalid replay magic header"),
            Self::IncompatibleVersion { expected, found } => write!(
                f,
                "incompatible replay protocol version: expected {}.{}, found {}.{}",
                expected.major, expected.minor, found.major, found.minor
            ),
            Self::UnexpectedEof => write!(f, "unexpected end of replay stream"),
            Self::InvalidTag { context, tag } => {
                write!(f, "invalid discriminant tag {tag} in {context}")
            }
        }
    }
}

impl std::error::Error for ReplayError {}

/// Metadata header stored at the start of every `.nemreplay` file.
#[derive(Clone, Eq, PartialEq, Debug)]
pub struct ReplayHeader {
    pub protocol_version: ProtocolVersion,
    pub seed: WorldSeed,
    pub capabilities: HostCapabilities,
}

/// Single recorded simulation tick and optional expected post-step state hash.
#[derive(Clone, PartialEq, Debug)]
pub struct ReplayFrame {
    pub input: WorldStepInput,
    pub expected_state_hash: Option<u64>,
}

/// Complete deterministic replay recording.
#[derive(Clone, PartialEq, Debug)]
pub struct ReplayFile {
    pub header: ReplayHeader,
    pub frames: Vec<ReplayFrame>,
}

impl ReplayFile {
    /// Encodes the replay into a deterministic little-endian binary buffer.
    pub fn encode(&self) -> Vec<u8> {
        let mut w = Writer::default();
        w.bytes(&REPLAY_MAGIC);
        w.u16(self.header.protocol_version.major);
        w.u16(self.header.protocol_version.minor);
        w.u64(self.header.seed.0);
        w.bool(self.header.capabilities.provides_spatial_proxy);
        w.bool(self.header.capabilities.supports_host_raycasts);
        w.bool(self.header.capabilities.supports_dynamic_obstacles);
        w.bool(self.header.capabilities.supports_vehicles);

        // Protocol 0.5: a frame whose updates carry a side or a domain ends in tag 2 (the hash option, then the
        // updates' sides and domains in update order), which a 0.4 reader refuses cleanly; any other frame is the
        // 0.4 layout. A stream headed older than 0.5 cannot carry them and leaves them out.
        let identity = self.header.protocol_version >= IDENTITY_UPDATES;
        w.u32(self.frames.len() as u32);
        for frame in &self.frames {
            encode_input(&mut w, &frame.input);
            let updates = &frame.input.updates;
            if identity
                && updates
                    .iter()
                    .any(|u| u.faction.is_some() || u.domain.is_some())
            {
                w.u8(2);
                encode_hash(&mut w, frame.expected_state_hash);
                for u in updates {
                    let mut has = 0;
                    if u.faction.is_some() {
                        has |= UPDATE_HAS_FACTION;
                    }
                    if u.domain.is_some() {
                        has |= UPDATE_HAS_DOMAIN;
                    }
                    w.u8(has);
                    if let Some(f) = u.faction {
                        w.u16(f.0);
                    }
                    if let Some(d) = u.domain {
                        w.u8(d as u8);
                    }
                }
            } else {
                encode_hash(&mut w, frame.expected_state_hash);
            }
        }
        w.buf
    }

    /// Decodes a `.nemreplay` binary buffer, validating magic and protocol major version.
    pub fn decode(data: &[u8]) -> Result<Self, ReplayError> {
        let mut r = Reader::new(data);
        let magic = r.fixed_bytes::<4>()?;
        if magic != REPLAY_MAGIC {
            return Err(ReplayError::InvalidMagic);
        }
        let version = ProtocolVersion {
            major: r.u16()?,
            minor: r.u16()?,
        };
        if version.major != CURRENT_PROTOCOL_VERSION.major {
            return Err(ReplayError::IncompatibleVersion {
                expected: CURRENT_PROTOCOL_VERSION,
                found: version,
            });
        }

        let seed = WorldSeed(r.u64()?);
        let capabilities = HostCapabilities {
            protocol_version: version,
            provides_spatial_proxy: r.bool()?,
            supports_host_raycasts: r.bool()?,
            supports_dynamic_obstacles: r.bool()?,
            supports_vehicles: r.bool()?,
        };

        let frame_count = r.u32()? as usize;
        let mut frames = Vec::with_capacity(frame_count.min(4096));
        for _ in 0..frame_count {
            let mut input = decode_input(&mut r)?;
            let expected_state_hash = match r.u8()? {
                // Protocol 0.5: the hash option, then each update's side and domain.
                2 => {
                    let hash = decode_hash(&mut r)?;
                    for u in &mut input.updates {
                        let has = r.u8()?;
                        if has & !(UPDATE_HAS_FACTION | UPDATE_HAS_DOMAIN) != 0 {
                            return Err(ReplayError::InvalidTag {
                                context: "EntityUpdate.identity",
                                tag: has,
                            });
                        }
                        if has & UPDATE_HAS_FACTION != 0 {
                            u.faction = Some(FactionId(r.u16()?));
                        }
                        if has & UPDATE_HAS_DOMAIN != 0 {
                            let tag = r.u8()?;
                            u.domain = Some(LocomotionDomain::from_u8(tag).ok_or(
                                ReplayError::InvalidTag {
                                    context: "EntityUpdate.domain",
                                    tag,
                                },
                            )?);
                        }
                    }
                    hash
                }
                tag => decode_hash_tag(&mut r, tag)?,
            };
            frames.push(ReplayFrame {
                input,
                expected_state_hash,
            });
        }

        Ok(Self {
            header: ReplayHeader {
                protocol_version: version,
                seed,
                capabilities,
            },
            frames,
        })
    }
}

fn encode_hash(w: &mut Writer, hash: Option<u64>) {
    match hash {
        Some(h) => {
            w.u8(1);
            w.u64(h);
        }
        None => w.u8(0),
    }
}

fn decode_hash(r: &mut Reader<'_>) -> Result<Option<u64>, ReplayError> {
    let tag = r.u8()?;
    decode_hash_tag(r, tag)
}

fn decode_hash_tag(r: &mut Reader<'_>, tag: u8) -> Result<Option<u64>, ReplayError> {
    match tag {
        0 => Ok(None),
        1 => Ok(Some(r.u64()?)),
        tag => Err(ReplayError::InvalidTag {
            context: "expected_state_hash",
            tag,
        }),
    }
}

fn encode_vec3(w: &mut Writer, v: Vec3) {
    w.f32(v.x);
    w.f32(v.y);
    w.f32(v.z);
}

fn decode_vec3(r: &mut Reader<'_>) -> Result<Vec3, ReplayError> {
    Ok(Vec3::new(r.f32()?, r.f32()?, r.f32()?))
}

fn encode_transform(w: &mut Writer, t: Transform) {
    encode_vec3(w, t.position);
    w.f32(t.yaw_rad);
    w.f32(t.pitch_rad);
}

fn decode_transform(r: &mut Reader<'_>) -> Result<Transform, ReplayError> {
    Ok(Transform {
        position: decode_vec3(r)?,
        yaw_rad: r.f32()?,
        pitch_rad: r.f32()?,
    })
}

fn encode_input(w: &mut Writer, input: &WorldStepInput) {
    w.u64(input.tick.0);
    w.f32(input.dt_seconds);

    w.u32(input.spawns.len() as u32);
    for s in &input.spawns {
        w.u64(s.entity_id.to_raw());
        w.u16(s.faction.0);
        w.u8(s.domain as u8);
        encode_transform(w, s.transform);
        encode_vec3(w, s.velocity);
        w.f32(s.health);
        w.f32(s.max_health);
        w.u32(s.flags.0);
        w.bool(s.autonomous);
    }

    w.u32(input.updates.len() as u32);
    for u in &input.updates {
        w.u64(u.entity_id.to_raw());
        encode_transform(w, u.transform);
        encode_vec3(w, u.velocity);
        w.f32(u.health);
        w.u32(u.flags.0);
    }

    w.u32(input.despawns.len() as u32);
    for id in &input.despawns {
        w.u64(id.to_raw());
    }

    w.u32(input.obstacle_deltas.len() as u32);
    for d in &input.obstacle_deltas {
        match *d {
            ObstacleDelta::Upsert {
                id,
                bounds,
                blocks_sight,
                blocks_movement,
            } => {
                w.u8(0);
                w.u32(id.0);
                encode_vec3(w, bounds.min);
                encode_vec3(w, bounds.max);
                w.bool(blocks_sight);
                w.bool(blocks_movement);
            }
            ObstacleDelta::Remove(id) => {
                w.u8(1);
                w.u32(id.0);
            }
        }
    }

    w.u32(input.events.len() as u32);
    for e in &input.events {
        if let WorldEvent::Nav(rec) = e {
            // Protocol 0.2: tag 3, kind, payload length, payload.
            w.u8(3);
            w.u16(rec.kind);
            w.u32(rec.payload.len() as u32);
            w.bytes(&rec.payload);
            continue;
        }
        match *e {
            WorldEvent::DamageTaken {
                victim,
                attacker,
                amount,
                impact_pos,
            } => {
                w.u8(0);
                w.u64(victim.to_raw());
                match attacker {
                    Some(a) => {
                        w.u8(1);
                        w.u64(a.to_raw());
                    }
                    None => w.u8(0),
                }
                w.f32(amount);
                encode_vec3(w, impact_pos);
            }
            WorldEvent::SoundEmitted {
                source,
                position,
                loudness,
            } => {
                w.u8(1);
                match source {
                    Some(s) => {
                        w.u8(1);
                        w.u64(s.to_raw());
                    }
                    None => w.u8(0),
                }
                encode_vec3(w, position);
                w.f32(loudness);
            }
            WorldEvent::ZoneControlChanged { zone, owner } => {
                w.u8(2);
                w.u32(zone.0);
                match owner {
                    Some(f) => {
                        w.u8(1);
                        w.u16(f.0);
                    }
                    None => w.u8(0),
                }
            }
            WorldEvent::Nav(_) => {}
        }
    }

    w.u32(input.query_responses.len() as u32);
    for q in &input.query_responses {
        w.u64(q.request_id);
        w.bool(q.clear_line_of_sight);
        w.f32(q.hit_distance);
    }
}

fn decode_input(r: &mut Reader<'_>) -> Result<WorldStepInput, ReplayError> {
    let tick = Tick(r.u64()?);
    let dt_seconds = r.f32()?;

    let spawn_count = r.u32()? as usize;
    let mut spawns = Vec::with_capacity(spawn_count.min(4096));
    for _ in 0..spawn_count {
        let entity_id = EntityId::from_raw(r.u64()?);
        let faction = FactionId(r.u16()?);
        let domain_tag = r.u8()?;
        let domain = LocomotionDomain::from_u8(domain_tag).ok_or(ReplayError::InvalidTag {
            context: "LocomotionDomain",
            tag: domain_tag,
        })?;
        let transform = decode_transform(r)?;
        let velocity = decode_vec3(r)?;
        let health = r.f32()?;
        let max_health = r.f32()?;
        let flags = EntityStateFlags(r.u32()?);
        let autonomous = r.bool()?;
        spawns.push(EntitySpawn {
            entity_id,
            faction,
            domain,
            transform,
            velocity,
            health,
            max_health,
            flags,
            autonomous,
        });
    }

    let update_count = r.u32()? as usize;
    let mut updates = Vec::with_capacity(update_count.min(4096));
    for _ in 0..update_count {
        updates.push(EntityUpdate {
            entity_id: EntityId::from_raw(r.u64()?),
            transform: decode_transform(r)?,
            velocity: decode_vec3(r)?,
            health: r.f32()?,
            flags: EntityStateFlags(r.u32()?),
            // Protocol 0.5: filled in from the frame's tag-2 tail, if any.
            faction: None,
            domain: None,
        });
    }

    let despawn_count = r.u32()? as usize;
    let mut despawns = Vec::with_capacity(despawn_count.min(4096));
    for _ in 0..despawn_count {
        despawns.push(EntityId::from_raw(r.u64()?));
    }

    let obstacle_count = r.u32()? as usize;
    let mut obstacle_deltas = Vec::with_capacity(obstacle_count.min(4096));
    for _ in 0..obstacle_count {
        match r.u8()? {
            0 => {
                let id = ObstacleId(r.u32()?);
                let bounds = Aabb::new(decode_vec3(r)?, decode_vec3(r)?);
                let blocks_sight = r.bool()?;
                let blocks_movement = r.bool()?;
                obstacle_deltas.push(ObstacleDelta::Upsert {
                    id,
                    bounds,
                    blocks_sight,
                    blocks_movement,
                });
            }
            1 => obstacle_deltas.push(ObstacleDelta::Remove(ObstacleId(r.u32()?))),
            tag => {
                return Err(ReplayError::InvalidTag {
                    context: "ObstacleDelta",
                    tag,
                });
            }
        }
    }

    let event_count = r.u32()? as usize;
    let mut events = Vec::with_capacity(event_count.min(4096));
    for _ in 0..event_count {
        match r.u8()? {
            0 => {
                let victim = EntityId::from_raw(r.u64()?);
                let attacker = match r.u8()? {
                    0 => None,
                    1 => Some(EntityId::from_raw(r.u64()?)),
                    tag => {
                        return Err(ReplayError::InvalidTag {
                            context: "DamageTaken.attacker",
                            tag,
                        });
                    }
                };
                let amount = r.f32()?;
                let impact_pos = decode_vec3(r)?;
                events.push(WorldEvent::DamageTaken {
                    victim,
                    attacker,
                    amount,
                    impact_pos,
                });
            }
            1 => {
                let source = match r.u8()? {
                    0 => None,
                    1 => Some(EntityId::from_raw(r.u64()?)),
                    tag => {
                        return Err(ReplayError::InvalidTag {
                            context: "SoundEmitted.source",
                            tag,
                        });
                    }
                };
                let position = decode_vec3(r)?;
                let loudness = r.f32()?;
                events.push(WorldEvent::SoundEmitted {
                    source,
                    position,
                    loudness,
                });
            }
            2 => {
                let zone = ZoneId(r.u32()?);
                let owner = match r.u8()? {
                    0 => None,
                    1 => Some(FactionId(r.u16()?)),
                    tag => {
                        return Err(ReplayError::InvalidTag {
                            context: "ZoneControlChanged.owner",
                            tag,
                        });
                    }
                };
                events.push(WorldEvent::ZoneControlChanged { zone, owner });
            }
            3 => {
                let kind = r.u16()?;
                let len = r.u32()? as usize;
                let payload = r.slice(len)?.to_vec();
                events.push(WorldEvent::Nav(NavEventRecord { kind, payload }));
            }
            tag => {
                return Err(ReplayError::InvalidTag {
                    context: "WorldEvent",
                    tag,
                });
            }
        }
    }

    let query_count = r.u32()? as usize;
    let mut query_responses = Vec::with_capacity(query_count.min(4096));
    for _ in 0..query_count {
        query_responses.push(SpatialQueryResponse {
            request_id: r.u64()?,
            clear_line_of_sight: r.bool()?,
            hit_distance: r.f32()?,
        });
    }

    Ok(WorldStepInput {
        tick,
        dt_seconds,
        spawns,
        updates,
        despawns,
        obstacle_deltas,
        events,
        query_responses,
    })
}

#[derive(Default)]
struct Writer {
    buf: Vec<u8>,
}

impl Writer {
    fn bytes(&mut self, b: &[u8]) {
        self.buf.extend_from_slice(b);
    }
    fn u8(&mut self, v: u8) {
        self.buf.push(v);
    }
    fn bool(&mut self, v: bool) {
        self.u8(u8::from(v));
    }
    fn u16(&mut self, v: u16) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }
    fn u32(&mut self, v: u32) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }
    fn u64(&mut self, v: u64) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }
    fn f32(&mut self, v: f32) {
        self.buf.extend_from_slice(&v.to_bits().to_le_bytes());
    }
}

struct Reader<'a> {
    data: &'a [u8],
    pos: usize,
}

impl<'a> Reader<'a> {
    fn new(data: &'a [u8]) -> Self {
        Self { data, pos: 0 }
    }

    fn fixed_bytes<const N: usize>(&mut self) -> Result<[u8; N], ReplayError> {
        if self.pos + N > self.data.len() {
            return Err(ReplayError::UnexpectedEof);
        }
        let mut out = [0u8; N];
        out.copy_from_slice(&self.data[self.pos..self.pos + N]);
        self.pos += N;
        Ok(out)
    }

    fn u8(&mut self) -> Result<u8, ReplayError> {
        Ok(self.fixed_bytes::<1>()?[0])
    }

    fn slice(&mut self, len: usize) -> Result<&'a [u8], ReplayError> {
        let end = self
            .pos
            .checked_add(len)
            .ok_or(ReplayError::UnexpectedEof)?;
        if end > self.data.len() {
            return Err(ReplayError::UnexpectedEof);
        }
        let out = &self.data[self.pos..end];
        self.pos = end;
        Ok(out)
    }

    fn bool(&mut self) -> Result<bool, ReplayError> {
        match self.u8()? {
            0 => Ok(false),
            1 => Ok(true),
            tag => Err(ReplayError::InvalidTag {
                context: "bool",
                tag,
            }),
        }
    }

    fn u16(&mut self) -> Result<u16, ReplayError> {
        Ok(u16::from_le_bytes(self.fixed_bytes::<2>()?))
    }

    fn u32(&mut self) -> Result<u32, ReplayError> {
        Ok(u32::from_le_bytes(self.fixed_bytes::<4>()?))
    }

    fn u64(&mut self) -> Result<u64, ReplayError> {
        Ok(u64::from_le_bytes(self.fixed_bytes::<8>()?))
    }

    fn f32(&mut self) -> Result<f32, ReplayError> {
        Ok(f32::from_bits(self.u32()?))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn replay_encode_decode_roundtrip() {
        let mut input = WorldStepInput::empty(Tick(1), 1.0 / 30.0);
        input.spawns.push(EntitySpawn {
            entity_id: EntityId::new(1, 0),
            faction: FactionId(2),
            domain: LocomotionDomain::Tracked,
            transform: Transform::from_position(Vec3::new(10.0, -5.0, 0.0)),
            velocity: Vec3::new(1.0, 0.0, 0.0),
            health: 100.0,
            max_health: 100.0,
            flags: EntityStateFlags::ALIVE,
            autonomous: true,
        });
        input.obstacle_deltas.push(ObstacleDelta::Upsert {
            id: ObstacleId(9),
            bounds: Aabb::new(Vec3::new(0.0, 0.0, 0.0), Vec3::new(2.0, 2.0, 2.0)),
            blocks_sight: true,
            blocks_movement: true,
        });

        let replay = ReplayFile {
            header: ReplayHeader {
                protocol_version: CURRENT_PROTOCOL_VERSION,
                seed: WorldSeed(12345),
                capabilities: HostCapabilities::default(),
            },
            frames: vec![ReplayFrame {
                input,
                expected_state_hash: Some(0xDEAD_BEEF_CAFE_BABE),
            }],
        };

        let bytes = replay.encode();
        let decoded = ReplayFile::decode(&bytes);
        assert_eq!(decoded, Ok(replay));
    }

    #[test]
    fn replay_roundtrips_nav_events() {
        let mut input = WorldStepInput::empty(Tick(7), 1.0 / 30.0);
        input.events.push(WorldEvent::Nav(NavEventRecord {
            kind: 1,
            payload: vec![1, 2, 3, 4, 5, 6, 7],
        }));
        input.events.push(WorldEvent::ZoneControlChanged {
            zone: ZoneId(3),
            owner: Some(FactionId(1)),
        });
        input.events.push(WorldEvent::Nav(NavEventRecord {
            kind: 0x8001,
            payload: Vec::new(),
        }));
        let replay = ReplayFile {
            header: ReplayHeader {
                protocol_version: CURRENT_PROTOCOL_VERSION,
                seed: WorldSeed(9),
                capabilities: HostCapabilities::default(),
            },
            frames: vec![ReplayFrame {
                input,
                expected_state_hash: None,
            }],
        };
        let bytes = replay.encode();
        assert_eq!(ReplayFile::decode(&bytes), Ok(replay));
        // A truncated payload is an error, not a panic.
        assert!(ReplayFile::decode(&bytes[..bytes.len() - 20]).is_err());
    }

    #[test]
    fn replay_reads_protocol_0_1_streams() {
        // A 0.1 stream (no Nav events) decodes under 0.2: the minor version is additive.
        let replay = ReplayFile {
            header: ReplayHeader {
                protocol_version: ProtocolVersion { major: 0, minor: 1 },
                seed: WorldSeed(5),
                capabilities: HostCapabilities::default(),
            },
            frames: vec![ReplayFrame {
                input: WorldStepInput::empty(Tick(1), 0.05),
                expected_state_hash: Some(1),
            }],
        };
        let decoded = ReplayFile::decode(&replay.encode());
        assert_eq!(
            decoded.map(|r| r.header.protocol_version),
            Ok(ProtocolVersion { major: 0, minor: 1 })
        );
    }

    #[test]
    fn replay_roundtrips_update_sides_and_domains() {
        let mut input = WorldStepInput::empty(Tick(4), 1.0 / 30.0);
        for (i, (faction, domain)) in [
            (Some(FactionId(2)), Some(LocomotionDomain::Tracked)),
            (None, None),
            (Some(FactionId(1)), None),
            (None, Some(LocomotionDomain::Foot)),
        ]
        .into_iter()
        .enumerate()
        {
            input.updates.push(EntityUpdate {
                entity_id: EntityId::new(i as u32, 0),
                transform: Transform::from_position(Vec3::new(i as f32, 0.0, 0.0)),
                velocity: Vec3::ZERO,
                health: 100.0,
                flags: EntityStateFlags::ALIVE,
                faction,
                domain,
            });
        }
        let replay = ReplayFile {
            header: ReplayHeader {
                protocol_version: CURRENT_PROTOCOL_VERSION,
                seed: WorldSeed(5),
                capabilities: HostCapabilities::default(),
            },
            frames: vec![
                ReplayFrame {
                    input: input.clone(),
                    expected_state_hash: Some(7),
                },
                ReplayFrame {
                    input,
                    expected_state_hash: None,
                },
            ],
        };
        let bytes = replay.encode();
        assert_eq!(ReplayFile::decode(&bytes), Ok(replay));
        // A bad domain is an error, not a panic.
        let mut bad = bytes.clone();
        let last = bad.len() - 1;
        bad[last] = 99;
        assert!(ReplayFile::decode(&bad).is_err());
    }

    #[test]
    fn replay_rejects_bad_magic() {
        let err = ReplayFile::decode(b"BAD!1234");
        assert_eq!(err, Err(ReplayError::InvalidMagic));
    }
}
