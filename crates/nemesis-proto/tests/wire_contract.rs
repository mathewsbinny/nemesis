//! The wire contract hosts and navigation libraries build against (round BOT-CONTRACT1): the protocol version, the
//! numeric values of every enum and flag that crosses a crate or process boundary, and the `.nemreplay` bytes.
//!
//! battlefield-opfor maps these values to the game's inputs and records replays; causeway's bridge carries
//! `WorldEvent::Nav` records. A change here is a protocol change: bump `CURRENT_PROTOCOL_VERSION` (minor for an
//! addition old readers can ignore, major for anything else), update the pins below with the reason, and update the
//! hosts.

use nemesis_proto::{
    Aabb, ActionFlags, CURRENT_PROTOCOL_VERSION, EntityId, EntitySpawn, EntityStateFlags,
    EntityUpdate, FactionId, HighLevelIntent, HostCapabilities, LocomotionDomain, NavEventRecord,
    ObstacleDelta, ObstacleId, ProtocolVersion, ReplayFile, ReplayFrame, ReplayHeader,
    SpatialQueryResponse, Tick, Transform, Vec3, WorldEvent, WorldSeed, WorldStepInput, ZoneId,
};

#[test]
fn the_protocol_version_is_pinned() {
    assert_eq!(
        CURRENT_PROTOCOL_VERSION,
        ProtocolVersion { major: 0, minor: 5 }
    );
}

#[test]
fn enum_and_flag_values_are_pinned() {
    let domains = [
        (LocomotionDomain::Foot, 0),
        (LocomotionDomain::Wheeled, 1),
        (LocomotionDomain::Tracked, 2),
        (LocomotionDomain::Amphibious, 3),
        (LocomotionDomain::RotaryAir, 4),
        (LocomotionDomain::FixedWingAir, 5),
        (LocomotionDomain::Naval, 6),
        (LocomotionDomain::Stationary, 7),
    ];
    for (d, v) in domains {
        assert_eq!(d as u8, v, "{d:?}");
        assert_eq!(LocomotionDomain::from_u8(v), Some(d));
    }
    assert_eq!(LocomotionDomain::from_u8(8), None);

    let entity = [
        (EntityStateFlags::ALIVE, 0),
        (EntityStateFlags::INCAPACITATED, 1),
        (EntityStateFlags::CROUCHED, 2),
        (EntityStateFlags::PRONE, 3),
        (EntityStateFlags::IN_VEHICLE, 4),
        (EntityStateFlags::SPRINTING, 5),
        (EntityStateFlags::FIRING, 6),
        (EntityStateFlags::SPOTTED, 7),
    ];
    for (f, bit) in entity {
        assert_eq!(f.0, 1 << bit, "entity flag bit {bit}");
    }

    let actions = [
        (ActionFlags::FIRE_PRIMARY, 0),
        (ActionFlags::FIRE_SECONDARY, 1),
        (ActionFlags::RELOAD, 2),
        (ActionFlags::CROUCH, 3),
        (ActionFlags::SPRINT, 4),
        (ActionFlags::INTERACT, 5),
        (ActionFlags::JUMP, 6),
        (ActionFlags::PRONE, 7),
        (ActionFlags::USE_GADGET, 8),
        (ActionFlags::THROW_ORDNANCE, 9),
        (ActionFlags::HEAL_OR_REVIVE, 10),
        (ActionFlags::REPAIR, 11),
        (ActionFlags::RESUPPLY, 12),
        (ActionFlags::SPOT_TARGET, 13),
        (ActionFlags::DEPLOY_CHUTE, 14),
        (ActionFlags::ZOOM, 15),
        // Protocol 0.4 (rounds BOT-15 / BOT-44).
        (ActionFlags::FIRE_COUNTERMEASURE, 16),
        (ActionFlags::GEAR_UP, 17),
        (ActionFlags::MELEE, 18),
    ];
    for (f, bit) in actions {
        assert_eq!(f.0, 1 << bit, "action flag bit {bit}");
    }

    let intents = [
        (HighLevelIntent::Idle, 0),
        (HighLevelIntent::MoveTo, 1),
        (HighLevelIntent::TakeCover, 2),
        (HighLevelIntent::Engage, 3),
        (HighLevelIntent::Suppress, 4),
        (HighLevelIntent::Flank, 5),
        (HighLevelIntent::AssaultObjective, 6),
        (HighLevelIntent::BoardVehicle, 7),
        (HighLevelIntent::DismountVehicle, 8),
        (HighLevelIntent::SupportAlly, 9),
    ];
    for (i, v) in intents {
        assert_eq!(i as u8, v, "{i:?}");
    }

    // Entity ids: index in the low 32 bits, generation in the high 32 (hosts key their tables by index).
    let e = EntityId::new(0x1234_5678, 0x9A);
    assert_eq!(e.to_raw(), 0x0000_009A_1234_5678);
    assert_eq!(EntityId::from_raw(e.to_raw()), e);
}

fn fnv1a(bytes: &[u8]) -> u64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for &b in bytes {
        h ^= u64::from(b);
        h = h.wrapping_mul(0x0000_0100_0000_01b3);
    }
    h
}

/// One frame with every input kind and every event kind.
fn every_kind() -> ReplayFile {
    let tf = Transform {
        position: Vec3::new(1.0, -2.0, 3.5),
        yaw_rad: 0.25,
        pitch_rad: -0.5,
    };
    let mut input = WorldStepInput::empty(Tick(77), 1.0 / 30.0);
    input.spawns.push(EntitySpawn {
        entity_id: EntityId::new(5, 1),
        faction: FactionId(2),
        domain: LocomotionDomain::Wheeled,
        transform: tf,
        velocity: Vec3::new(0.5, 0.0, 0.0),
        health: 80.0,
        max_health: 100.0,
        flags: EntityStateFlags(EntityStateFlags::ALIVE.0 | EntityStateFlags::SPOTTED.0),
        autonomous: true,
    });
    input.updates.push(EntityUpdate {
        entity_id: EntityId::new(6, 0),
        transform: tf,
        velocity: Vec3::ZERO,
        health: 10.0,
        flags: EntityStateFlags::PRONE,
        // A 0.4 host's update (no side, no domain): the 0.4 frame layout.
        faction: None,
        domain: None,
    });
    input.despawns.push(EntityId::new(7, 3));
    input.obstacle_deltas.push(ObstacleDelta::Upsert {
        id: ObstacleId(9),
        bounds: Aabb::new(Vec3::new(-1.0, -1.0, 0.0), Vec3::new(1.0, 1.0, 2.0)),
        blocks_sight: true,
        blocks_movement: false,
    });
    input
        .obstacle_deltas
        .push(ObstacleDelta::Remove(ObstacleId(4)));
    input.events.push(WorldEvent::DamageTaken {
        victim: EntityId::new(6, 0),
        attacker: Some(EntityId::new(5, 1)),
        amount: 12.5,
        impact_pos: Vec3::new(1.0, 1.0, 1.0),
    });
    input.events.push(WorldEvent::SoundEmitted {
        source: None,
        position: Vec3::new(3.0, 4.0, 0.0),
        loudness: 0.75,
    });
    input.events.push(WorldEvent::ZoneControlChanged {
        zone: ZoneId(2),
        owner: Some(FactionId(1)),
    });
    input.events.push(WorldEvent::Nav(NavEventRecord {
        kind: 2,
        payload: vec![7, 0, 0, 0],
    }));
    input.query_responses.push(SpatialQueryResponse {
        request_id: 42,
        clear_line_of_sight: false,
        hit_distance: 6.25,
    });
    ReplayFile {
        header: ReplayHeader {
            protocol_version: CURRENT_PROTOCOL_VERSION,
            seed: WorldSeed(0xDEAD_BEEF),
            capabilities: HostCapabilities::default(),
        },
        frames: vec![ReplayFrame {
            input,
            expected_state_hash: Some(0x0123_4567_89AB_CDEF),
        }],
    }
}

#[test]
fn replay_bytes_are_pinned() {
    let r = every_kind();
    let b = r.encode();
    // The header: magic, protocol version, seed, the four capability flags.
    assert_eq!(&b[..4], b"NEMR", "magic");
    assert_eq!(&b[4..8], &[0, 0, 5, 0], "protocol 0.5, little-endian");
    assert_eq!(&b[8..16], &0xDEAD_BEEF_u64.to_le_bytes());
    assert_eq!(&b[16..20], &[1, 0, 1, 0], "capability flags");
    // The whole stream (every input and event kind).
    assert_eq!(
        (b.len(), fnv1a(&b)),
        (PINNED_LEN, PINNED_FNV),
        "the .nemreplay bytes changed: a protocol change (see the module documentation)"
    );
    assert_eq!(ReplayFile::decode(&b), Ok(r));
}

const PINNED_LEN: usize = 301;
// Re-pinned for protocol 0.4 (was 0xf6de8627cd148e30 at 0.3), then 0.5 (was 0x40b58c0fda9a6095 at 0.4): the header
// carries the version, so byte 6 changes and with it the hash; the length and every other byte are as at 0.3
// (`protocol_0_3_and_0_4_peers_still_talk`, `protocol_0_4_and_0_5_peers`).
const PINNED_FNV: u64 = 0x9647_0673_2e19_0f3a;

#[test]
fn a_reader_takes_any_minor_and_refuses_another_major() {
    let mut b = every_kind().encode();
    b[6] = 9; // minor 9
    assert_eq!(
        ReplayFile::decode(&b).map(|r| r.header.protocol_version),
        Ok(ProtocolVersion { major: 0, minor: 9 })
    );
    b[4] = 1; // major 1
    assert!(ReplayFile::decode(&b).is_err());
}

/// Protocol 0.4 only adds action bits 16-18 (`AgentCommand`s are not in the replay stream), so 0.3 and 0.4 peers
/// still talk: the two encodings of one recording differ in the minor version bytes and nothing else, each side
/// decodes the other's stream, and a 0.3 host reading a 0.4 command sees its own bits 0-15 unchanged.
#[test]
fn protocol_0_3_and_0_4_peers_still_talk() {
    let mut v04 = every_kind();
    v04.header.protocol_version = ProtocolVersion { major: 0, minor: 4 };
    v04.header.capabilities.protocol_version = v04.header.protocol_version;
    let mut v03 = every_kind();
    v03.header.protocol_version = ProtocolVersion { major: 0, minor: 3 };
    // The decoder fills the capabilities' version from the header (it is not written twice).
    v03.header.capabilities.protocol_version = v03.header.protocol_version;
    let (b04, b03) = (v04.encode(), v03.encode());
    assert_eq!(b04.len(), b03.len());
    let differing: Vec<usize> = (0..b04.len()).filter(|&i| b04[i] != b03[i]).collect();
    assert_eq!(differing, vec![6], "only the minor version byte differs");
    // A 0.4 reader takes a 0.3 recording as it was written.
    assert_eq!(ReplayFile::decode(&b03), Ok(v03));
    // A 0.3 reader runs the same decoder over the same layout; it takes the 0.4 stream (same major).
    assert_eq!(
        ReplayFile::decode(&b04).map(|r| r.header.protocol_version),
        Ok(ProtocolVersion { major: 0, minor: 4 })
    );

    // A 0.4 command with every new bit set, as a 0.3 host tests it (`contains` per known flag).
    let new_bits =
        ActionFlags::FIRE_COUNTERMEASURE.0 | ActionFlags::GEAR_UP.0 | ActionFlags::MELEE.0;
    assert_eq!(
        new_bits & 0xFFFF,
        0,
        "the 0.4 bits stay out of the 0.3 range"
    );
    let cmd = ActionFlags(ActionFlags::FIRE_PRIMARY.0 | ActionFlags::ZOOM.0 | new_bits);
    for bit in 0..16 {
        let known = ActionFlags(1 << bit);
        let expected = bit == 0 || bit == 15;
        assert_eq!(cmd.contains(known), expected, "0.3 bit {bit}");
    }
}

/// Protocol 0.5 (round BOT-PROTO-05) adds `EntityUpdate::faction` and `::domain`. A frame whose updates carry
/// neither keeps the 0.4 layout, so a recording from a 0.4-style host differs from 0.4 in the minor version byte
/// only and each side decodes the other's. A frame that carries them ends in tag 2 instead of the hash tag (0 or
/// 1): the 0.4 decoder refuses it with `InvalidTag { context: "expected_state_hash", tag: 2 }` (the 0.2 rule for
/// `Nav` events), never misreads it. A 0.5 reader takes a 0.4 update as "side and domain unchanged" (`None`).
#[test]
fn protocol_0_4_and_0_5_peers() {
    let v05 = every_kind();
    let mut v04 = every_kind();
    v04.header.protocol_version = ProtocolVersion { major: 0, minor: 4 };
    v04.header.capabilities.protocol_version = v04.header.protocol_version;
    let (b05, b04) = (v05.encode(), v04.encode());
    assert_eq!(b05.len(), b04.len());
    let differing: Vec<usize> = (0..b05.len()).filter(|&i| b05[i] != b04[i]).collect();
    assert_eq!(differing, vec![6], "only the minor version byte differs");
    let decoded = ReplayFile::decode(&b04);
    assert_eq!(decoded, Ok(v04));
    let update = &decoded
        .as_ref()
        .map(|r| r.frames[0].input.updates[0].clone())
        .ok();
    assert_eq!(
        update.as_ref().map(|u| (u.faction, u.domain)),
        Some((None, None)),
        "a 0.4 update keeps the side and domain"
    );

    // A 0.5 update with a side and a domain: the same frame, then tag 2, the hash option, and per update a
    // presence byte (bit 0 side, bit 1 domain), the side (u16 LE) and the domain (u8).
    let mut with = every_kind();
    with.frames[0].input.updates[0].faction = Some(FactionId(0x0102));
    with.frames[0].input.updates[0].domain = Some(LocomotionDomain::Tracked);
    let bw = with.encode();
    let hash_at = b05.len() - 9;
    assert_eq!(
        &b05[hash_at..],
        &[&[1u8][..], &0x0123_4567_89AB_CDEF_u64.to_le_bytes()].concat()[..]
    );
    assert_eq!(
        &bw[..hash_at],
        &b05[..hash_at],
        "the frame body is the 0.4 layout"
    );
    assert_eq!(
        &bw[hash_at..],
        &[
            &[2u8, 1][..],
            &0x0123_4567_89AB_CDEF_u64.to_le_bytes(),
            &[0b11, 0x02, 0x01, 2],
        ]
        .concat()[..]
    );
    assert_eq!(ReplayFile::decode(&bw), Ok(with.clone()));

    // A stream headed 0.4 cannot carry them: the writer leaves them out (the 0.4 bytes).
    let mut as04 = with;
    as04.header.protocol_version = ProtocolVersion { major: 0, minor: 4 };
    assert_eq!(as04.encode(), b04);
}
