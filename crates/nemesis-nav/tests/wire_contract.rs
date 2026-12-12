//! The navigation contract's numbers and bytes (round BOT-CONTRACT1): leg modes (causeway's `Mode` has the same
//! order and bits; its bridge converts by index), perch roles, the well-known `NavEvent` kinds and their recorded
//! payloads (they travel through replays as `WorldEvent::Nav`; battlefield-opfor's event feed writes them).
//! A change here changes recorded replays and every adapter: bump the protocol (nemesis-proto) and say why.

use nemesis_nav::{LegMode, ModeSet, NavEvent, PerchRole, nav_event_kind};
use nemesis_proto::{EntityId, NavEventRecord, Vec3};

#[test]
fn leg_modes_and_perch_roles_are_pinned() {
    let modes = [
        (LegMode::Foot, 0),
        (LegMode::Swim, 1),
        (LegMode::Parachute, 2),
        (LegMode::Ground, 3),
        (LegMode::Boat, 4),
        (LegMode::Heli, 5),
        (LegMode::Plane, 6),
    ];
    assert_eq!(LegMode::ALL.len(), modes.len());
    for (i, (m, v)) in modes.into_iter().enumerate() {
        assert_eq!(m as u8, v, "{m:?}");
        assert_eq!(LegMode::ALL[i], m, "ALL is in index order");
        assert_eq!(m.bit(), 1 << v);
    }
    assert_eq!(ModeSet::ALL.0, 0x7F);
    assert_eq!(ModeSet::FOOT_ONLY.0, 1);
    for (r, v) in [
        (PerchRole::Sniper, 0),
        (PerchRole::MachineGun, 1),
        (PerchRole::AntiTank, 2),
    ] {
        assert_eq!(r as u8, v);
        assert_eq!(PerchRole::from_u8(v), Some(r));
    }
}

#[test]
fn nav_event_kinds_and_payloads_are_pinned() {
    use nav_event_kind as k;
    assert_eq!(
        [
            k::PART_STATE,
            k::OBJECT_COLLAPSED,
            k::LINK_STATE,
            k::BLOCKER_CYLINDER,
            k::BLOCKER_REMOVE,
            k::SEAT_OCCUPANCY,
            k::VEHICLE_GONE,
            k::CUSTOM_FIRST
        ],
        [1, 2, 3, 4, 5, 6, 7, 0x8000]
    );
    let v = EntityId::new(0x0102_0304, 5);
    let cases: Vec<(NavEvent, u16, Vec<u8>)> = vec![
        (
            NavEvent::PartState {
                object: 0x0A0B_0C0D,
                part: 0x0102,
                state: 3,
            },
            1,
            vec![0x0D, 0x0C, 0x0B, 0x0A, 0x02, 0x01, 3],
        ),
        (NavEvent::ObjectCollapsed { object: 9 }, 2, vec![9, 0, 0, 0]),
        (
            NavEvent::LinkState {
                link: 4,
                open: true,
            },
            3,
            vec![4, 0, 0, 0, 1],
        ),
        (
            NavEvent::BlockerCylinder {
                id: 1,
                center: Vec3::new(1.0, -2.0, 0.5),
                radius: 2.0,
                height: 3.0,
            },
            4,
            [
                vec![1, 0, 0, 0],
                1.0f32.to_le_bytes().to_vec(),
                (-2.0f32).to_le_bytes().to_vec(),
                0.5f32.to_le_bytes().to_vec(),
                2.0f32.to_le_bytes().to_vec(),
                3.0f32.to_le_bytes().to_vec(),
            ]
            .concat(),
        ),
        (NavEvent::BlockerRemove { id: 1 }, 5, vec![1, 0, 0, 0]),
        (
            NavEvent::SeatOccupancy {
                vehicle: v,
                seat: 2,
                occupant: Some(EntityId::new(7, 0)),
            },
            6,
            [
                v.to_raw().to_le_bytes().to_vec(),
                vec![2, 1],
                7u64.to_le_bytes().to_vec(),
            ]
            .concat(),
        ),
        (
            NavEvent::SeatOccupancy {
                vehicle: v,
                seat: 0,
                occupant: None,
            },
            6,
            [v.to_raw().to_le_bytes().to_vec(), vec![0, 0]].concat(),
        ),
        (
            NavEvent::VehicleGone { vehicle: v },
            7,
            v.to_raw().to_le_bytes().to_vec(),
        ),
    ];
    for (ev, kind, payload) in cases {
        let rec = ev.to_record();
        assert_eq!(
            rec,
            NavEventRecord {
                kind,
                payload: payload.clone()
            },
            "{ev:?}"
        );
        assert_eq!(NavEvent::from_record(&rec), Some(ev));
        // A trailing byte is refused (a reader never guesses at a longer layout).
        let mut longer = payload;
        longer.push(0);
        assert_eq!(
            NavEvent::from_record(&NavEventRecord {
                kind,
                payload: longer
            }),
            None
        );
    }
}
