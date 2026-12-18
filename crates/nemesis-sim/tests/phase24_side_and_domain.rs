//! Phase 24 (round BOT-PROTO-05, protocol 0.5): an entity's side and locomotion domain follow it on every update.
//!
//! Before 0.5 Nemesis took both only at the spawn: a human who changed team stayed on its first side (bfo worked
//! around it by despawning and re-adding it, round BOT-DETECT) and a human who boarded a tank stayed `Foot`. Now:
//! - a human who joins the bots' side stops being an enemy on that tick (no contact, no meter, no target, gone
//!   from the squad's picture), and one who leaves it is sensed as an enemy on the first tick;
//! - a human in tall grass who boards a tank is seen (grass hides soldiers on foot only) and engaged; out again,
//!   the grass counts on the first frame;
//! - a 0.4 host's updates (no side, no domain) keep what the spawn set;
//! - replays carry the changes and reproduce the run.

use nemesis_ai::{ConcealmentGrid, GroundCover, SensorConfig, TacticalAgentManager, TelemetryMask};
use nemesis_core::{NemesisRuntime, RuntimeConfig, WorkBudget};
use nemesis_proto::{
    Aabb, ActionFlags, AgentId, CommandNodeId, EntityId, EntitySpawn, EntityStateFlags,
    EntityUpdate, FactionId, LocomotionDomain, ReplayFile, Tick, Transform, Vec3, WorldSeed,
    WorldStepInput, WorldStepOutput,
};
use nemesis_sim::{SimArena, verify_replay};

const GROUND_Z: f32 = 1.0;
const BOT: AgentId = AgentId::new(0, 0);

fn bounds() -> Aabb {
    Aabb::new(Vec3::new(-100.0, -100.0, 0.0), Vec3::new(100.0, 100.0, 5.0))
}

/// 0.75 m grass from x = 12 to 70 (as phase 15).
fn field() -> ConcealmentGrid {
    let mut g = ConcealmentGrid::new([-100.0, -100.0], 1.0);
    g.fill_rect(
        12.0,
        -15.0,
        70.0,
        15.0,
        GroundCover {
            ground_z: GROUND_Z,
            height: 0.75,
            density: 1.0,
            view_distance: 55.0,
        },
    );
    g
}

struct World {
    arena: SimArena,
    runtime: NemesisRuntime,
    manager: TacticalAgentManager,
    human: EntityId,
    squad: CommandNodeId,
    tick: u64,
}

/// A bot of side 1 at the origin looking down +x, in a squad; a scripted human (not a Nemesis agent) at
/// `human_x` on `human_side`.
fn world(human_x: f32, human_side: u16, human_flags: u32, grass: bool) -> World {
    let b = bounds();
    let mut arena = SimArena::new(b, 1.0 / 30.0);
    arena.spawn_entity(
        FactionId(1),
        LocomotionDomain::Foot,
        Vec3::new(0.0, 0.0, GROUND_Z),
        100.0,
        true,
    );
    let human = arena.spawn_entity(
        FactionId(human_side),
        LocomotionDomain::Foot,
        Vec3::new(human_x, 0.0, GROUND_Z),
        10_000.0,
        false,
    );
    arena.set_flags(
        human,
        EntityStateFlags(EntityStateFlags::ALIVE.0 | human_flags),
    );
    let runtime = NemesisRuntime::new(RuntimeConfig {
        seed: WorldSeed(2405),
        record_replay: true,
        ..RuntimeConfig::default()
    });
    let mut manager = manager(grass);
    let squad = manager.create_squad(FactionId(1));
    manager.assign_agent_to_squad(0, squad);
    World {
        arena,
        runtime,
        manager,
        human,
        squad,
        tick: 0,
    }
}

fn manager(grass: bool) -> TacticalAgentManager {
    let mut m = TacticalAgentManager::new(
        bounds(),
        1.0,
        0.5,
        GROUND_Z,
        SensorConfig::default(),
        TelemetryMask::NONE,
    );
    if grass {
        m.set_concealment(Some(field()));
    }
    m
}

impl World {
    fn step(&mut self) -> WorldStepOutput {
        self.tick += 1;
        let input = self.arena.build_step_input(Tick(self.tick));
        let o = self.runtime.step(&input, &mut self.manager);
        self.arena.apply_step_output(&o);
        o
    }

    /// The bot's view of the human: (visible contact, any contact, meter, detected).
    fn view(&self) -> (bool, bool, f32, bool) {
        let b = self.manager.belief_for(BOT);
        let c = b.and_then(|b| b.contacts().find(|c| c.entity_id == self.human).copied());
        let d = b.and_then(|b| b.detection(self.human)).unwrap_or_default();
        (
            c.is_some_and(|c| c.currently_visible),
            c.is_some(),
            d.meter,
            d.detected,
        )
    }

    fn knows(&self) -> bool {
        self.manager
            .belief_for(BOT)
            .is_some_and(|b| b.knows(self.human))
    }

    fn in_squad_picture(&self) -> bool {
        self.manager
            .command_graph()
            .node(self.squad)
            .is_some_and(|n| n.picture.contacts.contains_key(&self.human))
    }

    /// The bot's command aims at, or fires on, the human.
    fn targets(&self, o: &WorldStepOutput) -> bool {
        o.commands
            .iter()
            .find(|c| c.agent_id == BOT)
            .is_some_and(|c| {
                // The human is the only other entity: any shot is at it.
                c.intent_target_entity == Some(self.human)
                    || c.actions.contains(ActionFlags::FIRE_PRIMARY)
            })
    }
}

#[test]
fn a_human_who_joins_the_bots_side_stops_being_an_enemy_on_that_tick() {
    let mut w = world(20.0, 2, 0, false);
    let mut targeted = false;
    for _ in 0..60 {
        let o = w.step();
        targeted |= w.targets(&o);
    }
    assert!(w.view().0, "the enemy 20 m in front in the open is seen");
    assert!(targeted, "and engaged");
    assert!(w.in_squad_picture(), "and in the squad's picture");

    // The human changes team: the next update carries side 1.
    w.arena.set_faction(w.human, FactionId(1));
    let o = w.step();
    assert!(
        !w.knows(),
        "1 frame after the change the bot still keeps state on its new teammate"
    );
    assert_eq!(w.view(), (false, false, 0.0, false));
    assert!(
        !w.targets(&o),
        "1 frame after the change the bot still targets its new teammate"
    );
    assert!(
        !w.in_squad_picture(),
        "the squad's picture still holds the new teammate"
    );
    for t in 0..90 {
        let o = w.step();
        assert!(
            !w.knows() && !w.targets(&o) && !w.in_squad_picture(),
            "tick {t} after the change"
        );
    }
}

#[test]
fn a_human_who_leaves_the_bots_side_is_sensed_as_an_enemy_on_the_first_tick() {
    let mut w = world(20.0, 1, 0, false);
    for _ in 0..30 {
        w.step();
    }
    assert!(!w.knows(), "a teammate is not a contact");

    w.arena.set_faction(w.human, FactionId(2));
    w.step();
    let (_, _, meter, _) = w.view();
    assert!(
        meter > 0.0,
        "1 frame after the change the meter has not started (meter {meter})"
    );
    let mut seen_at = None;
    let mut targeted_at = None;
    for t in 2..=60u32 {
        let o = w.step();
        if seen_at.is_none() && w.view().0 {
            seen_at = Some(t);
        }
        if targeted_at.is_none() && w.targets(&o) {
            targeted_at = Some(t);
        }
    }
    // The open-ground meter at 20 m (BOT-DETECT: 4 frames from a standing start).
    assert!(seen_at.is_some_and(|t| t <= 6), "seen at frame {seen_at:?}");
    assert!(targeted_at.is_some(), "never engaged");
}

#[test]
fn a_human_in_grass_who_boards_a_tank_is_seen_and_hides_again_on_foot() {
    // Prone in 0.75 m grass at 30 m: hidden on foot (phase 15).
    let mut w = world(30.0, 2, EntityStateFlags::PRONE.0, true);
    for _ in 0..90 {
        w.step();
    }
    assert_eq!(
        w.view().2,
        0.0,
        "on foot in the grass the meter never fills"
    );

    // Into a tank (the update's domain only: no IN_VEHICLE flag, so the domain alone decides).
    w.arena.set_domain(w.human, LocomotionDomain::Tracked);
    w.step();
    assert!(
        w.view().2 > 0.0,
        "1 frame after boarding, the tank is not being sensed"
    );
    let mut seen_at = None;
    let mut targeted = false;
    for t in 2..=60u32 {
        let o = w.step();
        if seen_at.is_none() && w.view().0 {
            seen_at = Some(t);
        }
        targeted |= w.targets(&o);
    }
    assert!(
        seen_at.is_some_and(|t| t <= 15),
        "tank seen at frame {seen_at:?}"
    );
    assert!(targeted, "the tank is engaged");
    let tank_conc = w
        .manager
        .belief_for(BOT)
        .map_or(1.0, |b| b.concealment_of(w.human));
    assert_eq!(tank_conc, 0.0, "grass hides a tank");

    // Out again, prone in the same grass: the grass counts again on the first frame. (The bot keeps tracking it:
    // its own spot marks it for 7 s and cuts the grass to a quarter, phase 15.)
    w.arena.set_domain(w.human, LocomotionDomain::Foot);
    w.step();
    let conc = w
        .manager
        .belief_for(BOT)
        .map_or(0.0, |b| b.concealment_of(w.human));
    assert!(
        conc > 0.2,
        "1 frame after getting out the grass does not hide it (concealment {conc})"
    );
}

#[test]
fn a_0_4_hosts_updates_keep_the_side_and_domain_of_the_spawn() {
    let mut rt = NemesisRuntime::new(RuntimeConfig::default());
    let mut m = manager(false);
    let human = EntityId::new(7, 0);
    let tf = Transform::from_position(Vec3::new(5.0, 0.0, GROUND_Z));
    let mut input = WorldStepInput::empty(Tick(1), 1.0 / 30.0);
    input.spawns.push(EntitySpawn {
        entity_id: human,
        faction: FactionId(2),
        domain: LocomotionDomain::Foot,
        transform: tf,
        velocity: Vec3::ZERO,
        health: 100.0,
        max_health: 100.0,
        flags: EntityStateFlags::ALIVE,
        autonomous: false,
    });
    rt.step(&input, &mut m);
    let update = |tick, faction, domain| {
        let mut i = WorldStepInput::empty(Tick(tick), 1.0 / 30.0);
        i.updates.push(EntityUpdate {
            entity_id: human,
            transform: tf,
            velocity: Vec3::ZERO,
            health: 100.0,
            flags: EntityStateFlags(EntityStateFlags::ALIVE.0 | EntityStateFlags::IN_VEHICLE.0),
            faction,
            domain,
        });
        i
    };
    let side_domain = |rt: &NemesisRuntime| {
        (
            rt.components().factions.get(human).copied(),
            rt.components().domains.get(human).copied(),
        )
    };
    // A 0.4 host: no side, no domain on the update.
    rt.step(&update(2, None, None), &mut m);
    assert_eq!(
        side_domain(&rt),
        (Some(FactionId(2)), Some(LocomotionDomain::Foot))
    );
    // A 0.5 host.
    rt.step(
        &update(3, Some(FactionId(1)), Some(LocomotionDomain::Tracked)),
        &mut m,
    );
    assert_eq!(
        side_domain(&rt),
        (Some(FactionId(1)), Some(LocomotionDomain::Tracked))
    );
    // Then one field only: the other keeps its value.
    rt.step(&update(4, None, Some(LocomotionDomain::Foot)), &mut m);
    assert_eq!(
        side_domain(&rt),
        (Some(FactionId(1)), Some(LocomotionDomain::Foot))
    );
}

#[test]
fn a_recorded_team_change_and_boarding_replay_identically() {
    let mut w = world(30.0, 2, EntityStateFlags::PRONE.0, true);
    let mut hashes = Vec::new();
    for t in 1..=150u64 {
        match t {
            40 => w.arena.set_domain(w.human, LocomotionDomain::Tracked),
            80 => w.arena.set_faction(w.human, FactionId(1)),
            110 => {
                w.arena.set_faction(w.human, FactionId(2));
                w.arena.set_domain(w.human, LocomotionDomain::Foot);
            }
            _ => {}
        }
        hashes.push(w.step().state_hash);
    }
    let replay = w.runtime.export_replay();
    let bytes = replay.encode();
    let decoded = ReplayFile::decode(&bytes);
    assert_eq!(decoded.as_ref(), Ok(&replay));
    let Ok(decoded) = decoded else {
        return;
    };
    let mut m = manager(true);
    let squad = m.create_squad(FactionId(1));
    m.assign_agent_to_squad(0, squad);
    let out = verify_replay(&decoded, WorkBudget::default(), &mut m);
    assert_eq!(
        out.map(|o| o.iter().map(|x| x.state_hash).collect::<Vec<_>>()),
        Ok(hashes)
    );
}
