//! Phase 28 (round SIM-1): the arena as a game stand-in. A host's [`Terrain`] puts foot entities on the ground and
//! stops rounds at hills and cover; the ballistic combat model hits by range, aim error, stance and cover and lets
//! near misses suppress; stance and sprint follow the agents' inputs after their transition times; the shared mode
//! rules (Conquest, Rush, Squad Deathmatch, respawns) run a whole match; and all of it replays identically.

#![allow(clippy::expect_used)]

mod ratchet;

use std::collections::BTreeMap;
use std::sync::Arc;

use nemesis_ai::{
    ConcealmentGrid, GameSquadConfig, GroundCover, MemberId, MemberObservation, SensorConfig,
    SquadAction, TacticalAgentManager, TelemetryMask,
};
use nemesis_core::{NemesisRuntime, RuntimeConfig, WorkBudget};
use nemesis_proto::{
    Aabb, ActionFlags, AgentCommand, AgentId, EntityId, EntityStateFlags, FactionId,
    LocomotionDomain, Tick, Vec3, WorldEvent, WorldSeed, WorldStepOutput, ZoneId,
};
use nemesis_sim::{
    BodyTuning, CombatModel, CombatTuning, Conquest, DEFAULT_RIFLE, Flag, HeightGrid, MatchRules,
    ModeRules, Respawn, SimArena, SquadDeathmatch, Terrain, WeaponSpec,
};

const DT: f32 = 1.0 / 30.0;

fn bounds() -> Aabb {
    Aabb::new(
        Vec3::new(-100.0, -100.0, -5.0),
        Vec3::new(100.0, 100.0, 30.0),
    )
}

/// One step of scripted commands (no agents): the arena's output side driven by hand.
fn step(arena: &mut SimArena, t: u64, cmds: Vec<AgentCommand>) -> Vec<WorldEvent> {
    arena.apply_step_output(&WorldStepOutput {
        tick: Tick(t),
        commands: cmds,
        query_requests: Vec::new(),
        state_hash: 0,
    });
    // What the agents get next tick.
    arena.build_step_input(Tick(t + 1)).events
}

fn cmd(id: EntityId) -> AgentCommand {
    AgentCommand::idle(AgentId::new(id.index(), 0), id)
}

/// A shooter firing every tick at `target`'s chest for `ticks`; returns (hits, rounds).
fn fire_at(
    arena: &mut SimArena,
    shooter: EntityId,
    target: EntityId,
    ticks: u64,
    actions: ActionFlags,
) -> (u32, u32) {
    for t in 1..=ticks {
        let s = arena.entity(shooter).expect("shooter").transform.position;
        let e = arena.entity(target).expect("target");
        let chest = e.transform.position + Vec3::new(0.0, 0.0, [1.2, 0.8, 0.25][e.stance_index()]);
        let mut c = cmd(shooter);
        c.aim_dir = (chest - (s + Vec3::new(0.0, 0.0, 1.6))).normalize_or_zero();
        c.actions = ActionFlags(ActionFlags::FIRE_PRIMARY.0 | actions.0);
        step(arena, t, vec![c]);
    }
    let m = arena.entity(shooter).expect("shooter").metrics;
    (m.hits, m.rounds_fired)
}

fn ballistic_duel(dist: f32, target_flags: EntityStateFlags, seed: u64) -> SimArena {
    let mut a = SimArena::new(bounds(), DT).with_combat(CombatModel::Ballistic(CombatTuning {
        seed,
        ..CombatTuning::default()
    }));
    a.spawn_entity(
        FactionId(1),
        LocomotionDomain::Foot,
        Vec3::new(0.0, 0.0, 0.0),
        100.0,
        false,
    );
    let t = a.spawn_entity(
        FactionId(2),
        LocomotionDomain::Foot,
        Vec3::new(dist, 0.0, 0.0),
        1.0e9,
        false,
    );
    a.set_flags(t, target_flags);
    a
}

#[test]
fn the_ballistic_model_hits_less_with_range_and_against_smaller_stances() {
    let hits = |dist: f32, flags: EntityStateFlags, zoom: bool| {
        let mut a = ballistic_duel(dist, flags, 7);
        let z = if zoom {
            ActionFlags::ZOOM
        } else {
            ActionFlags::NONE
        };
        fire_at(&mut a, EntityId::new(0, 0), EntityId::new(1, 0), 600, z)
    };
    let standing = EntityStateFlags::ALIVE;
    let prone = EntityStateFlags(EntityStateFlags::ALIVE.0 | EntityStateFlags::PRONE.0);
    let (near, n_near) = hits(15.0, standing, false);
    let (far, n_far) = hits(70.0, standing, false);
    assert!(n_near > 100 && n_near == n_far, "{n_near} {n_far}");
    assert!(
        near > far * 2,
        "hip fire: 15 m {near} vs 70 m {far} of {n_near}"
    );
    let (far_zoom, _) = hits(70.0, standing, true);
    assert!(far_zoom > far * 2, "aimed: {far_zoom} vs hip {far}");
    let (far_prone, _) = hits(70.0, prone, true);
    assert!(
        far_prone < far_zoom,
        "prone {far_prone} vs standing {far_zoom}"
    );
    // Not a hit every round, even close.
    assert!(near < n_near, "{near} of {n_near}");
}

#[test]
fn a_magazine_runs_dry_and_the_reload_takes_its_time() {
    let mut a = ballistic_duel(20.0, EntityStateFlags::ALIVE, 9);
    let s = EntityId::new(0, 0);
    a.set_weapon(
        s,
        WeaponSpec {
            magazine: 10,
            magazines: 2,
            reload_s: 2.0,
            ..DEFAULT_RIFLE
        },
    );
    // 600 rpm: 10 rounds in 1 s, then 2 s of reload, then the last 10; then nothing.
    let (_, fired) = fire_at(&mut a, s, EntityId::new(1, 0), 150, ActionFlags::NONE);
    assert_eq!(fired, 20);
    let e = a.entity(s).expect("shooter");
    assert_eq!(e.metrics.reloads, 1);
    let r = e.weapon.expect("weapon").reading();
    assert!(r.dry(), "{r:?}");
}

#[test]
fn cover_stops_rounds_and_near_misses_crack_past_the_soldier_behind_it() {
    // A 1 m wall 3 m in front of a crouched soldier 40 m away.
    let terrain = HeightGrid::flat([-100.0, -100.0], 2.0, 101, 101, 0.0)
        .with_cover(Vec3::new(36.5, -2.0, 0.0), Vec3::new(37.5, 2.0, 1.0));
    let mut a = SimArena::new(bounds(), DT)
        .with_terrain(Arc::new(terrain))
        .with_combat(CombatModel::Ballistic(CombatTuning::default()));
    let s = a.spawn_entity(
        FactionId(1),
        LocomotionDomain::Foot,
        Vec3::new(0.0, 0.0, 0.0),
        100.0,
        false,
    );
    let t = a.spawn_entity(
        FactionId(2),
        LocomotionDomain::Foot,
        Vec3::new(40.0, 0.0, 0.0),
        1.0e9,
        false,
    );
    a.set_flags(
        t,
        EntityStateFlags(EntityStateFlags::ALIVE.0 | EntityStateFlags::CROUCHED.0),
    );
    let mut cracks = 0;
    for tick in 1..=300u64 {
        let mut c = cmd(s);
        c.aim_dir = (Vec3::new(40.0, 0.0, 0.8) - Vec3::new(0.0, 0.0, 1.6)).normalize_or_zero();
        c.actions = ActionFlags(ActionFlags::FIRE_PRIMARY.0 | ActionFlags::ZOOM.0);
        cracks += step(&mut a, tick, vec![c])
            .iter()
            .filter(|e| matches!(e, WorldEvent::SoundEmitted { source: Some(src), loudness, .. } if *src == s && *loudness < 1.0))
            .count();
    }
    let target = a.entity(t).expect("target").metrics;
    let shooter = a.entity(s).expect("shooter").metrics;
    assert!(shooter.rounds_fired > 50);
    // Rounds over the wall's top can still reach the upper body; most stop in the wall.
    assert!(shooter.hits * 4 < shooter.rounds_fired, "{shooter:?}");
    assert!(
        target.near_misses as usize == cracks && cracks > 20,
        "{target:?} {cracks}"
    );
    // Standing up behind it, the chest shows.
    a.set_flags(t, EntityStateFlags::ALIVE);
    let (hits, fired) = fire_at(&mut a, s, t, 300, ActionFlags::ZOOM);
    assert!(
        hits - shooter.hits > (fired - shooter.rounds_fired) / 3,
        "{hits} of {fired}"
    );
}

#[test]
fn foot_entities_stand_on_the_terrain_and_cannot_leave_it() {
    // A 6 m hill (a cone) at the origin; no ground east of x = 30.
    let terrain = HeightGrid::flat([-100.0, -100.0], 2.0, 101, 101, 0.0).with_heights(|x, y| {
        if x > 30.5 {
            f32::NAN
        } else {
            (6.0 - 0.3 * (x * x + y * y).sqrt()).max(0.0)
        }
    });
    let t: Arc<dyn Terrain> = Arc::new(terrain);
    let mut a = SimArena::new(bounds(), DT).with_terrain(Arc::clone(&t));
    let e = a.spawn_entity(
        FactionId(1),
        LocomotionDomain::Foot,
        Vec3::new(-25.0, 0.0, 9.0),
        100.0,
        true,
    );
    assert_eq!(
        a.entity(e).expect("e").transform.position.z,
        0.0,
        "spawned on the ground"
    );
    let mut top = 0.0f32;
    for tick in 1..=600u64 {
        let mut c = cmd(e);
        c.move_dir = Vec3::new(1.0, 0.0, 0.0);
        c.desired_speed = 5.0;
        step(&mut a, tick, vec![c]);
        let p = a.entity(e).expect("e").transform.position;
        let g = t.ground_z(p.x, p.y).expect("on the ground");
        assert!((p.z - g).abs() < 1e-5, "tick {tick}: z {} ground {g}", p.z);
        top = top.max(p.z);
    }
    let p = a.entity(e).expect("e").transform.position;
    assert!(top > 5.5, "went over the hill: {top}");
    assert!(
        p.x <= 30.0 && p.x > 29.0,
        "stopped at the edge of the ground: {p:?}"
    );
    // The hill hides one side from the other.
    assert!(!a.line_clear(Vec3::new(-20.0, 0.0, 1.6), Vec3::new(20.0, 0.0, 1.6)));
    assert!(a.line_clear(Vec3::new(-20.0, 30.0, 1.6), Vec3::new(20.0, 30.0, 1.6)));
}

#[test]
fn stance_and_sprint_follow_the_inputs_after_their_transition_times() {
    let mut a = SimArena::new(bounds(), DT).with_body(BodyTuning::default());
    let e = a.spawn_entity(
        FactionId(1),
        LocomotionDomain::Foot,
        Vec3::new(0.0, 0.0, 0.0),
        100.0,
        true,
    );
    let flags_after = |a: &mut SimArena, from: u64, n: u64, actions: ActionFlags, speed: f32| {
        for t in from..from + n {
            let mut c = cmd(e);
            c.actions = actions;
            c.move_dir = Vec3::new(0.0, 1.0, 0.0);
            c.desired_speed = speed;
            step(a, t, vec![c]);
        }
        a.entity(e).expect("e").flags
    };
    // Crouch takes 0.25 s: 7 ticks are not enough, 8 are.
    let f = flags_after(&mut a, 1, 7, ActionFlags::CROUCH, 0.0);
    assert!(!f.contains(EntityStateFlags::CROUCHED));
    let f = flags_after(&mut a, 8, 1, ActionFlags::CROUCH, 0.0);
    assert!(f.contains(EntityStateFlags::CROUCHED));
    // Prone from a crouch: 1 s.
    let f = flags_after(&mut a, 9, 29, ActionFlags::PRONE, 0.0);
    assert!(f.contains(EntityStateFlags::CROUCHED) && !f.contains(EntityStateFlags::PRONE));
    let f = flags_after(&mut a, 38, 1, ActionFlags::PRONE, 0.0);
    assert!(f.contains(EntityStateFlags::PRONE) && !f.contains(EntityStateFlags::CROUCHED));
    // Prone, the speed is capped at 1 m/s.
    let y0 = a.entity(e).expect("e").transform.position.y;
    flags_after(&mut a, 39, 30, ActionFlags::PRONE, 6.0);
    let dy = a.entity(e).expect("e").transform.position.y - y0;
    assert!((dy - 1.0).abs() < 0.01, "{dy}");
    // Up and sprinting: 0.9 s to stand, 0.2 s more to sprint, then 7 m/s.
    let f = flags_after(&mut a, 69, 27, ActionFlags::SPRINT, 6.0);
    assert!(!f.contains(EntityStateFlags::SPRINTING));
    let f = flags_after(&mut a, 96, 8, ActionFlags::SPRINT, 8.0);
    assert!(f.contains(EntityStateFlags::SPRINTING) && !f.contains(EntityStateFlags::PRONE));
    let m = a.entity(e).expect("e").metrics;
    assert_eq!(m.stance_changes, 3);
    assert!(m.ticks_prone > 30 && m.ticks_crouched >= 30, "{m:?}");
}

#[test]
fn conquest_flags_change_hands_after_the_capture_time_and_the_loser_bleeds() {
    let mut a = SimArena::new(bounds(), DT);
    for k in 0..2 {
        a.spawn_entity(
            FactionId(1),
            LocomotionDomain::Foot,
            Vec3::new(k as f32, 0.0, 0.0),
            100.0,
            false,
        );
    }
    let mut c = Conquest::new(
        "conquest",
        vec![
            Flag::new(
                ZoneId(1),
                Vec3::new(0.0, 0.0, 0.0),
                10.0,
                Some(FactionId(2)),
            ),
            Flag::new(
                ZoneId(2),
                Vec3::new(50.0, 0.0, 0.0),
                10.0,
                Some(FactionId(2)),
            ),
        ],
        &[FactionId(1), FactionId(2)],
        100,
    );
    // Two soldiers drain team 2's full bar in 5 s, then fill their own in 5 s more.
    let mut owner_at = None;
    let mut events = Vec::new();
    for t in 1..=330u64 {
        events.extend(step(&mut a, t, Vec::new()));
        c.tick(&mut a, t as f32 * DT);
        if owner_at.is_none() && c.flags[0].owner == Some(FactionId(1)) {
            owner_at = Some(t);
        }
    }
    let at = owner_at.expect("captured");
    assert!((299..=301).contains(&at), "captured at tick {at}");
    assert_eq!(c.log.len(), 2, "neutralised, then captured: {:?}", c.log);
    assert!(events.iter().any(|e| matches!(
        e,
        WorldEvent::ZoneControlChanged {
            zone: ZoneId(1),
            owner: Some(FactionId(1))
        }
    )));
    // Team 1 held fewer flags until the capture (0 against 2, then 0 against 1): just under 10 s (the capture comes
    // first in its tick), so one ticket at 5 s; then 1 against 1.
    assert_eq!(c.tickets_left(FactionId(1)), Some(99));
    assert_eq!(c.tickets_left(FactionId(2)), Some(100));
    // A soldier of team 2 on the flag: contested, the bar holds.
    a.spawn_entity(
        FactionId(2),
        LocomotionDomain::Foot,
        Vec3::new(2.0, 2.0, 0.0),
        100.0,
        false,
    );
    step(&mut a, 331, Vec::new());
    c.tick(&mut a, 331.0 * DT);
    assert!(c.flags[0].contested && c.flags[0].bar >= 1.0);
}

#[test]
fn squad_deathmatch_scores_kills_and_respawns_bring_soldiers_back() {
    let mut a = SimArena::new(bounds(), DT);
    let s = a.spawn_entity(
        FactionId(1),
        LocomotionDomain::Foot,
        Vec3::new(0.0, 0.0, 0.0),
        100.0,
        false,
    );
    let v = a.spawn_entity(
        FactionId(2),
        LocomotionDomain::Foot,
        Vec3::new(10.0, 0.0, 0.0),
        40.0,
        false,
    );
    let spawns = BTreeMap::from([(FactionId(2), vec![Vec3::new(80.0, 80.0, 0.0)])]);
    let mut rules = MatchRules::new(
        ModeRules::SquadDeathmatch(SquadDeathmatch::new(
            "sqdm",
            &[FactionId(1), FactionId(2)],
            2,
        )),
        Some(Respawn::new(3.0, spawns)),
    );
    let mut died_at = None;
    for t in 1..=400u64 {
        let mut c = cmd(s);
        c.aim_dir = Vec3::new(1.0, 0.0, 0.0);
        c.actions = ActionFlags::FIRE_PRIMARY;
        let out = WorldStepOutput {
            tick: Tick(t),
            commands: vec![c],
            query_requests: Vec::new(),
            state_hash: 0,
        };
        let _ = a.build_step_input(Tick(t));
        a.apply_step_output(&out);
        rules.step(&mut a, &out);
        if died_at.is_none()
            && !a
                .entity(v)
                .expect("v")
                .flags
                .contains(EntityStateFlags::ALIVE)
        {
            died_at = Some(t);
        }
    }
    // Fixed model: 20 damage every 8 ticks; 40 health dies on the second round (tick 9). Back 3 s later at its spawn,
    // out of reach.
    assert_eq!(died_at, Some(9));
    let k = a.kills()[0];
    assert_eq!((k.victim, k.attacker, k.tick), (v, Some(s), Tick(9)));
    let e = a.entity(v).expect("v");
    assert!(e.flags.contains(EntityStateFlags::ALIVE) && e.health == 40.0);
    assert_eq!(e.transform.position, Vec3::new(80.0, 80.0, 0.0));
    let ModeRules::SquadDeathmatch(sdm) = &rules.mode else {
        panic!("mode")
    };
    assert_eq!(sdm.scores[&FactionId(1)], 1);
    assert_eq!(rules.winner(), None);
    assert_eq!(a.entity(s).expect("s").metrics.kills, 1);
    assert_eq!(rules.respawn.as_ref().expect("respawn").respawns, 1);
}

// ---------------------------------------------------------------------------------------------------------------
// A whole Conquest match on a terrain with the ballistic model, the body model and respawns.
// ---------------------------------------------------------------------------------------------------------------

/// The host's squad fields (as phase 20's).
#[derive(Default)]
struct Squads {
    players: BTreeMap<u32, (u16, Option<u8>, bool)>,
}

impl Squads {
    fn poll(&mut self, m: &mut TacticalAgentManager) {
        let obs: Vec<MemberObservation> = self
            .players
            .iter()
            .map(|(&id, &(team, squad, leader))| MemberObservation {
                member: MemberId(id),
                team: FactionId(team),
                squad,
                is_leader: leader,
                human: false,
                agent: Some(AgentId::new(id, 0)),
            })
            .collect();
        let now = m.clock_s();
        let mut actions = m.sync_game_squads(&obs, now);
        actions.extend(m.take_squad_actions());
        for a in actions {
            match a {
                SquadAction::Join { member, squad, .. } => {
                    if let Some(p) = self.players.get_mut(&member.0) {
                        p.1 = Some(squad);
                        p.2 = false;
                    }
                }
                SquadAction::MakeLeader {
                    member,
                    team,
                    squad,
                } => {
                    for p in self.players.values_mut() {
                        if p.0 == team.0 && p.1 == Some(squad) {
                            p.2 = false;
                        }
                    }
                    if let Some(p) = self.players.get_mut(&member.0) {
                        p.2 = true;
                    }
                }
                SquadAction::PlaceOrder { .. } => {}
            }
        }
    }
}

struct Match {
    hash: u64,
    arena: SimArena,
    rules: MatchRules,
}

/// Four a side on a valley floor with a 4 m hill in the middle, grass on its south side and a wall on its top;
/// three flags (each base's and the hill's), 50 tickets each, 5 s respawns; `secs` seconds.
fn conquest_match(seed: u64, secs: u64) -> Match {
    let mut grass = ConcealmentGrid::new([-100.0, -100.0], 1.0);
    grass.fill_rect(
        -20.0,
        -30.0,
        20.0,
        -8.0,
        GroundCover {
            ground_z: 0.0,
            height: 0.75,
            density: 1.0,
            view_distance: 55.0,
        },
    );
    let terrain = HeightGrid::flat([-100.0, -100.0], 2.0, 101, 101, 0.0)
        .with_heights(|x, y| (4.0 - 0.2 * (x * x + y * y).sqrt()).max(0.0))
        .with_cover(Vec3::new(-1.0, -6.0, 3.0), Vec3::new(1.0, 6.0, 5.0))
        .with_concealment(grass);
    let mut arena = SimArena::new(bounds(), DT)
        .with_terrain(Arc::new(terrain))
        .with_combat(CombatModel::Ballistic(CombatTuning {
            seed,
            ..CombatTuning::default()
        }))
        .with_body(BodyTuning::default());
    let mut squads = Squads::default();
    for team in 1..=2u16 {
        let x = if team == 1 { -70.0 } else { 70.0 };
        for k in 0..4u32 {
            let id = u32::from(team - 1) * 4 + k;
            arena.spawn_entity(
                FactionId(team),
                LocomotionDomain::Foot,
                Vec3::new(x, k as f32 * 3.0 - 4.5, 0.0),
                100.0,
                true,
            );
            squads.players.insert(id, (team, None, false));
        }
    }
    let conquest = Conquest::new(
        "bc2/conquest",
        vec![
            Flag::new(
                ZoneId(1),
                Vec3::new(-60.0, 0.0, 0.0),
                10.0,
                Some(FactionId(1)),
            ),
            Flag::new(ZoneId(2), Vec3::new(0.0, 0.0, 4.0), 10.0, None),
            Flag::new(
                ZoneId(3),
                Vec3::new(60.0, 0.0, 0.0),
                10.0,
                Some(FactionId(2)),
            ),
        ],
        &[FactionId(1), FactionId(2)],
        50,
    );
    let spawns = BTreeMap::from([
        (
            FactionId(1),
            vec![Vec3::new(-75.0, -5.0, 0.0), Vec3::new(-75.0, 5.0, 0.0)],
        ),
        (
            FactionId(2),
            vec![Vec3::new(75.0, -5.0, 0.0), Vec3::new(75.0, 5.0, 0.0)],
        ),
    ]);
    let mut rules = MatchRules::new(
        ModeRules::Conquest(conquest),
        Some(Respawn::new(5.0, spawns)),
    );

    let mut m = TacticalAgentManager::new(
        bounds(),
        1.0,
        0.5,
        1.0,
        SensorConfig::default(),
        TelemetryMask::NONE,
    );
    *m.game_squads_mut().config_mut() = GameSquadConfig {
        default_leash_m: 15.0,
        ..GameSquadConfig::default()
    };
    m.set_concealment(arena.terrain().and_then(|t| t.concealment()));
    rules.publish(&mut m);
    let mut rt = NemesisRuntime::new(RuntimeConfig {
        seed: WorldSeed(seed),
        replan_budget: WorkBudget {
            max_items_per_tick: 64,
        },
        ..RuntimeConfig::default()
    });
    let mut hash = 0;
    for t in 1..=secs * 30 {
        // The game's magazine counter, as a host reads it.
        for e in arena.entities() {
            if let Some(w) = e.weapon {
                m.set_weapon_reading(e.id.index(), Some(w.reading()));
            }
        }
        let input = arena.build_step_input(Tick(t));
        let out = rt.step(&input, &mut m);
        arena.apply_step_output(&out);
        hash = out.state_hash;
        if rules.step(&mut arena, &out) {
            rules.publish(&mut m);
        }
        if t % 30 == 0 {
            squads.poll(&mut m);
        }
    }
    Match { hash, arena, rules }
}

#[test]
fn a_conquest_match_on_a_terrain_fights_captures_and_replays_identically() {
    let a = conquest_match(2801, 90);
    let ModeRules::Conquest(c) = &a.rules.mode else {
        panic!("mode")
    };
    let all: Vec<_> = a.arena.entities().map(|e| e.metrics).collect();
    let fired: u32 = all.iter().map(|m| m.rounds_fired).sum();
    let hits: u32 = all.iter().map(|m| m.hits).sum();
    let crouched: u32 = all.iter().map(|m| m.ticks_crouched + m.ticks_prone).sum();
    let alive: u32 = all.iter().map(|m| m.ticks_alive).sum();
    eprintln!(
        "match: fired {fired} hits {hits} kills {} crouch/prone {crouched}/{alive} flags {:?} tickets {:?} log {:?}",
        a.arena.kills().len(),
        c.flags
            .iter()
            .map(|f| (f.zone.0, f.owner.map(|o| o.0), f.bar))
            .collect::<Vec<_>>(),
        c.tickets,
        c.log
    );
    assert!(fired > 0, "the teams met and fired");
    assert!(hits > 0 && hits < fired, "{hits} of {fired}");
    assert!(!c.log.is_empty(), "a flag changed hands: {:?}", c.flags);
    // Everyone alive on foot stands on the ground.
    let terrain = a.arena.terrain().expect("terrain");
    for e in a
        .arena
        .entities()
        .filter(|e| e.flags.contains(EntityStateFlags::ALIVE))
    {
        let p = e.transform.position;
        let g = terrain.ground_z(p.x, p.y).expect("ground");
        assert!((p.z - g).abs() < 1e-4, "{p:?} over {g}");
    }
    let b = conquest_match(2801, 90);
    assert_eq!(a.hash, b.hash);
    assert_eq!(a.arena.kills(), b.arena.kills());
    assert_eq!(a.rules, b.rules);
    ratchet::check("phase28_conquest_match", &format!("{:016x}", a.hash));
}
