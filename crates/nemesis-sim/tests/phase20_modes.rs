//! Phase 20 (rounds BOT-12 / BOT-08 / BOT-34): game modes. Squad Deathmatch squads hunt without objectives, Rush
//! attackers walk up to an M-COM and hold interact to arm it while defenders take the defuse, the mode's profile
//! changes the plan (Rush attackers low on tickets regroup, Conquest squads back-cap quiet flags), Hardcore turns
//! the team's spot markers off, and runs replay identically.

#![allow(clippy::expect_used)]

use std::collections::BTreeMap;

use nemesis_ai::{
    CommanderConfig, CommanderInput, ForceUnit, GameSquadConfig, HUNT_CONTACT_ZONE_BASE,
    HUNT_SEARCH_ZONE_BASE, InfluenceMap2D, MemberId, MemberObservation, ModeState, SearchPoint,
    SensorConfig, SquadAction, TacticalAgentManager, Tasking, TeamScore, TelemetryMask, UseKind,
    UsePoint, ZoneObjective, mode_profile, plan_forces,
};
use nemesis_core::{NemesisRuntime, RuntimeConfig, WorkBudget};
use nemesis_proto::{
    Aabb, ActionFlags, AgentId, EntityId, FactionId, LocomotionDomain, Tick, Vec3, WorldSeed,
    ZoneId,
};
use nemesis_sim::SimArena;

const DT: f32 = 1.0 / 30.0;

/// The scripted host's squad fields (as phase 13's, without humans).
#[derive(Default)]
struct FakeGame {
    players: BTreeMap<u32, (u16, Option<u8>, bool)>,
}

impl FakeGame {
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

fn manager(bounds: Aabb) -> TacticalAgentManager {
    let mut m = TacticalAgentManager::new(
        bounds,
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
    m
}

fn runtime(seed: u64) -> NemesisRuntime {
    NemesisRuntime::new(RuntimeConfig {
        seed: WorldSeed(seed),
        replan_budget: WorkBudget {
            max_items_per_tick: 64,
        },
        ..RuntimeConfig::default()
    })
}

/// Runs ticks `from..=to`; returns the last state hash and how many commands held interact.
fn run(
    arena: &mut SimArena,
    rt: &mut NemesisRuntime,
    m: &mut TacticalAgentManager,
    game: &mut FakeGame,
    from: u64,
    to: u64,
) -> (u64, u32) {
    let mut hash = 0;
    let mut interact = 0;
    for t in from..=to {
        let input = arena.build_step_input(Tick(t));
        let out = rt.step(&input, m);
        interact += out
            .commands
            .iter()
            .filter(|c| c.actions.contains(ActionFlags::INTERACT))
            .count() as u32;
        arena.apply_step_output(&out);
        hash = out.state_hash;
        if t % 30 == 0 {
            game.poll(m);
        }
    }
    (hash, interact)
}

fn sdm_mode() -> ModeState {
    let mut m = ModeState {
        mode: "bc2/squaddeathmatch".into(),
        ..ModeState::default()
    };
    for team in 1..=4u16 {
        m.set_team(TeamScore {
            team: FactionId(team),
            score: Some(0),
            score_target: Some(50),
            ..TeamScore::default()
        });
    }
    m
}

/// Four squads in the corners, walls between them, no objectives; the search points are the corners and the middle.
fn sdm_run(seed: u64, with_mode: bool) -> (u64, TacticalAgentManager, SimArena) {
    let bounds = Aabb::new(Vec3::new(-100.0, -100.0, 0.0), Vec3::new(100.0, 100.0, 5.0));
    let mut arena = SimArena::new(bounds, DT);
    let mut game = FakeGame::default();
    let corners = [(-80.0, -80.0), (80.0, -80.0), (-80.0, 80.0), (80.0, 80.0)];
    for team in 1..=4u16 {
        let (cx, cy) = corners[usize::from(team - 1)];
        for k in 0..4u32 {
            let id = u32::from(team - 1) * 4 + k;
            arena.spawn_entity(
                FactionId(team),
                LocomotionDomain::Foot,
                Vec3::new(cx + k as f32 * 2.0, cy, 1.0),
                100.0,
                true,
            );
            game.players.insert(id, (team, Some(0), false));
        }
    }
    let mut m = manager(bounds);
    let mut search: Vec<SearchPoint> = corners
        .iter()
        .map(|&(x, y)| SearchPoint {
            position: Vec3::new(x * 0.8, y * 0.8, 1.0),
            weight: 1.0,
        })
        .collect();
    search.push(SearchPoint {
        position: Vec3::new(0.0, 0.0, 1.0),
        weight: 1.5,
    });
    m.set_search_points(&search);
    if with_mode {
        m.set_mode_state(Some(sdm_mode()));
    }
    let mut rt = runtime(seed);
    let (hash, _) = run(&mut arena, &mut rt, &mut m, &mut game, 1, 600);
    (hash, m, arena)
}

#[test]
fn squad_deathmatch_squads_hunt_without_any_objective() {
    let (_, m, arena) = sdm_run(2001, true);
    for team in 1..=4u16 {
        let s = m.game_squads().squad(FactionId(team), 0).expect("squad 0");
        let o = s.order.expect("a hunt order");
        assert!(
            o.zone.0 >= HUNT_SEARCH_ZONE_BASE,
            "team {team}: a hunt zone, not a flag: {:?}",
            o.zone
        );
        let plan = m.team_plan(FactionId(team)).expect("a plan");
        assert!(plan.tasks.iter().all(|t| t.tasking == Tasking::Assault));
    }
    // The squads left their corners: the mean distance of every team from its start grew.
    let starts = [
        (-80.0f32, -80.0f32),
        (80.0, -80.0),
        (-80.0, 80.0),
        (80.0, 80.0),
    ];
    for team in 1..=4u32 {
        let (sx, sy) = starts[(team - 1) as usize];
        let moved = (0..4u32)
            .filter_map(|k| arena.entity(EntityId::new((team - 1) * 4 + k, 0)))
            .map(|e| {
                Vec3::new(
                    e.transform.position.x - sx,
                    e.transform.position.y - sy,
                    0.0,
                )
                .length()
            })
            .sum::<f32>()
            / 4.0;
        assert!(moved > 10.0, "team {team} moved {moved} m");
    }
}

#[test]
fn without_a_hunting_mode_squads_get_no_order_and_no_objective() {
    let (_, m, _) = sdm_run(2002, false);
    for team in 1..=4u16 {
        let s = m.game_squads().squad(FactionId(team), 0).expect("squad 0");
        assert!(s.order.is_none(), "no mode, no objectives: no plan");
    }
}

#[test]
fn squad_deathmatch_runs_replay_identically() {
    let a = sdm_run(2003, true).0;
    let b = sdm_run(2003, true).0;
    assert_eq!(a, b);
}

fn rush_mode(attacker_tickets: u32) -> ModeState {
    let mut m = ModeState {
        mode: "bc2/rush".into(),
        attackers: Some(FactionId(1)),
        objectives_remaining: Some(4),
        ..ModeState::default()
    };
    m.set_team(TeamScore {
        team: FactionId(1),
        tickets: Some(attacker_tickets),
        tickets_max: Some(100),
        ..TeamScore::default()
    });
    m.set_team(TeamScore {
        team: FactionId(2),
        ..TeamScore::default()
    });
    m
}

/// Four attackers 60 m from an M-COM the defenders own; returns the run's interact commands, the board and the
/// attackers' closest distance to the M-COM.
fn rush_run(seed: u64) -> (u32, TacticalAgentManager, f32, u64) {
    let bounds = Aabb::new(Vec3::new(-100.0, -100.0, 0.0), Vec3::new(100.0, 100.0, 5.0));
    let mut arena = SimArena::new(bounds, DT);
    let mut game = FakeGame::default();
    for k in 0..4u32 {
        arena.spawn_entity(
            FactionId(1),
            LocomotionDomain::Foot,
            Vec3::new(-60.0, k as f32 * 2.0, 1.0),
            100.0,
            true,
        );
        game.players.insert(k, (1, None, false));
    }
    let mcom = Vec3::new(0.0, 0.0, 1.0);
    let mut m = manager(bounds);
    m.upsert_zone_objective(ZoneObjective {
        zone_id: ZoneId(101),
        position: mcom,
        owner: Some(FactionId(2)),
        strategic_value: 1.2,
        contested: false,
    });
    m.set_mode_state(Some(rush_mode(90)));
    m.set_use_points(&[UsePoint {
        zone: ZoneId(101),
        position: mcom,
        team: FactionId(1),
        kind: UseKind::Arm,
        hold_s: 2.0,
    }]);
    let mut rt = runtime(seed);
    let (hash, interact) = run(&mut arena, &mut rt, &mut m, &mut game, 1, 1200);
    let closest = (0..4u32)
        .filter_map(|k| arena.entity(EntityId::new(k, 0)))
        .map(|e| Vec3::new(e.transform.position.x, e.transform.position.y, 0.0).length())
        .fold(f32::MAX, f32::min);
    (interact, m, closest, hash)
}

#[test]
fn a_rush_attacker_walks_to_the_mcom_and_holds_interact_to_arm_it() {
    let (interact, m, closest, _) = rush_run(2004);
    let b = m.use_board();
    assert_eq!(b.stats.claims, 1, "one attacker claims the M-COM");
    assert!(b.stats.uses_started >= 1, "{:?}", b.stats);
    assert!(closest <= 2.0, "an attacker reached it: {closest} m");
    // The arm hold is 2 s at 30 Hz: the input was held for longer than that.
    assert!(interact >= 60, "interact held {interact} ticks");
}

#[test]
fn rush_runs_replay_identically() {
    assert_eq!(rush_run(2005).3, rush_run(2005).3);
}

fn unit(key: u32, x: f32, y: f32, strength: f32) -> ForceUnit {
    ForceUnit {
        key,
        position: Some(Vec3::new(x, y, 0.0)),
        strength,
        full_strength: 4.0,
        contacts: 0,
        contact_centroid: None,
    }
}

#[test]
fn the_mode_profile_changes_the_plan_rush_attackers_regroup_and_conquest_back_caps() {
    let base = CommanderConfig::default();
    let inf = InfluenceMap2D::new(
        Aabb::new(Vec3::new(-200.0, -200.0, 0.0), Vec3::new(200.0, 200.0, 5.0)),
        10.0,
    );
    // An enemy-held objective far behind the lines nobody reported, and a near neutral one.
    let objectives = [
        ZoneObjective {
            zone_id: ZoneId(1),
            position: Vec3::new(0.0, 40.0, 0.0),
            owner: None,
            strategic_value: 1.0,
            contested: false,
        },
        ZoneObjective {
            zone_id: ZoneId(2),
            position: Vec3::new(0.0, 150.0, 0.0),
            owner: Some(FactionId(2)),
            strategic_value: 1.0,
            contested: false,
        },
    ];
    let units = [unit(0, 0.0, 0.0, 4.0), unit(1, 5.0, 0.0, 1.9)];
    let plan_with = |mode: &ModeState| {
        let p = mode_profile(Some(mode), FactionId(1), &base);
        plan_forces(
            &CommanderInput {
                faction: FactionId(1),
                objectives: &objectives,
                contacts: &[],
                influence: &inf,
                opponent_model: None,
                units: &units,
                mode: Some(mode),
            },
            &p.commander,
        )
    };
    // Conquest: the quiet enemy flag outranks the neutral one (back-capping).
    let cq = ModeState {
        mode: "bc2/conquest".into(),
        ..ModeState::default()
    };
    let plan = plan_with(&cq);
    assert_eq!(plan.zones[0].zone, ZoneId(2), "{:?}", plan.zones);
    let neutral = plan_forces(
        &CommanderInput {
            faction: FactionId(1),
            objectives: &objectives,
            contacts: &[],
            influence: &inf,
            opponent_model: None,
            units: &units,
            mode: None,
        },
        &base,
    );
    assert_eq!(
        neutral.zones[0].zone,
        ZoneId(1),
        "without the profile the neutral flag leads"
    );
    // Rush attackers: a squad at 1.9 of 4 keeps fighting with full tickets... (above the base 40 %) but regroups
    // once the profile's ticket-aware threshold applies, and earlier still when low on tickets.
    let rush = plan_with(&rush_mode(90));
    let low = plan_with(&rush_mode(20));
    let tasking = |p: &nemesis_ai::TeamPlan| p.task(1).map(|t| t.tasking);
    assert_eq!(tasking(&neutral), Some(Tasking::Assault));
    assert_eq!(tasking(&rush), Some(Tasking::Regroup));
    assert_eq!(tasking(&low), Some(Tasking::Regroup));
    assert!(
        low.tasks.iter().all(|t| t.acceptable_risk <= 0.45),
        "low tickets: careful"
    );
}

#[test]
fn hardcore_bots_send_no_spot_markers() {
    // Two bots face each other in the open: on a normal server the one that sees the other spots it; on Hardcore
    // nobody does.
    let spots = |hardcore: bool| {
        let bounds = Aabb::new(Vec3::new(-50.0, -50.0, 0.0), Vec3::new(50.0, 50.0, 5.0));
        let mut arena = SimArena::new(bounds, DT);
        arena.spawn_entity(
            FactionId(1),
            LocomotionDomain::Foot,
            Vec3::new(-10.0, 0.0, 1.0),
            100.0,
            true,
        );
        arena.spawn_entity(
            FactionId(2),
            LocomotionDomain::Foot,
            Vec3::new(10.0, 0.0, 1.0),
            100.0,
            true,
        );
        let mut m = manager(bounds);
        m.set_mode_state(Some(ModeState {
            mode: "bc2/conquest".into(),
            hardcore,
            ..ModeState::default()
        }));
        let mut rt = runtime(2006);
        let mut n = 0;
        for t in 1..=90 {
            let input = arena.build_step_input(Tick(t));
            let out = rt.step(&input, &mut m);
            n += out
                .commands
                .iter()
                .filter(|c| c.actions.contains(ActionFlags::SPOT_TARGET))
                .count();
            arena.apply_step_output(&out);
        }
        n
    };
    assert!(spots(false) > 0, "a normal server: spots");
    assert_eq!(spots(true), 0, "Hardcore: no spot markers");
}

#[test]
fn hunt_zone_ids_do_not_collide_with_flags_or_mcoms() {
    const { assert!(HUNT_SEARCH_ZONE_BASE > 1000 && HUNT_CONTACT_ZONE_BASE > HUNT_SEARCH_ZONE_BASE) };
}
