//! Phase 13 (round BOT-SQ1): game squads in headless scenarios. A scripted host stands in for the game: it keeps
//! each player's team, squad and leader flag, applies the squad actions nemesis asks for (join, make leader),
//! echoes bot leaders' orders back as the game would show them, and plays a human leader who orders their squad.
//!
//! Assertions follow the live cells of the design (_rounds/bot-11-12, section 4): every bot in a squad with a
//! leader, bot leaders ordering, members inside the order area, a human order moving the squad, one claim per
//! request, four teams, and identical replays.

#![allow(clippy::expect_used)]

use std::collections::BTreeMap;

use nemesis_ai::{
    AgentRole, GameSquadConfig, MemberId, MemberObservation, OrderKind, OrderSource, OrderVerdict,
    SensorConfig, SquadAction, TacticalAgentManager, TelemetryMask, ZoneObjective,
};
use nemesis_core::{NemesisRuntime, RuntimeConfig, WorkBudget};
use nemesis_proto::{
    Aabb, AgentId, EntityId, FactionId, LocomotionDomain, Tick, Vec3, WorldSeed, ZoneId,
};
use nemesis_sim::SimArena;

mod ratchet;

const DT: f32 = 1.0 / 30.0;
const POLL_TICKS: u64 = 30;

#[derive(Copy, Clone, Debug)]
struct Player {
    team: u16,
    squad: Option<u8>,
    leader: bool,
    human: bool,
}

/// The scripted host: the game's squad fields per player, and what it saw nemesis ask for.
#[derive(Default)]
struct FakeGame {
    players: BTreeMap<u32, Player>,
    orders_placed: Vec<(u16, u8, ZoneId)>,
    order_seq: u32,
    joins: u32,
    leaders_made: u32,
    /// Round BOT-14: the Faithful display, where the host places no visible game order, so nothing is echoed back.
    faithful: bool,
}

impl FakeGame {
    fn observations(&self) -> Vec<MemberObservation> {
        self.players
            .iter()
            .map(|(&id, p)| MemberObservation {
                member: MemberId(id),
                team: FactionId(p.team),
                squad: p.squad,
                is_leader: p.leader,
                human: p.human,
                agent: (!p.human).then(|| AgentId::new(id, 0)),
            })
            .collect()
    }

    fn apply(&mut self, actions: &[SquadAction]) {
        for a in actions {
            match *a {
                SquadAction::Join { member, squad, .. } => {
                    if let Some(p) = self.players.get_mut(&member.0) {
                        p.squad = Some(squad);
                        p.leader = false;
                        self.joins += 1;
                    }
                }
                SquadAction::MakeLeader {
                    member,
                    team,
                    squad,
                } => {
                    for p in self.players.values_mut() {
                        if p.team == team.0 && p.squad == Some(squad) {
                            p.leader = false;
                        }
                    }
                    if let Some(p) = self.players.get_mut(&member.0) {
                        p.leader = true;
                        self.leaders_made += 1;
                    }
                }
                SquadAction::PlaceOrder {
                    team, squad, zone, ..
                } => {
                    self.orders_placed.push((team.0, squad, zone));
                }
            }
        }
    }

    /// One poll: the squads go to nemesis, its actions come back into the game, and bot leaders' orders are echoed
    /// the way the game shows them (the newest member order).
    fn poll(&mut self, manager: &mut TacticalAgentManager, tick: u64) {
        let now_s = manager.clock_s();
        assert!(
            (now_s - tick as f32 * DT).abs() < 0.05,
            "one clock: {now_s} at tick {tick}"
        );
        let obs = self.observations();
        let actions = manager.sync_game_squads(&obs, now_s);
        self.apply(&actions);
        let placed = manager.take_squad_actions();
        for a in &placed {
            if let SquadAction::PlaceOrder {
                leader,
                team,
                squad,
                zone,
                position,
                kind,
            } = *a
            {
                // The game takes an order only from the squad's current leader.
                let leads = self
                    .players
                    .get(&leader.0)
                    .is_some_and(|p| p.leader && p.squad == Some(squad));
                if !leads || self.faithful {
                    continue;
                }
                self.order_seq += 1;
                let v = manager.game_squads_mut().observe_order(
                    team,
                    squad,
                    leader,
                    zone,
                    position,
                    kind,
                    self.order_seq,
                    now_s,
                );
                assert_eq!(
                    v,
                    OrderVerdict::Accepted,
                    "a bot leader's own order echoes back"
                );
            }
        }
        self.apply(&placed);
    }
}

fn manager(bounds: Aabb, leash_m: f32) -> TacticalAgentManager {
    let mut m = TacticalAgentManager::new(
        bounds,
        1.0,
        0.5,
        1.0,
        SensorConfig::default(),
        TelemetryMask::NONE,
    );
    m.game_squads_mut().config_mut().default_leash_m = leash_m;
    m
}

fn zone(id: u32, x: f32, y: f32) -> ZoneObjective {
    ZoneObjective {
        zone_id: ZoneId(id),
        position: Vec3::new(x, y, 1.0),
        owner: None,
        strategic_value: 1.0,
        contested: false,
    }
}

fn run(
    arena: &mut SimArena,
    runtime: &mut NemesisRuntime,
    manager: &mut TacticalAgentManager,
    game: &mut FakeGame,
    from: u64,
    to: u64,
) -> u64 {
    let mut hash = 0;
    for t in from..=to {
        let input = arena.build_step_input(Tick(t));
        let out = runtime.step(&input, manager);
        arena.apply_step_output(&out);
        hash = out.state_hash;
        if t % POLL_TICKS == 0 {
            game.poll(manager, t);
        }
    }
    hash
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

/// The share of `team`'s bots standing inside their squad order's area.
fn follow_share(
    arena: &SimArena,
    manager: &TacticalAgentManager,
    game: &FakeGame,
    team: u16,
) -> f32 {
    let mut inside = 0;
    let mut total = 0;
    for (&id, p) in &game.players {
        if p.human || p.team != team {
            continue;
        }
        let Some(s) = manager.game_squads().squad_of(MemberId(id)) else {
            continue;
        };
        let Some(o) = s.order else { continue };
        let Some(e) = arena.entity(EntityId::new(id, 0)) else {
            continue;
        };
        total += 1;
        let d = Vec3::new(
            e.transform.position.x - o.position.x,
            e.transform.position.y - o.position.y,
            0.0,
        );
        if d.length() <= s.leash_radius_m {
            inside += 1;
        }
    }
    if total == 0 {
        0.0
    } else {
        inside as f32 / total as f32
    }
}

#[test]
fn bots_form_squads_get_leaders_and_spread_over_the_plan_instead_of_the_first_flag() {
    let bounds = Aabb::new(Vec3::new(-80.0, -80.0, 0.0), Vec3::new(80.0, 80.0, 5.0));
    let mut arena = SimArena::new(bounds, DT);
    let mut game = FakeGame::default();
    for i in 0..8u32 {
        arena.spawn_entity(
            FactionId(1),
            LocomotionDomain::Foot,
            Vec3::new(-60.0, (i as f32 - 3.5) * 3.0, 1.0),
            100.0,
            true,
        );
        game.players.insert(
            i,
            Player {
                team: 1,
                squad: None,
                leader: false,
                human: false,
            },
        );
    }
    let mut m = manager(bounds, 12.0);
    m.upsert_zone_objective(zone(1, -20.0, 40.0));
    m.upsert_zone_objective(zone(2, -20.0, -40.0));
    let mut rt = runtime(1301);

    run(&mut arena, &mut rt, &mut m, &mut game, 1, 90);
    // CMD-SQUAD: every bot is in a squad of at most four, every squad has one leader.
    assert!(game.players.values().all(|p| p.squad.is_some()));
    let mut per_squad: BTreeMap<u8, (u32, u32)> = BTreeMap::new();
    for p in game.players.values() {
        let e = per_squad.entry(p.squad.unwrap_or(99)).or_default();
        e.0 += 1;
        e.1 += u32::from(p.leader);
    }
    assert_eq!(per_squad.len(), 2);
    assert!(
        per_squad.values().all(|&(n, l)| n == 4 && l == 1),
        "{per_squad:?}"
    );
    let cmd = m
        .game_squads()
        .commander(FactionId(1))
        .expect("team 1 commander");
    let subs = m.command_graph().node(cmd).map(|n| n.subordinates.len());
    assert_eq!(subs, Some(2), "the squads are the commander's subordinates");

    // CMD-BOTORDER: each bot leader placed an order, and the two squads took different flags.
    run(&mut arena, &mut rt, &mut m, &mut game, 91, 180);
    let ordered: std::collections::BTreeSet<u8> = game.orders_placed.iter().map(|o| o.1).collect();
    assert_eq!(ordered.len(), 2);
    let zones: std::collections::BTreeSet<ZoneId> = m
        .game_squads()
        .squads(FactionId(1))
        .filter_map(|s| s.order.map(|o| o.zone))
        .collect();
    assert_eq!(
        zones.len(),
        2,
        "squads spread over the plan, not all to one flag"
    );
    assert!(
        m.game_squads()
            .squads(FactionId(1))
            .all(|s| s.order.is_some_and(|o| o.source == OrderSource::BotLeader))
    );

    // CMD-FOLLOW: after 40 s most members stand inside their order area.
    run(&mut arena, &mut rt, &mut m, &mut game, 181, 1380);
    let share = follow_share(&arena, &m, &game, 1);
    assert!(share >= 0.6, "follow share {share}");
}

#[test]
fn a_human_who_joins_takes_the_lead_and_their_order_moves_the_bots() {
    let bounds = Aabb::new(Vec3::new(-80.0, -80.0, 0.0), Vec3::new(80.0, 80.0, 5.0));
    let mut arena = SimArena::new(bounds, DT);
    let mut game = FakeGame::default();
    for i in 0..3u32 {
        arena.spawn_entity(
            FactionId(1),
            LocomotionDomain::Foot,
            Vec3::new(-50.0, i as f32 * 3.0, 1.0),
            100.0,
            true,
        );
        game.players.insert(
            i,
            Player {
                team: 1,
                squad: Some(0),
                leader: i == 0,
                human: false,
            },
        );
    }
    // The human (not autonomous), already in the squad.
    arena.spawn_entity(
        FactionId(1),
        LocomotionDomain::Foot,
        Vec3::new(-52.0, 0.0, 1.0),
        100.0,
        false,
    );
    game.players.insert(
        3,
        Player {
            team: 1,
            squad: Some(0),
            leader: false,
            human: true,
        },
    );
    let mut m = manager(bounds, 12.0);
    m.upsert_zone_objective(zone(1, 40.0, 40.0));
    m.upsert_zone_objective(zone(2, 40.0, -40.0));
    let mut rt = runtime(1302);

    run(&mut arena, &mut rt, &mut m, &mut game, 1, 60);
    // B2: the bot leader handed the lead to the human.
    assert!(game.players[&3].leader);
    assert!(!game.players[&0].leader);
    let before = game.orders_placed.len();

    // A bot (not the leader) cannot order the squad (B3); the human leader can.
    let now = 60.0 * DT;
    assert_eq!(
        m.game_squads_mut().observe_order(
            FactionId(1),
            0,
            MemberId(1),
            ZoneId(1),
            Vec3::new(40.0, 40.0, 1.0),
            OrderKind::Attack,
            900,
            now
        ),
        OrderVerdict::NotLeader
    );
    assert_eq!(
        m.game_squads_mut().observe_order(
            FactionId(1),
            0,
            MemberId(3),
            ZoneId(2),
            Vec3::new(40.0, -40.0, 1.0),
            OrderKind::Attack,
            901,
            now
        ),
        OrderVerdict::Accepted
    );

    // CMD-HUMANORDER: within 60 s the bots are inside the human's order area; no bot ordered for the human.
    run(&mut arena, &mut rt, &mut m, &mut game, 61, 1860);
    assert_eq!(
        game.orders_placed.len(),
        before,
        "no bot places an order on a human leader's behalf"
    );
    let s = m.game_squads().squad(FactionId(1), 0).expect("squad");
    assert_eq!(
        s.order.map(|o| (o.zone, o.source)),
        Some((ZoneId(2), OrderSource::HumanLeader))
    );
    let share = follow_share(&arena, &m, &game, 1);
    assert!(share >= 0.6, "follow share {share}");
}

#[test]
fn a_request_is_claimed_by_one_medic_who_goes_to_the_requester() {
    let bounds = Aabb::new(Vec3::new(-60.0, -60.0, 0.0), Vec3::new(60.0, 60.0, 5.0));
    let mut arena = SimArena::new(bounds, DT);
    let mut game = FakeGame::default();
    for (i, x) in [(0u32, -30.0f32), (1, -25.0), (2, 30.0)] {
        arena.spawn_entity(
            FactionId(1),
            LocomotionDomain::Foot,
            Vec3::new(x, 0.0, 1.0),
            100.0,
            true,
        );
        game.players.insert(
            i,
            Player {
                team: 1,
                squad: Some(0),
                leader: i == 0,
                human: false,
            },
        );
    }
    let mut m = manager(bounds, 30.0);
    m.set_agent_role(1, AgentRole::Medic);
    m.set_agent_role(2, AgentRole::Medic);
    let mut rt = runtime(1303);
    run(&mut arena, &mut rt, &mut m, &mut game, 1, 30);

    // A human requester's call the host saw (or a bot's own), 20 m from the first medic, 40 m from the second.
    let at = Vec3::new(-5.0, 0.0, 1.0);
    let id = m.game_squads_mut().requests_mut(FactionId(1)).post(
        MemberId(7),
        nemesis_ai::RequestKind::Medic,
        at,
        None,
        1.0,
    );
    run(&mut arena, &mut rt, &mut m, &mut game, 31, 60);
    let board = m.game_squads().requests(FactionId(1)).expect("board");
    assert_eq!(
        board.get(id).and_then(|r| r.claimed_by),
        Some(MemberId(1)),
        "the nearer medic claims it"
    );
    assert_eq!(
        board.open().filter(|r| r.claimed_by.is_some()).count(),
        1,
        "one claim"
    );

    let start = arena
        .entity(EntityId::new(1, 0))
        .map(|e| e.transform.position)
        .expect("medic");
    run(&mut arena, &mut rt, &mut m, &mut game, 61, 360);
    let end = arena
        .entity(EntityId::new(1, 0))
        .map(|e| e.transform.position)
        .expect("medic");
    assert!(
        end.distance(at) < start.distance(at) - 5.0,
        "the medic answers: {start:?} -> {end:?}"
    );
    assert!(
        m.game_squads()
            .requests(FactionId(1))
            .is_some_and(|b| b.claim_of(MemberId(2)).is_none())
    );
    // Round BOT-11: the claim is a communication the host may voice ("let me heal"), made once.
    let acks: Vec<_> = m
        .take_comms_events()
        .into_iter()
        .filter(|e| matches!(e, nemesis_ai::CommsEvent::Ack { id: a, .. } if *a == id))
        .collect();
    assert_eq!(
        acks,
        vec![nemesis_ai::CommsEvent::Ack {
            faction: FactionId(1),
            id,
            responder: MemberId(1),
            requester: MemberId(7),
            kind: nemesis_ai::RequestKind::Medic,
        }]
    );
}

fn four_team_run(seed: u64) -> (u64, FakeGame, TacticalAgentManager) {
    four_team_run_shown(seed, false)
}

/// The four-team run, with bot leaders' orders shown in the game (echoed back) or not (`faithful`).
fn four_team_run_shown(seed: u64, faithful: bool) -> (u64, FakeGame, TacticalAgentManager) {
    let bounds = Aabb::new(Vec3::new(-80.0, -80.0, 0.0), Vec3::new(80.0, 80.0, 5.0));
    let mut arena = SimArena::new(bounds, DT);
    let mut game = FakeGame {
        faithful,
        ..FakeGame::default()
    };
    let corners = [(-60.0, -60.0), (60.0, -60.0), (-60.0, 60.0), (60.0, 60.0)];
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
            // Squad Deathmatch: the host puts everyone in squad 0 of their team; nemesis picks the leaders.
            game.players.insert(
                id,
                Player {
                    team,
                    squad: Some(0),
                    leader: false,
                    human: false,
                },
            );
        }
    }
    let mut m = manager(bounds, 15.0);
    *m.game_squads_mut().config_mut() = GameSquadConfig {
        default_leash_m: 15.0,
        ..GameSquadConfig::default()
    };
    m.upsert_zone_objective(zone(1, 0.0, 0.0));
    let mut rt = runtime(seed);
    let hash = run(&mut arena, &mut rt, &mut m, &mut game, 1, 300);
    (hash, game, m)
}

#[test]
fn squad_deathmatch_runs_four_teams_with_a_commander_and_a_led_squad_each() {
    let (_, game, m) = four_team_run(1304);
    assert_eq!(m.game_squads().teams().count(), 4);
    for team in 1..=4u16 {
        assert!(m.game_squads().commander(FactionId(team)).is_some());
        let s = m.game_squads().squad(FactionId(team), 0).expect("squad 0");
        assert_eq!(s.members.len(), 4);
        assert!(s.leader.is_some());
        assert!(s.order.is_some(), "team {team} has an order");
        assert_eq!(
            game.players
                .values()
                .filter(|p| p.team == team && p.leader)
                .count(),
            1
        );
    }
    assert_eq!(game.joins, 0, "nobody was squadless");
    assert_eq!(game.leaders_made, 4);
}

#[test]
fn game_squad_runs_replay_identically() {
    let (a, ga, _) = four_team_run(1305);
    let (b, gb, _) = four_team_run(1305);
    assert_eq!(a, b);
    assert_eq!(ga.orders_placed, gb.orders_placed);
    ratchet::check("phase13_four_teams", &format!("{a:016x}"));
}

/// Round BOT-41: a host that reports every zone's owner on every step (the bfo host did) must not break the order
/// hysteresis. One squad, two flags whose values swap every second, so the plan wants the other flag every second:
/// the squad's order changes at most once per hysteresis period, not every second. A real capture of the squad's
/// flag still moves it at once.
#[test]
fn unchanged_zone_owner_reports_keep_the_order_hysteresis() {
    let bounds = Aabb::new(Vec3::new(-80.0, -80.0, 0.0), Vec3::new(80.0, 80.0, 5.0));
    let mut arena = SimArena::new(bounds, DT);
    let mut game = FakeGame::default();
    for i in 0..4u32 {
        arena.spawn_entity(
            FactionId(1),
            LocomotionDomain::Foot,
            Vec3::new(-60.0, (i as f32 - 1.5) * 3.0, 1.0),
            100.0,
            true,
        );
        game.players.insert(
            i,
            Player {
                team: 1,
                squad: None,
                leader: false,
                human: false,
            },
        );
    }
    let mut m = manager(bounds, 12.0);
    let valued = |id: u32, y: f32, v: f32, owner: Option<FactionId>| ZoneObjective {
        strategic_value: v,
        owner,
        ..zone(id, -20.0, y)
    };
    m.upsert_zone_objective(valued(1, 40.0, 1.5, None));
    m.upsert_zone_objective(valued(2, -40.0, 1.0, None));
    let mut rt = runtime(1306);
    let hysteresis_s = m.game_squads().config().hysteresis_s;
    run(&mut arena, &mut rt, &mut m, &mut game, 1, 90);

    let order_zone = |m: &TacticalAgentManager| {
        m.game_squads()
            .squad(FactionId(1), 0)
            .and_then(|s| s.order)
            .map(|o| o.zone)
    };
    let mut changes = 0;
    let mut last = order_zone(&m);
    assert!(last.is_some(), "the squad has an order");
    let window_s = 60.0;
    let end = 90 + (window_s / DT) as u64;
    let mut owners: [Option<FactionId>; 2] = [None, None];
    let step = |arena: &mut SimArena,
                rt: &mut NemesisRuntime,
                m: &mut TacticalAgentManager,
                game: &mut FakeGame,
                t: u64,
                owners: [Option<FactionId>; 2]| {
        let mut input = arena.build_step_input(Tick(t));
        for (i, owner) in owners.iter().enumerate() {
            input
                .events
                .push(nemesis_proto::WorldEvent::ZoneControlChanged {
                    zone: ZoneId(i as u32 + 1),
                    owner: *owner,
                });
        }
        let out = rt.step(&input, m);
        arena.apply_step_output(&out);
        if t.is_multiple_of(POLL_TICKS) {
            game.poll(m, t);
        }
    };
    for t in 91..=end {
        if t % 30 == 0 {
            let first_high = (t / 30) % 2 == 0;
            m.upsert_zone_objective(valued(1, 40.0, if first_high { 1.5 } else { 1.0 }, None));
            m.upsert_zone_objective(valued(2, -40.0, if first_high { 1.0 } else { 1.5 }, None));
        }
        step(&mut arena, &mut rt, &mut m, &mut game, t, owners);
        let now = order_zone(&m);
        if now != last {
            changes += 1;
            last = now;
        }
    }
    let most = (window_s / hysteresis_s).ceil() as u32 + 1;
    assert!(
        (1..=most).contains(&changes),
        "{changes} order changes in {window_s} s (at most {most} with a {hysteresis_s} s hysteresis)"
    );

    // A real capture of the squad's flag (now its own, unthreatened: nothing to assault there) moves it at once.
    let target = last.expect("an order");
    let other = if target == ZoneId(1) {
        ZoneId(2)
    } else {
        ZoneId(1)
    };
    m.upsert_zone_objective(valued(
        target.0,
        if target == ZoneId(1) { 40.0 } else { -40.0 },
        1.5,
        Some(FactionId(1)),
    ));
    m.upsert_zone_objective(valued(
        other.0,
        if other == ZoneId(1) { 40.0 } else { -40.0 },
        1.0,
        None,
    ));
    owners[target.0 as usize - 1] = Some(FactionId(1));
    let mut moved_at = None;
    for t in end + 1..=end + 60 {
        step(&mut arena, &mut rt, &mut m, &mut game, t, owners);
        if moved_at.is_none() && order_zone(&m) == Some(other) {
            moved_at = Some(t - end);
        }
    }
    assert!(
        moved_at.is_some(),
        "a captured flag releases the squad within 2 s"
    );
}

/// Round BOT-42 (MP_005's churn): one squad walking to the farther of two flags whose values trade a 10 % lead
/// every second. Past the hysteresis the plan keeps wanting the other flag; a squad on its way keeps its objective
/// unless the new one is clearly better (25 %) or its own is gone. With commitment off it swaps at the hysteresis
/// cadence, as on MP_005.
fn en_route_order_changes(commit: bool) -> (u32, f32) {
    let bounds = Aabb::new(Vec3::new(-220.0, -220.0, 0.0), Vec3::new(220.0, 220.0, 5.0));
    let mut arena = SimArena::new(bounds, DT);
    let mut game = FakeGame::default();
    for i in 0..4u32 {
        arena.spawn_entity(
            FactionId(1),
            LocomotionDomain::Foot,
            Vec3::new(-190.0, (i as f32 - 1.5) * 3.0, 1.0),
            100.0,
            true,
        );
        game.players.insert(
            i,
            Player {
                team: 1,
                squad: None,
                leader: false,
                human: false,
            },
        );
    }
    let mut m = manager(bounds, 12.0);
    if !commit {
        m.game_squads_mut().config_mut().commit_max_s = 0.0;
    }
    let valued = |id: u32, y: f32, v: f32| ZoneObjective {
        strategic_value: v,
        ..zone(id, 180.0, y)
    };
    m.upsert_zone_objective(valued(1, 120.0, 1.1));
    m.upsert_zone_objective(valued(2, -120.0, 1.0));
    let mut rt = runtime(1342);
    let hysteresis_s = m.game_squads().config().hysteresis_s;
    run(&mut arena, &mut rt, &mut m, &mut game, 1, 90);
    let order_zone = |m: &TacticalAgentManager| {
        m.game_squads()
            .squad(FactionId(1), 0)
            .and_then(|s| s.order)
            .map(|o| o.zone)
    };
    let mut last = order_zone(&m);
    assert!(last.is_some(), "the squad has an order");
    let window_s = 60.0;
    let end = 90 + (window_s / DT) as u64;
    let mut changes = 0;
    for t in 91..=end {
        if t % 30 == 0 {
            let first_high = (t / 30) % 2 == 0;
            m.upsert_zone_objective(valued(1, 120.0, if first_high { 1.1 } else { 1.0 }));
            m.upsert_zone_objective(valued(2, -120.0, if first_high { 1.0 } else { 1.1 }));
        }
        let input = arena.build_step_input(Tick(t));
        let out = rt.step(&input, &mut m);
        arena.apply_step_output(&out);
        if t % POLL_TICKS == 0 {
            game.poll(&mut m, t);
        }
        let now = order_zone(&m);
        if now != last {
            changes += 1;
            last = now;
        }
    }
    (changes, hysteresis_s)
}

#[test]
fn a_squad_on_its_way_keeps_its_flag_when_the_other_is_only_slightly_better() {
    let (with, hysteresis_s) = en_route_order_changes(true);
    assert_eq!(with, 0, "{with} order changes on the way with commitment");
    let (without, _) = en_route_order_changes(false);
    assert!(
        without >= 2,
        "without commitment the squad swaps at the {hysteresis_s} s cadence ({without} changes): the churn this fixes"
    );
}

/// Round BOT-14: the display choice changes only what the host shows. With the Faithful display the host places no
/// game order, so no bot leader's order is echoed back; the bots still do exactly the same (identical state hashes
/// and the same orders asked for).
#[test]
fn the_bots_act_the_same_whether_their_orders_are_shown_or_not() {
    let (shown, gs, ms) = four_team_run_shown(1306, false);
    let (faithful, gf, mf) = four_team_run_shown(1306, true);
    assert_eq!(shown, faithful, "same world state either way");
    assert_eq!(gs.orders_placed, gf.orders_placed, "same orders asked for");
    for team in 1..=4u16 {
        let a = ms
            .game_squads()
            .squad(FactionId(team), 0)
            .and_then(|s| s.order);
        let b = mf
            .game_squads()
            .squad(FactionId(team), 0)
            .and_then(|s| s.order);
        assert_eq!(a.map(|o| (o.zone, o.kind)), b.map(|o| (o.zone, o.kind)));
        assert_eq!(a.map(|o| o.source), Some(OrderSource::BotLeader));
        assert_eq!(b.map(|o| o.source), Some(OrderSource::Plan));
    }
}

/// Round BOT-11: two bots facing each other in the open spot each other: one event per bot per cooldown, on the
/// enemy, and none on Hardcore (no spot markers there, so nothing a player could show).
#[test]
fn bots_spot_enemies_they_see_as_communications_for_the_host() {
    let run_spots = |hardcore: bool| {
        let bounds = Aabb::new(Vec3::new(-50.0, -50.0, 0.0), Vec3::new(50.0, 50.0, 5.0));
        let mut arena = SimArena::new(bounds, DT);
        for (x, team) in [(-10.0f32, 1u16), (10.0, 2)] {
            arena.spawn_entity(
                FactionId(team),
                LocomotionDomain::Foot,
                Vec3::new(x, 0.0, 1.0),
                100.0,
                true,
            );
        }
        let mut m = manager(bounds, 10.0);
        m.set_mode_state(Some(nemesis_ai::ModeState {
            mode: "bc2/conquest".into(),
            hardcore,
            ..nemesis_ai::ModeState::default()
        }));
        let mut rt = runtime(1307);
        let mut events = Vec::new();
        for t in 1..=180 {
            let input = arena.build_step_input(Tick(t));
            let out = rt.step(&input, &mut m);
            arena.apply_step_output(&out);
            events.extend(m.take_comms_events());
        }
        events
    };
    let spots: Vec<_> = run_spots(false)
        .into_iter()
        .filter_map(|e| match e {
            nemesis_ai::CommsEvent::Spot {
                agent,
                faction,
                target,
            } => Some((agent.index(), faction, target.index())),
            _ => None,
        })
        .collect();
    assert!(!spots.is_empty(), "a normal server: spots");
    for &(agent, faction, target) in &spots {
        assert_ne!(agent, target);
        assert_eq!(faction, FactionId(if agent == 0 { 1 } else { 2 }));
    }
    // 6 s with a 3 s cooldown and the team's spot window: at most a few spots per bot, no storm.
    assert!(spots.len() <= 6, "{spots:?}");
    assert!(run_spots(true).is_empty(), "Hardcore: no spots");
}

/// Round BOT-11: a spot the game shows (a human's) counts for that team from the next tick, and a bot of that team
/// does not spot the same enemy again.
#[test]
fn a_spot_from_the_game_is_shared_with_the_team_and_not_repeated() {
    let mut m = manager(
        Aabb::new(Vec3::new(-10.0, -10.0, 0.0), Vec3::new(10.0, 10.0, 5.0)),
        10.0,
    );
    m.observe_spot(FactionId(1), EntityId::new(5, 0), Tick(10));
    m.observe_spot(FactionId(1), EntityId::new(5, 0), Tick(8));
    assert!(
        m.take_comms_events().is_empty(),
        "a game spot is no bot communication"
    );
}

/// Round BOT-PERF-2: open ground with an islet around `ISLET` no foot path reaches (MP_012GR's M-COM on the islet).
const ISLET: Vec3 = Vec3 {
    x: 40.0,
    y: -40.0,
    z: 1.0,
};

#[derive(Clone, Debug)]
struct IsletGround;

impl nemesis_nav::NavBackend for IsletGround {
    fn is_traversable(&self, _point: Vec3, _domain: LocomotionDomain) -> bool {
        true
    }

    fn find_path(
        &self,
        start: Vec3,
        goal: Vec3,
        _domain: LocomotionDomain,
    ) -> Option<nemesis_nav::NavPath> {
        let on_islet = |p: Vec3| Vec3::new(p.x - ISLET.x, p.y - ISLET.y, 0.0).length() < 20.0;
        (on_islet(start) == on_islet(goal)).then(|| nemesis_nav::NavPath {
            waypoints: vec![start, goal],
        })
    }
}

/// Eight bots and two objectives, one of them on the islet, over `ticks`: (the islet's objective left out of the
/// plan, ticks after the first order on it that some squad still held it, the follow share at the end).
fn islet_run(ticks: u64) -> (bool, u64, f32) {
    let bounds = Aabb::new(Vec3::new(-80.0, -80.0, 0.0), Vec3::new(80.0, 80.0, 5.0));
    let mut arena = SimArena::new(bounds, DT);
    let mut game = FakeGame::default();
    for i in 0..8u32 {
        arena.spawn_entity(
            FactionId(1),
            LocomotionDomain::Foot,
            Vec3::new(-60.0, (i as f32 - 3.5) * 3.0, 1.0),
            100.0,
            true,
        );
        game.players.insert(
            i,
            Player {
                team: 1,
                squad: None,
                leader: false,
                human: false,
            },
        );
    }
    let mut m = manager(bounds, 12.0);
    m.set_nav_world(Box::new(nemesis_nav::BackendWorld::new(IsletGround)));
    m.upsert_zone_objective(zone(1, -20.0, 40.0));
    m.upsert_zone_objective(zone(2, ISLET.x, ISLET.y));
    let mut rt = runtime(1302);
    let (mut first, mut held) = (None, 0u64);
    for t in 1..=ticks {
        run(&mut arena, &mut rt, &mut m, &mut game, t, t);
        let on_islet = m
            .game_squads()
            .squads(FactionId(1))
            .any(|s| s.order.is_some_and(|o| o.zone == ZoneId(2)));
        if on_islet {
            first.get_or_insert(t);
            held += 1;
        }
    }
    (
        m.zone_demoted(FactionId(1), ZoneId(2)),
        held,
        follow_share(&arena, &m, &game, 1),
    )
}

#[test]
fn squads_are_not_left_on_an_objective_no_path_reaches() {
    let (demoted, held, share) = islet_run(1500);
    assert!(
        demoted,
        "the islet's objective is left out while it has no path"
    );
    // a squad is sent there at most briefly: its first plan fails and the order is replaced at the next team plan
    assert!(
        held <= 200,
        "a squad held the islet's order for {held} ticks"
    );
    assert!(
        share >= 0.6,
        "the squads stand at the objective they can reach: follow share {share}"
    );
}
