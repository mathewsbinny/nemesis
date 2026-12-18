//! Phase 16 (round BOT-35): the theatre commander's force allocation. Force ratios from reported contacts, a
//! commander-level reserve without platoons, regrouping depleted squads, the optional mode state (tickets, clock,
//! objective charges, flags) and situational order values; and the honesty check: an enemy nobody reported never
//! reaches the plan.

#![allow(clippy::expect_used)]

use nemesis_ai::{
    ChargeState, CommandGraph, ContactRecord, ContactSource, InfluenceMap2D, MemberId,
    MemberObservation, MissionType, ModeState, ObjectiveState, Posture, Report, ReportKind,
    RulesOfEngagement, SensorConfig, StrategicCommanderPolicy, TacticalAgentManager, Tasking,
    TeamPlan, TeamScore, TelemetryMask, ZoneObjective,
};
use nemesis_core::{NemesisRuntime, RuntimeConfig, WorkBudget};
use nemesis_proto::{
    Aabb, AgentId, CommandNodeId, EntityId, FactionId, LocomotionDomain, ObstacleId, Tick, Vec3,
    WorldSeed, ZoneId,
};
use nemesis_sim::SimArena;

mod ratchet;

const US: FactionId = FactionId(1);
const THEM: FactionId = FactionId(2);

// ---------------------------------------------------------------------------------------------------------------
// Command-graph scenarios: a commander over squads of four reporting bots, no platoons.
// ---------------------------------------------------------------------------------------------------------------

struct Team {
    graph: CommandGraph,
    cmd: CommandNodeId,
    squads: Vec<CommandNodeId>,
    members: Vec<Vec<CommandNodeId>>,
    influence: InfluenceMap2D,
    next_contact: u32,
    tick: u64,
}

impl Team {
    /// `positions`: one per squad; each squad's four bots report themselves there, fit and alive.
    fn new(positions: &[Vec3]) -> Self {
        let mut graph = CommandGraph::new();
        let cmd = graph.create_unit(US, None);
        let mut squads = Vec::new();
        let mut members = Vec::new();
        for si in 0..positions.len() {
            let sq = graph.create_unit(US, Some(cmd));
            let mut ms = Vec::new();
            for k in 0..4u32 {
                let agent = AgentId::new(si as u32 * 4 + k, 0);
                ms.push(graph.attach_agent(agent, US, Some(sq)));
            }
            squads.push(sq);
            members.push(ms);
        }
        let mut t = Self {
            graph,
            cmd,
            squads,
            members,
            influence: InfluenceMap2D::new(
                Aabb::new(
                    Vec3::new(-200.0, -200.0, 0.0),
                    Vec3::new(200.0, 200.0, 10.0),
                ),
                5.0,
            ),
            next_contact: 1000,
            tick: 1,
        };
        for (si, &p) in positions.iter().enumerate() {
            for k in 0..4 {
                t.status(si, k, p, true);
            }
        }
        t.pump();
        t
    }

    fn status(&mut self, squad: usize, member: usize, position: Vec3, alive: bool) {
        self.graph.send_report(Report {
            sender: self.members[squad][member],
            recipient: self.squads[squad],
            delivery_tick: Tick(self.tick),
            kind: ReportKind::StatusUpdate {
                position,
                health_ratio: if alive { 1.0 } else { 0.0 },
                alive,
            },
        });
    }

    /// Squad `by` reports `n` enemies around `at` (the only way enemies reach the commander).
    fn report_enemies(&mut self, by: usize, n: u32, at: Vec3) {
        for i in 0..n {
            let pos = Vec3::new(at.x + i as f32 * 1.5, at.y, at.z);
            let rec = ContactRecord {
                entity_id: EntityId::new(self.next_contact, 0),
                faction: Some(THEM),
                last_known_pos: pos,
                last_known_vel: Vec3::ZERO,
                last_sensed_tick: Tick(self.tick),
                confidence: 1.0,
                currently_visible: true,
                source: ContactSource::Visual,
                threat_score: 1.0,
            };
            self.next_contact += 1;
            self.graph.send_report(Report {
                sender: self.members[by][0],
                recipient: self.squads[by],
                delivery_tick: Tick(self.tick),
                kind: ReportKind::ContactSighted(rec),
            });
            // As the manager does: the team's influence map is stamped from reports.
            self.influence.stamp(pos, 10.0, 1.0, true);
        }
        self.pump();
    }

    fn pump(&mut self) {
        self.graph.pump_messages(Tick(self.tick));
        self.tick += 1;
    }

    fn plan(&self, objectives: &[ZoneObjective], mode: Option<&ModeState>) -> TeamPlan {
        StrategicCommanderPolicy::default()
            .plan_theatre(
                self.cmd,
                objectives,
                &self.influence,
                None,
                mode,
                &self.graph,
            )
            .expect("a plan")
    }
}

fn zone(id: u32, x: f32, y: f32, owner: Option<FactionId>, contested: bool) -> ZoneObjective {
    ZoneObjective {
        zone_id: ZoneId(id),
        position: Vec3::new(x, y, 0.0),
        owner,
        strategic_value: 1.0,
        contested,
    }
}

/// Units sent to `zone` (holding, assaulting or as a committed reserve).
fn sent_to(plan: &TeamPlan, zone: u32) -> usize {
    plan.tasks
        .iter()
        .filter(|t| {
            t.zone == Some(ZoneId(zone)) && matches!(t.tasking, Tasking::Assault | Tasking::Hold)
        })
        .count()
}

fn line_of_squads(n: usize) -> Vec<Vec3> {
    (0..n)
        .map(|i| Vec3::new(-30.0 + i as f32 * 20.0, -30.0, 0.0))
        .collect()
}

#[test]
fn uneven_enemy_pressure_draws_more_squads() {
    let objectives = [
        zone(1, -60.0, 0.0, Some(US), true),
        zone(2, 60.0, 0.0, Some(US), true),
    ];
    let mut t = Team::new(&line_of_squads(4));
    t.report_enemies(0, 6, Vec3::new(-62.0, 4.0, 0.0));
    t.report_enemies(3, 1, Vec3::new(62.0, 4.0, 0.0));
    let plan = t.plan(&objectives, None);
    let (a, b) = (sent_to(&plan, 1), sent_to(&plan, 2));
    assert!(
        a > b,
        "six reported enemies at A draw more squads: A {a}, B {b}"
    );
    assert!(b >= 1, "B is still held");
    let za = plan.zone(ZoneId(1)).copied().expect("A assessed");
    assert!(
        za.enemy_estimate >= 5.9 && za.committed >= za.need,
        "{za:?}"
    );

    // Mirrored pressure mirrors the allocation: it is the reports, not the squads' positions.
    let mut m = Team::new(&line_of_squads(4));
    m.report_enemies(0, 1, Vec3::new(-62.0, 4.0, 0.0));
    m.report_enemies(3, 6, Vec3::new(62.0, 4.0, 0.0));
    let mirrored = m.plan(&objectives, None);
    assert!(sent_to(&mirrored, 2) > sent_to(&mirrored, 1));

    // Same reports, same plan (deterministic).
    let mut again = Team::new(&line_of_squads(4));
    again.report_enemies(0, 6, Vec3::new(-62.0, 4.0, 0.0));
    again.report_enemies(3, 1, Vec3::new(62.0, 4.0, 0.0));
    assert_eq!(again.plan(&objectives, None), plan);
}

fn four_zone_map() -> [ZoneObjective; 4] {
    [
        zone(1, -80.0, 0.0, Some(US), false), // rear base: the rally point
        zone(2, 80.0, 0.0, Some(US), false),  // held flag
        zone(3, 0.0, 60.0, None, false),      // neutral
        zone(4, 0.0, 120.0, Some(THEM), false), // enemy flag
    ]
}

#[test]
fn the_reserve_waits_at_the_rally_point_and_is_committed_when_an_owned_flag_is_threatened() {
    let objectives = four_zone_map();
    let mut t = Team::new(&line_of_squads(4));
    let calm = t.plan(&objectives, None);
    assert_eq!(calm.count(Tasking::Reserve), 1, "{calm:?}");
    let reserve = *calm
        .tasks
        .iter()
        .find(|x| x.tasking == Tasking::Reserve)
        .expect("a reserve");
    assert_eq!(reserve.zone, Some(ZoneId(1)));
    assert!(!calm.reserve_committed);
    assert!(reserve.priority < 0.5 && reserve.acceptable_risk < 0.3);

    // The orders reach the squads with these values through the command graph.
    let mut issued_graph = t.graph.clone();
    let orders =
        StrategicCommanderPolicy::default().issue_plan(t.cmd, Tick(30), &calm, &mut issued_graph);
    assert_eq!(orders.len(), 4);
    let reserve_order = orders
        .iter()
        .find(|o| o.recipient == t.squads[reserve.key as usize])
        .expect("reserve order");
    assert_eq!(
        reserve_order.mission,
        MissionType::HoldPosition(Vec3::new(-80.0, 0.0, 0.0))
    );

    // Two enemies reported at the held flag: the reserve goes there at once.
    t.report_enemies(1, 2, Vec3::new(84.0, 6.0, 0.0));
    let threatened = t.plan(&objectives, None);
    assert!(threatened.reserve_committed);
    assert_eq!(threatened.count(Tasking::Reserve), 0);
    let committed = threatened.task(reserve.key).copied().expect("task");
    assert_eq!(committed.zone, Some(ZoneId(2)));
    assert_eq!(committed.tasking, Tasking::Hold);
    assert!(
        committed.urgent,
        "a committed reserve skips the order hysteresis"
    );
    assert!(threatened.zone(ZoneId(2)).is_some_and(|z| z.threatened));

    // Heavy contact away from any held flag also releases the reserve: to the objective nearest the contacts.
    let mut h = Team::new(&line_of_squads(4));
    h.report_enemies(2, 3, Vec3::new(-2.0, 118.0, 0.0));
    let heavy = h.plan(&objectives, None);
    assert!(heavy.reserve_committed);
    assert_eq!(
        heavy.task(reserve.key).and_then(|x| x.zone),
        Some(ZoneId(4)),
        "{heavy:?}"
    );
}

#[test]
fn depleted_squads_regroup_at_the_nearest_held_flag() {
    let objectives = four_zone_map();
    let mut t = Team::new(&line_of_squads(4));
    let pos = Vec3::new(30.0, -30.0, 0.0);
    for k in 0..3 {
        t.status(3, k, pos, false);
    }
    t.pump();
    let plan = t.plan(&objectives, None);
    let regroup = plan.task(3).copied().expect("squad 3 task");
    assert_eq!(regroup.tasking, Tasking::Regroup);
    assert_eq!(regroup.zone, Some(ZoneId(2)), "nearest held flag");
    assert_eq!(regroup.roe, RulesOfEngagement::ReturnFireOnly);
    assert!(regroup.acceptable_risk <= 0.2);
    assert_eq!(plan.count(Tasking::Regroup), 1);
}

fn ticket_map() -> [ZoneObjective; 4] {
    [
        zone(1, -80.0, 0.0, Some(US), false),
        zone(2, 0.0, 60.0, None, false),
        zone(3, 60.0, 120.0, Some(THEM), false),
        zone(4, -60.0, 120.0, Some(THEM), false),
    ]
}

fn tickets(us: u32, them: u32) -> ModeState {
    let mut m = ModeState {
        mode: "Conquest".to_owned(),
        ..ModeState::default()
    };
    m.set_team(TeamScore {
        team: US,
        tickets: Some(us),
        tickets_max: Some(300),
        flags_held: None,
        ..TeamScore::default()
    });
    m.set_team(TeamScore {
        team: THEM,
        tickets: Some(them),
        tickets_max: Some(300),
        flags_held: None,
        ..TeamScore::default()
    });
    m
}

fn mean_risk(plan: &TeamPlan) -> f32 {
    plan.tasks.iter().map(|t| t.acceptable_risk).sum::<f32>() / plan.tasks.len().max(1) as f32
}

#[test]
fn low_tickets_change_the_plan_a_lead_holds_and_the_last_objective_commits_everything() {
    let objectives = ticket_map();
    let mut t = Team::new(&line_of_squads(4));
    // Five enemies at the far enemy flag, reported by three squads (none of them in heavy contact).
    t.report_enemies(0, 2, Vec3::new(58.0, 118.0, 0.0));
    t.report_enemies(1, 2, Vec3::new(62.0, 121.0, 0.0));
    t.report_enemies(2, 1, Vec3::new(57.0, 123.0, 0.0));

    // No mode state and an empty one plan alike (backward compatible).
    let normal = t.plan(&objectives, None);
    assert_eq!(t.plan(&objectives, Some(&ModeState::default())), normal);
    assert_eq!(normal.posture, Posture::Normal);
    assert_eq!(sent_to(&normal, 3), 2, "{normal:?}");

    // Low own tickets: no assault on the strongly held flag, fewer assaults, a bigger reserve, less risk.
    let cautious = t.plan(&objectives, Some(&tickets(30, 220)));
    assert_eq!(cautious.posture, Posture::Cautious);
    assert_eq!(sent_to(&cautious, 3), 0, "{cautious:?}");
    assert!(cautious.count(Tasking::Assault) < normal.count(Tasking::Assault));
    assert!(cautious.count(Tasking::Reserve) > normal.count(Tasking::Reserve));
    assert!(mean_risk(&cautious) < mean_risk(&normal));

    // A big lead: the held flag is garrisoned and fewer squads assault.
    let lead = t.plan(&objectives, Some(&tickets(250, 100)));
    assert_eq!(lead.posture, Posture::HoldLead);
    assert!(
        sent_to(&lead, 1) + lead.count(Tasking::Reserve) >= 2,
        "{lead:?}"
    );
    assert!(lead.count(Tasking::Assault) < normal.count(Tasking::Assault));

    // The last objective: everyone, no reserve, top priority, high risk.
    let mut last = tickets(120, 200);
    last.objectives_remaining = Some(1);
    let all_in = t.plan(&objectives, Some(&last));
    assert_eq!(all_in.posture, Posture::AllIn);
    assert_eq!(all_in.count(Tasking::Reserve), 0);
    let target = all_in.tasks[0].zone;
    assert!(
        all_in
            .tasks
            .iter()
            .all(|x| x.zone == target && x.priority >= 1.0 && x.acceptable_risk >= 0.8 && x.urgent)
    );
    assert_eq!(all_in.tasks.len(), 4);
}

#[test]
fn objective_charges_reshape_the_plan() {
    // Rush-style: we defend two objectives; one is destroyed, the other has an armed charge.
    let objectives = [
        zone(1, -40.0, 60.0, Some(US), false),
        zone(2, 40.0, 60.0, Some(US), false),
        zone(3, 0.0, -80.0, Some(US), false),
    ];
    let t = Team::new(&line_of_squads(4));
    let mut m = ModeState {
        mode: "Rush".to_owned(),
        ..ModeState::default()
    };
    m.set_objective(ObjectiveState {
        zone: ZoneId(1),
        charge: ChargeState::Destroyed,
    });
    m.set_objective(ObjectiveState {
        zone: ZoneId(2),
        charge: ChargeState::Armed,
    });
    let plan = t.plan(&objectives, Some(&m));
    assert!(
        plan.zone(ZoneId(1)).is_none(),
        "destroyed objectives leave the plan"
    );
    assert_eq!(plan.zones[0].zone, ZoneId(2), "the armed objective leads");
    assert!(plan.zones[0].threatened);
    let defenders: Vec<_> = plan
        .tasks
        .iter()
        .filter(|x| x.zone == Some(ZoneId(2)) && x.tasking == Tasking::Hold)
        .collect();
    assert!(defenders.len() >= 2, "{plan:?}");
    assert!(
        defenders
            .iter()
            .all(|d| d.priority > 0.9 && d.acceptable_risk > 0.6)
    );
}

// ---------------------------------------------------------------------------------------------------------------
// Headless sim: the game-squad path, seeded runtime, replays, and the honesty check.
// ---------------------------------------------------------------------------------------------------------------

const DT: f32 = 1.0 / 30.0;

#[derive(Copy, Clone, PartialEq, Eq, Debug)]
enum Enemy {
    None,
    /// Six enemies at a far held flag behind a wall: nobody on the team can see or hear them.
    Hidden,
    /// Six enemies just in front of the team.
    Visible,
}

struct SimRun {
    hash: u64,
    plans: Vec<TeamPlan>,
}

fn sim(seed: u64, enemy: Enemy, ticks: u64) -> SimRun {
    let bounds = Aabb::new(Vec3::new(-200.0, -200.0, 0.0), Vec3::new(200.0, 200.0, 5.0));
    let mut arena = SimArena::new(bounds, DT);
    let mut players = Vec::new();
    for i in 0..8u32 {
        let id = arena.spawn_entity(
            US,
            LocomotionDomain::Foot,
            Vec3::new(-80.0, (i as f32 - 3.5) * 3.0, 1.0),
            100.0,
            true,
        );
        players.push(MemberObservation {
            member: MemberId(id.index()),
            team: US,
            squad: Some((i / 4) as u8),
            is_leader: i % 4 == 0,
            human: false,
            agent: Some(AgentId::new(id.index(), 0)),
        });
    }
    match enemy {
        Enemy::None => {}
        Enemy::Hidden => {
            arena.add_obstacle(
                ObstacleId(1),
                Aabb::new(Vec3::new(130.0, -175.0, 0.0), Vec3::new(135.0, -125.0, 5.0)),
                true,
                true,
            );
            for k in 0..6 {
                arena.spawn_entity(
                    THEM,
                    LocomotionDomain::Foot,
                    Vec3::new(150.0 + k as f32 * 2.0, -150.0, 1.0),
                    100.0,
                    false,
                );
            }
        }
        Enemy::Visible => {
            for k in 0..6 {
                arena.spawn_entity(
                    THEM,
                    LocomotionDomain::Foot,
                    Vec3::new(-62.0, -6.0 + k as f32 * 2.5, 1.0),
                    100.0,
                    false,
                );
            }
        }
    }
    let mut m = TacticalAgentManager::new(
        bounds,
        1.0,
        0.5,
        1.0,
        SensorConfig::default(),
        TelemetryMask::NONE,
    );
    // A: held, near the team. B: held, far away (where the hidden enemies are). C: enemy flag.
    m.upsert_zone_objective(zone(1, -60.0, 0.0, Some(US), false));
    m.upsert_zone_objective(zone(2, 150.0, -150.0, Some(US), false));
    m.upsert_zone_objective(zone(3, 0.0, 150.0, Some(THEM), false));
    let mut mode = ModeState {
        mode: "Conquest".to_owned(),
        ..ModeState::default()
    };
    mode.set_team(TeamScore {
        team: US,
        tickets: Some(200),
        tickets_max: Some(300),
        flags_held: Some(2),
        ..TeamScore::default()
    });
    mode.set_team(TeamScore {
        team: THEM,
        tickets: Some(180),
        tickets_max: Some(300),
        flags_held: Some(1),
        ..TeamScore::default()
    });
    m.set_mode_state(Some(mode));
    let mut rt = NemesisRuntime::new(RuntimeConfig {
        seed: WorldSeed(seed),
        replan_budget: WorkBudget {
            max_items_per_tick: 64,
        },
        ..RuntimeConfig::default()
    });
    let mut run = SimRun {
        hash: 0,
        plans: Vec::new(),
    };
    for t in 1..=ticks {
        let input = arena.build_step_input(Tick(t));
        let out = rt.step(&input, &mut m);
        arena.apply_step_output(&out);
        run.hash = out.state_hash;
        if t % 30 == 0 {
            let now = m.clock_s();
            let _ = m.sync_game_squads(&players, now);
            let _ = m.take_squad_actions();
        }
        if t % 60 == 0
            && let Some(p) = m.team_plan(US)
        {
            run.plans.push(p.clone());
        }
    }
    run
}

#[test]
fn the_commander_never_reads_unreported_enemy_positions() {
    let ticks = 300;
    let clean = sim(1601, Enemy::None, ticks);
    let hidden = sim(1601, Enemy::Hidden, ticks);
    assert!(!clean.plans.is_empty());
    // The hidden enemies are in the world, at a flag the team holds, and change nothing in the plan.
    assert_eq!(
        hidden.plans, clean.plans,
        "allocation ignores enemies nobody reported"
    );
    for p in &hidden.plans {
        let b = p.zone(ZoneId(2)).copied().expect("B assessed");
        assert_eq!(b.enemy_estimate, 0.0);
        assert!(!b.threatened);
    }

    // Positive control: the same enemies in sight are reported, and the plan reacts.
    let visible = sim(1601, Enemy::Visible, ticks);
    let seen = visible
        .plans
        .iter()
        .filter_map(|p| p.zone(ZoneId(1)).copied())
        .find(|a| a.enemy_estimate > 0.0 && a.threatened);
    assert!(
        seen.is_some(),
        "seen enemies reach the plan: {:?}",
        visible.plans
    );
    assert_ne!(visible.plans, clean.plans);
}

#[test]
fn commander_runs_replay_identically() {
    let a = sim(1602, Enemy::Visible, 240);
    let b = sim(1602, Enemy::Visible, 240);
    assert_eq!(a.hash, b.hash);
    ratchet::check("phase16_commander", &format!("{:016x}", a.hash));
    assert_eq!(a.plans, b.plans);
    assert!(a.plans.iter().all(|p| p.posture == Posture::Normal));
}
