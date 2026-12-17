//! Phase 20 (rounds BOT-12 / BOT-08 / BOT-34): game modes. Squad Deathmatch squads hunt without objectives, Rush
//! attackers walk up to an M-COM and hold interact to arm it while defenders take the defuse, the mode's profile
//! changes the plan (Rush attackers low on tickets regroup, Conquest squads back-cap quiet flags), Hardcore turns
//! the team's spot markers off, and runs replay identically. Round BOT-RUSH-2: a whole Rush stage against a
//! scripted host that applies DICE's use test (radius, flat facing, hold time): the attackers arm, cover the charge,
//! move up to the next stage and arm again; defenders garrison the M-COMs in play and defuse a planted charge.

#![allow(clippy::expect_used)]

mod ratchet;

use std::collections::BTreeMap;

use nemesis_ai::{
    ChargeState, CommanderConfig, CommanderInput, ForceUnit, GameSquadConfig,
    HUNT_CONTACT_ZONE_BASE, HUNT_SEARCH_ZONE_BASE, InfluenceMap2D, MemberId, MemberObservation,
    ModeState, ObjectiveState, SearchPoint, SensorConfig, SquadAction, TacticalAgentManager,
    Tasking, TeamScore, TelemetryMask, UseKind, UsePoint, ZoneObjective, mode_profile, plan_forces,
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
    m.set_use_points(&[UsePoint::new(
        ZoneId(101),
        mcom,
        FactionId(1),
        UseKind::Arm,
        2.0,
    )]);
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

// ---------------------------------------------------------------------------------------------------------------
// Round BOT-RUSH-2: a scripted Rush host with DICE's use test.
// ---------------------------------------------------------------------------------------------------------------

/// DICE's MP_005GR-style values: `UseWithinRadius`, `UseWithinAngle`, `HoldToInteractTime` (arm 2 s, defuse 5 s).
const USE_RADIUS_M: f32 = 2.0;
const USE_ANGLE_DEG: f32 = 30.0;
/// cos(30 deg), a constant (the platform cos is disallowed for determinism).
const COS_USE_ANGLE: f32 = 0.866_025_4;
const ARM_HOLD_S: f32 = 2.0;
const DEFUSE_HOLD_S: f32 = 5.0;

#[derive(Copy, Clone, PartialEq, Debug)]
enum Charge {
    Idle,
    InPlay,
    Armed { since_s: f32 },
    Destroyed,
}

struct FakeMcom {
    zone: ZoneId,
    pos: Vec3,
    facing: Vec3,
    stage: u32,
    charge: Charge,
}

/// The game side of Rush as the host reads it: the use test on each bot's command, the charge's fuse, the next
/// stage once a stage's M-COMs are destroyed, and what the host tells the manager (objectives, mode state, use
/// points).
struct FakeRush {
    mcoms: Vec<FakeMcom>,
    fuse_s: f32,
    hold: BTreeMap<u32, f32>,
    arms: u32,
    defuses: u32,
    destroyed: u32,
    /// (second, attacker, zone) of each arm.
    log: Vec<(f32, u32, ZoneId)>,
}

impl FakeRush {
    fn new(mcoms: Vec<FakeMcom>, fuse_s: f32) -> Self {
        Self {
            mcoms,
            fuse_s,
            hold: BTreeMap::new(),
            arms: 0,
            defuses: 0,
            destroyed: 0,
            log: Vec::new(),
        }
    }

    fn point(m: &FakeMcom) -> Option<UsePoint> {
        let (team, kind, hold) = match m.charge {
            Charge::InPlay => (1, UseKind::Arm, ARM_HOLD_S),
            Charge::Armed { .. } => (2, UseKind::Defuse, DEFUSE_HOLD_S),
            _ => return None,
        };
        let mut p = UsePoint::new(m.zone, m.pos, FactionId(team), kind, hold);
        p.radius_m = Some(USE_RADIUS_M);
        p.angle_deg = Some(USE_ANGLE_DEG);
        p.facing = Some(m.facing);
        Some(p)
    }

    fn publish(&self, m: &mut TacticalAgentManager) {
        let mut mode = rush_mode(90);
        let left = self
            .mcoms
            .iter()
            .filter(|c| c.charge != Charge::Destroyed)
            .count() as u32;
        mode.objectives_remaining = Some(left);
        for c in &self.mcoms {
            if matches!(c.charge, Charge::InPlay | Charge::Armed { .. }) {
                let armed = matches!(c.charge, Charge::Armed { .. });
                m.upsert_zone_objective(ZoneObjective {
                    zone_id: c.zone,
                    position: c.pos,
                    owner: Some(FactionId(2)),
                    strategic_value: if armed { 2.0 } else { 1.2 },
                    contested: armed,
                });
            }
            mode.set_objective(ObjectiveState {
                zone: c.zone,
                charge: match c.charge {
                    Charge::Armed { .. } => ChargeState::Armed,
                    Charge::Destroyed => ChargeState::Destroyed,
                    _ => ChargeState::None,
                },
            });
        }
        m.set_mode_state(Some(mode));
        let pts: Vec<UsePoint> = self.mcoms.iter().filter_map(Self::point).collect();
        m.set_use_points(&pts);
    }

    /// DICE's test for one command: the user's team, within the radius (3D), the flat facing within the angle of
    /// the point the radius ahead on the M-COM's axis.
    fn usable(c: &FakeMcom, team: u16, pos: Vec3, aim: Vec3) -> bool {
        let Some(p) = Self::point(c) else {
            return false;
        };
        if p.team.0 != team || pos.distance(c.pos) > USE_RADIUS_M {
            return false;
        }
        let t = p.aim_point();
        let want = Vec3::new(t.x - pos.x, t.y - pos.y, 0.0).normalize_or_zero();
        let have = Vec3::new(aim.x, aim.y, 0.0).normalize_or_zero();
        want.dot(have) >= COS_USE_ANGLE
    }

    /// One tick after the step: returns whether anything changed (the host then publishes).
    fn tick(&mut self, arena: &SimArena, cmds: &[nemesis_proto::AgentCommand], now_s: f32) -> bool {
        let mut changed = false;
        let mut held_now = Vec::new();
        for cmd in cmds {
            if !cmd.actions.contains(ActionFlags::INTERACT) {
                continue;
            }
            let Some(e) = arena.entity(cmd.entity_id) else {
                continue;
            };
            let idx = cmd.entity_id.index();
            let Some(i) = self
                .mcoms
                .iter()
                .position(|c| Self::usable(c, e.faction.0, e.transform.position, cmd.aim_dir))
            else {
                continue;
            };
            held_now.push(idx);
            let h = self.hold.entry(idx).or_insert(0.0);
            *h += DT;
            let need = Self::point(&self.mcoms[i]).map_or(f32::MAX, |p| p.hold_s);
            if *h + 1e-4 >= need {
                *h = 0.0;
                let c = &mut self.mcoms[i];
                c.charge = match c.charge {
                    Charge::InPlay => {
                        self.arms += 1;
                        self.log.push((now_s, idx, c.zone));
                        Charge::Armed { since_s: now_s }
                    }
                    Charge::Armed { .. } => {
                        self.defuses += 1;
                        Charge::InPlay
                    }
                    other => other,
                };
                changed = true;
            }
        }
        // DICE's hold restarts when the input is let go.
        self.hold.retain(|k, _| held_now.contains(k));
        for c in &mut self.mcoms {
            if let Charge::Armed { since_s } = c.charge
                && now_s - since_s >= self.fuse_s
            {
                c.charge = Charge::Destroyed;
                self.destroyed += 1;
                changed = true;
            }
        }
        // The next stage starts once every M-COM of the current one is destroyed.
        let live_stage = self
            .mcoms
            .iter()
            .filter(|c| c.charge != Charge::Destroyed)
            .map(|c| c.stage)
            .min();
        if let Some(st) = live_stage {
            for c in &mut self.mcoms {
                if c.stage == st && c.charge == Charge::Idle {
                    c.charge = Charge::InPlay;
                    changed = true;
                }
            }
        }
        changed
    }
}

struct RushStage {
    rush: FakeRush,
    hash: u64,
    /// Ticks an attacker held interact while the stage 1 charge was armed (none should: it covers it).
    attacker_holds_on_armed: u32,
}

/// Four attackers 60 m from stage 1's M-COM; stage 2's is 55 m past it. No defenders: the attackers arm stage 1,
/// cover it until it goes off (8 s fuse), move up and arm stage 2.
fn rush_stage_run(seed: u64, ticks: u64) -> RushStage {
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
    let mut rush = FakeRush::new(
        vec![
            FakeMcom {
                zone: ZoneId(101),
                pos: Vec3::new(0.0, 0.0, 1.0),
                facing: Vec3::new(1.0, 0.0, 0.0),
                stage: 0,
                charge: Charge::InPlay,
            },
            FakeMcom {
                zone: ZoneId(102),
                pos: Vec3::new(50.0, 25.0, 1.0),
                facing: Vec3::new(0.0, 1.0, 0.0),
                stage: 1,
                charge: Charge::Idle,
            },
        ],
        8.0,
    );
    let mut m = manager(bounds);
    rush.publish(&mut m);
    let mut rt = runtime(seed);
    let mut hash = 0;
    let mut attacker_holds_on_armed = 0;
    for t in 1..=ticks {
        let input = arena.build_step_input(Tick(t));
        let out = rt.step(&input, &mut m);
        if matches!(rush.mcoms[0].charge, Charge::Armed { .. }) {
            attacker_holds_on_armed += out
                .commands
                .iter()
                .filter(|c| c.actions.contains(ActionFlags::INTERACT))
                .count() as u32;
        }
        arena.apply_step_output(&out);
        hash = out.state_hash;
        if rush.tick(&arena, &out.commands, t as f32 * DT) {
            rush.publish(&mut m);
        }
        if t % 30 == 0 {
            game.poll(&mut m);
        }
    }
    RushStage {
        rush,
        hash,
        attacker_holds_on_armed,
    }
}

#[test]
fn rush_attackers_arm_cover_the_charge_and_advance_to_the_next_stage() {
    let r = rush_stage_run(2006, 2700);
    assert!(r.rush.arms >= 2, "both stages armed: {:?}", r.rush.log);
    assert_eq!(r.rush.destroyed, 2, "both charges went off");
    assert_eq!(r.rush.log[0].2, ZoneId(101));
    assert_eq!(
        r.rush.log[1].2,
        ZoneId(102),
        "stage 2 armed after stage 1 fell"
    );
    // Armed 2 s after reaching the stand point at the earliest: under DICE's use test, through the facing.
    assert!(r.rush.log[0].0 > ARM_HOLD_S, "{:?}", r.rush.log);
    assert_eq!(
        r.attacker_holds_on_armed, 0,
        "nobody holds interact on a planted charge (it is the defenders' to defuse)"
    );
    // Stage 2 (55 m on) is armed within 45 s of stage 1's arm (8 s of it the fuse).
    assert!(r.rush.log[1].0 - r.rush.log[0].0 < 45.0, "{:?}", r.rush.log);
}

#[test]
fn rush_stage_runs_replay_identically() {
    let a = rush_stage_run(2007, 1500);
    let b = rush_stage_run(2007, 1500);
    assert_eq!(a.hash, b.hash);
    assert_eq!(a.rush.log, b.rush.log);
    ratchet::check("phase20_rush_stage", &format!("{:016x}", a.hash));
}

/// Two defenders 12 m from an M-COM with a planted charge (a 40 s fuse): the nearest claims the defuse, faces it
/// under DICE's test and holds interact for the 5 s defuse.
#[test]
fn rush_defenders_defuse_a_planted_charge() {
    let bounds = Aabb::new(Vec3::new(-100.0, -100.0, 0.0), Vec3::new(100.0, 100.0, 5.0));
    let mut arena = SimArena::new(bounds, DT);
    let mut game = FakeGame::default();
    for k in 0..2u32 {
        arena.spawn_entity(
            FactionId(2),
            LocomotionDomain::Foot,
            Vec3::new(12.0, k as f32 * 3.0, 1.0),
            100.0,
            true,
        );
        game.players.insert(k, (2, None, false));
    }
    let mut rush = FakeRush::new(
        vec![FakeMcom {
            zone: ZoneId(101),
            pos: Vec3::new(0.0, 0.0, 1.0),
            facing: Vec3::new(-1.0, 0.0, 0.0),
            stage: 0,
            charge: Charge::Armed { since_s: 0.0 },
        }],
        40.0,
    );
    let mut m = manager(bounds);
    rush.publish(&mut m);
    let mut rt = runtime(2008);
    for t in 1..=900u64 {
        let input = arena.build_step_input(Tick(t));
        let out = rt.step(&input, &mut m);
        arena.apply_step_output(&out);
        if rush.tick(&arena, &out.commands, t as f32 * DT) {
            rush.publish(&mut m);
        }
        if t % 30 == 0 {
            game.poll(&mut m);
        }
    }
    assert_eq!(rush.defuses, 1, "defused once");
    assert_eq!(rush.destroyed, 0);
    assert_eq!(rush.mcoms[0].charge, Charge::InPlay);
    assert!(m.use_board().stats.uses_started >= 1);
}

/// The Rush profile's plan (round BOT-RUSH-2): the defenders garrison every M-COM in play and keep a reserve, which
/// goes in when a charge is planted; the attackers cover their planted charge from short of it, not on it.
#[test]
fn rush_plans_garrison_both_mcoms_surge_on_a_charge_and_cover_it() {
    let base = CommanderConfig::default();
    let inf = InfluenceMap2D::new(
        Aabb::new(Vec3::new(-200.0, -200.0, 0.0), Vec3::new(200.0, 200.0, 5.0)),
        10.0,
    );
    let mcom = |zone: u32, x: f32| ZoneObjective {
        zone_id: ZoneId(zone),
        position: Vec3::new(x, 50.0, 0.0),
        owner: Some(FactionId(2)),
        strategic_value: 1.2,
        contested: false,
    };
    let objectives = [mcom(101, -40.0), mcom(102, 40.0)];
    let plan = |faction: u16, units: &[ForceUnit], mode: &ModeState| {
        let p = mode_profile(Some(mode), FactionId(faction), &base);
        plan_forces(
            &CommanderInput {
                faction: FactionId(faction),
                objectives: &objectives,
                contacts: &[],
                influence: &inf,
                opponent_model: None,
                units,
                mode: Some(mode),
            },
            &p.commander,
        )
    };
    let defenders = [
        unit(0, -30.0, 60.0, 4.0),
        unit(1, 30.0, 60.0, 4.0),
        unit(2, 0.0, 80.0, 4.0),
    ];
    let quiet = rush_mode(90);
    let d = plan(2, &defenders, &quiet);
    for zone in [101, 102] {
        assert!(
            d.tasks
                .iter()
                .any(|t| t.zone == Some(ZoneId(zone)) && t.tasking == Tasking::Hold),
            "M-COM {zone} garrisoned: {d:?}"
        );
    }
    assert_eq!(d.count(Tasking::Reserve), 1, "{d:?}");
    // Without the Rush profile's garrison, the quiet M-COMs would get nobody but the leftovers.
    let mut armed = rush_mode(90);
    armed.set_objective(ObjectiveState {
        zone: ZoneId(102),
        charge: ChargeState::Armed,
    });
    let d = plan(2, &defenders, &armed);
    assert!(
        d.reserve_committed,
        "the reserve surges to the planted charge: {d:?}"
    );
    assert!(
        d.tasks
            .iter()
            .filter(|t| t.zone == Some(ZoneId(102)))
            .count()
            >= 2
    );
    // The attackers, 100 m south: the planted M-COM is covered from 18 m short, on their side.
    let attackers = [unit(0, 40.0, -50.0, 4.0), unit(1, 35.0, -50.0, 4.0)];
    let a = plan(1, &attackers, &armed);
    let on_armed: Vec<_> = a
        .tasks
        .iter()
        .filter(|t| t.zone == Some(ZoneId(102)))
        .collect();
    assert!(!on_armed.is_empty(), "{a:?}");
    for t in on_armed {
        assert_eq!(t.tasking, Tasking::Hold, "{t:?}");
        let d = t.position.distance(Vec3::new(40.0, 50.0, 0.0));
        assert!((d - 18.0).abs() < 0.01, "{d}");
        assert!(t.position.y < 50.0, "on the attackers' side");
    }
    // The unarmed M-COM is still assaulted.
    let a = plan(1, &attackers, &quiet);
    assert!(
        a.tasks
            .iter()
            .all(|t| t.tasking != Tasking::Hold || t.zone.is_none()),
        "{a:?}"
    );
}
