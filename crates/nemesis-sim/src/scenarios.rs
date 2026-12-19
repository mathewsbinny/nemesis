//! The scripted scenario suite (round NM-AAA-5). Each scenario stands on a synthetic [`Layout`] (no EA data), runs
//! the bots through [`SimHost`] and returns an [`Outcome`]: the numbers the live sessions measured when a bug showed,
//! with the bound the fix must hold. `regress/bugs.tsv` maps every past bug to its scenarios and unit tests, and
//! `regress/controls/` holds, per bug, the patch that disables its fix; with it applied the bug's scenario fails (the
//! control run, `regress/run-controls.sh`).
//!
//! Scenarios with [`Status::Open`] reproduce bugs not fixed yet (VEH-0's stuck tank under fire and idle pilot, the
//! host's aim yaw): their checks state the bar the fixing round (CW-AAA-2, NM-AAA-2, VEH-1) must reach, and the gate
//! reports them without failing.

use nemesis_ai::{SensorConfig, TacticalAgentManager, TelemetryMask};
use nemesis_nav::NavPosture;
use nemesis_proto::{EntityId, FactionId, LocomotionDomain, Vec3, ZoneId};

use crate::combat::{BodyTuning, CombatModel, CombatTuning, DEFAULT_RIFLE};
use crate::harness::{Outcome, SimHost, Status, agent_of};
use crate::layout::{Built, Layout, destroy_part};
use crate::rules::{Charge, Conquest, Flag, MatchRules, Mcom, ModeRules, Respawn, Rush};
use crate::vehicle::{SeatLayout, VehicleBody, VehicleKind, YawReport};

const DT: f32 = 1.0 / 30.0;

/// A scenario: its id and its runner.
pub type Scenario = (&'static str, fn() -> Outcome);

/// Every scenario, in report order.
pub fn all() -> Vec<Scenario> {
    vec![
        ("stuck_tank_bails_out", stuck_tank_bails_out),
        ("stuck_tank_under_fire", stuck_tank_under_fire),
        ("tank_turns_by_its_hull", tank_turns_by_its_hull),
        ("tank_steered_by_the_aim", tank_steered_by_the_aim),
        (
            "idle_pilot_seated_by_the_host",
            idle_pilot_seated_by_the_host,
        ),
        ("far_objective_ride", far_objective_ride),
        ("refused_seat_walks_on", refused_seat_walks_on),
        ("low_ceiling_mcom", low_ceiling_mcom),
        ("thin_wall_stand_point", thin_wall_stand_point),
        ("mcom_claimed_from_upstairs", mcom_claimed_from_upstairs),
        ("rush_stall_islet_mcom", rush_stall_islet_mcom),
        ("destruction_at_scale", destruction_at_scale),
        ("quiet_walk_keeps_its_aim", quiet_walk_keeps_its_aim),
        ("seated_gunner_sweeps", seated_gunner_sweeps),
        ("defended_mcom", defended_mcom),
        ("conquest_neutral_flags", conquest_neutral_flags),
    ]
}

/// Runs one scenario by id.
pub fn run(id: &str) -> Option<Outcome> {
    all().into_iter().find(|(n, _)| *n == id).map(|(_, f)| f())
}

fn host(b: Built, seed: u64) -> SimHost {
    let Built { arena, world, .. } = b;
    let counters = world.counters();
    let mut m = TacticalAgentManager::new(
        arena.bounds(),
        1.0,
        0.5,
        0.0,
        SensorConfig::default(),
        TelemetryMask::NONE,
    );
    m.set_nav_world(Box::new(world));
    SimHost::new(arena, m, seed).with_grid(counters)
}

fn flat(e: Option<Vec3>, to: Vec3) -> f32 {
    e.map_or(f32::MAX, |p| {
        Vec3::new(p.x - to.x, p.y - to.y, 0.0).length()
    })
}

fn pos(h: &SimHost, id: EntityId) -> Option<Vec3> {
    h.arena.entity(id).map(|e| e.transform.position)
}

// ---------------------------------------------------------------------------------------------------------------
// Vehicles
// ---------------------------------------------------------------------------------------------------------------

/// A field split by a wall at x = 0 with a 3 m gap: a jeep fits, a tank does not. The world plans ground vehicles
/// with a jeep's clearance (the live cause, VEH-0 cause 4: tracked queries on the light class), so the tank's route
/// runs into the gap and the hull wedges there.
fn gap_field(clearance: f32) -> Built {
    let mut l = Layout::new([-60.0, -30.0], [60.0, 30.0], 0.5, 0.0);
    l.wall(-0.25, -30.0, 0.25, -1.5, 3.0)
        .wall(-0.25, 1.5, 0.25, 30.0, 3.0);
    let mut b = l.build(DT);
    b.world.ground_clearance_m = clearance;
    b
}

/// A friendly tank at `at` and a soldier 3 m beside it whose objective lies past the boarding distance (lowered to
/// 20 m here): the soldier boards the tank's driver seat by its own plan and drives (a bot the host seated has no
/// ride plan: that is the open VEH-0 case, [`idle_pilot_seated_by_the_host`]).
fn seated_tank(b: &mut Built, at: Vec3, yaw: f32) -> (EntityId, EntityId) {
    let tank = b.arena.spawn_vehicle(
        FactionId(1),
        VehicleKind::Ground(VehicleBody::tank()),
        SeatLayout::new(&[false, true], 2.0),
        at,
        yaw,
        1.0e9,
    );
    b.world.register_vehicle(tank, 2);
    b.world.board_min_m = 20.0;
    let bot = b.arena.spawn_entity(
        FactionId(1),
        LocomotionDomain::Foot,
        at + Vec3::new(0.0, 3.0, 0.0),
        1.0e9,
        true,
    );
    (tank, bot)
}

/// BOT-38: a driver whose vehicle does not move gets out (after 15 s) and walks on.
pub fn stuck_tank_bails_out() -> Outcome {
    let mut b = gap_field(1.1);
    let (tank, bot) = seated_tank(&mut b, Vec3::new(-20.0, 0.0, 0.0), 0.0);
    let goal = Vec3::new(40.0, 0.0, 0.0);
    let mut h = host(b, 3801);
    h.mgr.set_objective(bot.index(), goal);
    h.run_for(90.0);
    let r = h.report();
    let v = h.arena.vehicle(tank).map(|v| v.metrics).unwrap_or_default();
    let mut o = Outcome::new(
        "stuck_tank_bails_out",
        "A tank wedged in a gap its hull does not fit: the driver gets out and walks on",
        &["BOT-38-vehicle-nobody-drives-or-stuck"],
        Status::Fixed,
    );
    o.at_least(
        "tank_blocked_s",
        f64::from(v.blocked_ticks) * f64::from(DT),
        1.0,
    )
    .at_least("dismounts", f64::from(v.dismounts), 1.0)
    .at_most(
        "tank_stuck_max_s",
        f64::from(v.stuck_run_max) * f64::from(DT),
        25.0,
    )
    .at_most("bot_to_goal_m", f64::from(flat(pos(&h, bot), goal)), 6.0);
    o.rounds.push(r);
    o
}

/// VEH-0 symptom 1 (open, CW-AAA-2 / NM-AAA-2): the same wedged tank with an enemy in sight. `hold_for_fight` resets
/// the stall window every tick a threat is seen, so the driver sits for good (VEH-0: never out in 120 s).
pub fn stuck_tank_under_fire() -> Outcome {
    let mut b = gap_field(1.1);
    let (tank, bot) = seated_tank(&mut b, Vec3::new(-20.0, 0.0, 0.0), 0.0);
    // An enemy the crew can see but not hurt, on the near side of the wall.
    b.arena.spawn_entity(
        FactionId(2),
        LocomotionDomain::Foot,
        Vec3::new(-12.0, 22.0, 0.0),
        1.0e9,
        false,
    );
    let goal = Vec3::new(40.0, 0.0, 0.0);
    let mut h = host(b, 3802);
    h.mgr.set_objective(bot.index(), goal);
    h.run_for(90.0);
    let v = h.arena.vehicle(tank).map(|v| v.metrics).unwrap_or_default();
    let mut o = Outcome::new(
        "stuck_tank_under_fire",
        "A wedged tank with an enemy in sight: the crew unsticks or gets out",
        &["VEH-0-tank-wedged-hold-for-fight"],
        Status::Open,
    );
    o.note = "open: VEH-1 / CW-AAA-2 (reverse/unstick; hold_for_fight defeats the bail-out). Passes in the sim so far \
         (2026-12-18: the crew got out): the live symptom is not reproduced offline yet";
    o.at_most(
        "tank_stuck_max_s",
        f64::from(v.stuck_run_max) * f64::from(DT),
        30.0,
    );
    o.rounds.push(h.report());
    o
}

/// An L-shaped route (a wall forces a 90-degree turn): the driver steers the hull round it.
fn corner_drive(report: YawReport, seed: u64) -> (f32, f32, crate::harness::RoundReport) {
    let mut l = Layout::new([-40.0, -40.0], [80.0, 80.0], 0.5, 0.0);
    // A wall from (20, -40) to (20, 40): the way to the goal north-east runs round its north end.
    l.wall(19.75, -40.0, 20.25, 40.0, 3.0);
    let mut b = l.build(DT);
    // The tracked class: clear of walls by more than half the hull's length, so its corners swing free at a turn.
    b.world.ground_clearance_m = 4.2;
    let (tank, bot) = seated_tank(&mut b, Vec3::new(0.0, 0.0, 0.0), 0.0);
    b.arena.set_yaw_report(report);
    let goal = Vec3::new(40.0, 0.0, 0.0);
    let mut h = host(b, seed);
    h.mgr.set_objective(bot.index(), goal);
    let mut best = f32::MAX;
    for _ in 0..(120.0 / DT) as u32 {
        h.step();
        best = best.min(flat(pos(&h, tank), goal));
    }
    let stuck = h
        .arena
        .vehicle(tank)
        .map_or(0.0, |v| v.metrics.stuck_ticks as f32 * DT);
    (best, stuck, h.report())
}

/// The sim's hull kinematics with the driver reading the hull's yaw (the arena's default): the tank drives round a
/// wall to a goal behind it.
pub fn tank_turns_by_its_hull() -> Outcome {
    let (best, stuck, r) = corner_drive(YawReport::Hull, 3803);
    let mut o = Outcome::new(
        "tank_turns_by_its_hull",
        "A tank driven by its hull's yaw follows a route with a 90-degree turn",
        &[],
        Status::Fixed,
    );
    o.at_most("tank_best_to_goal_m", f64::from(best), 12.0)
        .at_most("tank_stuck_s", f64::from(stuck), 10.0);
    o.rounds.push(r);
    o
}

/// VEH-0 cause 1 (open, VEH-1 in battlefield-opfor): the host reported a seated bot's aim as its yaw, not the hull's;
/// steering from the wrong heading drives off.
pub fn tank_steered_by_the_aim() -> Outcome {
    let (best, stuck, r) = corner_drive(YawReport::Aim, 3804);
    let mut o = Outcome::new(
        "tank_steered_by_the_aim",
        "A tank whose driver reads the aim as its heading (the live host before VEH-1)",
        &["VEH-0-host-aim-yaw"],
        Status::Open,
    );
    o.note = "open: VEH-1 (battlefield-opfor hull yaw + vehicle controller)";
    o.at_most("tank_best_to_goal_m", f64::from(best), 12.0)
        .at_most("tank_stuck_s", f64::from(stuck), 10.0);
    o.rounds.push(r);
    o
}

/// VEH-0 symptom 2 (open, NM-AAA-2): a pilot the host seated (a spawn in the craft, the game's ChangeVehicle) gets no
/// pilot, so the helicopter never lifts off.
pub fn idle_pilot_seated_by_the_host() -> Outcome {
    let mut b = Layout::new([-50.0, -50.0], [400.0, 50.0], 1.0, 0.0).build(DT);
    let heli = b.arena.spawn_vehicle(
        FactionId(1),
        VehicleKind::Heli(Box::new(nemesis_ai::flight_sim::HeliSim::new(
            Vec3::ZERO,
            0.0,
        ))),
        SeatLayout::new(&[false, true, false, false], 2.0),
        Vec3::ZERO,
        0.0,
        1.0e9,
    );
    b.world.register_vehicle(heli, 4);
    let bot = b.arena.spawn_entity(
        FactionId(1),
        LocomotionDomain::Foot,
        Vec3::ZERO,
        1.0e9,
        true,
    );
    b.arena.seat_now(bot, heli, 0);
    let goal = Vec3::new(350.0, 0.0, 0.0);
    let mut h = host(b, 3805);
    h.mgr.set_objective(bot.index(), goal);
    let mut airborne_at = None;
    for _ in 0..(60.0 / DT) as u32 {
        h.step();
        if airborne_at.is_none() && pos(&h, heli).is_some_and(|p| p.z > 5.0) {
            airborne_at = Some(h.seconds());
        }
    }
    let mut o = Outcome::new(
        "idle_pilot_seated_by_the_host",
        "A pilot seated by the host lifts off within 10 s",
        &["VEH-0-host-seated-pilot-idle"],
        Status::Open,
    );
    o.note = "open: NM-AAA-2 (pilot for any seated heli). Passes in the sim (2026-12-18: airborne after 1.8 s), so \
         the live idle pilot is not reproduced offline: look at what the host feeds a seat it filled";
    o.at_most(
        "airborne_after_s",
        f64::from(airborne_at.unwrap_or(999.0)),
        10.0,
    );
    o.rounds.push(h.report());
    o
}

/// A soldier 280 m from its objective with a friendly jeep 12 m away: it boards (the ruling: transports past
/// 250 m), drives and gets out near the goal.
fn ride(entry_m: f32, seed: u64) -> (SimHost, EntityId, EntityId, Vec3) {
    let mut b = Layout::new([-160.0, -40.0], [160.0, 40.0], 1.0, 0.0).build(DT);
    b.world.ground_clearance_m = 1.2;
    let jeep = b.arena.spawn_vehicle(
        FactionId(1),
        VehicleKind::Ground(VehicleBody::jeep()),
        SeatLayout::new(&[false, false, false, false], entry_m),
        Vec3::new(-128.0, 0.0, 0.0),
        0.0,
        1.0e9,
    );
    b.world.register_vehicle(jeep, 4);
    let bot = b.arena.spawn_entity(
        FactionId(1),
        LocomotionDomain::Foot,
        Vec3::new(-140.0, 0.0, 0.0),
        1.0e9,
        true,
    );
    let goal = Vec3::new(140.0, 0.0, 0.0);
    let mut h = host(b, seed);
    h.mgr.set_objective(bot.index(), goal);
    (h, bot, jeep, goal)
}

/// BOT-MOVE1: the walk to a seat ends only once inside the seat's reach (it walked up to 3.5 m and stood outside
/// causeway's 2 m); then the drive and the dismount near the goal.
pub fn far_objective_ride() -> Outcome {
    let (mut h, bot, jeep, goal) = ride(2.0, 3806);
    h.run_for(60.0);
    let v = h.arena.vehicle(jeep).map(|v| v.metrics).unwrap_or_default();
    let mut o = Outcome::new(
        "far_objective_ride",
        "A soldier far from its objective boards a friendly jeep, drives and gets out near the goal",
        &["BOT-MOVE1-board-ends-too-early"],
        Status::Fixed,
    );
    o.at_least("mounts", f64::from(v.mounts), 1.0)
        .at_least("jeep_distance_m", f64::from(v.distance_m), 150.0)
        .at_most("bot_to_goal_m", f64::from(flat(pos(&h, bot), goal)), 40.0);
    o.rounds.push(h.report());
    o
}

/// BOT-MOVE1: a host that never seats the bot (here the seat's reach is nil): the mount times out and the bot plans
/// on foot instead of standing at the vehicle for good.
pub fn refused_seat_walks_on() -> Outcome {
    let (mut h, bot, _jeep, _goal) = ride(0.0, 3807);
    let start = pos(&h, bot).unwrap_or(Vec3::ZERO);
    h.run_for(60.0);
    let r = h.report();
    let mut o = Outcome::new(
        "refused_seat_walks_on",
        "A mount the host never seats times out to a plan on foot",
        &["BOT-MOVE1-mount-never-seated"],
        Status::Fixed,
    );
    o.at_least("board_timeouts", f64::from(r.nav.board_timeouts), 1.0)
        .at_least(
            "walked_past_the_jeep_m",
            f64::from(pos(&h, bot).map_or(0.0, |p| p.x - start.x)),
            60.0,
        );
    o.rounds.push(r);
    o
}

// ---------------------------------------------------------------------------------------------------------------
// M-COMs
// ---------------------------------------------------------------------------------------------------------------

fn rush_one(mcoms: Vec<Mcom>, tickets: u32) -> Rush {
    let mut r = Rush::new("bc2/rush", FactionId(1), FactionId(2), mcoms, tickets);
    r.tuning.use_needs_line = true;
    r
}

fn attackers(b: &mut Built, n: u32, at: Vec3, spacing: f32) -> Vec<EntityId> {
    (0..n)
        .map(|k| {
            b.arena.spawn_entity(
                FactionId(1),
                LocomotionDomain::Foot,
                at + Vec3::new(0.0, k as f32 * spacing, 0.0),
                100.0,
                true,
            )
        })
        .collect()
}

fn rush_of(h: &SimHost) -> Option<&Rush> {
    match &h.rules.as_ref()?.mode {
        ModeRules::Rush(r) => Some(r),
        _ => None,
    }
}

/// A room whose only way in is a crouch-high gap: the M-COM inside (MP_012GR's M-COM 106, BOT-PERF-2).
pub fn low_ceiling_mcom() -> Outcome {
    let mut l = Layout::new([-50.0, -20.0], [30.0, 20.0], 0.5, 0.0);
    // The room x 10..20, y -5..5; its west wall has a 1.5 m gap at y -0.75..0.75 under a crouch-high slab.
    l.wall(9.75, -5.25, 10.25, -0.75, 3.0)
        .wall(9.75, 0.75, 10.25, 5.25, 3.0)
        .wall(19.75, -5.25, 20.25, 5.25, 3.0)
        .wall(9.75, -5.25, 20.25, -4.75, 3.0)
        .wall(9.75, 4.75, 20.25, 5.25, 3.0)
        .ceiling(9.0, -0.75, 11.0, 0.75, NavPosture::Crouch);
    let mut b = l.build(DT);
    b.arena = b.arena.with_body(BodyTuning::default());
    attackers(&mut b, 3, Vec3::new(-40.0, -2.0, 0.0), 2.0);
    let rush = rush_one(
        vec![Mcom::new(
            ZoneId(106),
            Vec3::new(17.0, 0.0, 0.0),
            Vec3::new(-1.0, 0.0, 0.0),
            0,
        )],
        40,
    );
    let mut h = host(b, 2606)
        .with_rules(MatchRules::new(ModeRules::Rush(rush), None))
        .with_squads();
    h.run_until(150.0, |h| rush_of(h).is_some_and(|r| r.arms > 0));
    let armed_at = h.seconds();
    let r = h.report();
    let jump_crouch: u32 = r.teams.iter().map(|t| t.jump_and_crouch_ticks).sum();
    let mut o = Outcome::new(
        "low_ceiling_mcom",
        "Attackers crouch through a crouch-high gap and arm the M-COM inside",
        &[
            "BOT-PERF-2-no-crouch-under-low-ceiling",
            "REVIEW-BP4-N1-ceiling-lookahead-too-short-sprinting",
            "REVIEW-BP4-N2-crouch-override-on-jump",
        ],
        Status::Fixed,
    );
    o.at_least("arms", f64::from(rush_of(&h).map_or(0, |r| r.arms)), 1.0)
        .at_most("armed_after_s", f64::from(armed_at), 120.0)
        .at_most("ceiling_stops", f64::from(r.ceiling_stops), 30.0)
        .equal("jump_and_crouch_ticks", f64::from(jump_crouch), 0.0);
    o.rounds.push(r);
    o
}

/// An M-COM with its back to a thin wall, facing into a room; the attackers come from behind the wall, where floor
/// lies 1 m from it through the wall (review BP4 SF2; BOT-PERF-2's stand point inside the wall).
pub fn thin_wall_stand_point() -> Outcome {
    let mut l = Layout::new([-30.0, -20.0], [40.0, 20.0], 0.25, 0.0);
    // The thin wall x 0.6..0.8, y -6..6; the M-COM at x 0, facing -x into the open west side.
    l.wall(0.6, -6.0, 0.8, 6.0, 3.0);
    let mut b = l.build(DT);
    attackers(&mut b, 2, Vec3::new(30.0, -1.0, 0.0), 2.0);
    let rush = rush_one(
        vec![Mcom::new(
            ZoneId(107),
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(-1.0, 0.0, 0.0),
            0,
        )],
        40,
    );
    let mut h = host(b, 2607)
        .with_rules(MatchRules::new(ModeRules::Rush(rush), None))
        .with_squads();
    h.run_until(120.0, |h| rush_of(h).is_some_and(|r| r.arms > 0));
    let armed_at = h.seconds();
    let r = h.report();
    let mut o = Outcome::new(
        "thin_wall_stand_point",
        "An M-COM against a thin wall is armed from its own side, never waited at from behind the wall",
        &[
            "REVIEW-BP4-SF2-stand-point-past-thin-wall",
            "BOT-PERF-2-mcom-stand-point-in-wall",
        ],
        Status::Fixed,
    );
    o.at_least("arms", f64::from(rush_of(&h).map_or(0, |r| r.arms)), 1.0)
        .at_most("armed_after_s", f64::from(armed_at), 90.0)
        .equal("use_timeouts", f64::from(r.objectives.use_timeouts), 0.0);
    o.rounds.push(r);
    o
}

/// An M-COM on the ground floor claimed by attackers on a platform 4 m up (a ramp down): the stand distance is the
/// point's own (review BP4 SF1: it was frozen from the claimant's height, all 16 spots inside the crate).
pub fn mcom_claimed_from_upstairs() -> Outcome {
    // A platform 4 m up over x < -10, a ramp down east to the ground in 0.3 m steps (y -3..3).
    let mut l2 = Layout::new([-40.0, -20.0], [30.0, 20.0], 0.5, 0.0);
    l2.floor(-40.0, -20.0, -10.0, 20.0, 4.0);
    for k in 0..14 {
        let x = -10.0 + k as f32;
        l2.floor(x, -3.0, x + 1.0, 3.0, 4.0 - 0.3 * (k + 1) as f32);
    }
    let mut b = l2.build(DT);
    attackers(&mut b, 2, Vec3::new(-30.0, 0.0, 4.0), 2.0);
    let rush = rush_one(
        vec![Mcom::new(
            ZoneId(108),
            Vec3::new(15.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            0,
        )],
        40,
    );
    let mut h = host(b, 2608)
        .with_rules(MatchRules::new(ModeRules::Rush(rush), None))
        .with_squads();
    h.run_until(120.0, |h| rush_of(h).is_some_and(|r| r.arms > 0));
    let armed_at = h.seconds();
    let r = h.report();
    let mut o = Outcome::new(
        "mcom_claimed_from_upstairs",
        "Attackers claiming a ground-floor M-COM from a storey up still find a stand point and arm it",
        &["REVIEW-BP4-SF1-stand-distance-from-claim-height"],
        Status::Fixed,
    );
    o.at_least("arms", f64::from(rush_of(&h).map_or(0, |r| r.arms)), 1.0)
        .at_most("armed_after_s", f64::from(armed_at), 100.0);
    o.rounds.push(r);
    o
}

/// Rush stage with two M-COMs, one on a walled islet no path reaches (MERGE-BP1 live MP_012GR: squads kept being
/// sent to it): attackers must reach and arm the other.
pub fn rush_stall_islet_mcom() -> Outcome {
    let mut l = Layout::new([-80.0, -40.0], [60.0, 40.0], 0.5, 0.0);
    // A closed box round the islet M-COM at (30, 25).
    l.wall(24.75, 19.75, 35.25, 20.25, 3.0)
        .wall(24.75, 29.75, 35.25, 30.25, 3.0)
        .wall(24.75, 19.75, 25.25, 30.25, 3.0)
        .wall(34.75, 19.75, 35.25, 30.25, 3.0);
    let mut b = l.build(DT);
    let ids = attackers(&mut b, 8, Vec3::new(-70.0, -14.0, 0.0), 4.0);
    let reachable = Vec3::new(30.0, -20.0, 0.0);
    let rush = rush_one(
        vec![
            Mcom::new(
                ZoneId(201),
                Vec3::new(30.0, 25.0, 0.0),
                Vec3::new(1.0, 0.0, 0.0),
                0,
            ),
            Mcom::new(ZoneId(202), reachable, Vec3::new(-1.0, 0.0, 0.0), 0),
        ],
        60,
    );
    let mut h = host(b, 2609)
        .with_rules(MatchRules::new(ModeRules::Rush(rush), None))
        .with_squads();
    h.run_for(90.0);
    let near_at_90 = ids
        .iter()
        .filter(|&&e| flat(pos(&h, e), reachable) <= 60.0)
        .count();
    let armed_reachable = rush_of(&h).is_some_and(|r| {
        r.mcoms
            .iter()
            .any(|c| c.zone == ZoneId(202) && !matches!(c.charge, Charge::InPlay | Charge::Idle))
    });
    let r = h.report();
    let mut o = Outcome::new(
        "rush_stall_islet_mcom",
        "A Rush stage with one M-COM on an unreachable islet does not stall the attack on the other",
        &["BOT-PERF-2-squads-sent-to-nopath-objective"],
        Status::Fixed,
    );
    o.at_least(
        "attackers_within_60m_at_90s_share",
        near_at_90 as f64 / ids.len() as f64,
        0.75,
    )
    .equal(
        "reachable_mcom_armed",
        f64::from(u8::from(armed_reachable)),
        1.0,
    );
    o.rounds.push(r);
    o
}

// ---------------------------------------------------------------------------------------------------------------
// Destruction at scale
// ---------------------------------------------------------------------------------------------------------------

/// 24 bots cross a 200 m field while 240 destructible walls break, 4 a second, most of them far from any route; the
/// world's plan budget puts some plans off (WorkLimit). Only the plans a change touches are replanned (BOT-PERF-1:
/// MP_012GR replanned every agent on every collapse), and a bot whose replan is put off keeps walking its old plan
/// (review BP1 S5: it stood still with no plan).
pub fn destruction_at_scale() -> Outcome {
    let mut l = Layout::new([-110.0, -60.0], [110.0, 60.0], 1.0, 0.0);
    // 240 wall segments in a 12 x 20 lattice; walls in the middle band (|y| < 12) break into openings.
    let mut keys = Vec::new();
    for i in 0..20 {
        for j in 0..12 {
            let x = -95.0 + i as f32 * 10.0;
            let y = -55.0 + j as f32 * 10.0;
            let key = (1000 + i * 12 + j, 0u16);
            l.part_wall(x, y, x + 3.0, y + 1.0, 2.5, key);
            keys.push(key);
        }
    }
    let mut b = l.build(DT);
    b.world.plan_budget_per_tick = Some(2);
    let mut bots = Vec::new();
    for k in 0..24u32 {
        let y = -46.0 + k as f32 * 4.0;
        bots.push(b.arena.spawn_entity(
            FactionId(1),
            LocomotionDomain::Foot,
            Vec3::new(-104.0, y, 0.0),
            1.0e9,
            true,
        ));
    }
    let parts = std::mem::take(&mut b.parts);
    let mut h = host(b, 1138);
    for (k, e) in bots.iter().enumerate() {
        let y = -46.0 + k as f32 * 4.0;
        h.mgr.set_objective(e.index(), Vec3::new(104.0, y, 0.0));
    }
    // Let everyone plan first, then 4 parts a second for 60 s.
    h.run_for(5.0);
    let mut planless_moving = 0u32;
    let mut next = 0usize;
    for t in 0..(60.0 / DT) as u32 {
        if t % ((0.25 / DT) as u32) == 0 && next < keys.len() {
            destroy_part(&mut h.arena, &parts, keys[next]);
            next += 1;
        }
        h.step();
        for &e in &bots {
            if let Some(ns) = h.mgr.nav_status(agent_of(e))
                && ns.phase == nemesis_ai::LegPhase::Idle
                && flat(
                    pos(&h, e),
                    Vec3::new(104.0, pos(&h, e).map_or(0.0, |p| p.y), 0.0),
                ) > 5.0
            {
                planless_moving += 1;
            }
        }
    }
    let r = h.report();
    let destroyed = next as f64;
    let mut o = Outcome::new(
        "destruction_at_scale",
        "240 parts break under 24 walking bots: replans only where touched, deferred replans keep walking",
        &[
            "BOT-PERF-1-world-change-replans-everyone",
            "REVIEW-BP1-S5-deferred-replan-stands-still",
        ],
        Status::Fixed,
    );
    o.at_least("parts_destroyed", destroyed, 200.0)
        .at_most(
            "replans_world_per_destruction_per_bot",
            f64::from(r.nav.replans_world) / (destroyed * 24.0),
            0.15,
        )
        .at_most(
            "planless_bot_seconds",
            f64::from(planless_moving) * f64::from(DT),
            10.0,
        );
    o.rounds.push(r);
    o
}

/// Eight bots walk to a point and stop there with nothing in sight for 20 s (FIX-T5: every tick started from the +x
/// default aim: 216 snaps on MP_005 with no fight).
pub fn quiet_walk_keeps_its_aim() -> Outcome {
    let mut b = Layout::new([-60.0, -30.0], [60.0, 30.0], 1.0, 0.0).build(DT);
    let mut bots = Vec::new();
    for k in 0..8u32 {
        bots.push(b.arena.spawn_entity(
            FactionId(1),
            LocomotionDomain::Foot,
            Vec3::new(-40.0, -14.0 + k as f32 * 4.0, 0.0),
            1.0e9,
            true,
        ));
    }
    let mut h = host(b, 523);
    for (k, e) in bots.iter().enumerate() {
        // West-bound: the walk faces away from +x.
        h.mgr
            .set_objective(e.index(), Vec3::new(-55.0, -14.0 + k as f32 * 4.0, 0.0));
    }
    h.run_for(40.0);
    let r = h.report();
    let snaps: u32 = r.teams.iter().map(|t| t.aim_snaps).sum();
    let mut o = Outcome::new(
        "quiet_walk_keeps_its_aim",
        "Bots that stop with nothing in sight keep their aim (no snap to +x and back)",
        &["FIX-T5-aim-snaps-to-plus-x"],
        Status::Fixed,
    );
    o.equal("aim_snaps", f64::from(snaps), 0.0);
    o.rounds.push(r);
    o
}

/// BOT-16: a gunner in a parked tank with nothing to fight sweeps its view, so it finds an enemy standing behind the
/// hull (live on MP_005 a seated bot saw a target in 2% of its samples against 15% on foot: it stared where it last
/// looked). The seat reports the gun's heading ([`YawReport::Aim`]); the enemy stands still and never fires, so
/// nothing but the sweep turns the gun to it.
pub fn seated_gunner_sweeps() -> Outcome {
    let mut b = Layout::new([-60.0, -30.0], [60.0, 30.0], 1.0, 0.0).build(DT);
    b.arena.set_yaw_report(YawReport::Aim);
    let at = Vec3::new(0.0, 0.0, 0.0);
    let tank = b.arena.spawn_vehicle(
        FactionId(1),
        VehicleKind::Ground(VehicleBody::tank()),
        SeatLayout::new(&[false, true], 2.0),
        at,
        0.0,
        1.0e9,
    );
    b.world.register_vehicle(tank, 2);
    let gunner = b
        .arena
        .spawn_entity(FactionId(1), LocomotionDomain::Foot, at, 1.0e9, true);
    b.arena.set_weapon(gunner, DEFAULT_RIFLE);
    b.arena.seat_now(gunner, tank, 1);
    b.arena.set_yaw(gunner, 0.0);
    let enemy = b.arena.spawn_entity(
        FactionId(2),
        LocomotionDomain::Foot,
        Vec3::new(-30.0, 4.0, 0.0),
        1.0e9,
        false,
    );
    let mut h = host(b, 1616);
    h.run_for(40.0);
    let r = h.report();
    let fired = r
        .teams
        .iter()
        .find(|t| t.team == 1)
        .map_or(0, |t| t.rounds_fired);
    let mut o = Outcome::new(
        "seated_gunner_sweeps",
        "A gunner in a parked tank with nothing in sight sweeps its view and finds the enemy behind the hull",
        &["BOT-16-seated-bot-stares"],
        Status::Fixed,
    );
    o.at_least("gunner_rounds_fired", f64::from(fired), 1.0)
        .equal(
            "gunner_still_seated",
            f64::from(u8::from(h.arena.seat_of(gunner).is_some())),
            1.0,
        )
        .equal(
            "enemy_alive",
            f64::from(u8::from(h.arena.entity(enemy).is_some())),
            1.0,
        );
    o.rounds.push(r);
    o
}

// ---------------------------------------------------------------------------------------------------------------
// Fights
// ---------------------------------------------------------------------------------------------------------------

/// Rush, six attackers against six defenders garrisoning an M-COM among low and full walls, ballistic fire, stance
/// kinematics, respawns, 180 s. The live bars of trains 5-6: cover claims not churned (superseded share <= 0.6 of
/// claims, none on the claim tick), crouch share >= 0.02, both sides fight.
pub fn defended_mcom() -> Outcome {
    let mut l = Layout::new([-90.0, -40.0], [50.0, 40.0], 0.5, 0.0);
    // Cover round the M-COM at (20, 0): low walls (1.0 m) and full walls (2.2 m).
    for (x, y, h) in [
        (0.0, -12.0, 1.0),
        (0.0, 10.0, 1.0),
        (8.0, -4.0, 2.2),
        (8.0, 4.0, 2.2),
        (-20.0, -15.0, 1.0),
        (-20.0, 13.0, 2.2),
        (-40.0, -2.0, 1.0),
        (-55.0, 10.0, 2.2),
        (-55.0, -12.0, 1.0),
        (12.0, -14.0, 2.2),
        (12.0, 12.0, 2.2),
    ] {
        l.wall(x, y, x + 0.5, y + 3.0, h);
    }
    let mut b = l.build(DT);
    b.arena = b
        .arena
        .with_combat(CombatModel::Ballistic(CombatTuning {
            seed: 5150,
            ..CombatTuning::default()
        }))
        .with_body(BodyTuning::default());
    let mut spawns = std::collections::BTreeMap::new();
    let att_spawn = vec![Vec3::new(-80.0, -6.0, 0.0), Vec3::new(-80.0, 6.0, 0.0)];
    let def_spawn = vec![Vec3::new(40.0, -6.0, 0.0), Vec3::new(40.0, 6.0, 0.0)];
    for k in 0..6u32 {
        let a = b.arena.spawn_entity(
            FactionId(1),
            LocomotionDomain::Foot,
            Vec3::new(-80.0, -10.0 + k as f32 * 4.0, 0.0),
            100.0,
            true,
        );
        b.arena.set_weapon(a, DEFAULT_RIFLE);
        let d = b.arena.spawn_entity(
            FactionId(2),
            LocomotionDomain::Foot,
            Vec3::new(30.0, -10.0 + k as f32 * 4.0, 0.0),
            100.0,
            true,
        );
        b.arena.set_weapon(d, DEFAULT_RIFLE);
    }
    spawns.insert(FactionId(1), att_spawn);
    spawns.insert(FactionId(2), def_spawn);
    let rush = rush_one(
        vec![Mcom::new(
            ZoneId(301),
            Vec3::new(20.0, 0.0, 0.0),
            Vec3::new(-1.0, 0.0, 0.0),
            0,
        )],
        60,
    );
    let mut h = host(b, 5150)
        .with_rules(MatchRules::new(
            ModeRules::Rush(rush),
            Some(Respawn::new(8.0, spawns)),
        ))
        .with_squads();
    h.run_for(180.0);
    let r = h.report();
    let mut o = Outcome::new(
        "defended_mcom",
        "A defended M-COM: cover is claimed only when chosen and held, crouching happens, both sides fight",
        &[
            "FIX-T5-cover-claim-churn",
            "FIX-T6-cover-claimed-before-arbitration",
            "FIX-T6-no-suppression-from-gunfire",
            "FIX-T6-suppress-position-standing",
        ],
        Status::Fixed,
    );
    let claims = f64::from(r.cover.claims.max(1));
    let crouch: (u32, u32) = r
        .teams
        .iter()
        .fold((0, 0), |a, t| (a.0 + t.crouched_ticks, a.1 + t.alive_ticks));
    let kills: Vec<u32> = r.teams.iter().map(|t| t.kills).collect();
    o.at_least("cover_claims", f64::from(r.cover.claims), 1.0)
        .at_most(
            "cover_superseded_share",
            f64::from(r.cover.superseded) / claims,
            0.6,
        )
        .at_most(
            "cover_superseded_on_claim_share",
            f64::from(r.cover.superseded_on_claim) / claims,
            0.05,
        )
        .at_least(
            "crouch_share",
            f64::from(crouch.0) / f64::from(crouch.1.max(1)),
            0.02,
        )
        .at_least(
            "kills_each_side_min",
            f64::from(kills.iter().copied().min().unwrap_or(0)),
            1.0,
        );
    o.rounds.push(r);
    o
}

/// Conquest on five flags in a row, both bases owned, three neutral between: each team takes its nearest neutral
/// flag first (BOT-39: equal neutral flags broke ties by zone id, both teams ran for the lowest).
pub fn conquest_neutral_flags() -> Outcome {
    let mut b = Layout::new([-120.0, -40.0], [120.0, 40.0], 1.0, 0.0).build(DT);
    for k in 0..4u32 {
        b.arena.spawn_entity(
            FactionId(1),
            LocomotionDomain::Foot,
            Vec3::new(-100.0, -6.0 + k as f32 * 4.0, 0.0),
            1.0e9,
            true,
        );
        b.arena.spawn_entity(
            FactionId(2),
            LocomotionDomain::Foot,
            Vec3::new(100.0, -6.0 + k as f32 * 4.0, 0.0),
            1.0e9,
            true,
        );
    }
    // Zone ids run against team 2's distance: the lowest id is nearest team 1's base and farthest from team 2's.
    let flags = vec![
        Flag::new(
            ZoneId(1),
            Vec3::new(-95.0, 0.0, 0.0),
            10.0,
            Some(FactionId(1)),
        ),
        Flag::new(ZoneId(2), Vec3::new(-50.0, 0.0, 0.0), 10.0, None),
        Flag::new(ZoneId(3), Vec3::new(0.0, 0.0, 0.0), 10.0, None),
        Flag::new(ZoneId(4), Vec3::new(50.0, 0.0, 0.0), 10.0, None),
        Flag::new(
            ZoneId(5),
            Vec3::new(95.0, 0.0, 0.0),
            10.0,
            Some(FactionId(2)),
        ),
    ];
    let conquest = Conquest::new("bc2/conquest", flags, &[FactionId(1), FactionId(2)], 200);
    let mut h = host(b, 3939)
        .with_rules(MatchRules::new(ModeRules::Conquest(conquest), None))
        .with_squads();
    let owner = |h: &SimHost, z: u32| match h.rules.as_ref().map(|r| &r.mode) {
        Some(ModeRules::Conquest(c)) => c
            .flags
            .iter()
            .find(|f| f.zone == ZoneId(z))
            .and_then(|f| f.owner),
        _ => None,
    };
    let mut first2: Option<u32> = None;
    for _ in 0..(120.0 / DT) as u32 {
        h.step();
        if first2.is_none() {
            for z in [2, 3, 4] {
                if owner(&h, z) == Some(FactionId(2)) {
                    first2 = Some(z);
                }
            }
        }
    }
    let r = h.report();
    let mut o = Outcome::new(
        "conquest_neutral_flags",
        "Each team takes its nearest neutral flag first",
        &["BOT-39-neutral-flags-lowest-id"],
        Status::Fixed,
    );
    o.equal(
        "team1_holds_flag_2",
        f64::from(u8::from(owner(&h, 2) == Some(FactionId(1)))),
        1.0,
    )
    .equal(
        "team2_first_capture_zone",
        f64::from(first2.unwrap_or(0)),
        4.0,
    );
    o.rounds.push(r);
    o
}
