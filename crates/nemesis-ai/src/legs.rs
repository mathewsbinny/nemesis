//! The leg executor (round CW12): walks a multimodal `NavPlan` leg by leg, emitting locomotion, seat and vehicle
//! commands, and replans when the navigation world says the plan no longer holds.
//!
//! Per leg (docs: `nemesis_nav::world`):
//! - **Foot / swim legs** follow their points; at a waypoint whose action is a ladder the agent holds forward
//!   (the move direction keeps its vertical part), a jump-up sets `JUMP`, a door sets `INTERACT`; a breach is
//!   walked through (the backend only routes through open breaches, and replans when one opens).
//! - **Board**: at the leg's end the agent stops and sends `SeatCommand::Mount` until the host reports
//!   `IN_VEHICLE` (a passenger first waits up to the plan's `wait_s` for the driver); too long means a replan.
//! - **Vehicle legs as the driver** follow the leg's points at the leg's planned average speed (vehicle legs may
//!   arrive as a first window and are refined again near its end), with throttle / steer / pitch / roll /
//!   collective synthesised from the direction in the vehicle's frame (hosts with calibrated controllers may use
//!   the backend's own steering instead).
//! - **Riding** (passenger, gunner) emits nothing until the vehicle has stopped at the leg's end, or anywhere
//!   after a stop of 3 s once it has moved (a pilot landing elsewhere): then it dismounts and replans from there.
//! - **Dismount / beach / dock / land**: stop (brake), `SeatCommand::Dismount` once slow, the next leg starts
//!   when the host clears `IN_VEHICLE`. **Parachute** exits jump (`Dismount` + `DEPLOY_CHUTE`) over the drop
//!   point; the parachute leg glides towards its end holding `DEPLOY_CHUTE`.
//! - **Replanning**: when the goal moves, every 15 ticks if the backend's `check_plan` fails (vehicle gone,
//!   seat taken, reservation lost, vehicle moved), when the backend's version moves (destruction rebuilt tiles or
//!   opened a breach), and when the agent stops making progress. New plans start in whatever mode the agent is in
//!   (on foot, seated, falling).
//!
//! Deterministic: no clocks, no randomness; times are ticks.

use nemesis_nav::{
    CostOverlay, LegMode, LegTransition, NavAgentProfile, NavLeg, NavPlan, NavPlanRequest,
    NavStart, NavWorld, PlanError, SeatRole, WaypointAction,
};
use nemesis_proto::fmath::DetMath;
use nemesis_proto::{AgentId, EntityId, FactionId, SeatCommand, Tick, Vec3, VehicleControlAxes};

use crate::channels::AgentIntents;
use crate::flight::{CraftKind, CraftState, Pilot, PilotOutput, PilotTarget, PilotTask};

/// What the executor is doing.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub enum LegPhase {
    /// No plan.
    Idle,
    /// Following the current leg's points.
    Moving,
    /// At a board point, mounting.
    Boarding,
    /// At the end of a vehicle leg, getting out.
    Dismounting,
    /// At the goal.
    Arrived,
}

/// What the executor reports after a tick.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub enum LegStatus {
    Idle,
    Running,
    Arrived,
    Failed(PlanError),
}

/// Counters for tests, telemetry and tuning.
#[derive(Copy, Clone, Eq, PartialEq, Default, Debug)]
pub struct LegStats {
    pub plans: u32,
    pub replans_world: u32,
    pub replans_check: u32,
    pub replans_stuck: u32,
    pub mounts: u32,
    pub dismounts: u32,
    pub legs_done: u32,
    pub failures: u32,
    /// Plans the backend deferred to a later tick (`PlanError::WorkLimit`: its search budget ran out; round
    /// BOT-PERF-1). Asked again the next tick.
    pub deferred: u32,
    /// Why the last failed plan failed.
    pub last_failure: Option<PlanError>,
    /// Mounts that timed out (the host did not seat the agent).
    pub board_timeouts: u32,
    /// Vehicles given up: the agent's vehicle moved less than `ride_stall_m` in `ride_stall_ticks` (a passenger
    /// nobody drives, a driver stuck on something), so it got out (round BOT-38).
    pub ride_stalls: u32,
    /// Seats the plan did not use that the agent left (round BOT-MODES-2; also counted in `ride_stalls`).
    pub off_plan_seats: u32,
    /// The stuck ladder's stages taken (ROADMAP 11.2, round BOT-44): melee at a breach, side-step and jump, runtime
    /// block and replan.
    pub stuck_melee: u32,
    pub stuck_sidesteps: u32,
    pub stuck_blocks: u32,
}

/// The agent as the executor sees it this tick.
#[derive(Copy, Clone, Debug)]
pub struct LegAgent {
    pub agent: AgentId,
    pub entity: EntityId,
    pub faction: FactionId,
    pub pos: Vec3,
    pub vel: Vec3,
    pub yaw: f32,
    /// The host reports the agent seated in a vehicle (`EntityStateFlags::IN_VEHICLE`).
    pub in_vehicle: bool,
    pub profile: NavAgentProfile,
}

/// Executor tuning.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct LegTuning {
    /// Waypoint reached within this plan distance on foot, metres.
    pub foot_arrive_m: f32,
    /// Walking / running speed, m/s.
    pub foot_speed: f32,
    /// Swimming speed, m/s.
    pub swim_speed: f32,
    /// Parachute glide speed, m/s.
    pub glide_speed: f32,
    /// Vehicle legs: waypoint radius, metres, per mode (ground, boat, heli, plane).
    pub vehicle_arrive_m: [f32; 4],
    /// Flying legs with a pilot (the host gives the craft, round BOT-15): waypoint radius on the plan, metres, for
    /// helicopters and aeroplanes. The pilot keeps its own clearance over the route's heights, so a point is
    /// passed over, not reached in three dimensions.
    pub piloted_arrive_m: [f32; 2],
    /// Ticks without 0.5 m of progress before a stuck replan.
    pub stuck_ticks: u32,
    /// A foot leg that ends in boarding and stops making progress (`board_stall_ticks`) this close (plan distance)
    /// to its end, metres, is done: a seat's entry point can sit inside the vehicle's hull (a tank's driver seat
    /// enters at the hull's centre), so walking to it within `foot_arrive_m` never ends; BFBC2 lets a soldier in
    /// from about 4-5 m. A walker that still closes in walks on to `foot_arrive_m` as before.
    pub board_arrive_m: f32,
    /// Ticks without 0.5 m of progress inside `board_arrive_m` before the walk to a seat ends there.
    pub board_stall_ticks: u32,
    /// After a stuck replan on foot, ticks spent side-stepping (with a jump) before following the new plan.
    pub unstick_ticks: u32,
    /// After a failed plan, ticks before the same goal is planned again (a goal off the mesh would otherwise be
    /// planned every tick by every agent: on MP_012GR twelve bots cut the server to 13 fps).
    pub plan_retry_ticks: u32,
    /// Ticks allowed for a mount or dismount before a replan.
    pub seat_timeout_ticks: u32,
    /// After a mount times out, ticks the agent plans on foot only (the host never seated it: without this the
    /// replan picks the same vehicle and the agent stands at it for good).
    pub seat_refuse_ticks: u32,
    /// An agent seated on a vehicle leg whose vehicle moves less than `ride_stall_m` (plan distance) in this many
    /// ticks gets out and plans on foot for `seat_refuse_ticks` (round BOT-38: on MP_005 bots took passenger seats
    /// of vehicles nobody drove, or drove into something and replanned there, for the whole match).
    pub ride_stall_ticks: u32,
    /// See `ride_stall_ticks`, metres.
    pub ride_stall_m: f32,
    /// A rider whose vehicle has not moved since it got in waits this many ticks for its driver before the stall
    /// rule applies (round BOT-45b: MP_005 passengers got in, their driver was still walking to the vehicle, and
    /// they were out after the 15 s stall). The navigation world drops a ride whose driver nobody is coming to
    /// take (`check_plan`), so the wait only covers a driver on the way.
    pub rider_wait_ticks: u32,
    /// Ticks between `check_plan` calls.
    pub check_every: u32,
    /// Ticks per second (seat waits are planned in seconds).
    pub tick_hz: u32,
    /// The stuck ladder (ROADMAP 11.2): a stuck replan within this distance (plan, metres) of the last one, and
    /// within `ladder_window_ticks` of it, climbs a stage; elsewhere or later it starts over.
    pub ladder_spot_m: f32,
    /// See `ladder_spot_m`.
    pub ladder_window_ticks: u32,
    /// Stage 1 at a breach: ticks of melee swings forward.
    pub melee_ticks: u32,
    /// Stage 3: the runtime block's radius (metres; its near edge at the agent, so it covers the way ahead), and how
    /// long it lasts (ticks) [E].
    pub block_radius_m: f32,
    pub block_ticks: u32,
}

impl Default for LegTuning {
    fn default() -> Self {
        Self {
            foot_arrive_m: 0.8,
            foot_speed: 4.5,
            swim_speed: 1.5,
            glide_speed: 5.0,
            vehicle_arrive_m: [3.0, 5.0, 8.0, 40.0],
            piloted_arrive_m: [25.0, 150.0],
            stuck_ticks: 90,
            board_arrive_m: 3.5,
            board_stall_ticks: 15,
            unstick_ticks: 20,
            plan_retry_ticks: 30,
            seat_timeout_ticks: 150,
            seat_refuse_ticks: 1800,
            ride_stall_ticks: 450,
            ride_stall_m: 5.0,
            rider_wait_ticks: 1350,
            check_every: 15,
            tick_hz: 30,
            ladder_spot_m: 2.0,
            ladder_window_ticks: 450,
            melee_ticks: 20,
            block_radius_m: 2.0,
            block_ticks: 900,
        }
    }
}

/// Walks multimodal plans (see the module documentation).
#[derive(Clone, Debug)]
pub struct LegExecutor {
    plan: Option<NavPlan>,
    leg: usize,
    wp: usize,
    phase: LegPhase,
    phase_since: Tick,
    goal: Option<Vec3>,
    planned_at: Tick,
    version: u64,
    seated: Option<(EntityId, u8)>,
    falling: bool,
    best_dist: f32,
    best_at: Tick,
    ride_moved: f32,
    ride_board_pos: Vec3,
    stopped_since: Option<Tick>,
    /// The last foot move direction (the side-step after a stuck replan is across it).
    last_dir: Vec3,
    /// Side-stepping until this tick, in this direction.
    unstick_until: Tick,
    unstick_dir: Vec3,
    /// Alternates the side of successive side-steps.
    unstick_left: bool,
    /// The stuck ladder (ROADMAP 11.2): the last stage taken, and where and when.
    stuck_stage: u8,
    stuck_spot: Option<(Vec3, Tick)>,
    /// Swinging melee forward until this tick (stage 1).
    melee_until: Tick,
    /// A runtime block for the decision layer to add (stage 3): centre and radius.
    block_request: Option<(Vec3, f32)>,
    /// Replan on the next tick (stage 3: once the block is in the overlay).
    replan_next: bool,
    /// A failed plan's goal is not planned again before this tick.
    retry_at: Tick,
    /// Plans use no vehicle before this tick (a mount timed out).
    foot_only_until: Tick,
    /// The only vehicle plans may use (a ride a driver offered; round BOT-LIVE1).
    vehicle_hint: Option<EntityId>,
    /// The ride stalled: once out, drop the plan and plan again (on foot).
    abandon_ride: bool,
    /// Where the agent's vehicle was at the start of the current stall window (round BOT-38).
    stall_window: Option<(Tick, Vec3)>,
    /// The seat has a gun of its own: the agent keeps it at a leg's end instead of getting out (round BOT-45b).
    keep_seat: bool,
    /// A teammate drives the agent's vehicle (round BOT-45b): an armed rider stays with it.
    driver_aboard: bool,
    /// The role and mode of the last vehicle leg entered, kept while seated after the plan is gone (round BOT-MODES:
    /// a parked armed driver whose plan was dropped was no longer "driving", so its overwatch never ran).
    seat_leg: Option<(Option<SeatRole>, LegMode)>,
    /// Seated with no goal since (round BOT-MODES): an unarmed seat with nothing to do gets out after
    /// `ride_stall_ticks`, as a player would; before, a dropped plan left crews sitting for good (MP_004: 562 s).
    goalless_since: Option<Tick>,
    /// Seated outside the plan since, and where (round BOT-MODES-2; `seated_off_plan`).
    off_plan_seat: Option<(Tick, Vec3)>,
    /// The craft the agent sits in, from the host (round BOT-15): set every tick while seated.
    craft: Option<CraftState>,
    /// The agent's pilot / helmsman while it drives a helicopter, aeroplane or boat.
    pilot: Option<Pilot>,
    pilot_target: Option<PilotTarget>,
    pilot_seed: u64,
    pilot_skill: f32,
    pilot_out: Option<PilotOutput>,
    /// Ticks left of a bomb release press.
    release_ticks: u8,
    /// The craft's height over the flight floor, when the navigation world knows the floor.
    craft_height: Option<f32>,
    pub stats: LegStats,
    pub tuning: LegTuning,
}

impl Default for LegExecutor {
    fn default() -> Self {
        Self::new(LegTuning::default())
    }
}

fn plan_dist(a: Vec3, b: Vec3) -> f32 {
    let dx = a.x - b.x;
    let dy = a.y - b.y;
    (dx * dx + dy * dy).sqrt()
}

impl LegExecutor {
    pub fn new(tuning: LegTuning) -> Self {
        Self {
            plan: None,
            leg: 0,
            wp: 0,
            phase: LegPhase::Idle,
            phase_since: Tick(0),
            goal: None,
            planned_at: Tick(0),
            version: 0,
            seated: None,
            falling: false,
            best_dist: f32::MAX,
            best_at: Tick(0),
            ride_moved: 0.0,
            ride_board_pos: Vec3::ZERO,
            stopped_since: None,
            last_dir: Vec3::ZERO,
            unstick_until: Tick(0),
            unstick_dir: Vec3::ZERO,
            unstick_left: false,
            stuck_stage: 0,
            stuck_spot: None,
            melee_until: Tick(0),
            block_request: None,
            replan_next: false,
            retry_at: Tick(0),
            foot_only_until: Tick(0),
            vehicle_hint: None,
            abandon_ride: false,
            stall_window: None,
            keep_seat: false,
            driver_aboard: false,
            seat_leg: None,
            goalless_since: None,
            off_plan_seat: None,
            craft: None,
            pilot: None,
            pilot_target: None,
            pilot_seed: 0,
            pilot_skill: 0.5,
            pilot_out: None,
            release_ticks: 0,
            craft_height: None,
            stats: LegStats::default(),
            tuning,
        }
    }

    /// The goal the executor last planned for (the decision layer's, after perches and lanes).
    pub fn goal(&self) -> Option<Vec3> {
        self.goal
    }

    /// The plan being executed.
    pub fn plan(&self) -> Option<&NavPlan> {
        self.plan.as_ref()
    }

    /// The current leg.
    pub fn current_leg(&self) -> Option<&NavLeg> {
        self.plan.as_ref().and_then(|p| p.legs.get(self.leg))
    }

    /// Index of the current leg.
    pub const fn leg_index(&self) -> usize {
        self.leg
    }

    pub const fn phase(&self) -> LegPhase {
        self.phase
    }

    /// The seat the executor believes it occupies.
    pub const fn seated(&self) -> Option<(EntityId, u8)> {
        self.seated
    }

    /// The role and mode of the vehicle leg that put the agent in its seat, while it stays seated (also after the
    /// plan ended or was dropped).
    pub fn seat_leg(&self) -> Option<(Option<SeatRole>, LegMode)> {
        self.seated.and(self.seat_leg)
    }

    /// The agent sits in a vehicle as its driver: on a driving leg now, or parked after one (round BOT-MODES).
    pub fn seated_driver(&self) -> bool {
        self.driving()
            || self
                .seat_leg()
                .is_some_and(|(r, m)| m.in_vehicle() && r == Some(SeatRole::Driver))
    }

    /// Restricts plans to one vehicle (a ride: the driver who claimed this agent's request), or lifts the
    /// restriction. A change replans at the next tick unless the agent is boarding, getting out or seated.
    pub fn set_vehicle_hint(&mut self, vehicle: Option<EntityId>) {
        if self.vehicle_hint == vehicle {
            return;
        }
        self.vehicle_hint = vehicle;
        if self.seated.is_none()
            && !matches!(self.phase, LegPhase::Boarding | LegPhase::Dismounting)
        {
            self.goal = None;
        }
    }

    /// The vehicle plans are restricted to.
    pub const fn vehicle_hint(&self) -> Option<EntityId> {
        self.vehicle_hint
    }

    /// Forgets the plan (releasing it in the backend).
    pub fn clear(&mut self, nav: &mut dyn NavWorld, entity: EntityId) {
        if let Some(p) = self.plan.take() {
            nav.release_plan(p.id, entity);
        }
        self.phase = LegPhase::Idle;
        self.goal = None;
    }

    fn start_of(&self, a: &LegAgent) -> NavStart {
        if a.in_vehicle
            && let Some((vehicle, seat)) = self.seated
        {
            return NavStart::InVehicle {
                vehicle,
                seat,
                pos: a.pos,
            };
        }
        if self.falling {
            return NavStart::Falling {
                pos: a.pos,
                parachute: true,
            };
        }
        NavStart::Foot(a.pos)
    }

    /// The staged stuck recovery (ROADMAP 11.2), on a stuck replan on foot: (1) at a breach (the way crosses a
    /// destructible part's opening), melee forward; (2) side-step across the way with a jump, alternating sides;
    /// (3) stuck again at the same spot: ask for a runtime block over the spot ahead (`take_block_request`) and
    /// replan around it once the block is in the overlay. A stuck replan elsewhere, or after
    /// `ladder_window_ticks`, starts again at the first stage that applies.
    fn climb_stuck_ladder(&mut self, a: &LegAgent, now: Tick) {
        let t = self.tuning;
        let same_spot = self.stuck_spot.is_some_and(|(p, at)| {
            plan_dist(p, a.pos) <= t.ladder_spot_m
                && now.0 <= at.0 + u64::from(t.ladder_window_ticks)
        });
        let at_breach = self.at_breach(a);
        let mut stage = if same_spot { self.stuck_stage + 1 } else { 1 };
        if stage == 1 && !at_breach {
            stage = 2;
        }
        self.stuck_spot = Some((a.pos, now));
        self.stuck_stage = stage.min(3);
        let d = self.last_dir;
        match self.stuck_stage {
            1 => {
                self.stats.stuck_melee += 1;
                self.melee_until = Tick(now.0 + u64::from(t.melee_ticks));
            }
            2 => {
                self.stats.stuck_sidesteps += 1;
                self.unstick_left = !self.unstick_left;
                let side = if self.unstick_left {
                    Vec3::new(-d.y, d.x, 0.0)
                } else {
                    Vec3::new(d.y, -d.x, 0.0)
                };
                self.unstick_dir = (side - d.scale(0.5)).normalize_or_zero();
                self.unstick_until = Tick(now.0 + u64::from(t.unstick_ticks));
            }
            _ => {
                self.stats.stuck_blocks += 1;
                // The circle's near edge at the agent: the way ahead is priced, the way back is not.
                let ahead = a.pos
                    + Vec3::new(d.x, d.y, 0.0)
                        .normalize_or_zero()
                        .scale(t.block_radius_m);
                self.block_request = Some((ahead, t.block_radius_m));
                self.replan_next = true;
                // The ladder starts over at the new route.
                self.stuck_spot = None;
                self.stuck_stage = 0;
            }
        }
    }

    /// Whether the agent's way crosses a breach here: the current or the next stretch of a foot leg starts at a
    /// `Breach` waypoint within 3 m.
    fn at_breach(&self, a: &LegAgent) -> bool {
        let Some(leg) = self.current_leg() else {
            return false;
        };
        if leg.mode != LegMode::Foot {
            return false;
        }
        let lo = self.wp.saturating_sub(1);
        let hi = (self.wp + 1).min(leg.points.len());
        leg.points[lo..hi].iter().any(|w| {
            matches!(w.action, WaypointAction::Breach { .. }) && plan_dist(w.pos, a.pos) <= 3.0
        })
    }

    /// The stuck ladder is acting now (a melee swing or a side-step; round BOT-22): its moves are not smoothed.
    #[must_use]
    pub fn recovering(&self, now: Tick) -> bool {
        now.0 < self.melee_until.0 || now.0 < self.unstick_until.0
    }

    /// The runtime block the stuck ladder asks for (stage 3), once: centre and radius (ROADMAP 11.1 / 11.2). The
    /// decision layer adds it to its planning overlay for `tuning.block_ticks`.
    pub fn take_block_request(&mut self) -> Option<(Vec3, f32)> {
        self.block_request.take()
    }

    fn replan(
        &mut self,
        nav: &mut dyn NavWorld,
        a: &LegAgent,
        goal: Vec3,
        now: Tick,
        overlay: &dyn CostOverlay,
    ) -> Result<(), PlanError> {
        // Round BOT-PERF-2 (review BP1 S5): the current plan is kept until its replacement arrives; a deferred ask
        // (the backend's tick budget) goes on with it while it still holds.
        let old = self.plan.take();
        self.goal = Some(goal);
        self.goalless_since = None;
        self.planned_at = now;
        self.version = nav.version();
        self.stats.plans += 1;
        let req = NavPlanRequest {
            agent: a.agent,
            entity: a.entity,
            faction: a.faction,
            start: self.start_of(a),
            goal,
            now,
            profile: a.profile,
            vehicles: if now < self.foot_only_until {
                Some(Vec::new())
            } else {
                self.vehicle_hint.map(|v| vec![v])
            },
        };
        let prof_plan = nemesis_core::prof::scope(nemesis_core::prof::Phase::NavPlan);
        let planned = nav.plan(&req, overlay);
        drop(prof_plan);
        match planned {
            Ok(p) => {
                if let Some(o) = old {
                    nav.release_plan(o.id, a.entity);
                }
                self.plan = Some(p);
                self.abandon_ride = false;
                self.leg = 0;
                self.enter_leg(nav, a, now);
                Ok(())
            }
            Err(PlanError::WorkLimit) => {
                // The backend's search budget ran out (round BOT-PERF-1: a host spreads long searches over ticks and
                // keeps this one): ask again next tick, where it goes on. Not a failure.
                self.stats.deferred += 1;
                self.retry_at = Tick(now.0 + 1);
                if let Some(o) = old {
                    if nav.check_plan(o.id, a.entity, now).is_ok() {
                        // still valid: follow it meanwhile and ask again next tick
                        self.plan = Some(o);
                        self.replan_next = true;
                        return Ok(());
                    }
                    nav.release_plan(o.id, a.entity);
                }
                self.phase = LegPhase::Idle;
                Err(PlanError::WorkLimit)
            }
            Err(e) => {
                if let Some(o) = old {
                    nav.release_plan(o.id, a.entity);
                }
                self.stats.failures += 1;
                self.stats.last_failure = Some(e);
                self.phase = LegPhase::Idle;
                self.retry_at = Tick(now.0 + u64::from(self.tuning.plan_retry_ticks));
                Err(e)
            }
        }
    }

    fn enter_leg(&mut self, nav: &mut dyn NavWorld, a: &LegAgent, now: Tick) {
        self.wp = 1;
        self.phase = LegPhase::Moving;
        self.phase_since = now;
        self.best_dist = f32::MAX;
        self.best_at = now;
        self.stopped_since = None;
        self.ride_moved = 0.0;
        self.ride_board_pos = a.pos;
        let Some(plan) = self.plan.as_ref() else {
            return;
        };
        if let Some(l) = plan.legs.get(self.leg)
            && l.mode.in_vehicle()
        {
            self.seat_leg = Some((l.role, l.mode));
        }
        let id = plan.id;
        let needs_refine = plan.legs.get(self.leg).is_some_and(|l| !l.refined);
        let prof_refine = nemesis_core::prof::scope(nemesis_core::prof::Phase::NavRefine);
        let refined = if needs_refine {
            nav.refine_leg(id, self.leg, Some(a.pos))
        } else {
            None
        };
        drop(prof_refine);
        if let Some(leg) = refined
            && let Some(p) = self.plan.as_mut()
            && let Some(slot) = p.legs.get_mut(self.leg)
        {
            *slot = leg;
        }
        let mut skip_to = None;
        let mut falling = self.falling;
        if let Some(leg) = self.plan.as_ref().and_then(|p| p.legs.get(self.leg)) {
            falling = leg.mode == LegMode::Parachute;
            // Skip points already behind the agent (a refined window starts where the agent is).
            if leg.points.len() > 2 {
                let mut best = (f32::MAX, 1usize);
                for (i, w) in leg.points.iter().enumerate().skip(1).take(4) {
                    let d = plan_dist(w.pos, a.pos);
                    if d < best.0 {
                        best = (d, i);
                    }
                }
                if best.0 < self.tuning.foot_arrive_m {
                    skip_to = Some((best.1 + 1).min(leg.points.len() - 1));
                }
            }
        }
        self.falling = falling;
        if let Some(w) = skip_to {
            self.wp = w;
        }
    }

    fn next_leg(&mut self, nav: &mut dyn NavWorld, a: &LegAgent, now: Tick) {
        self.stats.legs_done += 1;
        self.leg += 1;
        let done = self.plan.as_ref().is_none_or(|p| self.leg >= p.legs.len());
        if done {
            self.phase = LegPhase::Arrived;
            self.phase_since = now;
            return;
        }
        self.enter_leg(nav, a, now);
    }

    /// One tick: plan if needed, then execute the current leg into `out` (locomotion, seat command, vehicle
    /// axes, chute and jump flags). `goal` is where the decision layer wants the agent (reached on foot). A driver
    /// of a helicopter, aeroplane or boat with its craft's state ([`Self::set_craft`]) flies or steers it with its
    /// own pilot ([`crate::flight`], round BOT-15).
    pub fn tick(
        &mut self,
        nav: &mut dyn NavWorld,
        a: &LegAgent,
        goal: Option<Vec3>,
        now: Tick,
        overlay: &dyn CostOverlay,
        out: &mut AgentIntents,
    ) -> LegStatus {
        let status = self.tick_legs(nav, a, goal, now, overlay, out);
        self.fly(nav, a, goal, out);
        status
    }

    fn tick_legs(
        &mut self,
        nav: &mut dyn NavWorld,
        a: &LegAgent,
        goal: Option<Vec3>,
        now: Tick,
        overlay: &dyn CostOverlay,
        out: &mut AgentIntents,
    ) -> LegStatus {
        // Seat bookkeeping from the host's flag.
        if !a.in_vehicle && self.seated.is_some() && self.phase != LegPhase::Boarding {
            self.seated = None;
        }
        if self.seated_off_plan(a, now, out) {
            return LegStatus::Running;
        }
        let Some(goal) = goal else {
            if self.plan.is_some() {
                self.clear(nav, a.entity);
            }
            return self.seated_without_goal(a, now, out);
        };

        // A vehicle that does not move gets the agent out (a passenger nobody drives, a driver stuck on something).
        if self.vehicle_stalled(a, now) {
            self.stats.ride_stalls += 1;
            self.abandon_ride = true;
            self.foot_only_until = Tick(now.0 + u64::from(self.tuning.seat_refuse_ticks));
            self.phase = LegPhase::Dismounting;
            self.phase_since = now;
            out.seat_command = SeatCommand::Dismount;
            out.locomotion.desired_speed = 0.0;
            return LegStatus::Running;
        }

        // A goal that just failed to plan waits before the next attempt (unless the goal moved).
        if self.plan.is_none()
            && now.0 < self.retry_at.0
            && self.goal.is_some_and(|g| g.distance(goal) <= 2.0)
        {
            return LegStatus::Idle;
        }

        // Replanning triggers.
        let mut want = match (self.plan.as_ref(), self.goal) {
            (None, _) | (_, None) => true,
            (Some(_), Some(g)) => {
                let moved = goal.distance(g);
                moved > 2.0_f32.max(0.1 * plan_dist(a.pos, goal))
                    && now.0 >= self.planned_at.0 + u64::from(self.tuning.check_every)
            }
        };
        if !want
            && self.plan.is_some()
            && nav.version() != self.version
            && !matches!(self.phase, LegPhase::Boarding | LegPhase::Dismounting)
        {
            // Round BOT-PERF-1: a world change replans only the plans it touches (the world's own plan check);
            // replanning every agent on every change put all of them into one tick (MP_012GR with a collapse a
            // second: 31 searches, a 370 ms step). Only a multimodal world checks its plans against its changes; with
            // any other every change replans, as before.
            let touched = !nav.capabilities().multimodal
                || self.plan.as_ref().is_none_or(|p| {
                    let _prof_check =
                        nemesis_core::prof::scope(nemesis_core::prof::Phase::NavCheck);
                    nav.check_plan(p.id, a.entity, now).is_err()
                });
            if touched {
                want = true;
                self.stats.replans_world += 1;
            } else {
                self.version = nav.version();
            }
        }
        if !want
            && let Some(p) = self.plan.as_ref()
            && self.phase != LegPhase::Arrived
            && (now.0 - self.planned_at.0).is_multiple_of(u64::from(self.tuning.check_every.max(1)))
            && {
                let _prof_check = nemesis_core::prof::scope(nemesis_core::prof::Phase::NavCheck);
                nav.check_plan(p.id, a.entity, now).is_err()
            }
        {
            want = true;
            self.stats.replans_check += 1;
        }
        if !want
            && self.phase == LegPhase::Moving
            && now.0 >= self.best_at.0 + u64::from(self.tuning.stuck_ticks)
            && !self.riding()
            && !self.pilot_waiting()
        {
            want = true;
            self.stats.replans_stuck += 1;
            // Blocked by something the plan does not know (a parked vehicle, a prop, a fence): the staged ladder.
            if self.current_leg().is_some_and(|l| l.mode == LegMode::Foot)
                && self.last_dir.length_sq() > 1e-6
            {
                self.climb_stuck_ladder(a, now);
            }
        }
        if !want && self.replan_next && self.plan.is_some() {
            want = true;
        }
        self.replan_next = false;
        if !want
            && matches!(self.phase, LegPhase::Boarding | LegPhase::Dismounting)
            && now.0 >= self.phase_since.0 + u64::from(self.seat_timeout())
        {
            want = true;
            self.stats.replans_check += 1;
            if self.phase == LegPhase::Boarding {
                self.stats.board_timeouts += 1;
                self.foot_only_until = Tick(now.0 + u64::from(self.tuning.seat_refuse_ticks));
            }
        }
        if want && let Err(e) = self.replan(nav, a, goal, now, overlay) {
            return LegStatus::Failed(e);
        }

        let Some(leg) = self.current_leg().cloned() else {
            // The plan is done (its last leg ended in a seat): an unarmed seat with nowhere to go gets out.
            return self.seated_without_goal(a, now, out);
        };
        match self.phase {
            LegPhase::Arrived => {
                out.locomotion.desired_speed = 0.0;
                // Arrived in a seat (a vehicle leg that ends where the goal is): as with no goal.
                if self.seated_without_goal(a, now, out) == LegStatus::Running {
                    return LegStatus::Running;
                }
                return LegStatus::Arrived;
            }
            LegPhase::Boarding => {
                self.tick_boarding(nav, a, &leg, now, out);
                return LegStatus::Running;
            }
            LegPhase::Dismounting => {
                self.tick_dismounting(nav, a, &leg, now, out);
                return LegStatus::Running;
            }
            LegPhase::Moving | LegPhase::Idle => {}
        }
        if self.riding() {
            self.tick_riding(a, &leg, now, out);
        } else {
            self.tick_moving(nav, a, &leg, now, out);
        }
        if self.phase == LegPhase::Arrived {
            LegStatus::Arrived
        } else {
            LegStatus::Running
        }
    }

    /// The seat's context this tick (round BOT-45b). `keep_seat`: the seat has a gun of its own (a tank's main gun,
    /// a gunner's ring), so a crew keeps it as a player does: a driver stops at the end of a vehicle leg instead of
    /// getting out (the decision layer moves it on: `crate::overwatch`), an armed rider stays aboard while
    /// `driver_aboard` (a teammate drives) and is not stalled out while the vehicle stands. Without a gun, riders
    /// and drivers get out at their stop as before.
    pub fn set_seat_context(&mut self, keep_seat: bool, driver_aboard: bool) {
        self.keep_seat = keep_seat;
        self.driver_aboard = driver_aboard;
    }

    /// Whether the agent drives its vehicle now: seated on a vehicle leg as its driver (also once stopped at the
    /// leg's end with [`Self::set_seat_context`]'s `keep_seat`).
    pub fn driving(&self) -> bool {
        self.seated.is_some()
            && self
                .current_leg()
                .is_some_and(|l| l.mode.in_vehicle() && l.role == Some(SeatRole::Driver))
    }

    /// The seated agent is fighting (round BOT-45): a crew that stops to fight is not stuck, so the stall window
    /// starts again. MP_005 live: crews boarded, stopped to shoot and were all out 15 s later.
    pub fn hold_for_fight(&mut self) {
        self.stall_window = None;
    }

    /// Whether the agent's vehicle moved less than `ride_stall_m` over the last `ride_stall_ticks` while the agent
    /// sat on a vehicle leg (not boarding, getting out or falling).
    fn vehicle_stalled(&mut self, a: &LegAgent, now: Tick) -> bool {
        let on_vehicle_leg = a.in_vehicle
            && !self.falling
            && matches!(self.phase, LegPhase::Moving)
            && self.current_leg().is_some_and(|l| l.mode.in_vehicle());
        if !on_vehicle_leg
            || (self.keep_seat && self.driver_aboard && self.riding())
            || self.pilot_waiting()
            || !self.craft_down()
        {
            self.stall_window = None;
            return false;
        }
        let Some((t0, p0)) = self.stall_window else {
            self.stall_window = Some((now, a.pos));
            return false;
        };
        // A rider still where it got in waits for its driver first.
        let window =
            if self.riding() && plan_dist(a.pos, self.ride_board_pos) < self.tuning.ride_stall_m {
                self.tuning
                    .ride_stall_ticks
                    .max(self.tuning.rider_wait_ticks)
            } else {
                self.tuning.ride_stall_ticks
            };
        if now.0 < t0.0 + u64::from(window) {
            return false;
        }
        self.stall_window = None;
        plan_dist(a.pos, p0) < self.tuning.ride_stall_m
    }

    /// A seat the plan does not use (round BOT-MODES-2): the host reports the agent seated, but the executor's
    /// current leg is not a vehicle leg (a plan made on foot, e.g. the host gave the vehicle no locomotion domain),
    /// or it never seated the agent and has no plan. Unless the seat has a gun of its own, the agent gets out once
    /// the vehicle has stood still for `ride_stall_ticks` (a vehicle someone else drives keeps it aboard), and
    /// keeps asking to get out until the host has it out. Live-train-2 MP_004: a bot sat parked in a vehicle the
    /// host reported as domain Foot for 416 s, its foot plan steering nothing. Returns whether it is getting out.
    fn seated_off_plan(&mut self, a: &LegAgent, now: Tick, out: &mut AgentIntents) -> bool {
        let leg_in_vehicle = self.current_leg().is_some_and(|l| l.mode.in_vehicle());
        let off_plan = a.in_vehicle
            && !self.falling
            && !self.keep_seat
            && !self.driver_aboard
            && !matches!(self.phase, LegPhase::Boarding | LegPhase::Dismounting)
            && !leg_in_vehicle
            && (self.seated.is_none() || self.current_leg().is_some());
        if !off_plan {
            self.off_plan_seat = None;
            return false;
        }
        let (t0, p0) = *self.off_plan_seat.get_or_insert((now, a.pos));
        if plan_dist(a.pos, p0) >= self.tuning.ride_stall_m {
            // Someone drives it: the window starts again where it is now.
            self.off_plan_seat = Some((now, a.pos));
            return false;
        }
        let due = t0.0 + u64::from(self.tuning.ride_stall_ticks);
        if now.0 < due {
            return false;
        }
        if now.0 == due {
            self.stats.ride_stalls += 1;
            self.foot_only_until = Tick(now.0 + u64::from(self.tuning.seat_refuse_ticks));
            self.stats.off_plan_seats += 1;
        }
        out.seat_command = SeatCommand::Dismount;
        out.locomotion.move_dir = Vec3::ZERO;
        out.locomotion.desired_speed = 0.0;
        true
    }

    /// A seated agent the decision layer gives no goal (round BOT-MODES): a driver brakes; an armed seat keeps its
    /// crew (overwatch moves an armed driver on); a rider whose teammate drives stays; anyone else gets out after
    /// `ride_stall_ticks`.
    fn seated_without_goal(
        &mut self,
        a: &LegAgent,
        now: Tick,
        out: &mut AgentIntents,
    ) -> LegStatus {
        if !a.in_vehicle || self.seated.is_none() || self.falling {
            self.goalless_since = None;
            return LegStatus::Idle;
        }
        let driver = self
            .seat_leg()
            .is_some_and(|(r, _)| r == Some(SeatRole::Driver));
        if driver {
            out.vehicle_controls.brake = 1.0;
        }
        if self.keep_seat || (self.driver_aboard && !driver) {
            self.goalless_since = None;
            return LegStatus::Idle;
        }
        let since = *self.goalless_since.get_or_insert(now);
        // An aircraft lands first (its pilot puts it down, `fly`).
        if now.0 >= since.0 + u64::from(self.tuning.ride_stall_ticks) && self.craft_down() {
            if now.0 == since.0 + u64::from(self.tuning.ride_stall_ticks) {
                self.stats.ride_stalls += 1;
            }
            out.seat_command = SeatCommand::Dismount;
            out.locomotion.move_dir = Vec3::ZERO;
            out.locomotion.desired_speed = 0.0;
            return LegStatus::Running;
        }
        LegStatus::Idle
    }

    fn seat_timeout(&self) -> u32 {
        let wait = match self.current_leg().map(|l| l.exit) {
            Some(LegTransition::Board { wait_s, .. }) => wait_s.max(0.0),
            _ => 0.0,
        };
        // Getting out of an aircraft waits for the landing; a boat gets its beach run.
        let extra = match self.craft.map(|c| c.kind) {
            Some(k) if k.flies() && self.phase == LegPhase::Dismounting && !self.craft_down() => {
                return u32::MAX / 2;
            }
            Some(CraftKind::Boat) if self.phase == LegPhase::Dismounting => {
                20 * self.tuning.tick_hz
            }
            _ => 0,
        };
        self.tuning.seat_timeout_ticks + (wait * self.tuning.tick_hz as f32) as u32 + extra
    }

    fn riding(&self) -> bool {
        self.current_leg()
            .is_some_and(|l| l.mode.in_vehicle() && l.role != Some(SeatRole::Driver))
    }

    fn arrive_radius(&self, leg: &NavLeg) -> f32 {
        let piloted = self.craft.is_some_and(|c| c.kind.flies());
        match leg.mode {
            LegMode::Heli if piloted => self.tuning.piloted_arrive_m[0],
            LegMode::Plane if piloted => self.tuning.piloted_arrive_m[1],
            LegMode::Ground => self.tuning.vehicle_arrive_m[0],
            LegMode::Boat => self.tuning.vehicle_arrive_m[1],
            LegMode::Heli => self.tuning.vehicle_arrive_m[2],
            LegMode::Plane => self.tuning.vehicle_arrive_m[3],
            LegMode::Foot | LegMode::Swim | LegMode::Parachute => self.tuning.foot_arrive_m,
        }
    }

    fn leg_speed(&self, leg: &NavLeg) -> f32 {
        match leg.mode {
            LegMode::Foot => self.tuning.foot_speed,
            LegMode::Swim => self.tuning.swim_speed,
            LegMode::Parachute => self.tuning.glide_speed,
            _ => {
                let mut len = 0.0f32;
                let mut prev = leg.start;
                for w in &leg.points {
                    len += prev.distance(w.pos);
                    prev = w.pos;
                }
                // A refined vehicle window may stop short of the leg's end: the rest is still to cover in the
                // leg's planned time.
                len += prev.distance(leg.end);
                let t = (leg.eta_s - leg.t_start_s).max(1.0);
                (len / t).clamp(3.0, 80.0)
            }
        }
    }

    fn tick_moving(
        &mut self,
        nav: &mut dyn NavWorld,
        a: &LegAgent,
        leg: &NavLeg,
        now: Tick,
        out: &mut AgentIntents,
    ) {
        let n = leg.points.len();
        if n == 0 {
            self.finish_leg(nav, a, leg, now, out);
            return;
        }
        if leg.mode == LegMode::Foot && now.0 < self.melee_until.0 {
            // Stage 1 of the stuck ladder: swing at the barrier ahead, facing it, a swing every 10 ticks.
            out.locomotion.move_dir = self.last_dir;
            out.locomotion.desired_speed = 0.5;
            out.engagement.melee = (self.melee_until.0 - now.0).is_multiple_of(10);
            self.best_at = now;
            return;
        }
        if leg.mode == LegMode::Foot && now.0 < self.unstick_until.0 {
            out.locomotion.move_dir = self.unstick_dir;
            out.locomotion.desired_speed = self.tuning.foot_speed;
            out.locomotion.jump =
                now.0 + u64::from(self.tuning.unstick_ticks) < self.unstick_until.0 + 4;
            self.best_at = now;
            return;
        }
        let radius = self.arrive_radius(leg);
        let flying = matches!(leg.mode, LegMode::Heli | LegMode::Plane);
        // Advance past reached waypoints.
        while self.wp < n {
            let w = leg.points[self.wp];
            let prev_action = leg.points[self.wp - 1].action;
            let reached = if flying && self.craft.is_some() {
                plan_dist(a.pos, w.pos) <= radius
            } else if prev_action != WaypointAction::None || flying {
                a.pos.distance(w.pos) <= radius.max(0.6)
            } else {
                plan_dist(a.pos, w.pos) <= radius && (a.pos.z - w.pos.z).abs() < 2.5
            };
            if !reached {
                break;
            }
            self.wp += 1;
            self.best_dist = f32::MAX;
            self.best_at = now;
        }
        // A walk to a seat that stalls within the boarding distance ends there, even with waypoints left inside
        // the hull.
        let to_seat = leg.mode == LegMode::Foot && matches!(leg.exit, LegTransition::Board { .. });
        if self.wp >= n || ((self.wp == n - 1 || to_seat) && self.at_leg_end(a, leg, now)) {
            self.finish_leg(nav, a, leg, now, out);
            return;
        }
        // Vehicle windows that stop short of the leg's end are refined again near their end.
        if leg.mode.in_vehicle()
            && self.wp + 2 >= n
            && plan_dist(leg.points[n - 1].pos, leg.end) > radius
            && let Some(p) = self.plan.as_ref()
            && let Some(fresh) = nav.refine_leg(p.id, self.leg, Some(a.pos))
            && let Some(p) = self.plan.as_mut()
            && let Some(slot) = p.legs.get_mut(self.leg)
        {
            *slot = fresh;
            self.wp = 1;
        }
        let leg = self.current_leg().cloned().unwrap_or_else(|| leg.clone());
        let Some(target) = leg.points.get(self.wp).copied() else {
            return;
        };
        let prev = leg.points[self.wp - 1];
        let d = target.pos - a.pos;
        let traversal = prev.action != WaypointAction::None;
        let dir = if traversal || flying || leg.mode == LegMode::Parachute {
            d
        } else {
            Vec3::new(d.x, d.y, 0.0)
        };
        let dist = d.length();
        if dist + 0.5 < self.best_dist {
            self.best_dist = dist;
            self.best_at = now;
        }
        let mut speed = self.leg_speed(&leg);
        if self.wp == leg.points.len() - 1 && leg.mode.in_vehicle() {
            // Brake into the leg's end.
            speed = speed.min(1.0 + 0.5 * dist);
        }
        out.locomotion.move_dir = dir.normalize_or_zero();
        out.locomotion.desired_speed = speed;
        if leg.mode == LegMode::Foot {
            self.last_dir = out.locomotion.move_dir;
        }
        match prev.action {
            WaypointAction::JumpUp => out.locomotion.jump = true,
            WaypointAction::Door { .. } => out.engagement.interact = true,
            _ => {}
        }
        if leg.mode == LegMode::Parachute {
            out.locomotion.deploy_chute = true;
        }
        if leg.mode.in_vehicle() {
            vehicle_axes(
                &mut out.vehicle_controls,
                out.locomotion.move_dir,
                a.yaw,
                leg.mode,
            );
        }
    }

    fn at_leg_end(&self, a: &LegAgent, leg: &NavLeg, now: Tick) -> bool {
        let r = self.arrive_radius(leg);
        match leg.mode {
            // Flying legs end over their point when a pilot flies them (it lands, or the riders jump, from there).
            LegMode::Heli | LegMode::Plane => {
                if self.craft.is_some() || matches!(leg.exit, LegTransition::Parachute { .. }) {
                    plan_dist(a.pos, leg.end) <= r
                } else {
                    a.pos.distance(leg.end) <= r
                }
            }
            LegMode::Parachute => a.pos.z <= leg.end.z + 1.0 && plan_dist(a.pos, leg.end) <= 25.0,
            LegMode::Foot if matches!(leg.exit, LegTransition::Board { .. }) => {
                let d = plan_dist(a.pos, leg.end);
                let stalled = now.0 >= self.best_at.0 + u64::from(self.tuning.board_stall_ticks);
                (d <= r.max(1.0) || (d <= self.tuning.board_arrive_m && stalled))
                    && (a.pos.z - leg.end.z).abs() < 3.0
            }
            _ => plan_dist(a.pos, leg.end) <= r.max(1.0) && (a.pos.z - leg.end.z).abs() < 3.0,
        }
    }

    fn finish_leg(
        &mut self,
        nav: &mut dyn NavWorld,
        a: &LegAgent,
        leg: &NavLeg,
        now: Tick,
        out: &mut AgentIntents,
    ) {
        out.locomotion.move_dir = Vec3::ZERO;
        out.locomotion.desired_speed = 0.0;
        // An armed driver keeps its seat at the stop (round BOT-45b): it holds there, braked.
        if self.keep_seat
            && a.in_vehicle
            && leg.mode.in_vehicle()
            && leg.role == Some(SeatRole::Driver)
            && matches!(
                leg.exit,
                LegTransition::Dismount { .. }
                    | LegTransition::Beach { .. }
                    | LegTransition::Dock { .. }
                    | LegTransition::Land { .. }
            )
        {
            out.vehicle_controls.brake = 1.0;
            self.phase = LegPhase::Arrived;
            self.phase_since = now;
            self.stats.legs_done += 1;
            return;
        }
        match leg.exit {
            LegTransition::None => {
                self.phase = LegPhase::Arrived;
                self.phase_since = now;
                self.stats.legs_done += 1;
            }
            LegTransition::Board { .. } => {
                self.phase = LegPhase::Boarding;
                self.phase_since = now;
                self.tick_boarding(nav, a, leg, now, out);
            }
            LegTransition::Dismount { .. }
            | LegTransition::Beach { .. }
            | LegTransition::Dock { .. }
            | LegTransition::Land { .. }
            | LegTransition::Parachute { .. } => {
                self.phase = LegPhase::Dismounting;
                self.phase_since = now;
                self.tick_dismounting(nav, a, leg, now, out);
            }
            LegTransition::TakeOff { .. } | LegTransition::Swim => {
                self.next_leg(nav, a, now);
            }
        }
    }

    fn tick_boarding(
        &mut self,
        nav: &mut dyn NavWorld,
        a: &LegAgent,
        leg: &NavLeg,
        now: Tick,
        out: &mut AgentIntents,
    ) {
        let LegTransition::Board {
            vehicle,
            seat,
            wait_s,
            ..
        } = leg.exit
        else {
            return;
        };
        out.locomotion.move_dir = Vec3::ZERO;
        out.locomotion.desired_speed = 0.0;
        if a.in_vehicle {
            self.seated = Some((vehicle, seat));
            self.stats.mounts += 1;
            self.next_leg(nav, a, now);
            return;
        }
        let waited = (now.0 - self.phase_since.0) as f32 / self.tuning.tick_hz.max(1) as f32;
        let must_wait = self
            .plan
            .as_ref()
            .and_then(|p| p.legs.get(self.leg + 1))
            .is_some_and(|l| l.role != Some(SeatRole::Driver));
        if !must_wait || waited >= wait_s.min(1.0) || wait_s <= 0.0 {
            out.seat_command = SeatCommand::Mount {
                vehicle_entity: vehicle,
                preferred_seat: seat,
            };
        }
    }

    fn tick_dismounting(
        &mut self,
        nav: &mut dyn NavWorld,
        a: &LegAgent,
        leg: &NavLeg,
        now: Tick,
        out: &mut AgentIntents,
    ) {
        out.locomotion.move_dir = Vec3::ZERO;
        out.locomotion.desired_speed = 0.0;
        if !a.in_vehicle {
            self.seated = None;
            self.stats.dismounts += 1;
            if std::mem::take(&mut self.abandon_ride) {
                if let Some(p) = self.plan.take() {
                    nav.release_plan(p.id, a.entity);
                }
                self.phase = LegPhase::Idle;
                self.phase_since = now;
                return;
            }
            self.next_leg(nav, a, now);
            return;
        }
        // A vehicle given up (it did not move) is left on foot, never by parachute.
        let jump = !self.abandon_ride && matches!(leg.exit, LegTransition::Parachute { .. });
        if leg.role == Some(SeatRole::Driver) {
            out.vehicle_controls.brake = 1.0;
        }
        let down = self.craft_down();
        let slow = plan_dist(a.vel, Vec3::ZERO) < 1.5 && down;
        if jump || slow || (leg.role != Some(SeatRole::Driver) && down) {
            out.seat_command = SeatCommand::Dismount;
            if jump {
                out.locomotion.deploy_chute = true;
                self.falling = true;
            }
        }
    }

    fn tick_riding(&mut self, a: &LegAgent, leg: &NavLeg, now: Tick, out: &mut AgentIntents) {
        out.locomotion.move_dir = Vec3::ZERO;
        out.locomotion.desired_speed = 0.0;
        self.ride_moved = self.ride_moved.max(plan_dist(a.pos, self.ride_board_pos));
        // An armed rider stays with a teammate's vehicle wherever it goes (round BOT-45b).
        if self.keep_seat && self.driver_aboard {
            self.stopped_since = None;
            return;
        }
        let still = a.vel.length() < 0.8;
        self.stopped_since = match (still, self.stopped_since) {
            (true, None) => Some(now),
            (true, s) => s,
            (false, _) => None,
        };
        let jump = matches!(leg.exit, LegTransition::Parachute { .. });
        let near_end = plan_dist(a.pos, leg.end) <= if jump { 40.0 } else { 25.0 };
        let landed_elsewhere = self.ride_moved > 30.0
            && self
                .stopped_since
                .is_some_and(|s| now.0 >= s.0 + 3 * u64::from(self.tuning.tick_hz));
        // Out of an aircraft only once it is down (or by parachute).
        let down = self.craft_down();
        if (near_end && (jump || (still && down))) || (landed_elsewhere && down) {
            self.phase = LegPhase::Dismounting;
            self.phase_since = now;
            out.seat_command = SeatCommand::Dismount;
            if jump {
                out.locomotion.deploy_chute = true;
                self.falling = true;
            }
        }
    }

    /// The craft the agent sits in this tick (round BOT-15), `None` on foot or when the host cannot read it.
    pub fn set_craft(&mut self, craft: Option<CraftState>) {
        self.craft = craft;
    }

    /// The craft last given.
    pub const fn craft(&self) -> Option<CraftState> {
        self.craft
    }

    /// The agent's primary contact for its pilot (from its own belief), if any.
    pub fn set_pilot_target(&mut self, target: Option<PilotTarget>) {
        self.pilot_target = target;
    }

    /// The seed and skill the agent's pilot hands are drawn from (taken by the next pilot made).
    pub fn set_pilot_hands(&mut self, seed: u64, skill: f32) {
        self.pilot_seed = seed;
        self.pilot_skill = skill;
    }

    /// What the agent's pilot did this tick (`None` unless it drives a helicopter, aeroplane or boat).
    pub const fn pilot_output(&self) -> Option<&PilotOutput> {
        self.pilot_out.as_ref()
    }

    /// The agent's pilot, while it drives a craft.
    pub const fn pilot(&self) -> Option<&Pilot> {
        self.pilot.as_ref()
    }

    /// The craft's height over the flight floor, when known.
    pub const fn craft_height(&self) -> Option<f32> {
        self.craft_height
    }

    fn pilot_waiting(&self) -> bool {
        self.pilot_out.is_some_and(|p| p.waiting)
    }

    /// Whether the agent's craft is down (on foot, a ground vehicle or a boat always is): its pilot says it touched
    /// down, else it is within 3 m of the flight floor and slow, else (no floor known) it is still.
    fn craft_down(&self) -> bool {
        let Some(c) = self.craft else {
            return true;
        };
        if !c.kind.flies() {
            return true;
        }
        if let Some(p) = self.pilot_out {
            return p.on_ground;
        }
        match self.craft_height {
            Some(h) => h < 3.0 && c.vel.length() < 2.0,
            None => c.vel.length() < 1.0,
        }
    }

    /// The pilot's task from the executor's state.
    fn pilot_task(&self, c: &CraftState, goal: Option<Vec3>) -> PilotTask {
        let leg = self
            .current_leg()
            .filter(|l| l.mode.in_vehicle() && l.role == Some(SeatRole::Driver));
        match (self.phase, leg) {
            (LegPhase::Moving | LegPhase::Idle, Some(l)) if !l.points.is_empty() => {
                let n = l.points.len();
                let i = self.wp.min(n - 1);
                PilotTask::Follow {
                    wp: l.points[i].pos,
                    next: l.points.get(i + 1).map(|w| w.pos),
                    end: l.end,
                    last: i + 1 >= n,
                    speed: self.leg_speed(l),
                }
            }
            (LegPhase::Dismounting, Some(l)) => match (c.kind, l.exit) {
                (_, LegTransition::Parachute { .. }) => PilotTask::Follow {
                    wp: l.end,
                    next: None,
                    end: l.end,
                    last: true,
                    speed: self.leg_speed(l),
                },
                (CraftKind::Boat, LegTransition::Dock { .. }) => PilotTask::Hold,
                (CraftKind::Boat, _) => PilotTask::Beach { at: l.end },
                (_, _) if self.abandon_ride => PilotTask::Land { at: c.pos },
                (_, _) => PilotTask::Land { at: l.end },
            },
            _ => {
                let around = self.seat_leg_end().or(goal).unwrap_or(c.pos);
                match c.kind {
                    CraftKind::Boat => PilotTask::Hold,
                    // An armed pilot, or one with a crew aboard (door gunners), stays up over the objective; a
                    // pilot alone puts down where it is and gets out.
                    CraftKind::Heli if self.keep_seat || c.crew > 1 => PilotTask::Loiter { around },
                    CraftKind::Heli => PilotTask::Land { at: c.pos },
                    CraftKind::Plane => PilotTask::Loiter { around },
                }
            }
        }
    }

    /// Where the last vehicle leg the agent drove ends (the current plan's), if any.
    fn seat_leg_end(&self) -> Option<Vec3> {
        self.plan.as_ref().and_then(|p| {
            p.legs
                .iter()
                .rev()
                .find(|l| l.mode.in_vehicle() && l.role == Some(SeatRole::Driver))
                .map(|l| l.end)
        })
    }

    /// The pilot's tick (round BOT-15): a seated driver of a helicopter, aeroplane or boat whose craft the host
    /// reported flies or steers it; its axes replace the leg's direction-only ones, and it may raise the gear,
    /// release a bomb or bail out.
    fn fly(
        &mut self,
        nav: &dyn NavWorld,
        a: &LegAgent,
        goal: Option<Vec3>,
        out: &mut AgentIntents,
    ) {
        let craft = match self.craft {
            Some(c) if a.in_vehicle && self.seated.is_some() => c,
            _ => {
                self.pilot = None;
                self.pilot_out = None;
                self.craft_height = None;
                return;
            }
        };
        self.craft_height = nav
            .air_floor(craft.pos.x, craft.pos.y)
            .filter(|f| f.is_finite())
            .map(|f| craft.pos.z - f);
        let vehicle_leg = self
            .current_leg()
            .filter(|l| l.mode.in_vehicle())
            .map(|l| (l.role, l.mode))
            .or_else(|| self.seat_leg());
        let driven = matches!(
            vehicle_leg,
            Some((
                Some(SeatRole::Driver),
                LegMode::Heli | LegMode::Plane | LegMode::Boat
            ))
        );
        if !driven {
            self.pilot = None;
            self.pilot_out = None;
            return;
        }
        let kind = craft.kind;
        if self.pilot.as_ref().is_none_or(|p| p.kind != kind) {
            self.pilot = Some(Pilot::new(kind, self.pilot_seed, self.pilot_skill));
        }
        let task = self.pilot_task(&craft, goal);
        let dt = 1.0 / self.tuning.tick_hz.max(1) as f32;
        let target = self.pilot_target;
        let keep = self.keep_seat;
        let Some(pilot) = self.pilot.as_mut() else {
            return;
        };
        let floor = |x: f32, y: f32| nav.air_floor(x, y);
        let po = pilot.tick(&craft, task, target, keep, &floor, dt);
        out.vehicle_controls = po.axes;
        out.locomotion.gear_up = po.gear_up;
        if po.release {
            self.release_ticks = 4;
        }
        if self.release_ticks > 0 {
            self.release_ticks -= 1;
            out.engagement.countermeasure = true;
        }
        if po.bail {
            out.seat_command = SeatCommand::Dismount;
            out.locomotion.deploy_chute = true;
            self.falling = true;
            self.abandon_ride = true;
            self.phase = LegPhase::Dismounting;
        }
        self.pilot_out = Some(po);
    }

    /// The agent landed from a fall (the host reports it on the ground): parachute legs end.
    pub fn landed(&mut self) {
        self.falling = false;
    }
}

/// Throttle / steer / pitch / roll / yaw / collective from a desired direction in the vehicle's frame
/// (the same mapping `TacticalAgentManager` uses for vehicle-domain agents).
pub fn vehicle_axes(axes: &mut VehicleControlAxes, dir: Vec3, yaw: f32, mode: LegMode) {
    let fwd = Vec3::new(yaw.det_cos(), yaw.det_sin(), 0.0);
    let right = Vec3::new(yaw.det_sin(), -yaw.det_cos(), 0.0);
    if dir.length_sq() <= 1e-6 {
        axes.brake = 1.0;
        return;
    }
    axes.throttle = dir.dot(fwd).clamp(-1.0, 1.0);
    axes.steer = dir.dot(right).clamp(-1.0, 1.0);
    axes.yaw_rate = axes.steer;
    if matches!(mode, LegMode::Heli | LegMode::Plane) {
        axes.collective = dir.z.clamp(-1.0, 1.0);
        axes.pitch = (dir.dot(fwd) * 0.5).clamp(-1.0, 1.0);
        axes.roll = (dir.dot(right) * 0.5).clamp(-1.0, 1.0);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use nemesis_nav::{BackendWorld, NoOverlay, WaypointFlags, WaypointGraph, WaypointId};

    fn world() -> BackendWorld<WaypointGraph> {
        let mut g = WaypointGraph::new();
        g.add_node(WaypointId(0), Vec3::new(0.0, 0.0, 0.0), WaypointFlags::NONE);
        g.add_node(
            WaypointId(1),
            Vec3::new(10.0, 0.0, 0.0),
            WaypointFlags::NONE,
        );
        g.connect_bidirectional(WaypointId(0), WaypointId(1), 1.0, WaypointFlags::NONE);
        BackendWorld::new(g)
    }

    #[test]
    fn walks_a_single_leg_to_the_goal() {
        let mut nav = world();
        let mut ex = LegExecutor::default();
        let mut a = LegAgent {
            agent: AgentId::new(0, 0),
            entity: EntityId::new(0, 0),
            faction: FactionId(1),
            pos: Vec3::new(0.0, 0.0, 0.0),
            vel: Vec3::ZERO,
            yaw: 0.0,
            in_vehicle: false,
            profile: NavAgentProfile::default(),
        };
        let goal = Vec3::new(10.0, 0.0, 0.0);
        let mut arrived = None;
        for t in 1..200u64 {
            let mut out = AgentIntents::default();
            let s = ex.tick(&mut nav, &a, Some(goal), Tick(t), &NoOverlay, &mut out);
            if s == LegStatus::Arrived {
                arrived = Some(t);
                break;
            }
            let step = out
                .locomotion
                .move_dir
                .normalize_or_zero()
                .scale(out.locomotion.desired_speed / 30.0);
            a.pos = a.pos + step;
        }
        assert!(arrived.is_some_and(|t| t < 80), "arrived at {arrived:?}");
        assert_eq!(ex.stats.plans, 1);
        assert!(a.pos.distance(goal) < 1.0);
    }

    #[test]
    fn a_blocked_walker_steps_aside_and_jumps_after_a_stuck_replan() {
        // Something the plan does not know stops the agent at x = 5: after the stuck replan it side-steps across
        // its way (and jumps) instead of pushing on into the obstacle.
        let mut nav = world();
        let mut ex = LegExecutor::default();
        let mut a = LegAgent {
            agent: AgentId::new(0, 0),
            entity: EntityId::new(0, 0),
            faction: FactionId(1),
            pos: Vec3::new(0.0, 0.0, 0.0),
            vel: Vec3::ZERO,
            yaw: 0.0,
            in_vehicle: false,
            profile: NavAgentProfile::default(),
        };
        let goal = Vec3::new(10.0, 0.0, 0.0);
        let (mut sidestep, mut jumped) = (false, false);
        for t in 1..300u64 {
            let mut out = AgentIntents::default();
            let _ = ex.tick(&mut nav, &a, Some(goal), Tick(t), &NoOverlay, &mut out);
            let d = out.locomotion.move_dir;
            sidestep |= d.y.abs() > 0.5;
            jumped |= out.locomotion.jump;
            let step = d
                .normalize_or_zero()
                .scale(out.locomotion.desired_speed / 30.0);
            a.pos = a.pos + step;
            a.pos.x = a.pos.x.min(5.0);
        }
        assert!(ex.stats.replans_stuck >= 1, "{:?}", ex.stats);
        assert!(sidestep && jumped, "side-step {sidestep}, jump {jumped}");
    }

    use nemesis_nav::LegWaypoint;
    use nemesis_proto::LocomotionDomain;

    /// One foot leg from the start to (10, 0) through a breach at (5, 0) (ROADMAP 11.2).
    #[derive(Debug, Default)]
    struct BreachWorld {
        plans: u32,
        /// Plans answered `WorkLimit` first (a backend spreading its search over ticks).
        defer: u32,
        /// Round BOT-PERF-2: a multimodal world (its plan check decides world-change replans), its version, whether
        /// its plan check passes, and the plans released.
        multimodal: bool,
        version: u64,
        check_fails: bool,
        released: Vec<u32>,
    }

    impl NavWorld for BreachWorld {
        fn is_traversable(&self, _p: Vec3, _d: LocomotionDomain) -> bool {
            true
        }
        fn find_path(
            &self,
            _s: Vec3,
            _g: Vec3,
            _d: LocomotionDomain,
            _c: &dyn CostOverlay,
        ) -> Option<nemesis_nav::NavPath> {
            None
        }
        fn plan(
            &mut self,
            req: &NavPlanRequest,
            _cost: &dyn CostOverlay,
        ) -> Result<NavPlan, PlanError> {
            if self.defer > 0 {
                self.defer -= 1;
                return Err(PlanError::WorkLimit);
            }
            self.plans += 1;
            let NavStart::Foot(start) = req.start else {
                return Err(PlanError::Unsupported);
            };
            let mut breach = LegWaypoint::at(Vec3::new(5.0, 0.0, 0.0));
            breach.action = WaypointAction::Breach { part: 7 };
            let mid = if self.multimodal {
                LegWaypoint::at(Vec3::new(5.0, 0.0, 0.0))
            } else {
                breach
            };
            Ok(NavPlan {
                id: nemesis_nav::PlanId(self.plans),
                legs: vec![NavLeg {
                    mode: LegMode::Foot,
                    vehicle: None,
                    seat: None,
                    role: None,
                    start,
                    end: req.goal,
                    points: vec![LegWaypoint::at(start), mid, LegWaypoint::at(req.goal)],
                    refined: true,
                    enter: LegTransition::None,
                    exit: LegTransition::None,
                    t_start_s: 0.0,
                    eta_s: 0.0,
                    danger: 0.0,
                    end_yaw: None,
                }],
                eta_s: 0.0,
                cost: 0.0,
                danger: 0.0,
                made_at: req.now,
            })
        }
        fn capabilities(&self) -> nemesis_nav::NavCaps {
            nemesis_nav::NavCaps {
                multimodal: self.multimodal,
                ..nemesis_nav::NavCaps::default()
            }
        }
        fn version(&self) -> u64 {
            self.version
        }
        fn check_plan(
            &self,
            _plan: nemesis_nav::PlanId,
            _entity: EntityId,
            _now: Tick,
        ) -> Result<(), nemesis_nav::ReplanReason> {
            if self.check_fails {
                Err(nemesis_nav::ReplanReason::WorldChanged)
            } else {
                Ok(())
            }
        }
        fn release_plan(&mut self, plan: nemesis_nav::PlanId, _entity: EntityId) {
            self.released.push(plan.0);
        }
    }

    fn walker() -> LegAgent {
        LegAgent {
            agent: AgentId::new(0, 0),
            entity: EntityId::new(0, 0),
            faction: FactionId(1),
            pos: Vec3::new(0.0, 0.0, 0.0),
            vel: Vec3::ZERO,
            yaw: 0.0,
            in_vehicle: false,
            profile: NavAgentProfile::default(),
        }
    }

    #[test]
    fn a_world_change_replans_only_plans_its_check_finds_touched() {
        // Round BOT-PERF-2 (review BP1 T1): with a multimodal world a version change replans a plan only when the
        // world's plan check fails; any other world replans on every change, as before round BOT-PERF-1.
        let goal = Vec3::new(10.0, 0.0, 0.0);
        for (multimodal, check_fails, replans) in
            [(true, false, 0), (true, true, 1), (false, false, 1)]
        {
            let mut nav = BreachWorld {
                multimodal,
                ..BreachWorld::default()
            };
            let mut ex = LegExecutor::default();
            let a = walker();
            let mut out = AgentIntents::default();
            let _ = ex.tick(&mut nav, &a, Some(goal), Tick(1), &NoOverlay, &mut out);
            nav.version = 1;
            nav.check_fails = check_fails;
            let mut out = AgentIntents::default();
            let _ = ex.tick(&mut nav, &a, Some(goal), Tick(2), &NoOverlay, &mut out);
            assert_eq!(
                (ex.stats.replans_world, nav.plans),
                (replans, 1 + replans),
                "multimodal {multimodal}, check fails {check_fails}: {:?}",
                ex.stats
            );
            // a kept plan takes the new version: no second check the next tick
            nav.check_fails = true;
            let mut out = AgentIntents::default();
            let _ = ex.tick(&mut nav, &a, Some(goal), Tick(3), &NoOverlay, &mut out);
            assert_eq!(ex.stats.replans_world, replans);
        }
    }

    #[test]
    fn a_deferred_replan_keeps_following_the_plan_it_replaces() {
        // Round BOT-PERF-2 (review BP1 S5): the goal moves, the backend defers the new plan two ticks; meanwhile
        // the agent keeps walking its current plan (still valid), which is released only once the new one comes.
        let mut nav = BreachWorld {
            multimodal: true,
            ..BreachWorld::default()
        };
        let mut ex = LegExecutor::default();
        let a = walker();
        let mut out = AgentIntents::default();
        let _ = ex.tick(
            &mut nav,
            &a,
            Some(Vec3::new(10.0, 0.0, 0.0)),
            Tick(1),
            &NoOverlay,
            &mut out,
        );
        assert_eq!(nav.plans, 1);
        nav.defer = 2;
        let far = Vec3::new(40.0, 0.0, 0.0);
        let t0 = 1 + u64::from(LegTuning::default().check_every);
        for t in t0..t0 + 2 {
            let mut out = AgentIntents::default();
            let st = ex.tick(&mut nav, &a, Some(far), Tick(t), &NoOverlay, &mut out);
            assert_eq!(st, LegStatus::Running, "tick {t}");
            assert!(
                out.locomotion.desired_speed > 0.0,
                "tick {t}: the agent stood still"
            );
            assert_eq!(ex.plan().map(|p| p.id.0), Some(1));
            assert!(nav.released.is_empty());
        }
        let mut out = AgentIntents::default();
        let _ = ex.tick(&mut nav, &a, Some(far), Tick(t0 + 2), &NoOverlay, &mut out);
        assert_eq!(
            (nav.plans, ex.stats.deferred, ex.stats.failures),
            (2, 2, 0),
            "{:?}",
            ex.stats
        );
        assert_eq!(ex.plan().map(|p| p.id.0), Some(2));
        assert_eq!(nav.released, vec![1]);
        // a deferred replan of a plan no longer valid stops the agent and drops the plan
        nav.defer = 1;
        nav.check_fails = true;
        nav.version = 1;
        let mut out = AgentIntents::default();
        let _ = ex.tick(&mut nav, &a, Some(far), Tick(t0 + 3), &NoOverlay, &mut out);
        assert!(ex.plan().is_none());
        assert_eq!(nav.released, vec![1, 2]);
    }

    #[test]
    fn a_deferred_plan_is_asked_again_next_tick_and_is_no_failure() {
        // Round BOT-PERF-1: a backend whose search budget ran out answers WorkLimit; the executor asks again the
        // next tick (not after plan_retry_ticks) and counts no failure.
        let mut nav = BreachWorld {
            defer: 3,
            ..BreachWorld::default()
        };
        let mut ex = LegExecutor::default();
        let a = LegAgent {
            agent: AgentId::new(0, 0),
            entity: EntityId::new(0, 0),
            faction: FactionId(1),
            pos: Vec3::new(0.0, 0.0, 0.0),
            vel: Vec3::ZERO,
            yaw: 0.0,
            in_vehicle: false,
            profile: NavAgentProfile::default(),
        };
        let goal = Vec3::new(10.0, 0.0, 0.0);
        for t in 1..=4u64 {
            let mut out = AgentIntents::default();
            let _ = ex.tick(&mut nav, &a, Some(goal), Tick(t), &NoOverlay, &mut out);
        }
        assert_eq!(
            (nav.plans, ex.stats.deferred, ex.stats.failures),
            (1, 3, 0),
            "{:?}",
            ex.stats
        );
        assert!(ex.plan().is_some());
    }

    #[test]
    fn the_stuck_ladder_melees_at_a_breach_then_side_steps_then_blocks() {
        // A barrier the plan routes through (a breach not yet open) stops the agent at x = 4.5: stage 1 swings at
        // it, stage 2 side-steps with a jump, stage 3 asks for a runtime block ahead and replans (ROADMAP 11.2).
        let mut nav = BreachWorld::default();
        let mut ex = LegExecutor::default();
        let mut a = LegAgent {
            agent: AgentId::new(0, 0),
            entity: EntityId::new(0, 0),
            faction: FactionId(1),
            pos: Vec3::new(0.0, 0.0, 0.0),
            vel: Vec3::ZERO,
            yaw: 0.0,
            in_vehicle: false,
            profile: NavAgentProfile::default(),
        };
        let goal = Vec3::new(10.0, 0.0, 0.0);
        let (mut melee_at, mut side_at, mut block) = (None, None, None);
        for t in 1..600u64 {
            let mut out = AgentIntents::default();
            let _ = ex.tick(&mut nav, &a, Some(goal), Tick(t), &NoOverlay, &mut out);
            if out.engagement.melee && melee_at.is_none() {
                melee_at = Some(t);
            }
            if out.locomotion.move_dir.y.abs() > 0.5 && side_at.is_none() {
                side_at = Some(t);
            }
            if let Some(b) = ex.take_block_request() {
                block.get_or_insert((t, b));
            }
            let step = out
                .locomotion
                .move_dir
                .normalize_or_zero()
                .scale(out.locomotion.desired_speed / 30.0);
            a.pos = a.pos + step;
            a.pos.x = a.pos.x.min(4.5);
            a.pos.y = a.pos.y.clamp(-0.5, 0.5);
        }
        let (Some(m), Some(sd), Some((tb, (centre, r)))) = (melee_at, side_at, block) else {
            panic!(
                "ladder incomplete: melee {melee_at:?} side {side_at:?} block {block:?} {:?}",
                ex.stats
            );
        };
        assert!(
            m < sd && sd < tb,
            "order: melee {m}, side-step {sd}, block {tb}"
        );
        assert!(
            ex.stats.stuck_melee >= 1
                && ex.stats.stuck_sidesteps >= 1
                && ex.stats.stuck_blocks >= 1
        );
        assert!(
            (centre.x - 6.5).abs() < 0.6 && r >= 1.0,
            "block at {centre:?} r {r}"
        );
        // The block's replan follows on the next tick.
        assert!(ex.stats.plans >= 4, "{:?}", ex.stats);
    }

    #[test]
    fn a_stuck_spot_elsewhere_starts_the_ladder_over() {
        let mut ex = LegExecutor::default();
        let a = |x: f32| LegAgent {
            agent: AgentId::new(0, 0),
            entity: EntityId::new(0, 0),
            faction: FactionId(1),
            pos: Vec3::new(x, 0.0, 0.0),
            vel: Vec3::ZERO,
            yaw: 0.0,
            in_vehicle: false,
            profile: NavAgentProfile::default(),
        };
        ex.last_dir = Vec3::new(1.0, 0.0, 0.0);
        ex.climb_stuck_ladder(&a(0.0), Tick(100));
        assert_eq!(ex.stuck_stage, 2, "no breach: straight to the side-step");
        ex.climb_stuck_ladder(&a(0.5), Tick(200));
        assert_eq!(ex.stuck_stage, 0, "stage 3 ran and reset");
        assert!(ex.take_block_request().is_some());
        ex.climb_stuck_ladder(&a(0.5), Tick(300));
        ex.climb_stuck_ladder(&a(30.0), Tick(320));
        assert_eq!(ex.stuck_stage, 2, "a new spot starts over");
        ex.climb_stuck_ladder(&a(30.0), Tick(320 + 451));
        assert_eq!(ex.stuck_stage, 2, "too late: starts over");
        assert!(ex.take_block_request().is_none());
    }

    /// Plans through a jeep at (5, 0) when vehicles are allowed, else on foot; never seats anyone.
    #[derive(Debug, Default)]
    struct JeepWorld {
        foot_only_plans: u32,
        /// Plans board the jeep's passenger seat (1) instead of the driver's.
        passenger: bool,
        /// The vehicle legs' mode (`None`: ground); a flying world has a flat air floor at 0 (round BOT-15).
        craft: Option<LegMode>,
    }

    impl NavWorld for JeepWorld {
        fn is_traversable(&self, _p: Vec3, _d: nemesis_proto::LocomotionDomain) -> bool {
            true
        }
        fn air_floor(&self, _x: f32, _y: f32) -> Option<f32> {
            self.craft.map(|_| 0.0)
        }
        fn find_path(
            &self,
            _s: Vec3,
            _g: Vec3,
            _d: nemesis_proto::LocomotionDomain,
            _c: &dyn CostOverlay,
        ) -> Option<nemesis_nav::NavPath> {
            None
        }
        fn plan(
            &mut self,
            req: &NavPlanRequest,
            _c: &dyn CostOverlay,
        ) -> Result<NavPlan, PlanError> {
            let (seat, role) = if self.passenger {
                (1, SeatRole::Passenger)
            } else {
                (0, SeatRole::Driver)
            };
            let start = match req.start {
                NavStart::Foot(p) => p,
                // seated: on to the goal in the jeep (a replan in the seat)
                NavStart::InVehicle { pos, .. } => {
                    return Ok(NavPlan {
                        id: nemesis_nav::PlanId(2),
                        legs: vec![NavLeg {
                            mode: self.craft.unwrap_or(LegMode::Ground),
                            vehicle: Some(EntityId::new(7, 0)),
                            seat: Some(seat),
                            role: Some(role),
                            start: pos,
                            end: req.goal,
                            points: vec![
                                nemesis_nav::LegWaypoint::at(pos),
                                nemesis_nav::LegWaypoint::at(req.goal),
                            ],
                            refined: true,
                            enter: LegTransition::None,
                            exit: LegTransition::Dismount {
                                vehicle: EntityId::new(7, 0),
                                seat,
                            },
                            t_start_s: 0.0,
                            eta_s: 1.0,
                            danger: 0.0,
                            end_yaw: None,
                        }],
                        eta_s: 1.0,
                        cost: 1.0,
                        danger: 0.0,
                        made_at: req.now,
                    });
                }
                _ => return Err(PlanError::Unsupported),
            };
            let leg = |mode, end: Vec3, enter, exit| NavLeg {
                mode,
                vehicle: None,
                seat: None,
                role: None,
                start,
                end,
                points: vec![
                    nemesis_nav::LegWaypoint::at(start),
                    nemesis_nav::LegWaypoint::at(end),
                ],
                refined: true,
                enter,
                exit,
                t_start_s: 0.0,
                eta_s: 1.0,
                danger: 0.0,
                end_yaw: None,
            };
            let legs = if req.vehicles.as_ref().is_some_and(Vec::is_empty) {
                self.foot_only_plans += 1;
                vec![leg(
                    LegMode::Foot,
                    req.goal,
                    LegTransition::None,
                    LegTransition::None,
                )]
            } else {
                let board = LegTransition::Board {
                    vehicle: EntityId::new(7, 0),
                    seat,
                    role,
                    wait_s: 0.0,
                };
                vec![
                    leg(
                        LegMode::Foot,
                        Vec3::new(5.0, 0.0, 0.0),
                        LegTransition::None,
                        board,
                    ),
                    NavLeg {
                        seat: Some(seat),
                        role: Some(role),
                        ..leg(
                            self.craft.unwrap_or(LegMode::Ground),
                            req.goal,
                            board,
                            LegTransition::None,
                        )
                    },
                ]
            };
            Ok(NavPlan {
                id: nemesis_nav::PlanId(1),
                legs,
                eta_s: 1.0,
                cost: 1.0,
                danger: 0.0,
                made_at: req.now,
            })
        }
    }

    /// Round BOT-MODES-2 (live-train-2 MP_004: 416 s parked): an agent the host reports seated while its plan is on
    /// foot (a seat taken outside the plan, a vehicle with no locomotion domain) gets out once the vehicle has
    /// stood for the stall time, and keeps asking until it is out; with a gun of its own, or a teammate at the
    /// wheel, it stays; a vehicle that moves keeps it aboard.
    #[test]
    fn a_seat_the_plan_does_not_use_is_left_once_the_vehicle_stands() {
        for (armed, moving, driver) in [
            (false, false, false),
            (true, false, false),
            (false, true, false),
            (false, false, true),
        ] {
            let mut nav = JeepWorld::default();
            let mut ex = LegExecutor::default();
            let mut a = LegAgent {
                agent: AgentId::new(0, 0),
                entity: EntityId::new(0, 0),
                faction: FactionId(1),
                pos: Vec3::ZERO,
                vel: Vec3::ZERO,
                yaw: 0.0,
                in_vehicle: true,
                profile: NavAgentProfile::default(),
            };
            let goal = Vec3::new(400.0, 0.0, 0.0);
            let stall = u64::from(ex.tuning.ride_stall_ticks);
            let mut asks = Vec::new();
            for t in 1..(stall * 3) {
                ex.set_seat_context(armed, driver);
                if moving {
                    a.pos = Vec3::new(t as f32 * 0.5, 0.0, 0.0);
                }
                let mut out = AgentIntents::default();
                let _ = ex.tick(&mut nav, &a, Some(goal), Tick(t), &NoOverlay, &mut out);
                if out.seat_command == SeatCommand::Dismount {
                    asks.push(t);
                }
                // The host gets the agent out a few ticks after the first ask.
                if asks.first().is_some_and(|&f| t >= f + 5) {
                    a.in_vehicle = false;
                }
            }
            if moving {
                // Driven on, it boards by the plan and its seat is the plan's (the ride's own rules apply).
                assert_eq!(ex.stats.off_plan_seats, 0, "{:?}", ex.stats);
            } else if armed || driver {
                assert!(
                    asks.is_empty(),
                    "armed {armed} moving {moving} driver {driver}: {asks:?} {:?}",
                    ex.stats
                );
                assert_eq!(ex.stats.off_plan_seats, 0);
            } else {
                let first = asks[0];
                assert!(
                    first > stall && first <= stall + 2,
                    "got out at {first}: {:?}",
                    ex.stats
                );
                assert!(asks.len() >= 5, "asked again until out: {asks:?}");
                assert_eq!(ex.stats.off_plan_seats, 1, "{:?}", ex.stats);
                assert!(!a.in_vehicle);
            }
        }
    }

    #[test]
    fn a_mount_the_host_never_seats_times_out_to_a_plan_on_foot() {
        // The host does not seat the agent (BOT-MOVE1 live: bots stood at their vehicles for the whole session):
        // after the seat timeout the agent plans on foot and walks on.
        let mut nav = JeepWorld::default();
        let mut ex = LegExecutor::default();
        let mut a = LegAgent {
            agent: AgentId::new(0, 0),
            entity: EntityId::new(0, 0),
            faction: FactionId(1),
            pos: Vec3::ZERO,
            vel: Vec3::ZERO,
            yaw: 0.0,
            in_vehicle: false,
            profile: NavAgentProfile::default(),
        };
        let goal = Vec3::new(40.0, 0.0, 0.0);
        let mut mounted_asks = 0;
        for t in 1..600u64 {
            let mut out = AgentIntents::default();
            let _ = ex.tick(&mut nav, &a, Some(goal), Tick(t), &NoOverlay, &mut out);
            if matches!(out.seat_command, SeatCommand::Mount { .. }) {
                mounted_asks += 1;
            }
            let step = out
                .locomotion
                .move_dir
                .normalize_or_zero()
                .scale(out.locomotion.desired_speed / 30.0);
            a.pos = a.pos + step;
        }
        assert!(mounted_asks > 0, "never asked to mount");
        assert_eq!(ex.stats.board_timeouts, 1, "{:?}", ex.stats);
        assert!(nav.foot_only_plans >= 1, "{:?}", ex.stats);
        assert!(a.pos.x > 20.0, "stood at the jeep: {:?}", a.pos);
    }

    #[test]
    fn a_passenger_in_a_vehicle_nobody_drives_gets_out_and_walks() {
        // BOT-38 live (MP_005): bots took passenger seats of vehicles nobody drove and sat there all match. The
        // host seats the agent at once; the vehicle never moves: after the stall time it gets out and walks. A rider
        // still where it got in first waits for its driver (round BOT-45b: `rider_wait_ticks`, 45 s).
        stalled_vehicle_is_left(true);
    }

    #[test]
    fn a_driver_whose_vehicle_does_not_move_gets_out_and_walks() {
        // BOT-38 live (MP_005): a driver stuck on something replanned in its seat over a hundred times.
        stalled_vehicle_is_left(false);
    }

    fn stalled_vehicle_is_left(passenger: bool) {
        let mut nav = JeepWorld {
            passenger,
            ..JeepWorld::default()
        };
        let mut ex = LegExecutor::default();
        let mut a = LegAgent {
            agent: AgentId::new(0, 0),
            entity: EntityId::new(0, 0),
            faction: FactionId(1),
            pos: Vec3::ZERO,
            vel: Vec3::ZERO,
            yaw: 0.0,
            in_vehicle: false,
            profile: NavAgentProfile::default(),
        };
        let goal = Vec3::new(40.0, 0.0, 0.0);
        let (mut seated_at, mut out_at) = (None, None);
        for t in 1..2400u64 {
            let mut out = AgentIntents::default();
            let _ = ex.tick(&mut nav, &a, Some(goal), Tick(t), &NoOverlay, &mut out);
            match out.seat_command {
                SeatCommand::Mount { .. } if !a.in_vehicle && out_at.is_none() => {
                    a.in_vehicle = true;
                    seated_at = Some(t);
                }
                SeatCommand::Dismount if a.in_vehicle => {
                    a.in_vehicle = false;
                    out_at = Some(t);
                }
                _ => {}
            }
            if !a.in_vehicle {
                let step = out
                    .locomotion
                    .move_dir
                    .normalize_or_zero()
                    .scale(out.locomotion.desired_speed / 30.0);
                a.pos = a.pos + step;
            }
        }
        let (Some(seated), Some(out)) = (seated_at, out_at) else {
            panic!("seated at {seated_at:?}, out at {out_at:?}");
        };
        let waited = out - seated;
        let window = u64::from(if passenger {
            ex.tuning.rider_wait_ticks
        } else {
            ex.tuning.ride_stall_ticks
        });
        assert!(
            (window..window + 30).contains(&waited),
            "waited {waited} ticks"
        );
        assert_eq!(ex.stats.ride_stalls, 1, "{:?}", ex.stats);
        assert!(nav.foot_only_plans >= 1, "{:?}", ex.stats);
        assert!(a.pos.x > 30.0, "still at the jeep: {:?}", a.pos);
    }

    /// Round BOT-45b: a driver whose seat has a gun stops at the end of its vehicle leg and keeps the seat; without
    /// a gun it gets out there as before.
    #[test]
    fn an_armed_driver_keeps_its_seat_at_the_stop() {
        for armed in [true, false] {
            let mut nav = JeepWorld::default();
            let mut ex = LegExecutor::default();
            let mut a = LegAgent {
                agent: AgentId::new(0, 0),
                entity: EntityId::new(0, 0),
                faction: FactionId(1),
                pos: Vec3::ZERO,
                vel: Vec3::ZERO,
                yaw: 0.0,
                in_vehicle: false,
                profile: NavAgentProfile::default(),
            };
            let mut goal = Vec3::new(40.0, 0.0, 0.0);
            let (mut dismounted, mut held_at_goal) = (false, false);
            for t in 1..1500u64 {
                if t == 500 {
                    // A new goal: replanned in the seat, the leg ends in getting out.
                    goal = Vec3::new(40.0, 30.0, 0.0);
                }
                ex.set_seat_context(armed && a.in_vehicle, false);
                let mut out = AgentIntents::default();
                let st = ex.tick(&mut nav, &a, Some(goal), Tick(t), &NoOverlay, &mut out);
                match out.seat_command {
                    SeatCommand::Mount { .. } if !a.in_vehicle => a.in_vehicle = true,
                    SeatCommand::Dismount if a.in_vehicle => {
                        a.in_vehicle = false;
                        dismounted = true;
                    }
                    _ => {}
                }
                let step = out
                    .locomotion
                    .move_dir
                    .normalize_or_zero()
                    .scale(out.locomotion.desired_speed.min(8.0) / 30.0);
                a.pos = a.pos + step;
                if t > 500
                    && st == LegStatus::Arrived
                    && a.in_vehicle
                    && plan_dist(a.pos, goal) < 4.0
                {
                    held_at_goal = true;
                }
            }
            if armed {
                assert!(
                    !dismounted && held_at_goal,
                    "armed: {:?} at {:?}",
                    ex.stats,
                    a.pos
                );
                assert!(ex.driving());
            } else {
                assert!(dismounted, "unarmed: {:?}", ex.stats);
            }
        }
    }

    /// Round BOT-15: a bot that boards a helicopter's pilot seat flies the leg through the pilot (the craft model
    /// stands in for the game), lands near the goal and only then gets out; it never touches the floor in flight.
    #[test]
    fn a_heli_driver_flies_the_leg_lands_and_gets_out() {
        use crate::flight_sim::HeliSim;
        let mut nav = JeepWorld {
            craft: Some(LegMode::Heli),
            ..JeepWorld::default()
        };
        let mut ex = LegExecutor::default();
        ex.set_pilot_hands(11, 0.5);
        let mut a = LegAgent {
            agent: AgentId::new(0, 0),
            entity: EntityId::new(0, 0),
            faction: FactionId(1),
            pos: Vec3::ZERO,
            vel: Vec3::ZERO,
            yaw: 0.0,
            in_vehicle: false,
            profile: NavAgentProfile::default(),
        };
        let goal = Vec3::new(400.0, 0.0, 0.0);
        let mut sim: Option<HeliSim> = None;
        let (mut top, mut out_at) = (0.0f32, None);
        for t in 1..9000u64 {
            ex.set_craft(sim.as_ref().filter(|_| a.in_vehicle).map(HeliSim::state));
            let mut out = AgentIntents::default();
            let _ = ex.tick(&mut nav, &a, Some(goal), Tick(t), &NoOverlay, &mut out);
            match out.seat_command {
                SeatCommand::Mount { .. } if !a.in_vehicle && out_at.is_none() => {
                    a.in_vehicle = true;
                    sim = Some(HeliSim::new(a.pos, 0.0));
                }
                SeatCommand::Dismount if a.in_vehicle => {
                    a.in_vehicle = false;
                    out_at = Some(a.pos);
                    break;
                }
                _ => {}
            }
            if let (true, Some(h)) = (a.in_vehicle, sim.as_mut()) {
                h.step(&out.vehicle_controls, 1.0 / 30.0);
                assert!(!h.crashed, "crashed at {:?} (t {t})", h.st.pos);
                a.pos = h.st.pos;
                a.yaw = h.st.yaw;
                top = top.max(h.st.pos.z);
            } else {
                let step = out
                    .locomotion
                    .move_dir
                    .normalize_or_zero()
                    .scale(out.locomotion.desired_speed.min(8.0) / 30.0);
                a.pos = a.pos + step;
            }
        }
        let at = out_at.unwrap_or_else(|| panic!("never got out; at {:?}, {:?}", a.pos, ex.stats));
        assert!(top > 20.0, "never climbed: top {top}");
        assert!(at.z < 1.0, "got out in the air at {at:?}");
        let flat = Vec3::new(at.x - goal.x, at.y - goal.y, 0.0).length();
        assert!(flat < 60.0, "landed {flat} m from the goal at {at:?}");
    }

    /// Round BOT-MODES (BOT-45b live): a seated driver whose decision drops its goal (a lost contact) still counts as
    /// the driver, so overwatch can move it; armed it keeps the seat and brakes, unarmed it gets out after the stall
    /// time instead of sitting parked for good.
    #[test]
    fn a_seated_driver_without_a_goal_is_still_the_driver_and_unarmed_gets_out() {
        for armed in [true, false] {
            let mut nav = JeepWorld::default();
            let mut ex = LegExecutor::default();
            let mut a = LegAgent {
                agent: AgentId::new(0, 0),
                entity: EntityId::new(0, 0),
                faction: FactionId(1),
                pos: Vec3::ZERO,
                vel: Vec3::ZERO,
                yaw: 0.0,
                in_vehicle: false,
                profile: NavAgentProfile::default(),
            };
            let goal = Vec3::new(40.0, 0.0, 0.0);
            let (mut seated_at, mut out_at, mut dropped_at) = (None, None, None);
            let mut driver_while_dropped = true;
            for t in 1..2400u64 {
                ex.set_seat_context(armed && a.in_vehicle, false);
                // The goal goes away a second after the agent is seated.
                let g = match seated_at {
                    Some(s) if t > s + 30 => {
                        dropped_at.get_or_insert(t);
                        None
                    }
                    _ => Some(goal),
                };
                let mut out = AgentIntents::default();
                let _ = ex.tick(&mut nav, &a, g, Tick(t), &NoOverlay, &mut out);
                match out.seat_command {
                    SeatCommand::Mount { .. } if !a.in_vehicle && out_at.is_none() => {
                        a.in_vehicle = true;
                        seated_at = Some(t);
                    }
                    SeatCommand::Dismount if a.in_vehicle => {
                        a.in_vehicle = false;
                        out_at = Some(t);
                    }
                    _ => {}
                }
                if !a.in_vehicle {
                    let step = out
                        .locomotion
                        .move_dir
                        .normalize_or_zero()
                        .scale(out.locomotion.desired_speed / 30.0);
                    a.pos = a.pos + step;
                }
                if g.is_none() && a.in_vehicle {
                    driver_while_dropped &= ex.seated_driver();
                    assert!(out.vehicle_controls.brake > 0.5, "a parked driver brakes");
                }
            }
            let Some(dropped) = dropped_at else {
                panic!("the goal was never dropped: {:?}", ex.stats);
            };
            assert!(driver_while_dropped, "armed {armed}: {:?}", ex.stats);
            if armed {
                assert_eq!(out_at, None, "armed driver kept its seat: {:?}", ex.stats);
            } else {
                let Some(out) = out_at else {
                    panic!("the unarmed driver stayed: {:?}", ex.stats);
                };
                let window = u64::from(ex.tuning.ride_stall_ticks);
                assert!(
                    (window..window + 30).contains(&(out - dropped)),
                    "out {} ticks after the goal went",
                    out - dropped
                );
            }
        }
    }

    /// Round BOT-45b: an armed rider stays with a teammate's vehicle while it stands (no stall, no getting out at
    /// its stop); with nobody driving it waits for the driver (`rider_wait_ticks`) and then leaves.
    #[test]
    fn an_armed_rider_stays_while_a_teammate_drives() {
        for aboard in [true, false] {
            let mut nav = JeepWorld {
                passenger: true,
                ..JeepWorld::default()
            };
            let mut ex = LegExecutor::default();
            let mut a = LegAgent {
                agent: AgentId::new(0, 0),
                entity: EntityId::new(0, 0),
                faction: FactionId(1),
                pos: Vec3::ZERO,
                vel: Vec3::ZERO,
                yaw: 0.0,
                in_vehicle: false,
                profile: NavAgentProfile::default(),
            };
            let goal = Vec3::new(40.0, 0.0, 0.0);
            let mut left = false;
            for t in 1..2400u64 {
                ex.set_seat_context(a.in_vehicle, aboard && a.in_vehicle);
                let mut out = AgentIntents::default();
                let _ = ex.tick(&mut nav, &a, Some(goal), Tick(t), &NoOverlay, &mut out);
                match out.seat_command {
                    SeatCommand::Mount { .. } if !a.in_vehicle && !left => a.in_vehicle = true,
                    SeatCommand::Dismount if a.in_vehicle => {
                        a.in_vehicle = false;
                        left = true;
                    }
                    _ => {}
                }
                if !a.in_vehicle {
                    let step = out
                        .locomotion
                        .move_dir
                        .normalize_or_zero()
                        .scale(out.locomotion.desired_speed / 30.0);
                    a.pos = a.pos + step;
                }
            }
            assert_eq!(left, !aboard, "driver aboard {aboard}: {:?}", ex.stats);
        }
    }

    /// Round BOT-45: a crew that has stopped to fight stays aboard.
    #[test]
    fn a_fighting_crew_is_not_stalled() {
        let mut nav = JeepWorld::default();
        let mut ex = LegExecutor::default();
        let mut a = LegAgent {
            agent: AgentId::new(0, 0),
            entity: EntityId::new(0, 0),
            faction: FactionId(1),
            pos: Vec3::ZERO,
            vel: Vec3::ZERO,
            yaw: 0.0,
            in_vehicle: false,
            profile: NavAgentProfile::default(),
        };
        let goal = Vec3::new(40.0, 0.0, 0.0);
        let mut left = false;
        for t in 1..1500u64 {
            let mut out = AgentIntents::default();
            if a.in_vehicle {
                ex.hold_for_fight();
            }
            let _ = ex.tick(&mut nav, &a, Some(goal), Tick(t), &NoOverlay, &mut out);
            match out.seat_command {
                SeatCommand::Mount { .. } if !a.in_vehicle => a.in_vehicle = true,
                SeatCommand::Dismount if a.in_vehicle => left = true,
                _ => {}
            }
            if !a.in_vehicle {
                let step = out
                    .locomotion
                    .move_dir
                    .normalize_or_zero()
                    .scale(out.locomotion.desired_speed / 30.0);
                a.pos = a.pos + step;
            }
        }
        assert!(a.in_vehicle && !left, "{:?}", ex.stats);
        assert_eq!(ex.stats.ride_stalls, 0, "{:?}", ex.stats);
    }
}
