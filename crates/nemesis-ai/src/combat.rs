//! Tactical combat reasoning, spatial cover sampling, and `TacticalAgentManager`.

use nemesis_proto::fmath::DetMath;
use std::collections::BTreeMap;

use nemesis_core::{AgentController, AgentRecord, DeterministicRng, SpatialProxy, WorldView};
use nemesis_nav::{
    AreaBlocks, BLOCKED_COST, CostOverlay, LegMode, LegTransition, NavAgentProfile, NavBackend,
    NavEvent, NavGrid2D, NavLeg, NavMesh, NavPerch, NavPosture, NavVehicleState, NavWorld,
    PathFollower, PerchRole, PlanError, SeatRole, blend_steering, compute_separation,
};
use nemesis_proto::{
    Aabb, AgentCommand, AgentId, CommandNodeId, EntityId, EntityStateFlags, FactionId,
    HighLevelIntent, LocomotionDomain, SeatCommand, Tick, Vec3, ZoneId,
};

use crate::channels::AgentIntents;
use crate::command::{CommandGraph, MissionType, Report, ReportKind, RulesOfEngagement};
use crate::commander::{
    ChargeState, CommanderConfig, CommanderInput, ForceUnit, ModeState, Tasking, TeamPlan,
    plan_forces,
};
use crate::comms::{CommsEvent, CommsState, CommsTuning};
use crate::concealment::{ConcealmentGrid, GrassView};
use crate::cover::{
    CoverEnd, CoverEvent, CoverOrder, CoverPhase, CoverSource, CoverSpot, CoverState, CoverStats,
    CoverTuning, CoverView, search_cover,
};
use crate::decision::{TaskNode, TaskStatus, UtilityArbitrator, UtilityScore};
use crate::domains::{
    AgentRole, FixedWingState, drive_fixed_wing, drive_naval_craft, drive_rotary_wing,
    evaluate_kit_support, evaluate_parachute_drop,
};
use crate::game_squad::{
    BotNeeds, ClaimOutcome, GameSquadConfig, GameSquads, MemberId, MemberObservation, OrderKind,
    OrderSource, OrderTuning, PlanContext, PlannedMission, RequestKind, Responder, SquadAction,
    bot_request_need, leash_factor,
};
use crate::hunt::{HuntConfig, HuntInput, SearchPoint, plan_hunt, record_visits};
use crate::influence::InfluenceMap2D;
use crate::learning::{MemoryError, OpponentModel, TacticalBandit, TacticalMemory};
use crate::legs::{LegAgent, LegExecutor, LegPhase, LegStats, LegStatus};
use crate::mines::{MineLayer, MineStep, MineView, RouteMemory};
use crate::mode_profile::{ModeProfile, mode_profile};
use crate::motor::{
    AgentPerformanceProfile, AimInput, AimStats, Aimer, BODY_AIM_HEIGHT_M, EYE_HEIGHT_M,
    SkillProfile, SkillTier, WeaponReading, WeaponTracker, burst_for_range, posture_index,
};
use crate::moves::{
    FightView, MovePosture, MoveStats, MoveStyle, MoveTuning, wanted_posture, wants_sprint,
};
use crate::objective_use::{UseBoard, UsePoint, UseSeeker, UseStep};
use crate::overwatch::{Overwatch, OverwatchTuning, OverwatchView};
use crate::perception::{
    BeliefState, ContactSource, PerceptionContext, SeatEye, SensorConfig, Stance, TargetCue,
};
use crate::perch::{PerchBoard, PerchState, PerchTuning, RelocateReason, seed_perch_memory};
use crate::spread::{
    ApproachSlot, CrowdingMap, LaneChoice, NavTuning, ObjectiveSlots, TacticalOverlay, ThreatZone,
    assign_lane,
};
use crate::squad::{CoverQuery, CoverReservationTable, SquadPolicy};
use crate::strategic::{
    PlatoonPolicy, StrategicCommanderPolicy, ZoneObjective, mean, team_contacts,
};
use crate::target_domain::{
    ARMOUR_COVER_BONUS, ARMOUR_COVER_M, Arm, KitArms, LAUNCHER_DRAW_S, LAUNCHER_REFIRE_S,
    SLOT_AT_MINE, SLOT_LAUNCHER, SeatArms, TargetChoice, TargetClass, target_weight,
};
use crate::telemetry::{AgentTraceEvent, DebugDrawBuffer, TelemetryLog, TelemetryMask};
use crate::vehicle_use::{
    Emplacement, EmplacementBoard, GunSeeker, GunStep, RideDriverStep, ride_driver_step,
};

/// What `entity` is to a soldier's weapons now (round BOT-TARGET-DOMAIN): the host's seat class, else its domain;
/// a seated `Foot` entity (a bot, whose seat's domain is not sent) is light armour.
fn live_class(
    seat_classes: &BTreeMap<EntityId, TargetClass>,
    world: &WorldView<'_>,
    entity: EntityId,
) -> TargetClass {
    if let Some(&c) = seat_classes.get(&entity) {
        return c;
    }
    let domain = world
        .components
        .domains
        .get(entity)
        .copied()
        .unwrap_or(LocomotionDomain::Foot);
    let seated = world
        .components
        .flags
        .get(entity)
        .is_some_and(|f| f.contains(EntityStateFlags::IN_VEHICLE));
    if domain == LocomotionDomain::Foot && seated {
        TargetClass::LightArmour
    } else {
        TargetClass::of_domain(domain)
    }
}

/// How fast a seated agent with nothing to fight sweeps its view (radians per second; a full turn in ~12.6 s).
const SEATED_SWEEP_RAD_PER_S: f32 = 0.5;

/// High-level tactical intentions arbitrated by Utility AI.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub enum TacticalIntent {
    TakeCover,
    EngageThreat,
    ExecuteOrder,
    InvestigateContact,
    MoveToObjective,
}

/// The agent driving a squad member (rides).
/// `entity` is in the world on a side that is not hostile to `side` (a teammate, or of no side). An entity the
/// world no longer holds is not: a remembered contact of unknown side keeps its record.
fn known_teammate(world: &WorldView<'_>, side: FactionId, entity: EntityId) -> bool {
    world
        .components
        .factions
        .get(entity)
        .is_some_and(|f| !side.hostile_to(Some(*f)))
}

fn agent_of_member(squads: &GameSquads, team: FactionId, member: MemberId) -> Option<AgentId> {
    squads
        .squads(team)
        .flat_map(|s| s.members.iter())
        .find(|m| m.member == member)
        .and_then(|m| m.agent)
}

/// A cover event of one agent (round BOT-44), for the host's log.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct AgentCoverEvent {
    pub agent: AgentId,
    pub entity: EntityId,
    pub event: CoverEvent,
}

/// An agent's cover state (round BOT-44; telemetry, the host's log).
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct CoverStatus {
    pub phase: CoverPhase,
    pub spot: Option<CoverSpot>,
    pub stats: CoverStats,
}

/// A plan overlay plus the runtime blocks (ROADMAP 11.1, round BOT-44): a blocked point on the ground costs
/// [`BLOCKED_COST`] times the travel through it (per mille of travel time: `(BLOCKED_COST - 1) * 1000`).
struct BlockedOverlay<'a> {
    inner: &'a dyn CostOverlay,
    blocks: &'a AreaBlocks,
}

impl CostOverlay for BlockedOverlay<'_> {
    fn cost_per_mille(&self, mode: LegMode, p: Vec3) -> u32 {
        let _prof = nemesis_core::prof::scope(nemesis_core::prof::Phase::NavOverlay);
        let base = self.inner.cost_per_mille(mode, p);
        if matches!(mode, LegMode::Foot | LegMode::Ground) && self.blocks.is_blocked(p) {
            base.saturating_add(((BLOCKED_COST - 1.0) * 1000.0) as u32)
        } else {
            base
        }
    }
}

/// Finds a deterministic cover position near `agent_pos` that breaks line-of-sight to `threat_pos`.
pub fn find_cover_position(
    agent_pos: Vec3,
    threat_pos: Vec3,
    spatial: &SpatialProxy,
    nav: &dyn NavBackend,
    domain: LocomotionDomain,
    search_radius: f32,
) -> Option<Vec3> {
    let mut best: Option<(Vec3, f32)> = None;
    let margin = 1.25;

    for obs in spatial.obstacles() {
        if !obs.blocks_sight || !obs.blocks_movement {
            continue;
        }
        let cx = 0.5 * (obs.bounds.min.x + obs.bounds.max.x);
        let cy = 0.5 * (obs.bounds.min.y + obs.bounds.max.y);
        let candidates = [
            Vec3::new(obs.bounds.min.x - margin, cy, agent_pos.z),
            Vec3::new(obs.bounds.max.x + margin, cy, agent_pos.z),
            Vec3::new(cx, obs.bounds.min.y - margin, agent_pos.z),
            Vec3::new(cx, obs.bounds.max.y + margin, agent_pos.z),
        ];

        for cand in candidates {
            let dist = agent_pos.distance(cand);
            if dist > search_radius || !nav.is_traversable(cand, domain) {
                continue;
            }
            // Valid cover must block sight from the threat.
            if !spatial.has_line_of_sight(cand, threat_pos) {
                let better = match best {
                    Some((_, best_dist)) => dist < best_dist,
                    None => true,
                };
                if better {
                    best = Some((cand, dist));
                }
            }
        }
    }

    best.map(|(pos, _)| pos)
}

#[derive(Clone, Debug)]
struct PerAgentState {
    belief: BeliefState,
    arbitrator: UtilityArbitrator<TacticalIntent>,
    follower: PathFollower,
    aimer: Aimer,
    weapon: WeaponTracker,
    active_goal: Option<Vec3>,
    objective: Option<Vec3>,
    legs: LegExecutor,
    perch: PerchState,
    lane: Option<(ApproachSlot, u32)>,
    jitter_seed: u64,
    /// Aiming down the sights since this tick (round BOT-40).
    zoom_since: Option<Tick>,
    /// The last tick an enemy was in sight (round BOT-40: tactical reloads wait for a quiet moment).
    last_threat_seen: Option<Tick>,
    /// An armed driver's vantage points (round BOT-45b).
    overwatch: Overwatch,
    /// Dynamic cover (round BOT-44).
    cover: CoverState,
    /// Moving like a player (round BOT-22).
    moves: MoveStyle,
    /// What each contact was the last time it was seen (round BOT-TARGET-DOMAIN): a contact out of sight keeps it.
    seen_class: BTreeMap<EntityId, TargetClass>,
    /// The launcher asked for since this tick (round BOT-TARGET-DOMAIN).
    launcher_since: Option<Tick>,
    /// No rocket before this tick (reloading).
    launcher_next: Tick,
    /// Laying AT mines on enemy vehicle routes (round BOT-TARGET-DOMAIN-2).
    mines: MineLayer,
    /// The host's last count of this soldier's mines (a rise is a refill: a new life or an ammo box).
    mines_seen: Option<u32>,
}

impl PerAgentState {
    fn new(objective: Option<Vec3>, profile: SkillProfile, seed: u64) -> Self {
        let mut moves = MoveStyle::default();
        moves.ensure_seed(seed);
        Self {
            belief: BeliefState::new(),
            arbitrator: UtilityArbitrator::new(0.12),
            follower: PathFollower::new(0.8, 15),
            // Each bot aims in its own way inside its skill's band (round BOT-20).
            aimer: Aimer::with_seed(profile.clamped_human_fair(), seed),
            weapon: WeaponTracker::default(),
            active_goal: None,
            objective,
            legs: LegExecutor::default(),
            perch: PerchState::default(),
            lane: None,
            jitter_seed: 0,
            zoom_since: None,
            last_threat_seen: None,
            overwatch: Overwatch::default(),
            cover: CoverState::default(),
            moves,
            seen_class: BTreeMap::new(),
            launcher_since: None,
            launcher_next: Tick(0),
            mines: MineLayer::default(),
            mines_seen: None,
        }
    }
}

/// A bot aims down the sights at a visible enemy at least this far away (round BOT-40); closer it fires from the hip.
pub const ZOOM_MIN_M: f32 = 12.0;
/// Seconds from raising the sights to the first aimed shot (round BOT-40).
pub const ZOOM_SETTLE_S: f32 = 0.3;
/// A bot whose ammunition runs out holds fire at enemies farther than this (round BOT-40): live, its rounds past
/// 80 m hit about 1 % of the time and its magazines were empty within minutes. Unlimited weapons (BF1943) and
/// hosts without a weapon reading keep firing out to sight range.
pub const LIMITED_AMMO_FIRE_M: f32 = 75.0;
/// Seconds without an enemy in sight before a bot tops up a part-empty magazine (round BOT-40).
pub const QUIET_RELOAD_S: f32 = 2.0;
/// Within this of its goal (plan, metres) a route's own posture applies: a suppress order's fire position or a
/// hold is held crouched (FIX-T6-BOTS).
pub const ROUTE_POSTURE_M: f32 = 3.0;

/// An agent's navigation state when a `NavWorld` is attached (tests, telemetry, the decision layers that build
/// on it: vehicle choice, fire support).
#[derive(Clone, Debug)]
pub struct NavAgentStatus {
    pub phase: LegPhase,
    pub leg_index: usize,
    /// Modes of the current plan's legs.
    pub legs: Vec<LegMode>,
    pub current_leg: Option<NavLeg>,
    pub stats: LegStats,
    pub perch: Option<NavPerch>,
    pub perch_holding: bool,
    pub perch_relocations: u32,
    pub perch_last_reason: Option<RelocateReason>,
    pub lane: Option<(ApproachSlot, u32)>,
    /// The goal the leg executor last planned for.
    pub goal: Option<Vec3>,
}

/// How far ahead on its way a walking bot looks for a ceiling too low to stand under, metres (round BOT-PERF-2): a
/// stride and a half, so it is down before its head reaches the edge.
pub const CEILING_LOOKAHEAD_M: f32 = 0.8;
/// The spacing of those looks, metres.
pub const CEILING_STEP_M: f32 = 0.2;
/// A faster bot looks as far as it moves in this long (a stand-to-crouch change) plus [`CEILING_BODY_M`], seconds.
pub const CEILING_LEAD_S: f32 = 0.25;
/// A soldier's body radius, metres (its shoulder meets the edge before its centre does).
pub const CEILING_BODY_M: f32 = 0.4;

/// The lower of two postures (prone below crouch below stand).
fn lower_posture(a: NavPosture, b: NavPosture) -> NavPosture {
    match (a, b) {
        (NavPosture::Prone, _) | (_, NavPosture::Prone) => NavPosture::Prone,
        (NavPosture::Crouch, _) | (_, NavPosture::Crouch) => NavPosture::Crouch,
        _ => NavPosture::Stand,
    }
}

/// How long an objective no squad member could find a path to stays out of its team's plans, seconds (doubled on
/// each repeat; round BOT-PERF-2).
pub const NOPATH_DEMOTE_S: f32 = 30.0;
/// The longest such demotion, seconds.
pub const NOPATH_DEMOTE_MAX_S: f32 = 240.0;
/// How far past its squad's leash radius a failed goal still counts as the order's, metres (a use point beside an
/// M-COM, a lane point).
pub const NOPATH_ORDER_SLACK_M: f32 = 15.0;

/// An objective a team could find no path to.
#[derive(Clone, Copy, Debug, Default)]
struct NoPathMark {
    /// Left out of the team's plans until then (manager clock, seconds).
    until_s: f32,
    /// Times it was left out.
    strikes: u32,
}

/// First-party autonomous tactical controller combining perception, `NavGrid2D`,
/// Utility arbitration, hierarchical task execution, spatial influence maps,
/// recursive `CommandGraph` squad coordination, cover deconfliction, and telemetry.
#[derive(Debug)]
pub struct TacticalAgentManager {
    bounds: Aabb,
    cell_size: f32,
    agent_radius: f32,
    plane_z: f32,
    sensor: SensorConfig,
    nav_grid: Option<NavGrid2D>,
    nav_mesh: Option<NavMesh>,
    /// A multi-domain navigation world; when attached, movement runs through it (multimodal legs, lanes,
    /// perches, crowding) instead of the grid / mesh path follower.
    nav_world: Option<Box<dyn NavWorld>>,
    nav_profiles: BTreeMap<u32, NavAgentProfile>,
    nav_tuning: NavTuning,
    perch_roles: BTreeMap<u32, PerchRole>,
    perch_tuning: PerchTuning,
    perch_board: PerchBoard,
    perch_seeded: Vec<FactionId>,
    objective_slots: ObjectiveSlots,
    crowding: BTreeMap<FactionId, CrowdingMap>,
    lane_cache: BTreeMap<(u64, (i32, i32)), Option<LaneChoice>>,
    last_obstacle_count: usize,
    agents: BTreeMap<AgentId, PerAgentState>,
    default_objectives: BTreeMap<u32, Vec3>,
    skill_overrides: BTreeMap<u32, SkillTier>,
    performance_overrides: BTreeMap<u32, AgentPerformanceProfile>,
    role_overrides: BTreeMap<u32, AgentRole>,
    /// The game's reading of each bot's weapon in hand, by agent index (round BOT-40; absent: the default model).
    weapon_readings: BTreeMap<u32, WeaponReading>,
    /// Each zone's owner as the host last reported it (round BOT-41): only a real change invalidates squad orders.
    zone_owner_seen: BTreeMap<ZoneId, Option<FactionId>>,
    rtb_positions: BTreeMap<FactionId, Vec3>,
    command_graph: CommandGraph,
    squad_assignments: BTreeMap<u32, CommandNodeId>,
    commander_units: Vec<CommandNodeId>,
    platoon_units: Vec<CommandNodeId>,
    squad_units: Vec<CommandNodeId>,
    zone_objectives: BTreeMap<ZoneId, ZoneObjective>,
    strategic_policy: StrategicCommanderPolicy,
    platoon_policy: PlatoonPolicy,
    squad_policy: SquadPolicy,
    influence_maps: BTreeMap<FactionId, InfluenceMap2D>,
    tactical_memories: BTreeMap<FactionId, TacticalMemory>,
    tactical_bandits: BTreeMap<FactionId, TacticalBandit>,
    opponent_models: BTreeMap<FactionId, OpponentModel>,
    cover_reservations: CoverReservationTable,
    /// Dynamic cover (round BOT-44): tunings, per-agent biases (personality hooks, BOT-19), and the events for the
    /// host since its last `take_cover_events`.
    cover_tuning: CoverTuning,
    cover_bias: BTreeMap<u32, f32>,
    cover_events: Vec<AgentCoverEvent>,
    /// Runtime blocks over stuck spots (ROADMAP 11.1 / 11.2, round BOT-44), priced into every plan.
    area_blocks: AreaBlocks,
    /// Moving like a player (round BOT-22).
    move_tuning: MoveTuning,
    /// The host's game squads, leaders, squad orders and request boards (`crate::game_squad`).
    game_squads: GameSquads,
    /// Squad actions for the host (`take_squad_actions`).
    squad_actions: Vec<SquadAction>,
    /// Each agent's last decided position, domain-on-foot flag and team (request responders, medic checks).
    agent_positions: BTreeMap<AgentId, (Vec3, bool, FactionId)>,
    /// Seconds simulated so far (the sum of each tick's `dt`): the game squads' clock.
    clock_s: f32,
    /// The level's stationary guns and their claims (round BOT-LIVE1).
    emplacements: EmplacementBoard,
    /// Agents driving a vehicle (position, team, vehicle): ride responders.
    drivers: BTreeMap<AgentId, (Vec3, FactionId, EntityId)>,
    /// Agents seated in a vehicle (the leg executor's seat).
    seated_in: BTreeMap<AgentId, EntityId>,
    /// Ride drivers stopped at their requester, since (clock seconds).
    ride_waits: BTreeMap<AgentId, f32>,
    /// The level's ground cover and foliage (round BOT-17; none: no grass).
    concealment: Option<ConcealmentGrid>,
    /// Seated agents' eyes as the host measured them for the next step (round BOT-45).
    seat_eyes: BTreeMap<EntityId, SeatEye>,
    /// Seated agents whose seat has a gun of its own (round BOT-45b; the host's reading).
    seat_guns: std::collections::BTreeSet<EntityId>,
    /// What a seated soldier is to the other side's weapons (round BOT-TARGET-DOMAIN; the host's reading).
    seat_classes: BTreeMap<EntityId, TargetClass>,
    /// Rockets each agent's launcher has left (the host's reading; none: the kit's, assumed loaded).
    launcher_rounds: BTreeMap<u32, u32>,
    /// Each agent's kit weapons as the host read their DICE data (round BOT-TARGET-DOMAIN-2; none: the role's kit).
    kit_arms: BTreeMap<u32, KitArms>,
    /// Each seated agent's seat guns as the host read their DICE data (round BOT-TARGET-DOMAIN-2).
    seat_arms: BTreeMap<u32, SeatArms>,
    /// AT mines each agent's kit has left (the host's reading; none: no mines).
    mine_rounds: BTreeMap<u32, u32>,
    /// Where each team saw enemy vehicles drive (round BOT-TARGET-DOMAIN-2).
    routes: BTreeMap<FactionId, RouteMemory>,
    /// Each agent's target choice this tick (round BOT-TARGET-DOMAIN).
    target_choices: BTreeMap<AgentId, TargetChoice>,
    /// Each seated agent's craft (round BOT-15): the vehicle's attitude, velocity and seats from the host.
    crafts: BTreeMap<EntityId, crate::flight::CraftState>,
    /// Each piloting agent's last pilot output and its axis-sign flips so far, by entity (round BOT-15).
    pilots: BTreeMap<EntityId, (crate::flight::PilotOutput, u32)>,
    /// Armed drivers' overwatch (round BOT-45b).
    overwatch_tuning: OverwatchTuning,
    /// The human's grass settings (where grass is drawn, so where it conceals).
    grass_view: GrassView,
    /// Own agents' stance, last shot and sprint, as perception reads them this tick (swapped in `begin_tick`).
    cues: BTreeMap<EntityId, TargetCue>,
    next_cues: BTreeMap<EntityId, TargetCue>,
    /// Shots own agents fired at each entity last tick (swapped in `begin_tick`; FIX-T6-BOTS): being shot at
    /// suppresses, as a near miss does (the crack of the rounds going past), hit or not.
    incoming_fire: BTreeMap<EntityId, u32>,
    next_incoming_fire: BTreeMap<EntityId, u32>,
    /// Targets each team spotted, and when (swapped in `begin_tick`).
    team_spots: BTreeMap<FactionId, BTreeMap<EntityId, Tick>>,
    next_spots: BTreeMap<FactionId, BTreeMap<EntityId, Tick>>,
    /// Communications for the host to show or not (round BOT-11; [`crate::comms`]).
    comms: CommsState,
    /// The game mode's state as the host reports it (round BOT-35; `None`: no mode input).
    mode_state: Option<ModeState>,
    /// Objectives already seen destroyed (their squad orders were invalidated once).
    destroyed_seen: std::collections::BTreeSet<ZoneId>,
    /// Plans that found no path (agent, its side, the goal), since the last squad step.
    nopath_reports: Vec<(AgentId, FactionId, Vec3)>,
    /// Objectives a team's squads could find no path to, left out of its plans for a while (round BOT-PERF-2).
    nopath_zones: BTreeMap<(FactionId, ZoneId), NoPathMark>,
    /// Each team's latest commander plan.
    team_plans: BTreeMap<FactionId, TeamPlan>,
    /// Places a hunting squad sweeps when its team knows of no enemy (round BOT-12; the host's level data).
    search_points: Vec<SearchPoint>,
    /// When each team last swept each search point (clock seconds).
    hunt_visits: BTreeMap<FactionId, BTreeMap<usize, f32>>,
    hunt_config: HuntConfig,
    /// Objectives used by holding the interact input, and who is on each (round BOT-08).
    use_board: UseBoard,
    last_command_tick: Option<Tick>,
    telemetry: TelemetryLog,
    debug_draw: DebugDrawBuffer,
}

impl TacticalAgentManager {
    pub fn new(
        bounds: Aabb,
        cell_size: f32,
        agent_radius: f32,
        plane_z: f32,
        sensor: SensorConfig,
        telemetry_mask: TelemetryMask,
    ) -> Self {
        Self {
            bounds,
            cell_size,
            agent_radius,
            plane_z,
            sensor,
            nav_grid: None,
            nav_mesh: None,
            nav_world: None,
            nav_profiles: BTreeMap::new(),
            nav_tuning: NavTuning::default(),
            perch_roles: BTreeMap::new(),
            perch_tuning: PerchTuning::default(),
            perch_board: PerchBoard::default(),
            perch_seeded: Vec::new(),
            objective_slots: ObjectiveSlots::new(10.0),
            crowding: BTreeMap::new(),
            lane_cache: BTreeMap::new(),
            last_obstacle_count: usize::MAX,
            agents: BTreeMap::new(),
            default_objectives: BTreeMap::new(),
            skill_overrides: BTreeMap::new(),
            performance_overrides: BTreeMap::new(),
            role_overrides: BTreeMap::new(),
            weapon_readings: BTreeMap::new(),
            zone_owner_seen: BTreeMap::new(),
            rtb_positions: BTreeMap::new(),
            command_graph: CommandGraph::new(),
            squad_assignments: BTreeMap::new(),
            commander_units: Vec::new(),
            platoon_units: Vec::new(),
            squad_units: Vec::new(),
            zone_objectives: BTreeMap::new(),
            strategic_policy: StrategicCommanderPolicy::default(),
            platoon_policy: PlatoonPolicy::default(),
            squad_policy: SquadPolicy::default(),
            influence_maps: BTreeMap::new(),
            tactical_memories: BTreeMap::new(),
            tactical_bandits: BTreeMap::new(),
            opponent_models: BTreeMap::new(),
            cover_reservations: CoverReservationTable::new(2.0),
            cover_tuning: CoverTuning::default(),
            cover_bias: BTreeMap::new(),
            cover_events: Vec::new(),
            area_blocks: AreaBlocks::new(),
            move_tuning: MoveTuning::default(),
            game_squads: GameSquads::new(GameSquadConfig::default()),
            squad_actions: Vec::new(),
            agent_positions: BTreeMap::new(),
            clock_s: 0.0,
            emplacements: EmplacementBoard::default(),
            drivers: BTreeMap::new(),
            seated_in: BTreeMap::new(),
            ride_waits: BTreeMap::new(),
            concealment: None,
            seat_eyes: BTreeMap::new(),
            seat_guns: std::collections::BTreeSet::new(),
            seat_classes: BTreeMap::new(),
            launcher_rounds: BTreeMap::new(),
            kit_arms: BTreeMap::new(),
            seat_arms: BTreeMap::new(),
            mine_rounds: BTreeMap::new(),
            routes: BTreeMap::new(),
            target_choices: BTreeMap::new(),
            crafts: BTreeMap::new(),
            pilots: BTreeMap::new(),
            overwatch_tuning: OverwatchTuning::default(),
            grass_view: GrassView::default(),
            cues: BTreeMap::new(),
            next_cues: BTreeMap::new(),
            incoming_fire: BTreeMap::new(),
            next_incoming_fire: BTreeMap::new(),
            team_spots: BTreeMap::new(),
            next_spots: BTreeMap::new(),
            comms: CommsState::default(),
            mode_state: None,
            destroyed_seen: std::collections::BTreeSet::new(),
            nopath_reports: Vec::new(),
            nopath_zones: BTreeMap::new(),
            team_plans: BTreeMap::new(),
            search_points: Vec::new(),
            hunt_visits: BTreeMap::new(),
            hunt_config: HuntConfig::default(),
            use_board: UseBoard::new(),
            last_command_tick: None,
            telemetry: TelemetryLog::new(telemetry_mask),
            debug_draw: DebugDrawBuffer::default(),
        }
    }

    /// The game mode's state (tickets, time left, objective charges, flag counts, the mode's name): information
    /// every player sees. `None` (the default) plans without it. Hosts may set it whole each poll, or edit it in
    /// place with [`Self::mode_state_mut`].
    pub fn set_mode_state(&mut self, state: Option<ModeState>) {
        self.mode_state = state;
    }

    /// The mode state, if any.
    pub fn mode_state(&self) -> Option<&ModeState> {
        self.mode_state.as_ref()
    }

    /// The mode state, created empty on first use.
    pub fn mode_state_mut(&mut self) -> &mut ModeState {
        self.mode_state.get_or_insert_with(ModeState::default)
    }

    /// The mode profile `faction` plays with now (round BOT-34): from the mode state and the commander's settings;
    /// the neutral profile without a mode state.
    pub fn mode_profile(&self, faction: FactionId) -> ModeProfile {
        mode_profile(
            self.mode_state.as_ref(),
            faction,
            &self.strategic_policy.allocation,
        )
    }

    /// The level's search points for hunting squads (round BOT-12: Squad Deathmatch has no objectives). Level data
    /// every player knows (bases, the shared vehicle, the middle); a new list forgets the sweeps.
    pub fn set_search_points(&mut self, points: &[SearchPoint]) {
        if self.search_points != points {
            self.search_points = points.to_vec();
            self.hunt_visits.clear();
        }
    }

    pub fn search_points(&self) -> &[SearchPoint] {
        &self.search_points
    }

    /// The objectives in play that a soldier uses by holding interact (round BOT-08: Rush M-COMs, Gold Rush crates),
    /// as every player's HUD shows them. Call on each change (or each step).
    pub fn set_use_points(&mut self, points: &[UsePoint]) {
        self.use_board.set_points(points);
    }

    pub fn use_board(&self) -> &UseBoard {
        &self.use_board
    }

    pub fn use_board_mut(&mut self) -> &mut UseBoard {
        &mut self.use_board
    }

    /// `faction`'s latest commander plan (the game squads' plan when the team has game squads).
    pub fn team_plan(&self, faction: FactionId) -> Option<&TeamPlan> {
        self.team_plans.get(&faction)
    }

    /// The commander's allocation settings.
    pub fn commander_config(&self) -> &CommanderConfig {
        &self.strategic_policy.allocation
    }

    /// The commander's allocation settings, to change them.
    pub fn commander_config_mut(&mut self) -> &mut CommanderConfig {
        &mut self.strategic_policy.allocation
    }

    /// The level's ground cover and foliage (round BOT-17): grass and foliage hide soldiers from bots as they do
    /// from the human. `None`: no concealment anywhere (detection still fills gradually).
    pub fn set_concealment(&mut self, grid: Option<ConcealmentGrid>) {
        self.concealment = grid;
    }

    /// A seated agent's eye (round BOT-45): the host's measurement of the seat's gun or camera, used by the next
    /// steps' perception while the agent is seated; `None` forgets it (the seated height over its position).
    pub fn set_seat_eye(&mut self, entity: EntityId, eye: Option<SeatEye>) {
        match eye {
            Some(e) => {
                self.seat_eyes.insert(entity, e);
            }
            None => {
                self.seat_eyes.remove(&entity);
            }
        }
    }

    /// The craft a seated agent sits in (round BOT-15): its vehicle's measured state, which a driver of a
    /// helicopter, aeroplane or boat flies or steers with its own pilot (`crate::flight`); `None` forgets it.
    pub fn set_craft(&mut self, entity: EntityId, craft: Option<crate::flight::CraftState>) {
        match craft {
            Some(c) => {
                self.crafts.insert(entity, c);
            }
            None => {
                self.crafts.remove(&entity);
            }
        }
    }

    /// What an agent's pilot did on its last tick, by the agent's entity, while it drives a craft.
    pub fn pilot_output_of(&self, entity: EntityId) -> Option<crate::flight::PilotOutput> {
        self.pilots.get(&entity).map(|p| p.0)
    }

    /// How many times an agent's pilot flipped an attitude axis's sign (telemetry; 0 when not piloting).
    pub fn pilot_flips_of(&self, entity: EntityId) -> u32 {
        self.pilots.get(&entity).map_or(0, |p| p.1)
    }

    /// Whether a seated agent's seat has a gun of its own (round BOT-45b): a tank's main gun, a gunner's ring. Such
    /// a crew keeps its seat at a stop (`LegExecutor::set_seat_context`), an armed rider stays aboard while a
    /// teammate drives, and an armed driver parked with nothing in sight moves to a vantage point
    /// (`crate::overwatch`). The host clears it when the agent leaves the seat.
    pub fn set_seat_gun(&mut self, entity: EntityId, armed: bool) {
        if armed {
            self.seat_guns.insert(entity);
        } else {
            self.seat_guns.remove(&entity);
        }
    }

    /// What a seated soldier is to the other side's weapons (round BOT-TARGET-DOMAIN): its vehicle's class (DICE's
    /// `ObjectData.StrengthType`), or `Infantry` in an open seat (a seat that is not `IsShielded`: a gunner on an
    /// exposed mount, who rifles can hit). `None` clears it: the entity's own domain decides, and a seated entity
    /// whose domain is `Foot` (a bot, whose seat's domain is not sent) counts as light armour. The host clears it
    /// when the soldier leaves the seat.
    pub fn set_seat_class(&mut self, entity: EntityId, class: Option<TargetClass>) {
        match class {
            Some(c) => {
                self.seat_classes.insert(entity, c);
            }
            None => {
                self.seat_classes.remove(&entity);
            }
        }
    }

    /// Rockets an agent's anti-tank launcher has left (round BOT-TARGET-DOMAIN; `None`: unknown, assumed loaded).
    pub fn set_launcher_rounds(&mut self, agent_index: u32, rounds: Option<u32>) {
        match rounds {
            Some(n) => {
                self.launcher_rounds.insert(agent_index, n);
            }
            None => {
                self.launcher_rounds.remove(&agent_index);
            }
        }
    }

    /// An agent's kit weapons as the host read their DICE data (round BOT-TARGET-DOMAIN-2: each slot's
    /// `SoldierWeaponData.AIData`); `None`: the role's kit ([`KitArms::for_role`]).
    pub fn set_kit_arms(&mut self, agent_index: u32, arms: Option<KitArms>) {
        match arms {
            Some(a) => {
                self.kit_arms.insert(agent_index, a);
            }
            None => {
                self.kit_arms.remove(&agent_index);
            }
        }
    }

    /// A seated agent's seat guns as the host read their DICE data (round BOT-TARGET-DOMAIN-2:
    /// `WeaponComponentData.AIData`, by trigger). With them the agent picks its target and gun by DICE's strengths
    /// ([`SeatArms::arm_for`]) and fires the gun of use on its own trigger; without (`None`, unread) it fires as
    /// before. The host clears it when the agent leaves the seat.
    pub fn set_seat_arms(&mut self, agent_index: u32, arms: Option<SeatArms>) {
        match arms {
            Some(a) => {
                self.seat_arms.insert(agent_index, a);
            }
            None => {
                self.seat_arms.remove(&agent_index);
            }
        }
    }

    /// AT mines an agent's kit has left (round BOT-TARGET-DOMAIN-2; `None`: none, or not on foot). An engineer with
    /// mines and nothing in sight lays them on the routes his team saw enemy vehicles drive (`crate::mines`).
    pub fn set_mine_rounds(&mut self, agent_index: u32, rounds: Option<u32>) {
        match rounds {
            Some(n) => {
                self.mine_rounds.insert(agent_index, n);
            }
            None => {
                self.mine_rounds.remove(&agent_index);
            }
        }
    }

    /// Route cells a team has seen enemy vehicles use (tests, telemetry).
    #[must_use]
    pub fn route_cells(&self, faction: FactionId) -> usize {
        self.routes
            .get(&faction)
            .map_or(0, RouteMemory::route_cells)
    }

    /// AT mines an agent has laid in all (tests, telemetry).
    #[must_use]
    pub fn mines_laid(&self, agent: AgentId) -> u32 {
        self.agents.get(&agent).map_or(0, |s| s.mines.laid)
    }

    /// An agent's target choice on its last decision (round BOT-TARGET-DOMAIN): what it fights or watches, its
    /// class, and the weapon (none: it holds fire).
    #[must_use]
    pub fn target_choice(&self, agent: AgentId) -> Option<TargetChoice> {
        self.target_choices.get(&agent).copied()
    }

    /// Overwatch tuning (round BOT-45b).
    pub fn set_overwatch_tuning(&mut self, tuning: OverwatchTuning) {
        self.overwatch_tuning = tuning;
    }

    /// How many vantage points an agent's overwatch chose, and the one it holds (tests, telemetry).
    pub fn overwatch_of(&self, agent_index: u32) -> Option<(u32, Option<Vec3>)> {
        self.agents
            .iter()
            .find(|(id, _)| id.index() == agent_index)
            .map(|(_, st)| (st.overwatch.moves, st.overwatch.vantage()))
    }

    /// An agent's overwatch (telemetry, round BOT-MODES-2): vantages chosen, the one it holds, and why the last
    /// tick did not move it on (`Overwatch::why`).
    pub fn overwatch_status(&self, agent: AgentId) -> Option<(u32, Option<Vec3>, &'static str)> {
        self.agents
            .get(&agent)
            .map(|st| (st.overwatch.moves, st.overwatch.vantage(), st.overwatch.why))
    }

    /// The level's ground cover, if set.
    pub fn concealment(&self) -> Option<&ConcealmentGrid> {
        self.concealment.as_ref()
    }

    /// The human's grass settings (DICE `Undergrowth` quality; GFX-04's Enhanced): grass conceals only out to the
    /// distance the human's renderer draws it.
    pub fn set_grass_view(&mut self, view: GrassView) {
        self.grass_view = view;
    }

    /// The grass settings in use.
    pub fn grass_view(&self) -> GrassView {
        self.grass_view
    }

    /// The sensor settings.
    pub fn sensor(&self) -> &SensorConfig {
        &self.sensor
    }

    /// Enables or disables live debug draw primitive generation for in-engine visualization.
    pub fn set_debug_draw_enabled(&mut self, enabled: bool) {
        self.debug_draw.enabled = enabled;
        if !enabled {
            self.debug_draw.clear();
        }
    }

    #[inline]
    pub fn debug_draw(&self) -> &DebugDrawBuffer {
        &self.debug_draw
    }

    /// Attaches or replaces an optional 3D `NavMesh` backend (used in preference to `NavGrid2D`).
    pub fn set_navmesh(&mut self, mesh: NavMesh) {
        self.nav_mesh = Some(mesh);
    }

    /// Attaches a multi-domain `NavWorld` (any backend: `nemesis_nav::BackendWorld` over a grid, waypoint
    /// graph or mesh, or a navigation library's adapter). Movement then runs through it: multimodal plans walked
    /// leg by leg (`LegExecutor`), seats reserved, lanes dealt per squad, crowding and threats priced, perches
    /// used by agents with a perch role. Navigation events (`WorldEvent::Nav`) reach it every tick.
    pub fn set_nav_world(&mut self, world: Box<dyn NavWorld>) {
        self.nav_world = Some(world);
        self.lane_cache.clear();
    }

    /// Detaches the `NavWorld` (agents fall back to the grid / mesh follower).
    pub fn take_nav_world(&mut self) -> Option<Box<dyn NavWorld>> {
        self.lane_cache.clear();
        self.nav_world.take()
    }

    #[inline]
    pub fn nav_world(&self) -> Option<&dyn NavWorld> {
        self.nav_world.as_deref()
    }

    #[inline]
    pub fn nav_world_mut(&mut self) -> Option<&mut (dyn NavWorld + 'static)> {
        self.nav_world.as_deref_mut()
    }

    /// What an agent may use when it plans (drive, pilot, modes); default: everything.
    pub fn set_nav_profile(&mut self, agent_index: u32, profile: NavAgentProfile) {
        self.nav_profiles.insert(agent_index, profile);
    }

    /// Overlay weights (threat costs per mode, crowding, lanes, jitter).
    pub fn set_nav_tuning(&mut self, tuning: NavTuning) {
        self.nav_tuning = tuning;
    }

    /// Gives an agent a perch role (sniper, machine-gun overwatch, anti-tank ambush): with a `NavWorld` that
    /// has perches it reserves, reaches and holds one instead of walking onto the objective.
    pub fn set_perch_role(&mut self, agent_index: u32, role: PerchRole) {
        self.perch_roles.insert(agent_index, role);
    }

    pub fn set_perch_tuning(&mut self, tuning: PerchTuning) {
        self.perch_tuning = tuning;
    }

    #[inline]
    pub fn perch_board(&self) -> &PerchBoard {
        &self.perch_board
    }

    /// An agent's navigation state (with a `NavWorld` attached).
    pub fn nav_status(&self, agent_id: AgentId) -> Option<NavAgentStatus> {
        let st = self.agents.get(&agent_id)?;
        Some(NavAgentStatus {
            phase: st.legs.phase(),
            leg_index: st.legs.leg_index(),
            legs: st
                .legs
                .plan()
                .map(|p| p.legs.iter().map(|l| l.mode).collect())
                .unwrap_or_default(),
            current_leg: st.legs.current_leg().cloned(),
            stats: st.legs.stats,
            perch: st.perch.perch,
            perch_holding: st.perch.holding(),
            perch_relocations: st.perch.relocations,
            perch_last_reason: st.perch.last_reason,
            lane: st.lane,
            goal: st.legs.goal(),
        })
    }

    /// Returns a mutable reference to the optional 3D `NavMesh`, creating an empty one if needed.
    pub fn navmesh_or_create_mut(&mut self) -> &mut NavMesh {
        self.nav_mesh.get_or_insert_with(|| NavMesh::new(2.0))
    }

    /// Creates a theatre-level Strategic Commander `CommandNode` for `faction`.
    pub fn create_commander(&mut self, faction: FactionId) -> CommandNodeId {
        let id = self.command_graph.create_unit(faction, None);
        self.commander_units.push(id);
        self.influence_maps
            .entry(faction)
            .or_insert_with(|| InfluenceMap2D::new(self.bounds, (self.cell_size * 2.0).max(2.0)));
        id
    }

    /// `faction`'s theatre commander: the first created for it, else a new one. Any number of teams.
    pub fn ensure_commander(&mut self, faction: FactionId) -> CommandNodeId {
        let existing = self.commander_units.iter().copied().find(|&id| {
            self.command_graph
                .node(id)
                .is_some_and(|n| n.faction == faction)
        });
        let id = existing.unwrap_or_else(|| self.create_commander(faction));
        if self.game_squads.commander(faction).is_none() {
            self.game_squads.set_commander(faction, id);
        }
        id
    }

    /// The game squads (orders, leaders, request boards).
    pub fn game_squads(&self) -> &GameSquads {
        &self.game_squads
    }

    /// The game squads, to observe orders, post requests or change the settings.
    pub fn game_squads_mut(&mut self) -> &mut GameSquads {
        &mut self.game_squads
    }

    /// Mirrors the host's squads as squad nodes under each team's commander (created per team on first sight)
    /// and attaches each registered bot to its squad's node. Returns the actions for the host (joins, leaders);
    /// order actions come from the command layer through [`Self::take_squad_actions`].
    pub fn sync_game_squads(
        &mut self,
        observed: &[MemberObservation],
        now_s: f32,
    ) -> Vec<SquadAction> {
        let teams: std::collections::BTreeSet<FactionId> =
            observed.iter().map(|o| o.team).collect();
        for team in teams {
            let _ = self.ensure_commander(team);
        }
        let r = self
            .game_squads
            .sync(observed, now_s, &mut self.command_graph);
        for node in r.new_nodes {
            self.squad_units.push(node);
        }
        for (agent, node) in r.assignments {
            self.squad_assignments.insert(agent.index(), node);
            if let Some(agent_node) = self.command_graph.node_for_agent(agent)
                && self.command_graph.node(agent_node).and_then(|n| n.parent) != Some(node)
            {
                self.command_graph.reparent(agent_node, Some(node));
            }
        }
        r.actions
    }

    /// Seconds simulated so far (each command-layer tick adds its `dt`). Hosts pass it as `now_s` to
    /// [`Self::sync_game_squads`] and the game squads' order and request calls, so all of them share one clock.
    pub fn clock_s(&self) -> f32 {
        self.clock_s
    }

    /// This tick's stationary guns (the host reports them with their occupants; round BOT-LIVE1).
    pub fn set_emplacements(&mut self, guns: &[Emplacement]) {
        self.emplacements.set_guns(guns);
    }

    /// The stationary guns and their claims.
    pub fn emplacements(&self) -> &EmplacementBoard {
        &self.emplacements
    }

    /// The vehicle an agent is driving, if it is a driver.
    pub fn driving(&self, agent: AgentId) -> Option<EntityId> {
        self.drivers.get(&agent).map(|d| d.2)
    }

    /// The squad actions the command layer produced since the last call (bot leaders' orders).
    pub fn take_squad_actions(&mut self) -> Vec<SquadAction> {
        core::mem::take(&mut self.squad_actions)
    }

    /// Creates an operational Platoon `CommandNode`, optionally attached under a Commander.
    pub fn create_platoon(
        &mut self,
        faction: FactionId,
        parent: Option<CommandNodeId>,
    ) -> CommandNodeId {
        let id = self.command_graph.create_unit(faction, parent);
        self.platoon_units.push(id);
        self.influence_maps
            .entry(faction)
            .or_insert_with(|| InfluenceMap2D::new(self.bounds, (self.cell_size * 2.0).max(2.0)));
        id
    }

    /// Creates a squad `CommandNode`, optionally attached under a Platoon or Commander.
    pub fn create_squad_under(
        &mut self,
        faction: FactionId,
        parent: Option<CommandNodeId>,
    ) -> CommandNodeId {
        let id = self.command_graph.create_unit(faction, parent);
        self.squad_units.push(id);
        self.influence_maps
            .entry(faction)
            .or_insert_with(|| InfluenceMap2D::new(self.bounds, (self.cell_size * 2.0).max(2.0)));
        id
    }

    /// Inserts or updates a strategic `ZoneObjective` tracked by theatre commanders.
    pub fn upsert_zone_objective(&mut self, zone: ZoneObjective) {
        self.zone_objectives.insert(zone.zone_id, zone);
    }

    /// Exports learned spatial kill-zone memory for `faction` as versioned bytes.
    pub fn export_tactical_memory(&self, faction: FactionId) -> Option<Vec<u8>> {
        self.tactical_memories
            .get(&faction)
            .map(TacticalMemory::encode)
    }

    /// Imports persisted spatial kill-zone memory for `faction` (enabling cross-match learning).
    pub fn import_tactical_memory(
        &mut self,
        faction: FactionId,
        bytes: &[u8],
    ) -> Result<(), MemoryError> {
        let mem = TacticalMemory::decode(bytes)?;
        self.tactical_memories.insert(faction, mem);
        Ok(())
    }

    /// Returns a mutable reference to `faction`'s spatial `TacticalMemory`.
    pub fn tactical_memory_mut(&mut self, faction: FactionId) -> &mut TacticalMemory {
        let bounds = self.bounds;
        let cell = (self.cell_size * 2.0).max(2.0);
        self.tactical_memories
            .entry(faction)
            .or_insert_with(|| TacticalMemory::new(bounds, cell))
    }

    /// Returns a mutable reference to `faction`'s online `TacticalBandit`.
    pub fn tactical_bandit_mut(&mut self, faction: FactionId) -> &mut TacticalBandit {
        self.tactical_bandits.entry(faction).or_default()
    }

    /// Creates a new squad-level `CommandNode` for `faction`.
    pub fn create_squad(&mut self, faction: FactionId) -> CommandNodeId {
        let id = self.command_graph.create_unit(faction, None);
        self.squad_units.push(id);
        self.influence_maps
            .entry(faction)
            .or_insert_with(|| InfluenceMap2D::new(self.bounds, (self.cell_size * 2.0).max(2.0)));
        id
    }

    /// Assigns an agent (by `AgentId::index()`) to a squad `CommandNode`.
    pub fn assign_agent_to_squad(&mut self, agent_index: u32, squad_id: CommandNodeId) {
        self.squad_assignments.insert(agent_index, squad_id);
    }

    #[inline]
    pub fn command_graph(&self) -> &CommandGraph {
        &self.command_graph
    }

    #[inline]
    pub fn command_graph_mut(&mut self) -> &mut CommandGraph {
        &mut self.command_graph
    }

    #[inline]
    pub fn cover_reservations(&self) -> &CoverReservationTable {
        &self.cover_reservations
    }

    /// Cover tunings (round BOT-44).
    pub fn set_cover_tuning(&mut self, tuning: CoverTuning) {
        self.cover_tuning = tuning;
    }

    pub fn cover_tuning(&self) -> &CoverTuning {
        &self.cover_tuning
    }

    /// A bot's leaning to cover (round BOT-44; a personality hook for BOT-19): added to its take-cover score
    /// (about -0.3 bold to +0.3 careful); 0 by default.
    pub fn set_cover_bias(&mut self, agent_index: u32, bias: f32) {
        if bias == 0.0 {
            self.cover_bias.remove(&agent_index);
        } else {
            self.cover_bias.insert(agent_index, bias.clamp(-1.0, 1.0));
        }
    }

    /// An agent's suppression (`0..=1`; hits, nearby enemy shots and rounds fired at it).
    pub fn suppression(&self, agent: AgentId) -> Option<f32> {
        self.agents.get(&agent).map(|st| st.weapon.suppression)
    }

    /// An agent's cover state (round BOT-44).
    pub fn cover_status(&self, agent: AgentId) -> Option<CoverStatus> {
        self.agents.get(&agent).map(|st| CoverStatus {
            phase: st.cover.phase,
            spot: st.cover.spot,
            stats: st.cover.stats,
        })
    }

    /// The cover events since the last call (round BOT-44; at most the last 4096 are kept).
    pub fn take_cover_events(&mut self) -> Vec<AgentCoverEvent> {
        std::mem::take(&mut self.cover_events)
    }

    /// The bots' communications since the last call (round BOT-11): spots, requests, acknowledgements. The host
    /// shows them the game's way or not at all; the bots act the same either way.
    pub fn take_comms_events(&mut self) -> Vec<CommsEvent> {
        std::mem::take(&mut self.comms.events)
    }

    pub fn set_comms_tuning(&mut self, tuning: CommsTuning) {
        self.comms.tuning = tuning;
    }

    pub fn comms_tuning(&self) -> &CommsTuning {
        &self.comms.tuning
    }

    /// A spot the game shows `faction` (a human's, the game's auto-spot when zoomed, or a bot's own echoed back):
    /// from the next tick the spotted target counts as spotted for that team, exactly as a player of that team
    /// sees it on the minimap (BOT-11; not omniscient: only what the team's spot markers show).
    pub fn observe_spot(&mut self, faction: FactionId, target: EntityId, tick: Tick) {
        let spots = self.next_spots.entry(faction).or_default();
        let t = spots.entry(target).or_insert(tick);
        if tick.0 > t.0 {
            *t = tick;
        }
    }

    fn push_comms(&mut self, e: CommsEvent) {
        self.comms.push(e);
    }

    /// The runtime blocks the stuck ladder placed (ROADMAP 11.1 / 11.2).
    pub fn area_blocks(&self) -> &AreaBlocks {
        &self.area_blocks
    }

    /// Blocks an area for every plan for `duration_ticks` (ROADMAP 11.1: an unbreakable barrier the host knows of).
    pub fn block_area(&mut self, pos: Vec3, radius: f32, duration_ticks: u64) {
        self.area_blocks.block_area(pos, radius, duration_ticks);
    }

    /// Lifts the blocks centred within `radius` of `pos`; returns how many.
    pub fn unblock_area(&mut self, pos: Vec3, radius: f32) -> usize {
        self.area_blocks.unblock_area(pos, radius)
    }

    /// Movement tunings (round BOT-22), e.g. `allow_prone` for a game with a prone stance.
    pub fn set_move_tuning(&mut self, tuning: MoveTuning) {
        self.move_tuning = tuning;
    }

    /// The movement tunings.
    #[must_use]
    pub const fn move_tuning(&self) -> MoveTuning {
        self.move_tuning
    }

    /// An agent's aim counters (round BOT-20; telemetry).
    #[must_use]
    pub fn aim_stats(&self, agent: AgentId) -> Option<AimStats> {
        self.agents.get(&agent).map(|s| s.aimer.stats())
    }

    /// An agent's movement counters (round BOT-22; telemetry).
    #[must_use]
    pub fn move_stats(&self, agent: AgentId) -> Option<MoveStats> {
        self.agents.get(&agent).map(|s| s.moves.stats)
    }

    /// Assigns a kit/support role (`Rifleman`, `Medic`, `Engineer`, `Support`, `AntiArmor`).
    pub fn set_agent_role(&mut self, agent_index: u32, role: AgentRole) {
        self.role_overrides.insert(agent_index, role);
    }

    /// The game's reading of the bot's weapon in hand (round BOT-40), or `None` when the host cannot read it (the
    /// default ten-round model then paces fire and reloads). Its magazine drives reloads, and its load the bot's
    /// ammunition request.
    pub fn set_weapon_reading(&mut self, agent_index: u32, reading: Option<WeaponReading>) {
        match reading {
            Some(r) => {
                self.weapon_readings.insert(agent_index, r);
            }
            None => {
                self.weapon_readings.remove(&agent_index);
            }
        }
    }

    /// Sets the Return-to-Base (airfield/repair) position for `faction` fixed-wing aircraft.
    pub fn set_faction_rtb(&mut self, faction: FactionId, rtb_pos: Vec3) {
        self.rtb_positions.insert(faction, rtb_pos);
    }

    /// Assigns a skill tier (`Recruit`, `Regular`, `Veteran`, `Elite`) to an agent index.
    pub fn set_skill_tier(&mut self, agent_index: u32, tier: SkillTier) {
        self.skill_overrides.insert(agent_index, tier);
        self.performance_overrides.remove(&agent_index);
        for (&id, st) in &mut self.agents {
            if id.index() == agent_index {
                st.aimer.profile = tier.profile();
            }
        }
    }

    /// Assigns a continuous `AgentPerformanceProfile` (with hard human-fairness caps) to an agent.
    pub fn set_performance_profile(&mut self, agent_index: u32, profile: AgentPerformanceProfile) {
        let skill_prof = profile.to_skill_profile();
        self.performance_overrides.insert(agent_index, profile);
        for (&id, st) in &mut self.agents {
            if id.index() == agent_index {
                st.aimer.profile = skill_prof;
            }
        }
    }

    /// Returns the agent's assigned `AgentPerformanceProfile`, if any.
    #[inline]
    pub fn performance_profile(&self, agent_index: u32) -> Option<AgentPerformanceProfile> {
        self.performance_overrides.get(&agent_index).copied()
    }

    /// Applies bounded in-match momentum (`[-0.05, +0.05]`) to an agent with a performance profile
    /// and updates its live `Aimer` immediately while preserving all human-fairness caps.
    pub fn add_agent_momentum(&mut self, agent_index: u32, delta: f32) {
        if let Some(prof) = self.performance_overrides.get_mut(&agent_index) {
            prof.add_momentum(delta);
            let skill_prof = prof.to_skill_profile();
            for (&id, st) in &mut self.agents {
                if id.index() == agent_index {
                    st.aimer.profile = skill_prof;
                }
            }
        }
    }

    /// Assigns a patrol/navigation objective to an agent index.
    pub fn set_objective(&mut self, agent_index: u32, objective: Vec3) {
        self.default_objectives.insert(agent_index, objective);
        for (&id, st) in &mut self.agents {
            if id.index() == agent_index {
                st.objective = Some(objective);
            }
        }
    }

    #[inline]
    pub fn telemetry(&self) -> &TelemetryLog {
        &self.telemetry
    }

    /// Returns a read-only view of an agent's current `BeliefState` (for testing/inspection).
    pub fn belief_for(&self, agent_id: AgentId) -> Option<&BeliefState> {
        self.agents.get(&agent_id).map(|s| &s.belief)
    }

    fn step_command_layer(&mut self, world: &WorldView<'_>) {
        if self.last_command_tick == Some(world.tick) {
            return;
        }
        self.last_command_tick = Some(world.tick);
        if world.dt_seconds.is_finite() && world.dt_seconds > 0.0 {
            self.clock_s += world.dt_seconds;
        }
        self.debug_draw.clear();

        // Navigation world: recorded nav events, then this tick's vehicle poses.
        if let Some(nw) = self.nav_world.as_deref_mut() {
            for ev in world.events {
                if let nemesis_proto::WorldEvent::Nav(rec) = ev
                    && let Some(nev) = NavEvent::from_record(rec)
                {
                    let _ = nw.apply_event(&nev);
                }
            }
            let mut vehicles = Vec::new();
            for (id, tf) in world.components.transforms.sorted_entries() {
                let domain = world
                    .components
                    .domains
                    .get(id)
                    .copied()
                    .unwrap_or(LocomotionDomain::Foot);
                if matches!(
                    domain,
                    LocomotionDomain::Foot | LocomotionDomain::Stationary
                ) {
                    continue;
                }
                let alive = world
                    .components
                    .flags
                    .get(id)
                    .is_some_and(|f| f.contains(EntityStateFlags::ALIVE))
                    && world
                        .components
                        .health
                        .get(id)
                        .is_none_or(|h| h.current > 0.0);
                vehicles.push(NavVehicleState {
                    entity: id,
                    faction: world
                        .components
                        .factions
                        .get(id)
                        .copied()
                        .unwrap_or(FactionId(0)),
                    domain,
                    position: tf.position,
                    yaw_rad: tf.yaw_rad,
                    velocity: world
                        .components
                        .velocities
                        .get(id)
                        .copied()
                        .unwrap_or(Vec3::ZERO),
                    alive,
                });
            }
            nw.observe(world.tick, &vehicles);
            if world.tick.0.is_multiple_of(300) {
                for map in self.crowding.values_mut() {
                    map.prune(world.tick, 0.02);
                }
            }
        }

        // Online kill-zone learning & zone control tracking.
        for ev in world.events {
            match *ev {
                nemesis_proto::WorldEvent::DamageTaken {
                    victim,
                    attacker,
                    amount,
                    impact_pos,
                } => {
                    // Layer 1 (Death Zones): record victim damage into victim faction's memory.
                    if let Some(&faction) = world.components.factions.get(victim) {
                        let bounds = self.bounds;
                        let cell = (self.cell_size * 2.0).max(2.0);
                        let mem = self
                            .tactical_memories
                            .entry(faction)
                            .or_insert_with(|| TacticalMemory::new(bounds, cell));
                        mem.record_danger(impact_pos, 4.0, (amount / 10.0).clamp(0.5, 6.0));
                    }
                    // Layer 4 (Perches): record successful attacker vantage position.
                    if let Some(att_id) = attacker
                        && let (Some(&att_fac), Some(att_tf)) = (
                            world.components.factions.get(att_id),
                            world.components.transforms.get(att_id),
                        )
                    {
                        let bounds = self.bounds;
                        let cell = (self.cell_size * 2.0).max(2.0);
                        let mem = self
                            .tactical_memories
                            .entry(att_fac)
                            .or_insert_with(|| TacticalMemory::new(bounds, cell));
                        mem.record_perch(att_tf.position, (amount / 20.0).clamp(0.25, 3.0));
                    }
                }
                nemesis_proto::WorldEvent::ZoneControlChanged { zone, owner } => {
                    // A host may report every zone's owner every step (BOT-41: the bfo host did, so every squad
                    // order was invalidated at every plan and the 20 s hysteresis never held). Only a real change
                    // counts.
                    if self.zone_owner_seen.insert(zone, owner) == Some(owner) {
                        continue;
                    }
                    self.game_squads.invalidate_zone(zone);
                    if let Some(z) = self.zone_objectives.get_mut(&zone) {
                        z.owner = owner;
                        z.contested = false;
                    }
                    // Record opponent pressure for all factions that do not own this zone.
                    for &cmd_id in &self.commander_units {
                        if let Some(cmd) = self.command_graph.node(cmd_id)
                            && owner.is_some()
                            && owner != Some(cmd.faction)
                        {
                            self.opponent_models
                                .entry(cmd.faction)
                                .or_default()
                                .record_enemy_activity(zone, 1.0);
                        }
                    }
                }
                _ => {}
            }
        }

        // Layer 3 (Human Routes): sample moving non-autonomous entities into their faction's memory.
        for (ent_id, tf) in world.components.transforms.sorted_entries() {
            let is_bot = self.agents.values().any(|_| false)
                || self.agents.keys().any(|a| a.index() == ent_id.index());
            if !is_bot
                && let Some(&fac) = world.components.factions.get(ent_id)
                && let Some(vel) = world.components.velocities.get(ent_id)
                && vel.length_sq() > 0.25
            {
                let bounds = self.bounds;
                let cell = (self.cell_size * 2.0).max(2.0);
                let mem = self
                    .tactical_memories
                    .entry(fac)
                    .or_insert_with(|| TacticalMemory::new(bounds, cell));
                mem.record_human_route(tf.position, 0.2);
            }
        }

        if self.squad_units.is_empty()
            && self.platoon_units.is_empty()
            && self.commander_units.is_empty()
        {
            return;
        }

        // Update subordinate alive status for any incapacitated agents before pumping messages
        // so leader succession happens immediately even when an agent is no longer ticked.
        let mut status_reports = Vec::new();
        for node in self.command_graph.nodes() {
            if let (Some(agent_id), Some(parent_id)) = (node.bound_agent, node.parent) {
                // Find entity status if known in world components.
                if let Some((ent_id, flags)) = self.find_entity_for_agent(agent_id, world) {
                    let alive = flags.contains(EntityStateFlags::ALIVE)
                        && world
                            .components
                            .health
                            .get(ent_id)
                            .is_none_or(|h| h.current > 0.0);
                    let pos = world
                        .components
                        .transforms
                        .get(ent_id)
                        .map_or(Vec3::ZERO, |t| t.position);
                    let hp = world
                        .components
                        .health
                        .get(ent_id)
                        .map_or(0.0, |h| (h.current / h.max.max(1.0)).clamp(0.0, 1.0));
                    if !alive {
                        self.cover_reservations.release(agent_id);
                        if let Some(st) = self.agents.get_mut(&agent_id) {
                            st.cover.reset();
                        }
                    }
                    status_reports.push(Report {
                        sender: node.id,
                        recipient: parent_id,
                        delivery_tick: world.tick,
                        kind: ReportKind::StatusUpdate {
                            position: pos,
                            health_ratio: hp,
                            alive,
                        },
                    });
                }
            }
        }
        for rep in status_reports {
            self.command_graph.send_report(rep);
        }

        self.command_graph.pump_messages(world.tick);
        self.purge_pictures(world);

        // Refresh faction influence maps from squad SituationPictures (never ground truth).
        for map in self.influence_maps.values_mut() {
            map.decay(0.85);
        }
        for &unit_id in &self.squad_units {
            if let Some(unit) = self.command_graph.node(unit_id)
                && let Some(map) = self.influence_maps.get_mut(&unit.faction)
            {
                for sub in unit.picture.subordinates.values() {
                    if sub.alive {
                        map.stamp(sub.position, 8.0, 0.5, false);
                    }
                }
                for contact in unit.picture.contacts.values() {
                    map.stamp(contact.last_known_pos, 10.0, contact.threat_score, true);
                }
            }
        }

        // Top-down command evaluation: Strategic Commander -> Platoon -> Squad.
        let zones_snapshot: Vec<ZoneObjective> = self.zone_objectives.values().copied().collect();
        let cmd_ids = self.commander_units.clone();
        for cmd_id in cmd_ids {
            let faction = self.command_graph.node(cmd_id).map(|n| n.faction);
            let Some(faction) = faction else {
                continue;
            };
            let Some(inf_map) = self.influence_maps.get(&faction) else {
                continue;
            };
            if zones_snapshot.is_empty()
                || !world
                    .tick
                    .0
                    .is_multiple_of(self.strategic_policy.replan_interval_ticks)
            {
                continue;
            }
            let opp = self.opponent_models.get(&faction);
            let Some(plan) = self.strategic_policy.plan_theatre(
                cmd_id,
                &zones_snapshot,
                inf_map,
                opp,
                self.mode_state.as_ref(),
                &self.command_graph,
            ) else {
                continue;
            };
            let _ = self.strategic_policy.issue_plan(
                cmd_id,
                world.tick,
                &plan,
                &mut self.command_graph,
            );
            // Game squads plan for themselves (`step_game_squads`); keep theirs as the team's plan.
            if self.game_squads.squads(faction).next().is_none() {
                self.team_plans.insert(faction, plan);
            }
        }

        let plt_ids = self.platoon_units.clone();
        for plt_id in plt_ids {
            let _ =
                self.platoon_policy
                    .evaluate_platoon(plt_id, world.tick, &mut self.command_graph);
        }

        self.step_game_squads(world, &zones_snapshot);

        // Run SquadPolicy for each squad unit.
        let Some(nav) = self.nav_grid.as_ref() else {
            return;
        };
        let unit_ids = self.squad_units.clone();
        for unit_id in unit_ids {
            let faction = self.command_graph.node(unit_id).map(|n| n.faction);
            let Some(faction) = faction else {
                continue;
            };
            let Some(inf_map) = self.influence_maps.get(&faction) else {
                continue;
            };
            let bandit = self.tactical_bandits.get(&faction);
            let issued = self.squad_policy.evaluate_unit(
                unit_id,
                world.tick,
                &mut self.command_graph,
                inf_map,
                nav,
                bandit,
            );
            if self.telemetry.is_enabled(TelemetryMask::COMMAND) {
                for ord in issued {
                    let label = match ord.mission {
                        MissionType::HoldPosition(_) => "HoldPosition",
                        MissionType::MoveTo(_) => "MoveTo",
                        MissionType::SuppressArea { .. } => "SuppressArea",
                        MissionType::FlankTarget { .. } => "FlankTarget",
                        MissionType::AssaultObjective(_) => "AssaultObjective",
                    };
                    self.telemetry.push(AgentTraceEvent::CommandOrder {
                        tick: world.tick,
                        order_id: ord.id,
                        issuer: ord.issuer,
                        recipient: ord.recipient,
                        mission_label: label,
                    });
                }
            }
        }
    }

    /// The team plan -> squad orders step (every 10 ticks; the board keeps the 20 s hysteresis), each squad's
    /// order written into its node, and the request boards: expiry and claims (every 15 ticks). Does nothing
    /// without game squads.
    /// Every squad's (and higher echelon's) picture keeps only who is still an enemy of its side: a contact who
    /// changed team (protocol 0.5, round BOT-PROTO-05) leaves every picture of its new side on that tick, and a
    /// contact's recorded side follows the live one.
    fn purge_pictures(&mut self, world: &WorldView<'_>) {
        let ids: Vec<CommandNodeId> = self.command_graph.nodes().map(|n| n.id).collect();
        for id in ids {
            let Some(node) = self.command_graph.node_mut(id) else {
                continue;
            };
            let side = node.faction;
            node.picture
                .contacts
                .retain(|&e, _| !known_teammate(world, side, e));
            for (e, rec) in &mut node.picture.contacts {
                if let Some(&f) = world.components.factions.get(*e) {
                    rec.faction = Some(f);
                }
            }
        }
    }

    /// Plan orders no member could find a path to (round BOT-PERF-2: on MP_012GR the squads kept being sent to an
    /// M-COM on an islet no foot path reaches, and parked there): a failed plan whose goal lies in its squad's plan
    /// order area leaves that objective out of the team's plans for [`NOPATH_DEMOTE_S`] (doubled on each repeat,
    /// up to [`NOPATH_DEMOTE_MAX_S`]), and the squads on it get another at the next plan. A human leader's order
    /// stands.
    fn demote_nopath_orders(&mut self, now_s: f32) {
        for (agent, team, goal) in std::mem::take(&mut self.nopath_reports) {
            let Some(s) = self.game_squads.squad_of_agent(agent) else {
                continue;
            };
            let Some(o) = s.order.filter(|o| o.source != OrderSource::HumanLeader) else {
                continue;
            };
            if goal.distance(o.position) > s.leash_radius_m + NOPATH_ORDER_SLACK_M {
                continue; // a goal of its own (cover, a fight), not the order
            }
            let mark = self.nopath_zones.entry((team, o.zone)).or_default();
            if mark.until_s > now_s {
                continue; // already left out
            }
            mark.strikes = mark.strikes.saturating_add(1);
            let doubling = 2f32.powi(mark.strikes.min(8) as i32 - 1);
            mark.until_s = now_s + (NOPATH_DEMOTE_S * doubling).min(NOPATH_DEMOTE_MAX_S);
            self.game_squads.invalidate_zone_for(team, o.zone);
        }
    }

    /// Whether `team`'s plans leave `zone` out now (no path to it; [`Self::demote_nopath_orders`]).
    pub fn zone_demoted(&self, team: FactionId, zone: ZoneId) -> bool {
        self.nopath_zones
            .get(&(team, zone))
            .is_some_and(|m| m.until_s > self.clock_s)
    }

    fn step_game_squads(&mut self, world: &WorldView<'_>, zones: &[ZoneObjective]) {
        let teams: Vec<FactionId> = self.game_squads.teams().collect();
        if teams.is_empty() {
            return;
        }
        let now_s = self.clock_s;
        // A destroyed objective: every squad order on it is replaced at the next plan.
        let newly_destroyed: Vec<ZoneId> = self
            .mode_state
            .iter()
            .flat_map(|m| m.objectives.iter())
            .filter(|o| {
                o.charge == ChargeState::Destroyed && !self.destroyed_seen.contains(&o.zone)
            })
            .map(|o| o.zone)
            .collect();
        for zone in newly_destroyed {
            self.destroyed_seen.insert(zone);
            self.game_squads.invalidate_zone(zone);
        }
        self.demote_nopath_orders(now_s);
        if world.tick.0.is_multiple_of(10) {
            for &team in &teams {
                let Some(inf) = self.influence_maps.get(&team) else {
                    continue;
                };
                // The mode's profile (round BOT-34) sets the commander's bands; a mode without objectives hunts
                // (round BOT-12, Squad Deathmatch).
                let profile = self.mode_profile(team);
                let hunting = zones.is_empty() && profile.hunt && !self.search_points.is_empty();
                if zones.is_empty() && !hunting {
                    continue;
                }
                let units = self.game_squad_units(team);
                let contacts = self
                    .game_squads
                    .commander(team)
                    .map(|c| team_contacts(&self.command_graph, c))
                    .unwrap_or_default();
                // objectives this team's squads cannot reach now are left out while others remain (round BOT-PERF-2)
                let reachable: Vec<ZoneObjective> = zones
                    .iter()
                    .filter(|z| {
                        self.nopath_zones
                            .get(&(team, z.zone_id))
                            .is_none_or(|m| m.until_s <= now_s)
                    })
                    .copied()
                    .collect();
                let zones_now: &[ZoneObjective] = if reachable.is_empty() {
                    zones
                } else {
                    &reachable
                };
                let plan = if hunting {
                    let visits = self.hunt_visits.entry(team).or_default();
                    record_visits(
                        visits,
                        &self.search_points,
                        &units,
                        now_s,
                        &self.hunt_config,
                    );
                    plan_hunt(
                        &HuntInput {
                            faction: team,
                            contacts: &contacts,
                            units: &units,
                            search: &self.search_points,
                            visits,
                            now_s,
                            phase: profile.phase,
                        },
                        &self.hunt_config,
                    )
                } else {
                    plan_forces(
                        &CommanderInput {
                            faction: team,
                            objectives: zones_now,
                            contacts: &contacts,
                            influence: inf,
                            opponent_model: self.opponent_models.get(&team),
                            units: &units,
                            mode: self.mode_state.as_ref(),
                        },
                        &profile.commander,
                    )
                };
                let missions: BTreeMap<u8, PlannedMission> = plan
                    .tasks
                    .iter()
                    .filter_map(|t| {
                        let zone = t.zone?;
                        let squad = u8::try_from(t.key).ok()?;
                        Some((
                            squad,
                            PlannedMission {
                                zone,
                                position: t.position,
                                kind: if t.tasking == Tasking::Assault {
                                    OrderKind::Attack
                                } else {
                                    OrderKind::Defend
                                },
                                tuning: Some(OrderTuning {
                                    priority: t.priority,
                                    acceptable_risk: t.acceptable_risk,
                                    roe: t.roe,
                                    urgent: t.urgent,
                                }),
                            },
                        ))
                    })
                    .collect();
                // Commitment (round BOT-42): the plan's objective scores and where each squad is, so a squad on
                // its way keeps its objective unless the new one is clearly better or its own is gone.
                let ctx = PlanContext {
                    zone_scores: plan.zones.iter().map(|z| (z.zone, z.score)).collect(),
                    squad_positions: units
                        .iter()
                        .filter_map(|u| Some((u8::try_from(u.key).ok()?, u.position?)))
                        .collect(),
                };
                let actions = self
                    .game_squads
                    .plan_team_committed(team, &missions, &ctx, now_s);
                self.squad_actions.extend(actions);
                self.team_plans.insert(team, plan);
            }
        }
        self.game_squads
            .apply_to_graph(&mut self.command_graph, world.tick);

        if world.tick.0.is_multiple_of(15) {
            for &team in &teams {
                let responders: Vec<Responder> = self
                    .game_squads
                    .squads(team)
                    .flat_map(|s| s.members.iter())
                    .filter_map(|m| {
                        let agent = m.agent?;
                        let &(position, on_foot, _) = self.agent_positions.get(&agent)?;
                        Some(Responder {
                            member: m.member,
                            role: self
                                .role_overrides
                                .get(&agent.index())
                                .copied()
                                .unwrap_or(AgentRole::Rifleman),
                            position,
                            driver_with_free_seat: !on_foot && self.drivers.contains_key(&agent),
                            busy_cost: 0.0,
                        })
                    })
                    .collect();
                let board = self.game_squads.requests_mut(team);
                board.expire(now_s);
                let claims = board.assign(&responders);
                let acks: Vec<CommsEvent> = claims
                    .into_iter()
                    .filter_map(|(id, responder)| {
                        let r = board.get(id)?;
                        Some(CommsEvent::Ack {
                            faction: team,
                            id,
                            responder,
                            requester: r.requester,
                            kind: r.kind,
                        })
                    })
                    .collect();
                for e in acks {
                    self.push_comms(e);
                }
            }
        }
    }

    /// `team`'s game squads with members as the commander's units (key: the squad id): each bot counts by its
    /// reported status in the squad node's picture (a dead bot 0, a wounded one partly, no report: fit), each human
    /// 1; the position is the mean of the bots' last decided positions; contacts are the squad picture's.
    fn game_squad_units(&self, team: FactionId) -> Vec<ForceUnit> {
        let graph = &self.command_graph;
        self.game_squads
            .squads(team)
            .filter(|s| !s.members.is_empty())
            .map(|s| {
                let picture = graph.node(s.node).map(|n| &n.picture);
                let mut strength = 0.0f32;
                let mut alive_positions = Vec::new();
                for m in &s.members {
                    let Some(agent) = m.agent else {
                        strength += 1.0;
                        continue;
                    };
                    let status = graph
                        .node_for_agent(agent)
                        .and_then(|n| picture.and_then(|p| p.subordinates.get(&n)));
                    match status {
                        Some(st) if !st.alive => {}
                        Some(st) => strength += 0.5 + 0.5 * st.health_ratio.clamp(0.0, 1.0),
                        None => strength += 1.0,
                    }
                    if status.is_none_or(|st| st.alive)
                        && let Some(&(pos, _, _)) = self.agent_positions.get(&agent)
                    {
                        alive_positions.push(pos);
                    }
                }
                let contacts: Vec<Vec3> = picture
                    .map(|p| {
                        p.contacts
                            .values()
                            .filter(|c| c.faction != Some(team))
                            .map(|c| c.last_known_pos)
                            .collect()
                    })
                    .unwrap_or_default();
                ForceUnit {
                    key: u32::from(s.squad),
                    position: mean(alive_positions.into_iter()),
                    strength,
                    full_strength: s.members.len() as f32,
                    contacts: contacts.len(),
                    contact_centroid: mean(contacts.into_iter()),
                }
            })
            .collect()
    }

    /// The position of the open request the bot driven by `agent` claimed.
    fn claimed_request_goal(&self, agent: AgentId) -> Option<Vec3> {
        let (team, member) = self.game_squads.member_of_agent(agent)?;
        self.game_squads
            .requests(team)?
            .claim_of(member.member)
            .map(|r| r.position)
    }

    /// A bot in a game squad asks its team for a medic (health below 50 % with no friendly medic within 15 m).
    fn post_bot_request(
        &mut self,
        agent: AgentId,
        my_pos: Vec3,
        health_ratio: f32,
        on_foot: bool,
        objective: Option<Vec3>,
        now_s: f32,
    ) {
        let Some((team, member)) = self.game_squads.member_of_agent(agent) else {
            return;
        };
        let ammo_ratio = self
            .weapon_readings
            .get(&agent.index())
            .map_or(1.0, WeaponReading::ammo_ratio);
        let medic_near = self.agent_positions.iter().any(|(&other, &(pos, _, fac))| {
            other != agent
                && fac == team
                && pos.distance(my_pos) <= 15.0
                && self.role_overrides.get(&other.index()) == Some(&AgentRole::Medic)
        });
        let need = bot_request_need(&BotNeeds {
            health_ratio,
            medic_near,
            ammo_ratio,
            vehicle_health_ratio: None,
            objective_distance_m: objective.map_or(0.0, |o| o.distance(my_pos)),
            in_vehicle: !on_foot,
            ride_available: self.drivers.iter().any(|(&a, &(pos, fac, _))| {
                a != agent && fac == team && pos.distance(my_pos) <= RequestKind::Ride.range_m()
            }),
        });
        if let Some(kind) = need {
            let board = self.game_squads.requests_mut(team);
            let fresh = !board
                .open()
                .any(|r| r.requester == member.member && r.kind == kind);
            let id = board.post(member.member, kind, my_pos, None, now_s);
            if fresh {
                self.push_comms(CommsEvent::Request {
                    faction: team,
                    id,
                    requester: member.member,
                    kind,
                });
            }
        }
    }

    fn find_entity_for_agent(
        &self,
        agent_id: AgentId,
        world: &WorldView<'_>,
    ) -> Option<(nemesis_proto::EntityId, EntityStateFlags)> {
        // Match by deterministic slot index for active/dead entities in Phase 3.
        let target_id = nemesis_proto::EntityId::new(agent_id.index(), 0);
        world
            .components
            .flags
            .get(target_id)
            .copied()
            .map(|f| (target_id, f))
    }

    fn ensure_nav_grid(&mut self, spatial: &SpatialProxy) {
        let obs_count = spatial.obstacle_count();
        match &mut self.nav_grid {
            Some(grid) if self.last_obstacle_count != obs_count => {
                grid.rebuild_from_spatial(spatial);
                self.last_obstacle_count = obs_count;
                // Invalidate cached paths so agents can immediately use newly opened shortcuts.
                for st in self.agents.values_mut() {
                    st.active_goal = None;
                    st.follower.clear();
                }
            }
            None => {
                let grid = NavGrid2D::from_spatial(
                    self.bounds,
                    self.cell_size,
                    self.agent_radius,
                    self.plane_z,
                    spatial,
                );
                self.nav_grid = Some(grid);
                self.last_obstacle_count = obs_count;
            }
            _ => {}
        }
    }
}

struct TaskExecCtx<'a> {
    my_pos: Vec3,
    domain: LocomotionDomain,
    target_goal: Option<Vec3>,
    desired_speed: f32,
    crouch: bool,
    force_replan: bool,
    follower: &'a mut PathFollower,
    active_goal: &'a mut Option<Vec3>,
    nav: &'a NavGrid2D,
    nav_mesh: Option<&'a NavMesh>,
    memory: Option<&'a TacticalMemory>,
    intents: &'a mut AgentIntents,
}

fn task_plan_if_needed(ctx: &mut TaskExecCtx<'_>) -> TaskStatus {
    let Some(goal) = ctx.target_goal else {
        return TaskStatus::Failed;
    };
    let goal_changed = match *ctx.active_goal {
        Some(prev) => prev.distance(goal) > 1.0,
        None => true,
    };
    let needs_plan = goal_changed || !ctx.follower.has_active_path() || ctx.follower.is_stuck();
    if needs_plan && (ctx.force_replan || !ctx.follower.has_active_path() || goal_changed) {
        let maybe_path = if let Some(mesh) = ctx.nav_mesh {
            mesh.find_path(ctx.my_pos, goal, ctx.domain)
        } else {
            let mem = ctx.memory;
            ctx.nav
                .find_path_with_cost(ctx.my_pos, goal, ctx.domain, |p| {
                    mem.map_or(0.0, |m| m.danger_penalty_at(p))
                })
        };
        if let Some(path) = maybe_path {
            ctx.follower.set_path(path);
            *ctx.active_goal = Some(goal);
            TaskStatus::Succeeded
        } else {
            TaskStatus::Failed
        }
    } else {
        TaskStatus::Succeeded
    }
}

fn task_follow_path(ctx: &mut TaskExecCtx<'_>) -> TaskStatus {
    if let Some(dir) = ctx.follower.steer(ctx.my_pos) {
        ctx.intents.locomotion.move_dir = dir;
        ctx.intents.locomotion.desired_speed = ctx.desired_speed;
        ctx.intents.locomotion.crouch = ctx.crouch;
        TaskStatus::Running
    } else {
        ctx.intents.locomotion.move_dir = Vec3::ZERO;
        ctx.intents.locomotion.desired_speed = 0.0;
        ctx.intents.locomotion.crouch = ctx.crouch;
        TaskStatus::Succeeded
    }
}

/// Suppression per round fired at an agent (FIX-T6-BOTS): it decays 0.02 a tick, so with a round every 8 ticks
/// (the weapon model's fire interval) sustained fire builds it up (0.4 after about five rounds) and one round does not.
pub const INCOMING_FIRE_SUPPRESSION: f32 = 0.25;
/// Rounds fired from farther than this (metres) do not suppress.
pub const INCOMING_FIRE_MAX_M: f32 = 120.0;

impl AgentController for TacticalAgentManager {
    /// The command layer (and with it the navigation world's events) runs even when no agent is active: events
    /// reported while every bot is dead or before the first spawn (a level's load) reach the nav world.
    fn begin_tick(&mut self, world: &WorldView<'_>) {
        // Last tick's own-agent cues and team spots become what perception reads this tick (every observer sees
        // the same, whatever the agents' order).
        for (e, c) in std::mem::take(&mut self.next_cues) {
            self.cues.insert(e, c);
        }
        self.incoming_fire = std::mem::take(&mut self.next_incoming_fire);
        for (team, spots) in std::mem::take(&mut self.next_spots) {
            self.team_spots.entry(team).or_default().extend(spots);
        }
        let window = self.sensor.detection.spot_window_s;
        let dt = world.dt_seconds.max(1e-4);
        for spots in self.team_spots.values_mut() {
            spots.retain(|_, t| (world.tick.0.saturating_sub(t.0) as f32) * dt <= window);
        }
        self.ensure_nav_grid(world.spatial);
        self.area_blocks.set_now(world.tick.0);
        self.step_command_layer(world);
    }

    fn decide(
        &mut self,
        agent: &AgentRecord,
        rng: &mut DeterministicRng,
        world: &WorldView<'_>,
        is_budgeted_replan: bool,
    ) -> AgentCommand {
        self.ensure_nav_grid(world.spatial);
        self.step_command_layer(world);

        let my_tf = world
            .components
            .transforms
            .get(agent.entity_id)
            .copied()
            .unwrap_or_default();
        let my_pos = my_tf.position;
        let my_vel = world
            .components
            .velocities
            .get(agent.entity_id)
            .copied()
            .unwrap_or(Vec3::ZERO);
        let my_faction = world
            .components
            .factions
            .get(agent.entity_id)
            .copied()
            .unwrap_or(FactionId(0));
        let domain = world
            .components
            .domains
            .get(agent.entity_id)
            .copied()
            .unwrap_or(LocomotionDomain::Foot);
        let role = self
            .role_overrides
            .get(&agent.agent_id.index())
            .copied()
            .unwrap_or(AgentRole::Rifleman);
        let health_ratio = world
            .components
            .health
            .get(agent.entity_id)
            .map_or(1.0, |h| (h.current / h.max.max(1.0)).clamp(0.0, 1.0));

        // Game squads: this agent's position for the request board, and its own requests.
        let on_foot = domain == LocomotionDomain::Foot;
        self.agent_positions
            .insert(agent.agent_id, (my_pos, on_foot, my_faction));
        let squad_order = self
            .game_squads
            .squad_of_agent(agent.agent_id)
            .and_then(|s| s.order.map(|o| (o.position, s.leash_radius_m)));
        let claimed_goal = self.claimed_request_goal(agent.agent_id);
        if world.tick.0.is_multiple_of(30) {
            let now_s = self.clock_s;
            let objective = squad_order
                .map(|(p, _)| p)
                .or_else(|| self.agents.get(&agent.agent_id).and_then(|s| s.objective));
            self.post_bot_request(
                agent.agent_id,
                my_pos,
                health_ratio,
                on_foot,
                objective,
                now_s,
            );
        }

        // Ensure agent is attached to its assigned squad CommandNode (if any).
        if self.command_graph.node_for_agent(agent.agent_id).is_none()
            && let Some(&squad_id) = self.squad_assignments.get(&agent.agent_id.index())
        {
            self.command_graph
                .attach_agent(agent.agent_id, my_faction, Some(squad_id));
        }

        let agent_node_id = self.command_graph.node_for_agent(agent.agent_id);
        let parent_squad_id = agent_node_id
            .and_then(|nid| self.command_graph.node(nid))
            .and_then(|n| n.parent);
        let active_order = agent_node_id
            .and_then(|nid| self.command_graph.node(nid))
            .and_then(|n| n.active_order);

        // Collect squad-shared contacts (non-omniscient radio intel) before borrowing self.agents.
        let shared_contacts: Vec<_> = parent_squad_id
            .and_then(|pid| self.command_graph.node(pid))
            .map(|p| p.picture.contacts.values().copied().collect())
            .unwrap_or_default();

        let default_obj = self
            .default_objectives
            .get(&agent.agent_id.index())
            .copied();
        let perf_profile = self
            .performance_overrides
            .get(&agent.agent_id.index())
            .copied();
        let skill_profile = perf_profile.map_or_else(
            || {
                self.skill_overrides
                    .get(&agent.agent_id.index())
                    .copied()
                    .unwrap_or(SkillTier::Regular)
                    .profile()
            },
            |p| p.to_skill_profile(),
        );
        let readiness = perf_profile.map_or(0.5, |p| p.effective_readiness());
        // A pilot's hands follow the bot's skill (round BOT-15).
        let pilot_skill = perf_profile.map_or_else(
            || match self
                .skill_overrides
                .get(&agent.agent_id.index())
                .copied()
                .unwrap_or(SkillTier::Regular)
            {
                SkillTier::Recruit => 0.2,
                SkillTier::Regular => 0.45,
                SkillTier::Veteran => 0.65,
                SkillTier::Elite => 0.85,
            },
            |p| p.effective_skill(),
        );
        // The mode's behaviour band and information rules for this bot's team (round BOT-34).
        let mode_band = self.mode_profile(my_faction);
        // Route spots teammates are mining (round BOT-TARGET-DOMAIN-2): one engineer per spot.
        let mine_taken: Vec<Vec3> = if self
            .mine_rounds
            .get(&agent.agent_id.index())
            .is_some_and(|&n| n > 0)
        {
            self.agents
                .iter()
                .filter(|(a, _)| {
                    **a != agent.agent_id
                        && self
                            .agent_positions
                            .get(a)
                            .is_some_and(|p| p.2 == my_faction)
                })
                .filter_map(|(_, s)| s.mines.spot().map(|sp| sp.pos))
                .collect()
        } else {
            Vec::new()
        };
        let st = self.agents.entry(agent.agent_id).or_insert_with(|| {
            PerAgentState::new(
                default_obj,
                skill_profile,
                u64::from(agent.agent_id.index()).wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ 0x20,
            )
        });

        // Tick weapon cooldown, reload timer, and suppression decay; then the game's own magazine (round BOT-40).
        st.weapon.tick_decay();
        if let Some(&r) = self.weapon_readings.get(&agent.agent_id.index()) {
            st.weapon.sync(r);
        } else {
            // No reading now (a seat without a gun of its own; round BOT-45b): the stale one is dropped.
            st.weapon.forget_game();
        }
        for ev in world.events {
            match *ev {
                nemesis_proto::WorldEvent::DamageTaken { victim, .. }
                    if victim == agent.entity_id =>
                {
                    st.weapon.add_suppression(0.45);
                    // Being hit throws the aim off (round BOT-20).
                    st.aimer.flinch(world.tick, world.dt_seconds, rng);
                }
                nemesis_proto::WorldEvent::SoundEmitted {
                    source,
                    position,
                    loudness,
                } if source != Some(agent.entity_id)
                    && source.and_then(|s| world.components.factions.get(s).copied())
                        != Some(my_faction)
                    && my_pos.distance(position) <= 18.0 * loudness.max(0.5) =>
                {
                    st.weapon.add_suppression(0.15);
                }
                _ => {}
            }
        }
        // Shot at last tick (FIX-T6-BOTS): every round fired at this agent suppresses like a nearby enemy shot. Before,
        // a host that reports hits but no gunfire sounds (OPFOR) left suppression to hits alone, so a bot was "under
        // fire" only for 1.5 s after a hit and almost never in cover (LIVE-TRAIN-6 MP_005: 20 s in cover under fire
        // against 486 s in the open).
        if let Some(&n) = self.incoming_fire.get(&agent.entity_id) {
            st.weapon
                .add_suppression(INCOMING_FIRE_SUPPRESSION * n.min(4) as f32);
        }
        // Perch bookkeeping (NavWorld mode): hits dealt from the perch, and being hit while holding it.
        if self.nav_world.is_some() && st.perch.perch.is_some() {
            for ev in world.events {
                if let nemesis_proto::WorldEvent::DamageTaken {
                    victim, attacker, ..
                } = *ev
                {
                    if victim == agent.entity_id && st.perch.holding() {
                        st.perch.compromised = true;
                    }
                    if attacker == Some(agent.entity_id) && st.perch.holding() {
                        st.perch.hits_dealt += 1;
                    }
                }
            }
        }

        let prof_perception = nemesis_core::prof::scope(nemesis_core::prof::Phase::Perception);
        // 1. Update non-omniscient BeliefState from local sensors + squad radio reports.
        let ctx = PerceptionContext {
            concealment: self.concealment.as_ref(),
            grass: self.grass_view,
            cues: Some(&self.cues),
            // Hardcore: no team spot markers, so a teammate's spot tells this bot nothing (BOT-34).
            spots: if mode_band.info.spot_markers {
                self.team_spots.get(&my_faction)
            } else {
                None
            },
            sight: self.nav_world.as_deref(),
            seat_eyes: Some(&self.seat_eyes),
        };
        st.belief
            .update_with(agent.entity_id, my_faction, &self.sensor, world, &ctx);
        for rep_contact in shared_contacts {
            // A callout of someone now on this agent's side (it changed team since; protocol 0.5) is stale.
            if !known_teammate(world, my_faction, rep_contact.entity_id) {
                st.belief.ingest_report(rep_contact, world.tick);
            }
        }

        // Report directly sensed contacts upward to parent squad CommandNode.
        // Low-readiness agents spot/callout slightly less frequently (every other tick),
        // while keeping perception 100% non-omniscient and deterministic.
        let can_spot_this_tick = readiness >= 0.35 || world.tick.0.is_multiple_of(2);
        if can_spot_this_tick
            && let (Some(sender), Some(recipient)) = (agent_node_id, parent_squad_id)
        {
            for rec in st.belief.contacts() {
                // Noticed-only sightings (awareness below 1.0) are not called out (ROADMAP 11.3).
                let noticed_only = rec.source == ContactSource::Visual && !rec.currently_visible;
                if rec.source != ContactSource::Report
                    && !noticed_only
                    && rec.last_sensed_tick == world.tick
                {
                    self.command_graph.send_report(Report {
                        sender,
                        recipient,
                        delivery_tick: world.tick.next(),
                        kind: ReportKind::ContactSighted(*rec),
                    });
                }
            }
        }

        // Target choice by vehicle domain (round BOT-TARGET-DOMAIN): a soldier on foot fights what his kit can hurt
        // (DICE's weapon strengths per target class, crate::target_domain), with the launcher if that is the stronger
        // weapon; armour he cannot hurt is watched and hidden from, not shot at. A seated agent fights with its seat's
        // gun as before.
        drop(prof_perception);
        let prof_targeting = nemesis_core::prof::scope(nemesis_core::prof::Phase::Targeting);
        let aware = st.belief.primary_threat().copied();
        let on_foot_kit = domain == LocomotionDomain::Foot
            && !world
                .components
                .flags
                .get(agent.entity_id)
                .is_some_and(|f| f.contains(EntityStateFlags::IN_VEHICLE));
        let mut fight_arm = Some(Arm::Primary);
        let mut armour_threat = false;
        let mut primary_class = TargetClass::Infantry;
        // Mine traffic (round BOT-TARGET-DOMAIN-2): an enemy ground vehicle seen driving is remembered by the team
        // where it drove (crate::mines), whoever saw it.
        {
            let routes = self.routes.entry(my_faction).or_default();
            for c in st.belief.contacts().filter(|c| c.currently_visible) {
                let ground = world.components.domains.get(c.entity_id).is_some_and(|d| {
                    matches!(
                        d,
                        LocomotionDomain::Wheeled
                            | LocomotionDomain::Tracked
                            | LocomotionDomain::Amphibious
                    )
                });
                if ground {
                    routes.observe(
                        c.entity_id,
                        c.last_known_pos,
                        c.last_known_vel,
                        self.clock_s,
                    );
                }
            }
        }
        // A seat's own guns as the host read them (round BOT-TARGET-DOMAIN-2): a seated agent on the ground or the
        // water picks its target and its gun by them as a soldier on foot does by his kit. Aircraft keep their
        // pilots' own target rules (crate::flight).
        let seat_arms = (!on_foot_kit
            && world
                .components
                .flags
                .get(agent.entity_id)
                .is_some_and(|f| f.contains(EntityStateFlags::IN_VEHICLE))
            && !matches!(
                domain,
                LocomotionDomain::RotaryAir | LocomotionDomain::FixedWingAir
            ))
        .then(|| self.seat_arms.get(&agent.agent_id.index()).copied())
        .flatten()
        .filter(SeatArms::armed);
        let primary = if on_foot_kit || seat_arms.is_some() {
            // A contact's class is read while it is seen, even only noticed (a tank's shape is seen before the
            // soldier is sure of it), and remembered while it is not (never omniscient). A contact never seen
            // (heard, called out) counts as infantry.
            for c in st.belief.contacts() {
                if c.currently_visible
                    || (c.source == ContactSource::Visual && c.last_sensed_tick == world.tick)
                {
                    st.seen_class.insert(
                        c.entity_id,
                        live_class(&self.seat_classes, world, c.entity_id),
                    );
                }
            }
            let belief = &st.belief;
            st.seen_class.retain(|e, _| belief.knows(*e));
            // The kit's own DICE data as the host read it, else the role's kit.
            let kit = self
                .kit_arms
                .get(&agent.agent_id.index())
                .copied()
                .unwrap_or_else(|| KitArms::for_role(role));
            let launcher_ready = self
                .launcher_rounds
                .get(&agent.agent_id.index())
                .is_none_or(|&n| n > 0);
            let arm_for = |class: TargetClass, dist: f32| match seat_arms {
                Some(s) => s.arm_for(class, dist),
                None => kit.arm_for(class, dist, launcher_ready),
            };
            let mut best: Option<(crate::perception::ContactRecord, TargetClass, Arm, f32)> = None;
            let mut armour: Option<(crate::perception::ContactRecord, TargetClass)> = None;
            for c in st.belief.contacts() {
                let class = st.seen_class.get(&c.entity_id).copied().unwrap_or_default();
                let dist = my_pos.distance(c.last_known_pos);
                match arm_for(class, dist) {
                    Some((arm, strength)) => {
                        let score = c.threat_score * target_weight(class, strength);
                        let better = best.is_none_or(|b| {
                            score > b.3 || (score == b.3 && c.threat_score > b.0.threat_score)
                        });
                        if better {
                            best = Some((*c, class, arm, score));
                        }
                    }
                    None => {
                        if class.is_vehicle()
                            && c.currently_visible
                            && dist <= ARMOUR_COVER_M
                            && armour.is_none_or(|a| c.threat_score > a.0.threat_score)
                        {
                            armour = Some((*c, class));
                        }
                    }
                }
            }
            match (best, armour) {
                // A target in sight to fight, or no armour to hide from.
                (Some(b), a) if b.0.currently_visible || a.is_none() => {
                    fight_arm = Some(b.2);
                    primary_class = b.1;
                    Some(b.0)
                }
                // Armour it cannot hurt in sight: it holds fire and, on foot, takes cover from it.
                (_, Some(a)) => {
                    fight_arm = None;
                    armour_threat = on_foot_kit;
                    primary_class = a.1;
                    Some(a.0)
                }
                // Nothing of use to fight: the most threatening contact is watched, not shot.
                _ => {
                    fight_arm = None;
                    if let Some(a) = aware {
                        primary_class =
                            st.seen_class.get(&a.entity_id).copied().unwrap_or_default();
                    }
                    aware
                }
            }
        } else {
            if let Some(a) = aware {
                primary_class = live_class(&self.seat_classes, world, a.entity_id);
            }
            aware
        };
        match primary {
            Some(p) => {
                self.target_choices.insert(
                    agent.agent_id,
                    TargetChoice {
                        target: p.entity_id,
                        class: primary_class,
                        arm: fight_arm,
                    },
                );
            }
            None => {
                self.target_choices.remove(&agent.agent_id);
            }
        }
        drop(prof_targeting);
        if self.telemetry.is_enabled(TelemetryMask::PERCEPTION) {
            self.telemetry.push(AgentTraceEvent::Perception {
                tick: world.tick,
                agent: agent.agent_id,
                contact_count: st.belief.contact_count(),
                has_visible_threat: primary.is_some_and(|p| p.currently_visible),
            });
        }

        let Some(nav) = self.nav_grid.as_ref() else {
            return AgentIntents::default().into_command(agent.agent_id, agent.entity_id);
        };

        // Specialized non-infantry domain controllers (FixedWingAir, RotaryAir, Naval)
        // and Foot aerial parachute drops bypass ground-infantry cover/A* logic cleanly.
        if matches!(
            domain,
            LocomotionDomain::FixedWingAir | LocomotionDomain::RotaryAir | LocomotionDomain::Naval
        ) {
            let mut intents = AgentIntents::default();
            let goal = st.objective.unwrap_or(my_pos);
            match domain {
                LocomotionDomain::FixedWingAir => {
                    let rtb = self.rtb_positions.get(&my_faction).copied();
                    drive_fixed_wing(
                        FixedWingState {
                            pos: my_pos,
                            yaw: my_tf.yaw_rad,
                            vel: my_vel,
                            health_ratio,
                            target_pos: goal,
                            rtb_pos: rtb,
                        },
                        primary.as_ref(),
                        &mut intents,
                    );
                }
                LocomotionDomain::RotaryAir => {
                    drive_rotary_wing(
                        my_pos,
                        my_tf.yaw_rad,
                        self.plane_z + 25.0,
                        goal,
                        primary.as_ref(),
                        &mut intents,
                    );
                }
                LocomotionDomain::Naval => {
                    drive_naval_craft(my_pos, my_tf.yaw_rad, goal, 4.0, &mut intents);
                }
                _ => {}
            }
            return intents.into_command(agent.agent_id, agent.entity_id);
        }

        if domain == LocomotionDomain::Foot && self.nav_world.is_none() {
            let mut chute_intents = AgentIntents::default();
            chute_intents.aim.aim_dir = st.aimer.current();
            if evaluate_parachute_drop(
                my_pos,
                my_vel,
                self.plane_z,
                st.objective,
                &mut chute_intents,
            ) {
                return chute_intents.into_command(agent.agent_id, agent.entity_id);
            }
        }

        // 2. Utility Arbitration ("What" to do), with deconflicted cover reservation,
        // reload-in-cover desire, suppression pressure, and `combat_readiness` tactical discipline.
        let recently_hit = st.belief.recently_damaged(world.tick, 45);
        let reloading_or_empty = st.weapon.is_reloading() || st.weapon.needs_reload();
        let high_suppression = st.weapon.suppression >= 0.4;
        let cover_hp_threshold = 0.58 + 0.24 * readiness;
        // Dynamic cover through the navigation world (round BOT-44): on foot, the navigation world's baked cover or
        // the run-time fallback, held by the cover state machine (crate::cover). Without a navigation world the
        // simple world's obstacle boxes, as before.
        let seated_now = world
            .components
            .flags
            .get(agent.entity_id)
            .is_some_and(|f| f.contains(EntityStateFlags::IN_VEHICLE));
        let nav_cover = self.nav_world.is_some() && domain == LocomotionDomain::Foot && !seated_now;
        let cover_tuning = self.cover_tuning;
        let under_fire = recently_hit || high_suppression;
        let holding_cover = nav_cover && st.cover.active();
        let need_cover_check = primary.is_some()
            && (health_ratio < cover_hp_threshold
                || recently_hit
                || reloading_or_empty
                || high_suppression
                || holding_cover
                || armour_threat);
        let pressure = nav_cover
            && squad_order
                .map(|(p, _)| p)
                .or(st.objective)
                .is_some_and(|o| {
                    Vec3::new(o.x - my_pos.x, o.y - my_pos.y, 0.0).length()
                        <= cover_tuning.pressure_radius_m
                });
        st.cover.ensure_seed(
            u64::from(agent.agent_id.index()).wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ 0x44,
        );

        // The scores that do not depend on a cover spot, first: a spot is searched for and claimed only when taking
        // cover would win the arbitration (FIX-T6-BOTS). Claimed first, a spot that lost to an order or the fight
        // the same tick was left as superseded at once (LIVE-TRAIN-6 MP_005: 1,108 of 1,124 superseded leaves were
        // on the claim tick, 75% of all claims).
        let risk_mod = active_order.map_or(0.0, |o| o.acceptable_risk * 0.25);
        let reload_bonus = if reloading_or_empty { 0.45 } else { 0.0 };
        let readiness_cover_bonus = (readiness - 0.5) * 0.20;
        let personal_cover_bias = self
            .cover_bias
            .get(&agent.agent_id.index())
            .copied()
            .unwrap_or(0.0);
        let pressure_penalty = if pressure {
            cover_tuning.pressure_penalty
        } else {
            0.0
        };
        // Without the hold bonus (added below once a spot is held).
        let cover_score_base = 0.55
            + (1.0 - health_ratio) * 0.75
            + if recently_hit { 0.40 } else { 0.0 }
            + st.weapon.suppression * 0.35
            + reload_bonus
            + readiness_cover_bonus
            + mode_band.agent.cover_bias
            + personal_cover_bias
            + if armour_threat {
                ARMOUR_COVER_BONUS
            } else {
                0.0
            }
            - pressure_penalty
            - risk_mod;

        let engage_score = match primary {
            Some(p) if p.currently_visible && fight_arm.is_some() => {
                0.75 + 0.25 * p.threat_score.min(1.0)
            }
            _ => 0.0,
        };

        let order_compliance = 0.80 + 0.35 * readiness + mode_band.agent.compliance_bias;
        let order_score = active_order.map_or(0.0, |o| {
            order_compliance
                * match o.mission {
                    MissionType::FlankTarget { .. } => 0.90 * o.priority,
                    MissionType::SuppressArea { .. } => 0.72 * o.priority,
                    MissionType::AssaultObjective(_) | MissionType::MoveTo(_) => 0.60 * o.priority,
                    MissionType::HoldPosition(_) => 0.50 * o.priority,
                }
        });

        // A game squad's order pulls harder the farther the member is outside the order area (the leash).
        let order_score = squad_order.map_or(order_score, |(pos, radius)| {
            let radius = radius * mode_band.agent.leash_scale;
            order_score * (leash_factor(my_pos.distance(pos), radius) / 0.6).min(1.8)
        });

        let investigate_score = match primary {
            Some(p) if !p.currently_visible && p.confidence > 0.2 && fight_arm.is_some() => {
                (0.75 + 0.40 * readiness) * 0.55 * p.confidence * mode_band.agent.investigate_scale
            }
            _ => 0.0,
        };

        let objective_score = if st.objective.is_some() { 0.35 } else { 0.05 };
        let candidates_with = |take_cover_score: f32| {
            [
                UtilityScore {
                    intent: TacticalIntent::TakeCover,
                    label: "TakeCover",
                    score: take_cover_score,
                },
                UtilityScore {
                    intent: TacticalIntent::EngageThreat,
                    label: "EngageThreat",
                    score: engage_score,
                },
                UtilityScore {
                    intent: TacticalIntent::ExecuteOrder,
                    label: "ExecuteOrder",
                    score: order_score,
                },
                UtilityScore {
                    intent: TacticalIntent::InvestigateContact,
                    label: "InvestigateContact",
                    score: investigate_score,
                },
                UtilityScore {
                    intent: TacticalIntent::MoveToObjective,
                    label: "MoveToObjective",
                    score: objective_score,
                },
            ]
        };
        // Would cover win this tick if a spot were found (the claim tick has no hold bonus)? Asked of a copy, so the
        // arbitration's own state (its hysteresis) moves only with the real choice below.
        let cover_would_win = {
            let mut probe = st.arbitrator;
            probe
                .select(&candidates_with(cover_score_base.max(0.0)))
                .is_some_and(|c| c.intent == TacticalIntent::TakeCover)
        };

        let prof_cover = nemesis_core::prof::scope(nemesis_core::prof::Phase::Cover);
        let cover_pos = if nav_cover {
            match (primary, self.nav_world.as_deref()) {
                (Some(p), Some(nw)) => {
                    let version = nw.version();
                    if st.cover.active() {
                        let _ = st.cover.validate(
                            nw,
                            p.last_known_pos,
                            world.tick,
                            version,
                            &cover_tuning,
                        );
                    }
                    if need_cover_check
                        && cover_would_win
                        && !st.cover.active()
                        && st.cover.may_search(world.tick)
                    {
                        let me = agent.agent_id;
                        let reservations = &self.cover_reservations;
                        let taken = |q: Vec3| reservations.is_taken(me, q);
                        let prefer_full = health_ratio < cover_hp_threshold || reloading_or_empty;
                        let found = search_cover(
                            nw,
                            my_pos,
                            p.last_known_pos,
                            &cover_tuning,
                            prefer_full,
                            &taken,
                        )
                        .or_else(|| {
                            // The simple world's obstacle boxes, where a host has them.
                            self.cover_reservations
                                .claim_cover(
                                    CoverQuery {
                                        agent: agent.agent_id,
                                        agent_pos: my_pos,
                                        threat_pos: p.last_known_pos,
                                        domain,
                                        search_radius: cover_tuning.search_radius_m,
                                    },
                                    world.spatial,
                                    nav,
                                )
                                .map(|pos| CoverSpot {
                                    pos,
                                    face: Vec3::new(
                                        p.last_known_pos.x - pos.x,
                                        p.last_known_pos.y - pos.y,
                                        0.0,
                                    )
                                    .normalize_or_zero(),
                                    height: 1.6,
                                    full: true,
                                    destructible: false,
                                    exposure: 0,
                                    source: CoverSource::Obstacle,
                                    peek: None,
                                })
                        });
                        match found {
                            Some(spot) => st.cover.claim(spot, world.tick, version),
                            None => st.cover.search_failed(world.tick, &cover_tuning),
                        }
                    }
                }
                _ => {
                    if st.cover.active() {
                        st.cover
                            .leave(CoverEnd::Recovered, world.tick, &cover_tuning);
                    }
                }
            }
            match st.cover.spot {
                Some(s) => self.cover_reservations.claim_point(agent.agent_id, s.pos),
                None => self.cover_reservations.release(agent.agent_id),
            }
            st.cover.spot.map(|s| s.pos)
        } else if need_cover_check {
            primary.and_then(|p| {
                self.cover_reservations.claim_cover(
                    CoverQuery {
                        agent: agent.agent_id,
                        agent_pos: my_pos,
                        threat_pos: p.last_known_pos,
                        domain,
                        search_radius: 25.0,
                    },
                    world.spatial,
                    nav,
                )
            })
        } else {
            self.cover_reservations.release(agent.agent_id);
            None
        };

        drop(prof_cover);
        // From the tick after the claim, running to the spot as well as at it (FIX-T5-BOTS: given only at the spot,
        // the run was given up whenever the fight scored a little higher; MP_005 had 3 arrivals in 15 minutes).
        let hold_bonus = if nav_cover {
            st.cover.hold_bonus(world.tick, &cover_tuning)
        } else {
            0.0
        };
        let take_cover_score = if cover_pos.is_some() && need_cover_check {
            (cover_score_base + hold_bonus).max(0.0)
        } else {
            0.0
        };
        let candidates = candidates_with(take_cover_score);

        let chosen = st.arbitrator.select(&candidates);
        let chosen_intent = chosen.map_or(TacticalIntent::MoveToObjective, |c| c.intent);

        if self.telemetry.is_enabled(TelemetryMask::DECISION) {
            self.telemetry.push(AgentTraceEvent::UtilityDecision {
                tick: world.tick,
                agent: agent.agent_id,
                chosen: chosen.map_or("None", |c| c.label),
                scores: candidates.iter().map(|c| (c.label, c.score)).collect(),
            });
        }

        // 3. Hierarchical Task Execution ("How") across orthogonal channels.
        let mut intents = AgentIntents::default();
        // A tick that sets no aim keeps the current one (FIX-T5-BOTS): the channel's default is +x, so a bot standing
        // with nothing in sight (or any branch that left the aim alone) snapped its view to +x and back the next
        // time the aimer turned it (LIVE-TRAIN-5: 216 snaps on MP_005, 196 on MP_004, 32 on Wake with 0 fights).
        intents.aim.aim_dir = st.aimer.current();

        // Evaluate kit/support role behaviors (Medic heal/revive, Engineer repair, Support resupply).
        let support_goal = evaluate_kit_support(
            role,
            agent.entity_id,
            my_pos,
            my_faction,
            world,
            &mut intents,
        )
        .map(|(pos, _)| pos)
        .or_else(|| {
            // A claimed request is answered when no threat is in sight and the bot is not badly hurt.
            claimed_goal
                .filter(|_| health_ratio > 0.35 && !primary.is_some_and(|p| p.currently_visible))
        });

        // Aim & Engagement channels using human-like Aimer (reaction delay, slew-rate, lead, jitter)
        // and WeaponTracker (ammo, reload-in-cover, ROE).
        let roe = active_order.map_or(RulesOfEngagement::WeaponsFree, |o| o.roe);
        let allowed_to_fire = match roe {
            RulesOfEngagement::WeaponsFree => true,
            RulesOfEngagement::ReturnFireOnly => recently_hit,
            RulesOfEngagement::HoldFire => false,
        };

        let threat_in_sight = primary.is_some_and(|p| p.currently_visible);
        if threat_in_sight {
            st.last_threat_seen = Some(world.tick);
        }
        let quiet_s = st.last_threat_seen.map_or(f32::MAX, |t| {
            world.tick.0.saturating_sub(t.0) as f32 * world.dt_seconds
        });
        // Empty: reload. Part-empty with nobody in sight for a while: top up, as a player does (round BOT-40).
        if st.weapon.needs_reload()
            || (quiet_s >= QUIET_RELOAD_S && st.weapon.wants_tactical_reload())
        {
            st.weapon.start_reload();
            intents.engagement.reload = true;
        }

        if let Some(threat) = primary {
            // Concealment costs aim (round BOT-17): wider spread, a longer settle before the first shot.
            let det = &self.sensor.detection;
            st.aimer.set_target_concealment(
                st.belief.concealment_of(threat.entity_id),
                det.aim_spread_per_conc,
                det.settle_s_per_conc,
            );
            let lead_vel = if threat.currently_visible {
                threat.last_known_vel
            } else {
                Vec3::ZERO
            };
            // Aim from the eye at the body (round BOT-40), not along the feet-to-feet line. The target's posture
            // counts only while it is seen.
            let posture_of = |flags: EntityStateFlags| {
                posture_index(
                    flags.contains(EntityStateFlags::CROUCHED),
                    flags.contains(EntityStateFlags::PRONE),
                )
            };
            let me_flags = world
                .components
                .flags
                .get(agent.entity_id)
                .copied()
                .unwrap_or(EntityStateFlags::NONE);
            let target_posture = if threat.currently_visible {
                world
                    .components
                    .flags
                    .get(threat.entity_id)
                    .copied()
                    .map_or(0, posture_of)
            } else {
                0
            };
            // A seated agent aims from its gun (round BOT-45): aimed from its feet, a tank's gun 3 m up laid its
            // shells over infantry at 15 m (MP_005: aim pitch +0.09 where the gun needed -0.09).
            let seat_eye = me_flags
                .contains(EntityStateFlags::IN_VEHICLE)
                .then(|| self.seat_eyes.get(&agent.entity_id))
                .flatten();
            let eye = seat_eye.map_or_else(
                || my_pos + Vec3::new(0.0, 0.0, EYE_HEIGHT_M[posture_of(me_flags)]),
                |s| s.eye,
            );
            let aim_point =
                threat.last_known_pos + Vec3::new(0.0, 0.0, BODY_AIM_HEIGHT_M[target_posture]);
            // Human-like aim (round BOT-20): the shot clock runs only while the threat is engageable (live sight at
            // full awareness, BOT-17), so a noticed contact can be turned to but its reaction starts at recognition.
            let aimed = st.aimer.aim(
                &AimInput {
                    target: threat.entity_id,
                    eye,
                    target_pos: aim_point,
                    target_vel: lead_vel,
                    engageable: threat.engageable(),
                    tick: world.tick,
                    dt_seconds: world.dt_seconds,
                    suppression: st.weapon.suppression,
                },
                rng,
            );
            let (aim_dir, ready_to_fire) = (aimed.dir, aimed.ready);
            intents.aim.aim_dir = aim_dir;
            st.weapon.burst_length = burst_for_range(my_pos.distance(threat.last_known_pos));

            // Past close range a player aims down the sights before firing (round BOT-40): hip fire at 40 - 80 m
            // scatters wider than any target. The sights take a moment to come up.
            let zoom =
                threat.currently_visible && my_pos.distance(threat.last_known_pos) >= ZOOM_MIN_M;
            let zoom_ready = if zoom {
                let since = *st.zoom_since.get_or_insert(world.tick);
                world.tick.0.saturating_sub(since.0) as f32 * world.dt_seconds >= ZOOM_SETTLE_S
            } else {
                st.zoom_since = None;
                true
            };
            intents.engagement.zoom = zoom;

            let in_range = st.weapon.game.is_none_or(|g| g.infinite)
                || my_pos.distance(threat.last_known_pos) <= LIMITED_AMMO_FIRE_M;
            // Hidden in cover (round BOT-44): no shots into the cover's own wall; peeks fire.
            let hidden_in_cover = nav_cover
                && chosen_intent == TacticalIntent::TakeCover
                && st.cover.phase == CoverPhase::Hidden;
            // Direct fire only at a contact in live sight with full awareness (ROADMAP 11.3 / 11.4): a lost, heard,
            // hit-by, called-out or only noticed contact, and a suppress order's area, draw looks and moves, not
            // shots (before: 3 s of fire at a lost contact's last-known place and at a suppress order's area).
            // The weapon of use against this target (round BOT-TARGET-DOMAIN): none holds fire; the launcher is
            // asked for, raised, then fired a rocket at a time.
            let launcher = fight_arm == Some(Arm::Launcher) && threat.currently_visible;
            let launcher_up = if launcher {
                intents.engagement.desired_slot = Some(SLOT_LAUNCHER);
                let since = *st.launcher_since.get_or_insert(world.tick);
                world.tick.0.saturating_sub(since.0) as f32 * world.dt_seconds >= LAUNCHER_DRAW_S
            } else {
                st.launcher_since = None;
                false
            };
            let can_fire = threat.engageable()
                && !hidden_in_cover
                && allowed_to_fire
                && ready_to_fire
                && zoom_ready;
            match fight_arm {
                Some(Arm::Primary) if can_fire && in_range && st.weapon.try_fire() => {
                    intents.engagement.fire_primary = true;
                    st.aimer.note_shot(st.weapon.recoil_kick_rad);
                }
                // A seat's gun on EiaAltFire (round BOT-TARGET-DOMAIN-2): its own trigger.
                Some(Arm::Secondary) if can_fire && in_range && st.weapon.try_fire() => {
                    intents.engagement.fire_secondary = true;
                    st.aimer.note_shot(st.weapon.recoil_kick_rad);
                }
                Some(Arm::Launcher)
                    if can_fire && launcher_up && world.tick >= st.launcher_next =>
                {
                    intents.engagement.fire_primary = true;
                    st.aimer.note_shot(st.weapon.recoil_kick_rad);
                    st.launcher_next = Tick(
                        world.tick.0
                            + (LAUNCHER_REFIRE_S / world.dt_seconds.max(1e-3)).ceil() as u64,
                    );
                    if let Some(n) = self.launcher_rounds.get_mut(&agent.agent_id.index()) {
                        *n = n.saturating_sub(1);
                    }
                }
                _ => {}
            }
        } else {
            st.zoom_since = None;
            st.launcher_since = None;
        }

        // Dynamic cover (round BOT-44): this tick's time in or out of cover; with cover chosen, the state machine's
        // order (run, hide, peek); another choice gives the spot up.
        let mut cover_order: Option<CoverOrder> = None;
        if nav_cover {
            let view = CoverView {
                now: world.tick,
                dt_s: world.dt_seconds,
                pos: my_pos,
                threat: primary.map(|p| (p.last_known_pos, p.currently_visible)),
                health: health_ratio,
                recently_hit,
                under_fire,
                reloading: reloading_or_empty,
                pressure,
                medic: role == AgentRole::Medic,
            };
            st.cover.count(&view);
            if st.cover.active() {
                if chosen_intent == TacticalIntent::TakeCover && support_goal.is_none() {
                    cover_order = Some(st.cover.tick(&view, &cover_tuning));
                } else {
                    st.cover
                        .leave(CoverEnd::Superseded, world.tick, &cover_tuning);
                }
                if !st.cover.active() {
                    self.cover_reservations.release(agent.agent_id);
                }
            }
            for ev in st.cover.take_events() {
                if self.cover_events.len() >= 4096 {
                    self.cover_events.remove(0);
                }
                self.cover_events.push(AgentCoverEvent {
                    agent: agent.agent_id,
                    entity: agent.entity_id,
                    event: ev,
                });
            }
        }

        // Locomotion channel via composable Hierarchical Task tree (prioritizing kit support goal).
        let (target_goal, desired_speed, crouch) = if let Some(s_goal) = support_goal {
            (Some(s_goal), 5.0, false)
        } else {
            match chosen_intent {
                TacticalIntent::TakeCover => match cover_order {
                    // The state machine's goal: the spot while running to it; none at it (it steps there itself).
                    Some(o) => (o.goal, 5.5, o.crouch),
                    // Left this tick (quiet, held too long): carry on to the objective.
                    None if nav_cover => (st.objective, 4.5, false),
                    None => (cover_pos, 5.5, true),
                },
                TacticalIntent::EngageThreat => {
                    let goal = primary.and_then(|p| {
                        if my_pos.distance(p.last_known_pos) > 15.0 {
                            Some(p.last_known_pos)
                        } else {
                            None
                        }
                    });
                    (goal, 3.5, false)
                }
                TacticalIntent::ExecuteOrder => match active_order.map(|o| o.mission) {
                    Some(MissionType::FlankTarget { flank_pos, target }) => {
                        let goal = if my_pos.distance(flank_pos) < 2.0 {
                            Some(target)
                        } else {
                            Some(flank_pos)
                        };
                        (goal, 5.0, false)
                    }
                    Some(MissionType::SuppressArea { from_pos, .. }) => (Some(from_pos), 3.0, true),
                    Some(MissionType::AssaultObjective(pos)) => (Some(pos), 4.8, false),
                    Some(MissionType::MoveTo(pos)) => (Some(pos), 4.5, false),
                    Some(MissionType::HoldPosition(pos)) => (Some(pos), 3.5, true),
                    None => (st.objective, 4.0, false),
                },
                TacticalIntent::InvestigateContact => {
                    (primary.map(|p| p.last_known_pos), 4.0, false)
                }
                TacticalIntent::MoveToObjective => (st.objective, 4.5, false),
            }
        };

        // Objectives used by holding interact (round BOT-08: arm or defuse an M-COM, a Gold Rush crate): one bot of
        // the right team claims the point its squad is sent to, walks up, faces it and holds the input. A close
        // visible enemy is fought first; kit support and answered requests come first too.
        let on_foot_now = domain == LocomotionDomain::Foot
            && !world
                .components
                .flags
                .get(agent.entity_id)
                .is_some_and(|f| f.contains(EntityStateFlags::IN_VEHICLE));
        let close_threat = primary.is_some_and(|p| {
            p.currently_visible
                && my_pos.distance(p.last_known_pos) <= self.use_board.tuning.threat_close_m
        });
        let use_step = if support_goal.is_none() {
            // the stand point is a walkable one within the use radius (round BOT-PERF-2: an M-COM against a wall)
            let nw = self.nav_world.as_deref();
            let ground = |q: Vec3| match nw {
                Some(w) => w.nearest(q, LocomotionDomain::Foot, 1.5),
                None => Some(q),
            };
            // and walked to straight from the point's own floor (review BP4 SF2: not past a thin wall)
            let clear = |a: Vec3, b: Vec3| match nw {
                Some(w) => w.raycast(a, b, LocomotionDomain::Foot).is_none(),
                None => true,
            };
            self.use_board.step_on(
                &UseSeeker {
                    agent: agent.agent_id,
                    faction: my_faction,
                    pos: my_pos,
                    objective: squad_order.map(|(p, _)| p).or(st.objective),
                    on_foot: on_foot_now,
                    close_threat,
                },
                self.clock_s,
                &ground,
                &clear,
            )
        } else {
            None
        };
        let target_goal = match use_step {
            Some(UseStep::Approach(p)) => Some(p),
            Some(UseStep::Use { .. }) => None,
            None => target_goal,
        };

        // AT mines on the routes the team saw enemy vehicles drive (round BOT-TARGET-DOMAIN-2, crate::mines): an
        // engineer with mines, on foot, with nothing in sight and nothing else to do, walks to the most used route
        // near him and lays a stack across it. Lowest of the kit tasks: support, requests and objectives first.
        let mine_step = {
            let idx = agent.agent_id.index();
            let left = self.mine_rounds.get(&idx).copied();
            if let (Some(n), Some(prev)) = (left, st.mines_seen)
                && n > prev
            {
                st.mines.reset_life();
            }
            st.mines_seen = left;
            if world.tick.0.is_multiple_of(30)
                && let Some(r) = self.routes.get_mut(&my_faction)
            {
                r.expire(self.clock_s);
            }
            let engineer = matches!(role, AgentRole::Engineer | AgentRole::AntiArmor);
            match left.filter(|_| engineer) {
                Some(n) => {
                    let view = MineView {
                        now_s: self.clock_s,
                        pos: my_pos,
                        mines_left: n,
                        free: on_foot_now
                            && support_goal.is_none()
                            && use_step.is_none()
                            && !primary.is_some_and(|p| p.currently_visible)
                            && health_ratio > 0.35,
                    };
                    let routes = self.routes.get(&my_faction);
                    let taken = &mine_taken;
                    let (step, laid) = st.mines.step(&view, || {
                        routes.and_then(|r| r.best_spot(my_pos, taken, |_| true))
                    });
                    if let Some(p) = laid {
                        if let Some(n) = self.mine_rounds.get_mut(&idx) {
                            *n = n.saturating_sub(1);
                        }
                        self.routes
                            .entry(my_faction)
                            .or_default()
                            .note_mined(p, self.clock_s);
                    }
                    step
                }
                None => None,
            }
        };
        let target_goal = match mine_step {
            Some(MineStep::Approach(p)) => Some(p),
            Some(MineStep::Lay { .. }) => None,
            None => target_goal,
        };

        let my_flags = world
            .components
            .flags
            .get(agent.entity_id)
            .copied()
            .unwrap_or(EntityStateFlags::NONE);
        let in_vehicle = my_flags.contains(EntityStateFlags::IN_VEHICLE);
        let mut nav_hold = false;
        if self.nav_world.is_some() {
            let _prof_nav = nemesis_core::prof::scope(nemesis_core::prof::Phase::NavMove);
            // Movement through the NavWorld: perch, lane, overlay, then the leg executor.
            let mut nav_goal = target_goal;
            let routine = support_goal.is_none()
                && use_step.is_none()
                && mine_step.is_none()
                && matches!(
                    chosen_intent,
                    TacticalIntent::MoveToObjective
                        | TacticalIntent::EngageThreat
                        | TacticalIntent::ExecuteOrder
                );
            let perch_role = self.perch_roles.get(&agent.agent_id.index()).copied();
            if let (Some(role), Some(nw)) = (perch_role, self.nav_world.as_deref())
                && nw.capabilities().perches
                && !in_vehicle
                && routine
            {
                if !self.perch_seeded.contains(&my_faction) {
                    self.perch_seeded.push(my_faction);
                    let bounds = self.bounds;
                    let cell = (self.cell_size * 2.0).max(2.0);
                    let mem = self
                        .tactical_memories
                        .entry(my_faction)
                        .or_insert_with(|| TacticalMemory::new(bounds, cell));
                    let _ = seed_perch_memory(nw, mem, my_faction);
                }
                let tuning = self.perch_tuning;
                if let Some(p) = st.perch.perch {
                    let occupied = world
                        .components
                        .transforms
                        .sorted_entries()
                        .into_iter()
                        .any(|(id, tf)| {
                            id != agent.entity_id
                                && tf.position.distance(p.pos) <= tuning.occupied_radius
                                && world
                                    .components
                                    .flags
                                    .get(id)
                                    .is_some_and(|f| f.contains(EntityStateFlags::ALIVE))
                                && (world.components.factions.get(id).copied() == Some(my_faction)
                                    || st.belief.contacts().any(|c| c.entity_id == id))
                        });
                    let held_too_long = tuning.max_hold_ticks > 0
                        && st
                            .perch
                            .arrived_at
                            .is_some_and(|t| world.tick.0 >= t.0 + tuning.max_hold_ticks);
                    let reason = if !nw.perch_valid(p.id) {
                        Some(RelocateReason::Destroyed)
                    } else if st.perch.compromised {
                        Some(RelocateReason::Compromised)
                    } else if tuning.relocate_after_hits > 0
                        && st.perch.hits_dealt >= tuning.relocate_after_hits
                    {
                        Some(RelocateReason::HitsDealt)
                    } else if occupied {
                        Some(RelocateReason::Occupied)
                    } else if held_too_long {
                        Some(RelocateReason::HeldTooLong)
                    } else {
                        None
                    };
                    if let Some(r) = reason {
                        st.perch.relocate(
                            &mut self.perch_board,
                            agent.agent_id,
                            r,
                            world.tick,
                            &tuning,
                        );
                    }
                }
                let front: Vec<Vec3> = st.objective.into_iter().collect();
                if let Some(p) = st.perch.choose(
                    nw,
                    &mut self.perch_board,
                    self.tactical_memories.get(&my_faction),
                    agent.agent_id,
                    my_faction,
                    role,
                    my_pos,
                    &front,
                    world.tick,
                    &tuning,
                ) {
                    let flat = Vec3::new(p.pos.x - my_pos.x, p.pos.y - my_pos.y, 0.0).length();
                    if flat <= tuning.hold_radius && (p.pos.z - my_pos.z).abs() < 2.0 {
                        if st.perch.arrived_at.is_none() {
                            st.perch.arrived_at = Some(world.tick);
                        }
                        nav_hold = true;
                        nav_goal = None;
                    } else {
                        nav_goal = Some(p.pos);
                    }
                }
            }
            // Lanes: squads heading for a distant objective are dealt approach slots and lanes.
            let owner = parent_squad_id.map_or(
                (1u64 << 63) | agent.agent_id.to_raw(),
                nemesis_proto::CommandNodeId::to_raw,
            );
            let mut lane_pts: Option<Vec<Vec3>> = None;
            if let (Some(goal), Some(nw)) = (nav_goal, self.nav_world.as_deref())
                && st.perch.perch.is_none()
                && !in_vehicle
                && routine
                && nw.capabilities().lanes
                && Vec3::new(goal.x - my_pos.x, goal.y - my_pos.y, 0.0).length() > 40.0
            {
                let key = (
                    owner,
                    (
                        (goal.x / 10.0).floor() as i32,
                        (goal.y / 10.0).floor() as i32,
                    ),
                );
                let slots = &mut self.objective_slots;
                let choice = self
                    .lane_cache
                    .entry(key)
                    .or_insert_with(|| {
                        let (slot, deal) = slots.slot_for(owner, goal);
                        let mut lanes = Vec::new();
                        nw.lanes(my_pos, goal, LegMode::Foot, &mut lanes);
                        assign_lane(slot, deal, &lanes, my_pos, goal)
                    })
                    .clone();
                if let Some(c) = choice {
                    let (slot, _) = self.objective_slots.slot_for(owner, goal);
                    st.lane = Some((slot, c.lane_id));
                    nav_goal = Some(c.goal);
                    lane_pts = Some(c.points);
                }
            }
            // Stationary guns and rides (round BOT-LIVE1): a gun worth manning, a driver's ride claim, a
            // requester's ride.
            let mut seat_override: Option<SeatCommand> = None;
            let objective_now = squad_order.map(|(p, _)| p).or(st.objective);
            let seated_gun = self.emplacements.claim_of(agent.agent_id).filter(|g| {
                in_vehicle
                    && self
                        .emplacements
                        .guns()
                        .any(|e| e.entity == *g && e.position.distance(my_pos) <= 4.0)
            });
            let walking_to_seat = st.legs.phase() == LegPhase::Boarding
                || st.legs.current_leg().is_some_and(|l| {
                    l.mode != LegMode::Foot || matches!(l.exit, LegTransition::Board { .. })
                });
            let seeker = GunSeeker {
                agent: agent.agent_id,
                entity: agent.entity_id,
                faction: my_faction,
                pos: my_pos,
                seated_in: seated_gun,
                threat: primary.map(|p| p.last_known_pos),
                objective: objective_now,
                free: !in_vehicle
                    && claimed_goal.is_none()
                    && !walking_to_seat
                    && use_step.is_none()
                    && mine_step.is_none(),
            };
            match self.emplacements.step(&seeker, self.clock_s) {
                Some(GunStep::Approach(p)) => nav_goal = Some(p),
                Some(GunStep::Mount(g)) => {
                    nav_goal = None;
                    seat_override = Some(SeatCommand::Mount {
                        vehicle_entity: g,
                        preferred_seat: 0,
                    });
                }
                Some(GunStep::Man(_)) => nav_goal = None,
                Some(GunStep::Leave(_)) => {
                    nav_goal = None;
                    seat_override = Some(SeatCommand::Dismount);
                }
                None => {}
            }
            if let Some((team, member)) = self.game_squads.member_of_agent(agent.agent_id) {
                let now_s = self.clock_s;
                let board = self.game_squads.requests(team);
                // Requester: plan with the claiming driver's vehicle only; in it, the ride is done.
                let my_ride = board.and_then(|b| {
                    b.open()
                        .find(|r| r.requester == member.member && r.kind == RequestKind::Ride)
                        .copied()
                });
                let ride_vehicle = my_ride
                    .and_then(|r| r.claimed_by)
                    .and_then(|drv| agent_of_member(&self.game_squads, team, drv))
                    .and_then(|a| self.drivers.get(&a).map(|d| d.2));
                st.legs.set_vehicle_hint(ride_vehicle);
                // Driver: drive to the requester, wait there, then give up or finish.
                let my_claim = board.and_then(|b| b.claim_of(member.member).copied());
                if let Some(r) = my_claim.filter(|r| r.kind == RequestKind::Ride)
                    && let Some(&(_, _, vehicle)) = self.drivers.get(&agent.agent_id)
                {
                    let requester_in = agent_of_member(&self.game_squads, team, r.requester)
                        .and_then(|a| self.seated_in.get(&a).copied())
                        == Some(vehicle);
                    let waiting = self.ride_waits.get(&agent.agent_id).copied();
                    match ride_driver_step(my_pos, r.position, requester_in, waiting, now_s) {
                        RideDriverStep::DriveTo(p) => nav_goal = Some(p),
                        RideDriverStep::Wait => {
                            self.ride_waits.entry(agent.agent_id).or_insert(now_s);
                            nav_goal = None;
                        }
                        RideDriverStep::Done | RideDriverStep::GiveUp => {
                            let outcome = if requester_in {
                                ClaimOutcome::Satisfied
                            } else {
                                ClaimOutcome::Failed
                            };
                            self.game_squads.requests_mut(team).finish(r.id, outcome);
                            self.ride_waits.remove(&agent.agent_id);
                        }
                    }
                } else {
                    self.ride_waits.remove(&agent.agent_id);
                }
            }
            if st.jitter_seed == 0 {
                st.jitter_seed = rng.next_u64() | 1;
            }
            let threats: Vec<ThreatZone> = st
                .belief
                .contacts()
                .filter(|c| c.faction != Some(my_faction))
                .map(|c| ThreatZone {
                    pos: c.last_known_pos,
                    weight: (c.confidence * c.threat_score.max(0.25)).clamp(0.0, 1.0),
                })
                .collect();
            let profile = self
                .nav_profiles
                .get(&agent.agent_id.index())
                .copied()
                .unwrap_or_default();
            let leg_agent = LegAgent {
                agent: agent.agent_id,
                entity: agent.entity_id,
                faction: my_faction,
                pos: my_pos,
                vel: my_vel,
                yaw: my_tf.yaw_rad,
                in_vehicle,
                profile,
            };
            if in_vehicle && primary.is_some_and(|p| p.currently_visible) {
                st.legs.hold_for_fight();
            }
            // The craft and the pilot's view of the fight (round BOT-15): only the agent's own contact, its velocity
            // only while seen; it flies if it is well above the flight floor (as a player sees an aircraft).
            st.legs.set_craft(
                in_vehicle
                    .then(|| self.crafts.get(&agent.entity_id).copied())
                    .flatten(),
            );
            st.legs.set_pilot_hands(
                u64::from(agent.agent_id.index()).wrapping_mul(0x9E37_79B9) ^ 0x15,
                pilot_skill,
            );
            let nav_ref = self.nav_world.as_deref();
            st.legs.set_pilot_target(primary.map(|p| {
                let floor =
                    nav_ref.and_then(|n| n.air_floor(p.last_known_pos.x, p.last_known_pos.y));
                crate::flight::PilotTarget {
                    pos: p.last_known_pos,
                    vel: if p.currently_visible {
                        p.last_known_vel
                    } else {
                        Vec3::ZERO
                    },
                    visible: p.currently_visible,
                    air: floor.is_some_and(|f| p.last_known_pos.z - f > 15.0),
                }
            }));
            // Armed seats (round BOT-45b): the crew keeps its vehicle; an armed rider stays while a teammate drives;
            // an armed driver parked with nothing in sight moves to a vantage point over its objective.
            // A manned emplacement is a gun of its own too (round BOT-MODES-2: the leg executor's off-plan seat
            // rule must not take a gunner off it; the emplacement's own idle release does).
            let armed_seat =
                in_vehicle && (self.seat_guns.contains(&agent.entity_id) || seated_gun.is_some());
            let my_vehicle = st.legs.seated().map(|s| s.0);
            let driver_aboard = my_vehicle.is_some_and(|v| {
                self.drivers
                    .iter()
                    .any(|(a, d)| *a != agent.agent_id && d.2 == v && d.1 == my_faction)
            });
            st.legs.set_seat_context(armed_seat, driver_aboard);
            // The vehicle's ground: the current leg's, else (parked after the plan ended or was dropped) the leg that
            // seated it. Round BOT-MODES: live on MP_005 a parked armed tank's plan was dropped whenever its decision
            // had no goal (suppressing a lost contact), so it no longer counted as driving and sat 208 s.
            let ground = st
                .legs
                .current_leg()
                .map(|l| l.mode)
                .or_else(|| st.legs.seat_leg().map(|(_, m)| m))
                .and_then(|m| match m {
                    LegMode::Ground => Some(LocomotionDomain::Tracked),
                    LegMode::Boat => Some(LocomotionDomain::Naval),
                    _ => None,
                })
                // Round BOT-MODES-2: no vehicle leg known (a replan that failed in the seat): the host's own
                // reading of the vehicle's ground.
                .or_else(|| {
                    (in_vehicle
                        && matches!(
                            domain,
                            LocomotionDomain::Wheeled
                                | LocomotionDomain::Tracked
                                | LocomotionDomain::Amphibious
                                | LocomotionDomain::Naval
                        ))
                    .then_some(domain)
                });
            if in_vehicle {
                st.overwatch.why = if !armed_seat {
                    "unarmed"
                } else if !st.legs.seated_driver() {
                    "not_driver"
                } else if ground.is_none() {
                    "no_ground"
                } else if self.nav_world.is_none() {
                    "no_nav"
                } else if seat_override.is_some() {
                    "seat_command"
                } else {
                    st.overwatch.why
                };
            }
            match (
                armed_seat && st.legs.seated_driver(),
                ground,
                self.nav_world.as_deref(),
            ) {
                (true, Some(domain), Some(nw)) if seat_override.is_none() => {
                    let view = OverwatchView {
                        now: world.tick,
                        dt_s: world.dt_seconds,
                        pos: my_pos,
                        speed: Vec3::new(my_vel.x, my_vel.y, 0.0).length(),
                        threat_visible: primary.is_some_and(|p| p.currently_visible),
                        objective: objective_now,
                        domain,
                        faction: my_faction,
                    };
                    if let Some(v) = st.overwatch.step(nw, &view, &self.overwatch_tuning) {
                        nav_goal = Some(v);
                    }
                }
                _ if !in_vehicle => st.overwatch.reset(),
                _ => {}
            }
            st.legs.tuning.foot_speed = f32::max(desired_speed, 1.0);
            let plans_before = st.legs.stats.plans;
            if let Some(nw) = self.nav_world.as_deref_mut() {
                let _prof_legs = nemesis_core::prof::scope(nemesis_core::prof::Phase::Legs);
                let overlay = TacticalOverlay {
                    tuning: &self.nav_tuning,
                    now: world.tick,
                    lane: lane_pts.as_deref(),
                    crowd: self.crowding.get(&my_faction).map(|m| (m, Some(owner))),
                    threats: &threats,
                    memory: self.tactical_memories.get(&my_faction),
                    jitter_seed: st.jitter_seed,
                };
                let priced = BlockedOverlay {
                    inner: &overlay,
                    blocks: &self.area_blocks,
                };
                let status =
                    st.legs
                        .tick(nw, &leg_agent, nav_goal, world.tick, &priced, &mut intents);
                if status == LegStatus::Failed(PlanError::NoPath)
                    && let Some(g) = nav_goal
                {
                    self.nopath_reports.push((agent.agent_id, my_faction, g));
                }
            }
            // The stuck ladder's third stage (ROADMAP 11.2): a runtime block over the spot it could not pass, priced
            // into every plan until it lapses (11.1).
            if let Some((centre, radius)) = st.legs.take_block_request() {
                self.area_blocks
                    .block_area(centre, radius, u64::from(st.legs.tuning.block_ticks));
            }
            // The route's own posture at its end (FIX-T6-BOTS): a suppress order's fire position and a hold are held
            // crouched, as without a navigation world. The leg executor never took the intent's crouch, so with one
            // every bot suppressing from its position stood (LIVE-TRAIN-6 MP_005: crouch share 0.014; half the
            // Suppress samples barely moved in 10 s, standing).
            if crouch
                && cover_order.is_none()
                && support_goal.is_none()
                && use_step.is_none()
                && mine_step.is_none()
                && target_goal.is_some_and(|g| {
                    Vec3::new(g.x - my_pos.x, g.y - my_pos.y, 0.0).length() <= ROUTE_POSTURE_M
                })
            {
                intents.locomotion.crouch = true;
            }
            // At the cover spot (round BOT-44): step into it or out to peek, crouch behind half cover, heal.
            if let Some(o) = cover_order {
                if let Some(to) = o.steer_to {
                    intents.locomotion.move_dir =
                        Vec3::new(to.x - my_pos.x, to.y - my_pos.y, 0.0).normalize_or_zero();
                    intents.locomotion.desired_speed = 2.5;
                } else if o.goal.is_none() {
                    intents.locomotion.move_dir = Vec3::ZERO;
                    intents.locomotion.desired_speed = 0.0;
                }
                intents.locomotion.crouch = o.crouch;
                intents.locomotion.sprint = false;
                if !o.allow_fire {
                    intents.engagement.fire_primary = false;
                    intents.engagement.fire_secondary = false;
                    intents.engagement.zoom = false;
                }
                if o.heal {
                    intents.engagement.desired_slot = Some(2);
                    intents.engagement.heal_or_revive = true;
                    intents.engagement.use_gadget = true;
                }
            }
            // A pilot fires its craft's own gun only with the nose on the target (round BOT-15).
            match st.legs.pilot_output().copied() {
                Some(po) => {
                    if armed_seat && !po.aligned {
                        intents.engagement.fire_primary = false;
                        intents.engagement.fire_secondary = false;
                    }
                    let flips = st.legs.pilot().map_or(0, |p| p.stats.sign_flips);
                    self.pilots.insert(agent.entity_id, (po, flips));
                }
                None => {
                    self.pilots.remove(&agent.entity_id);
                }
            }
            // Stamp the new plan's foot route for the next squads' crowding cost.
            if st.legs.stats.plans != plans_before
                && let Some(plan) = st.legs.plan()
            {
                let tuning = self.nav_tuning;
                let map = self.crowding.entry(my_faction).or_insert_with(|| {
                    CrowdingMap::new(tuning.crowd_cell_m, tuning.crowd_half_life_ticks)
                });
                for leg in plan.legs.iter().filter(|l| l.mode == LegMode::Foot) {
                    let pts: Vec<Vec3> = leg.points.iter().map(|w| w.pos).collect();
                    map.stamp_route(owner, &pts, 1.0, world.tick);
                }
            }
            // Who drives what, and who sits where (rides; round BOT-LIVE1).
            match st.legs.seated().filter(|_| in_vehicle) {
                Some((vehicle, _)) => {
                    self.seated_in.insert(agent.agent_id, vehicle);
                    if st.legs.current_leg().and_then(|l| l.role) == Some(SeatRole::Driver) {
                        self.drivers
                            .insert(agent.agent_id, (my_pos, my_faction, vehicle));
                    } else {
                        self.drivers.remove(&agent.agent_id);
                    }
                }
                None => {
                    self.seated_in.remove(&agent.agent_id);
                    self.drivers.remove(&agent.agent_id);
                }
            }
            if let Some(sc) = seat_override {
                intents.seat_command = sc;
                intents.locomotion.move_dir = Vec3::ZERO;
                intents.locomotion.desired_speed = 0.0;
            }
            if nav_hold {
                intents.locomotion.move_dir = Vec3::ZERO;
                intents.locomotion.desired_speed = 0.0;
                intents.locomotion.crouch = true;
                if primary.is_none()
                    && let Some(obj) = st.objective
                {
                    let look = Vec3::new(obj.x - my_pos.x, obj.y - my_pos.y, 0.0);
                    if look.length_sq() > 1e-6 {
                        intents.aim.aim_dir = st.aimer.look_toward(look, world.dt_seconds);
                    }
                }
            }
        } else {
            let move_task: TaskNode<TaskExecCtx<'_>> = TaskNode::Sequence(vec![
                TaskNode::Action {
                    name: "PlanIfNeeded",
                    step: task_plan_if_needed,
                },
                TaskNode::Action {
                    name: "FollowPath",
                    step: task_follow_path,
                },
            ]);

            let mut ctx = TaskExecCtx {
                my_pos,
                domain,
                target_goal,
                desired_speed,
                crouch,
                force_replan: is_budgeted_replan && target_goal.is_some(),
                follower: &mut st.follower,
                active_goal: &mut st.active_goal,
                nav,
                nav_mesh: self.nav_mesh.as_ref(),
                memory: self.tactical_memories.get(&my_faction),
                intents: &mut intents,
            };
            let _ = move_task.tick(&mut ctx);
        }
        // Moving like a player (round BOT-22), on foot: strafes and stops in a fight, backing off when hurt, sprints,
        // and postures held long enough not to bob. Nothing here reads more than the bot's own contact.
        let mt = self.move_tuning;
        let now_s = world.tick.0 as f32 * world.dt_seconds;
        let on_foot_free = domain == LocomotionDomain::Foot
            && !in_vehicle
            && !nav_hold
            && !st.legs.recovering(world.tick);
        let foot_free =
            on_foot_free && support_goal.is_none() && use_step.is_none() && mine_step.is_none();
        let visible_threat = primary.filter(|p| p.currently_visible);
        let mut fight_moving = false;
        if foot_free && chosen_intent == TacticalIntent::EngageThreat && cover_order.is_none() {
            if let Some(p) = visible_threat {
                let path_dir = if intents.locomotion.desired_speed > 0.1 {
                    intents.locomotion.move_dir
                } else {
                    Vec3::ZERO
                };
                let nw = self.nav_world.as_deref();
                let walkable = |q: Vec3| match nw {
                    Some(w) => w.is_traversable(q, LocomotionDomain::Foot),
                    None => nav.is_traversable(q, LocomotionDomain::Foot),
                };
                let view = FightView {
                    pos: my_pos,
                    threat: p.last_known_pos,
                    path_dir,
                    now_s,
                    health: health_ratio,
                };
                if let Some((dir, speed)) = st.moves.fight(&view, &mt, &walkable) {
                    intents.locomotion.move_dir = dir;
                    intents.locomotion.desired_speed = speed;
                    fight_moving = true;
                }
            }
        } else {
            st.moves.end_fight();
        }
        if foot_free {
            let flat_to = |g: Vec3| Vec3::new(g.x - my_pos.x, g.y - my_pos.y, 0.0).length();
            let to_cover = cover_order.and_then(|o| o.goal).map(flat_to);
            let walk_left = if fight_moving || intents.locomotion.desired_speed < 3.0 {
                None
            } else {
                target_goal.map(flat_to)
            };
            let moving = intents.locomotion.desired_speed > 0.1
                && intents.locomotion.move_dir.length_sq() > 1e-6;
            let sprint = moving
                && wants_sprint(
                    &mt,
                    to_cover,
                    walk_left,
                    visible_threat.is_some(),
                    health_ratio,
                    reloading_or_empty,
                    intents.engagement.fire_primary,
                    intents.engagement.zoom,
                );
            // The cover state machine and the route's own posture (a hold, a suppress order) are followed at once;
            // otherwise the bot picks its posture from the fight.
            let forced = cover_order.is_some();
            let wanted = if forced || intents.locomotion.crouch {
                if intents.locomotion.crouch {
                    MovePosture::Crouch
                } else {
                    MovePosture::Stand
                }
            } else {
                wanted_posture(
                    &mt,
                    moving,
                    visible_threat.map(|p| my_pos.distance(p.last_known_pos)),
                    st.weapon.suppression,
                )
            };
            let posture = st.moves.posture(wanted, forced, now_s, &mt);
            intents.locomotion.crouch = posture == MovePosture::Crouch;
            intents.locomotion.prone = posture == MovePosture::Prone;
            intents.locomotion.sprint = sprint && posture == MovePosture::Stand;
            if intents.locomotion.sprint {
                st.moves.note_sprint();
            }
        }

        // With a NavWorld, local separation and learned stuck escapes apply only while walking a foot leg.
        let nav_walking = self.nav_world.is_none()
            || (!in_vehicle
                && !nav_hold
                && st
                    .legs
                    .current_leg()
                    .is_none_or(|l| l.mode == LegMode::Foot)
                && intents.locomotion.move_dir.z.abs() < 0.3);

        // Blend local separation force against nearby friendly agents to prevent clumping. With a NavWorld an agent
        // only gives way to allies of lower entity index: two allies meeting at a door would otherwise push each other
        // off it for ever (a one-way yield order never deadlocks).
        let yield_order = self.nav_world.is_some();
        let nearby_allies: Vec<Vec3> = world
            .components
            .transforms
            .sorted_entries()
            .into_iter()
            .filter_map(|(id, tf)| {
                if id != agent.entity_id
                    && (!yield_order || id.index() < agent.entity_id.index())
                    && world.components.factions.get(id).copied() == Some(my_faction)
                    && world
                        .components
                        .flags
                        .get(id)
                        .is_some_and(|f| f.contains(EntityStateFlags::ALIVE))
                {
                    Some(tf.position)
                } else {
                    None
                }
            })
            .collect();
        let sep = compute_separation(my_pos, &nearby_allies, 2.0);
        if nav_walking && sep.length_sq() > 1e-6 {
            if intents.locomotion.move_dir.length_sq() > 1e-6 {
                intents.locomotion.move_dir =
                    blend_steering(intents.locomotion.move_dir, sep, 0.35);
            } else {
                intents.locomotion.move_dir = sep;
                intents.locomotion.desired_speed = 2.0;
            }
        }

        if primary.is_none() && intents.locomotion.move_dir.length_sq() > 1e-6 {
            intents.aim.aim_dir = st
                .aimer
                .look_toward(intents.locomotion.move_dir, world.dt_seconds);
        } else if primary.is_none() && in_vehicle {
            // Round BOT-16: a seated agent with nothing to fight sweeps its view. Live on MP_005 a seated bot saw a
            // target in 2% of its samples against 15% on foot: it stared where it last looked, so its turret never
            // found anyone.
            intents.aim.aim_dir = st.aimer.sweep(SEATED_SWEEP_RAD_PER_S, world.dt_seconds);
        }

        // Layer 2 (Stuck Spots & Escapes): if near a known stuck spot or currently stuck,
        // apply learned escape vector + jump hint.
        let mut escaping = false;
        if nav_walking
            && let Some(mem) = self.tactical_memories.get(&my_faction)
            && let Some(esc) = mem.query_stuck_escape(my_pos, 1.5)
        {
            intents.locomotion.move_dir = esc.escape_dir;
            intents.locomotion.desired_speed = 4.5;
            escaping = true;
            if esc.jump_required {
                intents.locomotion.jump = true;
            }
        }

        // Laying a mine (round BOT-TARGET-DOMAIN-2): stop, crouch, mines in hand, face the mine's place and throw
        // (DICE's throw: 5 m/s forward after the 0.5 s draw).
        if let Some(MineStep::Lay { at, throw }) = mine_step {
            intents.locomotion.move_dir = Vec3::ZERO;
            intents.locomotion.desired_speed = 0.0;
            intents.locomotion.crouch = true;
            intents.locomotion.sprint = false;
            intents.engagement.desired_slot = Some(SLOT_AT_MINE);
            let eye = my_pos + Vec3::new(0.0, 0.0, EYE_HEIGHT_M[1]);
            let toward = at - eye;
            if toward.length_sq() > 1e-6 {
                intents.aim.aim_dir = st.aimer.look_toward(toward, world.dt_seconds);
            }
            intents.engagement.fire_primary = throw;
        }

        // Using an objective: stand, face it, hold interact (DICE's use test: within the objective's radius, the
        // flat facing within its angle; the hold timer restarts when the input is let go, so the board lets go
        // briefly between holds).
        if let Some(UseStep::Use { toward, press, .. }) = use_step {
            intents.locomotion.move_dir = Vec3::ZERO;
            intents.locomotion.desired_speed = 0.0;
            intents.locomotion.crouch = false;
            if !primary.is_some_and(|p| p.currently_visible) && toward.length_sq() > 1e-6 {
                intents.aim.aim_dir = st.aimer.look_toward(toward, world.dt_seconds);
            }
            intents.engagement.interact = press;
        }

        // Low ceilings (round BOT-PERF-2): on foot, where the surface under the bot or a step ahead on its way leaves
        // no room to stand (the backend's crouch-only and prone-only places), it crouches (goes prone) and does not
        // sprint; standing, a soldier stops at the ceiling's edge (MP_012GR: the only way from the east to M-COM 106
        // is a crouch-high gap, and attackers stood at its mouth until their claims ran out).
        // Not on a jump (a stuck escape's or a ledge's: the jump goes up, a crouch would cancel it; review BP4 N2).
        if domain == LocomotionDomain::Foot
            && !in_vehicle
            && !intents.locomotion.jump
            && let Some(w) = self.nav_world.as_deref()
        {
            // under the bot, then every CEILING_STEP_M ahead (a crouch-high gap can be a wall's thickness wide), as
            // far as it covers in CEILING_LEAD_S plus its body's radius, at least CEILING_LOOKAHEAD_M (review BP4 N1:
            // a sprinter is down before its shoulder reaches the edge)
            let d = intents.locomotion.move_dir;
            let dir = Vec3::new(d.x, d.y, 0.0).normalize_or_zero();
            let speed = intents.locomotion.desired_speed;
            let steps = if speed > 0.1 && dir.length_sq() > 0.5 {
                let reach = CEILING_LOOKAHEAD_M.max(speed * CEILING_LEAD_S + CEILING_BODY_M);
                (reach / CEILING_STEP_M).ceil() as usize
            } else {
                0
            };
            let need = (0..=steps)
                .map(|k| {
                    w.posture_at(
                        my_pos + dir.scale(k as f32 * CEILING_STEP_M),
                        LocomotionDomain::Foot,
                    )
                })
                .fold(NavPosture::Stand, lower_posture);
            match need {
                NavPosture::Stand => {}
                NavPosture::Crouch => {
                    intents.locomotion.crouch = true;
                    intents.locomotion.prone = false;
                    intents.locomotion.sprint = false;
                }
                NavPosture::Prone => {
                    intents.locomotion.crouch = false;
                    intents.locomotion.prone = true;
                    intents.locomotion.sprint = false;
                }
            }
        }

        // The move direction turns like a stick (round BOT-22): no snaps on foot. Stuck escapes, jumps, climbs and
        // objective use keep their exact direction.
        if on_foot_free
            && !escaping
            && !intents.locomotion.jump
            && intents.locomotion.move_dir.z.abs() < 0.3
            && !matches!(use_step, Some(UseStep::Use { .. }))
        {
            intents.locomotion.move_dir =
                st.moves
                    .smooth(intents.locomotion.move_dir, world.dt_seconds, &mt);
        } else {
            st.moves.reset_heading();
        }

        // Populate high-level semantic intent & target for hosts driving native order systems
        // (preserving SupportAlly if kit support already claimed intent).
        if support_goal.is_none() {
            intents.intent.intent = match chosen_intent {
                TacticalIntent::TakeCover => HighLevelIntent::TakeCover,
                TacticalIntent::EngageThreat => HighLevelIntent::Engage,
                TacticalIntent::ExecuteOrder => match active_order.map(|o| o.mission) {
                    Some(MissionType::SuppressArea { .. }) => HighLevelIntent::Suppress,
                    Some(MissionType::FlankTarget { .. }) => HighLevelIntent::Flank,
                    Some(MissionType::AssaultObjective(_)) => HighLevelIntent::AssaultObjective,
                    Some(MissionType::MoveTo(_) | MissionType::HoldPosition(_)) => {
                        HighLevelIntent::MoveTo
                    }
                    None => HighLevelIntent::Idle,
                },
                TacticalIntent::InvestigateContact | TacticalIntent::MoveToObjective => {
                    if target_goal.is_some() {
                        HighLevelIntent::MoveTo
                    } else {
                        HighLevelIntent::Idle
                    }
                }
            };
            if let Some(goal) = target_goal {
                intents.intent.target_pos = goal;
            } else if let Some(threat) = primary {
                intents.intent.target_pos = threat.last_known_pos;
            }
            intents.intent.target_entity = primary.map(|p| p.entity_id);
        }
        if let Some(p) = primary.filter(|p| p.currently_visible && mode_band.info.spot_markers) {
            intents.engagement.spot_target = true;
            let known = self
                .team_spots
                .get(&my_faction)
                .is_some_and(|m| m.contains_key(&p.entity_id))
                || self
                    .next_spots
                    .get(&my_faction)
                    .is_some_and(|m| m.contains_key(&p.entity_id));
            if !known {
                self.comms
                    .note_spot(agent.agent_id, my_faction, p.entity_id, self.clock_s);
            }
            self.next_spots
                .entry(my_faction)
                .or_default()
                .insert(p.entity_id, world.tick);
        }

        // Synthesize vehicle/aircraft control axes when operating in non-foot locomotion domains.
        if matches!(
            domain,
            LocomotionDomain::Wheeled
                | LocomotionDomain::Tracked
                | LocomotionDomain::Amphibious
                | LocomotionDomain::Naval
                | LocomotionDomain::RotaryAir
                | LocomotionDomain::FixedWingAir
        ) {
            let yaw = world
                .components
                .transforms
                .get(agent.entity_id)
                .map_or(0.0, |t| t.yaw_rad);
            let fwd = Vec3::new(yaw.det_cos(), yaw.det_sin(), 0.0);
            let right = Vec3::new(yaw.det_sin(), -yaw.det_cos(), 0.0);
            let move_d = intents.locomotion.move_dir;
            if move_d.length_sq() > 1e-6 && intents.locomotion.desired_speed > 0.1 {
                intents.vehicle_controls.throttle = move_d.dot(fwd).clamp(-1.0, 1.0);
                intents.vehicle_controls.steer = move_d.dot(right).clamp(-1.0, 1.0);
                intents.vehicle_controls.yaw_rate = intents.vehicle_controls.steer;
                if matches!(
                    domain,
                    LocomotionDomain::RotaryAir | LocomotionDomain::FixedWingAir
                ) {
                    intents.vehicle_controls.collective = move_d.z.clamp(-1.0, 1.0);
                    intents.vehicle_controls.pitch = (move_d.dot(fwd) * 0.5).clamp(-1.0, 1.0);
                    intents.vehicle_controls.roll = (move_d.dot(right) * 0.5).clamp(-1.0, 1.0);
                }
            } else {
                intents.vehicle_controls.brake = 1.0;
            }
        }

        // Emit optional live debug draw primitives for in-engine playtest overlays.
        if self.debug_draw.enabled {
            if let Some(goal) = target_goal {
                self.debug_draw.line(my_pos, goal, 0x00FF_FFFF); // Cyan: active goal
            }
            if let Some(threat) = primary {
                let color = if threat.currently_visible {
                    0xFF22_22FF // Red: visible threat
                } else {
                    0xFFCC_00FF // Yellow: memory/reported ghost
                };
                self.debug_draw.line(my_pos, threat.last_known_pos, color);
                self.debug_draw.sphere(threat.last_known_pos, 0.5, color);
            }
            if let Some(cov) = cover_pos {
                self.debug_draw.sphere(cov, 0.4, 0x22FF_44FF); // Green: reserved cover
            }
        }

        if self.telemetry.is_enabled(TelemetryMask::NAVIGATION) {
            self.telemetry.push(AgentTraceEvent::Navigation {
                tick: world.tick,
                agent: agent.agent_id,
                remaining_waypoints: st.follower.remaining_waypoints(),
                stuck: st.follower.is_stuck(),
            });
        }

        // The rounds this agent fires at its threat suppress the threat next tick (FIX-T6-BOTS).
        if intents.engagement.fire_primary
            && let Some(p) = primary
            && my_pos.distance(p.last_known_pos) <= INCOMING_FIRE_MAX_M
        {
            *self.next_incoming_fire.entry(p.entity_id).or_insert(0) += 1;
        }

        // This agent as others will see it next tick (round BOT-17).
        let prev_fire = self.cues.get(&agent.entity_id).and_then(|c| c.last_fire);
        self.next_cues.insert(
            agent.entity_id,
            TargetCue {
                stance: Some(if intents.locomotion.prone {
                    Stance::Prone
                } else if intents.locomotion.crouch {
                    Stance::Crouched
                } else {
                    Stance::Standing
                }),
                last_fire: if intents.engagement.fire_primary || intents.engagement.fire_secondary {
                    Some(world.tick)
                } else {
                    prev_fire
                },
                sprinting: intents.locomotion.sprint,
            },
        );

        intents.into_command(agent.agent_id, agent.entity_id)
    }
}
