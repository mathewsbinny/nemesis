//! `nemesis-ai`: Non-omniscient perception, orthogonal control channels, unified Utility +
//! Hierarchical Task decision engine, spatial influence maps, recursive holonic command graph,
//! squad tactical policies, and structured telemetry.

pub mod channels;
pub mod combat;
pub mod command;
pub mod commander;
pub mod comms;
pub mod concealment;
pub mod cover;
pub mod decision;
pub mod domains;
pub mod flight;
pub mod flight_sim;
pub mod game_squad;
pub mod hunt;
pub mod influence;
pub mod learning;
pub mod legs;
pub mod mines;
pub mod mode_profile;
pub mod motor;
pub mod moves;
pub mod objective_use;
pub mod overwatch;
pub mod perception;
pub mod perch;
pub mod spread;
pub mod squad;
pub mod strategic;
pub mod target_domain;
pub mod telemetry;
pub mod vehicle_use;
pub mod vehicles;

pub use channels::{AgentIntents, AimChannel, EngagementChannel, IntentChannel, LocomotionChannel};
pub use combat::{
    AgentCoverEvent, CoverStatus, LIMITED_AMMO_FIRE_M, NavAgentStatus, QUIET_RELOAD_S,
    TacticalAgentManager, TacticalIntent, ZOOM_MIN_M, ZOOM_SETTLE_S, find_cover_position,
};
pub use command::{
    CommandGraph, CommandNode, MissionType, Order, OrderProgress, OrderRequest, Report, ReportKind,
    RulesOfEngagement, SituationPicture, SubordinateStatus,
};
pub use commander::{
    ChargeState, CommanderConfig, CommanderInput, ForceUnit, ModeState, ObjectiveState, Posture,
    Tasking, TeamPlan, TeamScore, UnitTask, ZoneAssessment, plan_forces, posture,
    rank_zones_in_mode,
};
pub use comms::{CommsEvent, CommsState, CommsTuning};
pub use concealment::{
    ConcealmentGrid, ConcealmentParts, FoliageVolume, GrassView, GroundCover, SightLine,
    concealment,
};
pub use cover::{
    CoverEnd, CoverEvent, CoverEventKind, CoverOrder, CoverPhase, CoverSource, CoverSpot,
    CoverState, CoverStats, CoverTuning, CoverView, check_spot, peek_point, sample_cover,
    search_cover, spot_cost,
};
pub use decision::{Brain, TaskNode, TaskStatus, UtilityArbitrator, UtilityScore};
pub use domains::{
    AgentRole, FixedWingState, drive_fixed_wing, drive_naval_craft, drive_rotary_wing,
    evaluate_kit_support, evaluate_parachute_drop,
};
pub use flight::{
    CraftKind, CraftState, Pilot, PilotHands, PilotOutput, PilotPhase, PilotStats, PilotTarget,
    PilotTask,
};
pub use game_squad::{
    BotNeeds, ClaimOutcome, ComplianceTracker, FollowerChoice, FollowerSituation, GameSquad,
    GameSquadConfig, GameSquads, MemberId, MemberObservation, OrderKind, OrderSource, OrderTuning,
    OrderVerdict, PlanContext, PlannedMission, RequestBoard, RequestId, RequestKind, Responder,
    SquadAction, SquadMember, SquadOrder, SyncResult, TeamRequest, bot_request_need, leash_factor,
    weigh_follower,
};
pub use hunt::{
    HUNT_CONTACT_ZONE_BASE, HUNT_SEARCH_ZONE_BASE, HuntConfig, HuntInput, SearchPoint, plan_hunt,
    record_visits,
};
pub use influence::InfluenceMap2D;
pub use learning::{
    MemoryError, OpponentModel, PerchRecord, StuckEscapeRecord, TacticalBandit, TacticalMemory,
    TacticalPlay,
};
pub use legs::{LegAgent, LegExecutor, LegPhase, LegStats, LegStatus, LegTuning, vehicle_axes};
pub use mines::{MineLayer, MineStep, MineView, RouteMemory, RouteSpot};
pub use mode_profile::{
    AgentBand, InfoRules, ModeFamily, ModePhase, ModeProfile, ModeSide, mode_era, mode_phase,
    mode_profile, mode_side,
};
pub use motor::{
    AgentPerformanceProfile, AimInput, AimOutput, AimStats, AimTraits, Aimer, BODY_AIM_HEIGHT_M,
    DEFAULT_RECOIL_KICK_RAD, ENGAGE_GAP_TICKS, EYE_HEIGHT_M, FLINCH_RAD, HUMAN_MAX_RECOIL_COMP,
    HUMAN_MAX_TURN_RATE_RAD_PER_SEC, HUMAN_MIN_AIM_SPREAD_RAD, HUMAN_MIN_LEAD_ERR,
    HUMAN_MIN_REACTION_TICKS, HUMAN_MIN_SETTLE_S, HUMAN_MIN_SWING, HUMAN_MIN_TRACK_LAG_S,
    HUMAN_MIN_WOBBLE_RAD, MAX_EFFECTIVE_SKILL, MAX_MATCH_FORM_ABS, MAX_MOMENTUM_ABS,
    MIN_EFFECTIVE_SKILL, OPENING_ERROR_MULT, OPENING_FADE_S, SkillProfile, SkillTier,
    TACTICAL_RELOAD_SHARE, WeaponReading, WeaponTracker, aim_skill, angle_between, burst_for_range,
    posture_index,
};
pub use moves::{
    FightView, MovePosture, MoveSegment, MoveStats, MoveStyle, MoveTuning, wanted_posture,
    wants_sprint,
};
pub use objective_use::{UseBoard, UseKind, UsePoint, UseSeeker, UseStats, UseStep, UseTuning};
pub use overwatch::{Overwatch, OverwatchTuning, OverwatchView};
pub use perception::{
    BeliefState, CALLOUT_AWARENESS_CAP, ContactRecord, ContactSource, Detection, DetectionConfig,
    ENGAGE_AWARENESS, HEAR_AWARENESS_CAP, PerceptionContext, SeatEye, SensorConfig, Stance,
    TargetActs, TargetCue, leave_solid,
};
pub use perch::{PerchBoard, PerchState, PerchTuning, RelocateReason, seed_perch_memory};
pub use spread::{
    ApproachSlot, CrowdingMap, LaneChoice, NavTuning, ObjectiveSlots, TacticalOverlay, ThreatZone,
    assign_lane, distance_to_polyline, point_along, route_overlap,
};
pub use squad::{CoverQuery, CoverReservationTable, SquadPolicy, SquadRole};
pub use strategic::{
    PlatoonPolicy, StrategicCommanderPolicy, ZoneObjective, rank_zones, team_contacts,
    unit_from_graph,
};
pub use target_domain::{
    ARMOUR_COVER_M, AT_MINE, Arm, ArmProfile, AtMineData, KitArms, MIN_USEFUL_STRENGTH,
    SLOT_AT_MINE, SLOT_LAUNCHER, SeatArms, Strengths, TargetChoice, TargetClass, target_weight,
};
pub use telemetry::{
    AgentTraceEvent, DebugDrawBuffer, DebugLine, DebugSphere, TelemetryLog, TelemetryMask,
};
pub use vehicle_use::{
    Emplacement, EmplacementBoard, EmplacementStats, EmplacementTuning, GunSeeker, GunStep,
    RIDE_PICKUP_M, RIDE_WAIT_S, RideDriverStep, ride_driver_step,
};
pub use vehicles::{
    ArmorClass, CapabilityProfile, CrewSeatRole, EffectorCaps, VehicleCrewHolon,
    select_best_combined_arms_target,
};
