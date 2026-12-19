//! `NavWorld`: the multi-domain navigation contract (round CW12).
//!
//! [`NavBackend`] answers "is this point walkable" and "a polyline from A to B" for one locomotion domain.
//! A combined-arms host needs more: plans that change domain on the way (walk to a jeep, drive, dismount, walk;
//! sail to a beach; ride a helicopter; jump with a parachute), seats reserved on vehicles, plans that notice when
//! the world changes under them (a wall breached, a bridge dropped, the jeep destroyed), and the tactical
//! geometry an agent decides with (cover, exposure, lines of sight, perches, lanes). [`NavWorld`] is that
//! contract. It is engine-agnostic and owned by `nemesis-nav`; engines and navigation libraries implement it in
//! their own adapter crates (nemesis never depends on them).
//!
//! Only [`NavWorld::find_path`] and [`NavWorld::is_traversable`] are required; every other method has a default
//! that reports "not supported" (`None`, empty, [`PlanError::Unsupported`]), so a simple backend is a two-method
//! implementation and callers degrade gracefully ([`NavWorld::capabilities`] says what is there).
//! [`BackendWorld`] wraps any [`NavBackend`] (grid, waypoint graph, simple mesh); [`WorldAsBackend`] goes the other
//! way, so code written against `&dyn NavBackend` keeps working on a `NavWorld`.
//!
//! Plans are multimodal: a [`NavPlan`] is a list of [`NavLeg`]s, one mode and one vehicle (or none) each, joined by
//! [`LegTransition`]s. Later legs may be returned unrefined (their [`NavLeg::points`] are an abstract route) and are
//! refined when the executor reaches them ([`NavWorld::refine_leg`]). Navigation-world changes reach a backend as
//! [`NavEvent`]s, which travel through the replay stream as `WorldEvent::Nav` records so replays are exact.
//!
//! Determinism: implementations must answer identically for identical inputs and event sequences (no wall clock,
//! no hash-order dependence); times are [`Tick`]s.

use nemesis_proto::{
    AgentId, EntityId, FactionId, LocomotionDomain, NavEventRecord, Tick, Vec3, WorldEvent,
};

use crate::backend::{NavBackend, NavPath};

/// How an agent moves on a leg.
#[derive(Copy, Clone, Eq, PartialEq, Ord, PartialOrd, Hash, Debug)]
#[repr(u8)]
pub enum LegMode {
    /// Walking (on foot).
    Foot = 0,
    /// Swimming to the shore.
    Swim = 1,
    /// Falling under a parachute.
    Parachute = 2,
    /// In a ground vehicle (driving or riding).
    Ground = 3,
    /// In a boat.
    Boat = 4,
    /// In a helicopter.
    Heli = 5,
    /// In an aeroplane.
    Plane = 6,
}

impl LegMode {
    /// Every mode, in index order.
    pub const ALL: [Self; 7] = [
        Self::Foot,
        Self::Swim,
        Self::Parachute,
        Self::Ground,
        Self::Boat,
        Self::Heli,
        Self::Plane,
    ];

    /// The mode for an index (`self as u8`).
    pub const fn from_u8(v: u8) -> Option<Self> {
        match v {
            0 => Some(Self::Foot),
            1 => Some(Self::Swim),
            2 => Some(Self::Parachute),
            3 => Some(Self::Ground),
            4 => Some(Self::Boat),
            5 => Some(Self::Heli),
            6 => Some(Self::Plane),
            _ => None,
        }
    }

    /// The mode's bit in a [`ModeSet`].
    pub const fn bit(self) -> u32 {
        1 << (self as u32)
    }

    /// The locomotion domain whose controller drives the leg (swims and parachute falls are on foot).
    pub const fn domain(self) -> LocomotionDomain {
        match self {
            Self::Foot | Self::Swim | Self::Parachute => LocomotionDomain::Foot,
            Self::Ground => LocomotionDomain::Wheeled,
            Self::Boat => LocomotionDomain::Naval,
            Self::Heli => LocomotionDomain::RotaryAir,
            Self::Plane => LocomotionDomain::FixedWingAir,
        }
    }

    /// Whether the agent sits in a vehicle on this leg.
    pub const fn in_vehicle(self) -> bool {
        matches!(self, Self::Ground | Self::Boat | Self::Heli | Self::Plane)
    }
}

/// A set of [`LegMode`]s a plan may use.
#[derive(Copy, Clone, Eq, PartialEq, Hash, Debug)]
pub struct ModeSet(pub u32);

impl ModeSet {
    /// Every mode.
    pub const ALL: Self = Self(0x7F);
    /// Walking only.
    pub const FOOT_ONLY: Self = Self(1);

    /// Whether `mode` is in the set.
    pub const fn contains(self, mode: LegMode) -> bool {
        self.0 & mode.bit() != 0
    }
}

impl Default for ModeSet {
    fn default() -> Self {
        Self::ALL
    }
}

/// A vehicle seat's role.
#[derive(Copy, Clone, Eq, PartialEq, Ord, PartialOrd, Hash, Debug)]
pub enum SeatRole {
    /// Drives or pilots (exclusive).
    Driver,
    /// A gunner's seat.
    Gunner,
    /// A passenger's seat.
    Passenger,
}

/// What happens between two legs: the executor's cue.
#[derive(Copy, Clone, PartialEq, Debug)]
pub enum LegTransition {
    /// Nothing: the plan's start or goal.
    None,
    /// Get into a seat (`SeatCommand::Mount`), after waiting up to `wait_s` for a driver (passengers).
    Board {
        vehicle: EntityId,
        seat: u8,
        role: SeatRole,
        wait_s: f32,
    },
    /// Stop and get out (`SeatCommand::Dismount`).
    Dismount { vehicle: EntityId, seat: u8 },
    /// Run a boat onto a beach and get out.
    Beach { vehicle: EntityId },
    /// Moor a boat at a dock and get out.
    Dock { vehicle: EntityId },
    /// Take off (the first action of a flight).
    TakeOff { vehicle: EntityId },
    /// Land an aircraft and get out.
    Land { vehicle: EntityId },
    /// Jump with a parachute (from `vehicle`, or already falling).
    Parachute { vehicle: Option<EntityId> },
    /// Swim to the shore.
    Swim,
}

impl LegTransition {
    /// The vehicle this transition involves.
    pub const fn vehicle(self) -> Option<EntityId> {
        match self {
            Self::Board { vehicle, .. }
            | Self::Dismount { vehicle, .. }
            | Self::Beach { vehicle }
            | Self::Dock { vehicle }
            | Self::TakeOff { vehicle }
            | Self::Land { vehicle } => Some(vehicle),
            Self::Parachute { vehicle } => vehicle,
            Self::None | Self::Swim => None,
        }
    }
}

/// An off-mesh traversal that starts at a waypoint (inside a foot leg).
#[derive(Copy, Clone, Eq, PartialEq, Hash, Debug)]
pub enum WaypointAction {
    /// A plain corner.
    None,
    /// Climb a ladder to the next waypoint (hold forward).
    Ladder,
    /// Jump up a ledge (`ActionFlags::JUMP`).
    JumpUp,
    /// Drop down a ledge.
    Drop,
    /// Go through a breach in a destructible part (wait until it is open).
    Breach { part: u32 },
    /// Go through a door (interact while it is closed).
    Door { id: u32 },
}

/// A point of a leg.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct LegWaypoint {
    pub pos: Vec3,
    /// A traversal that starts here and ends at the next waypoint.
    pub action: WaypointAction,
}

impl LegWaypoint {
    /// A plain point.
    pub const fn at(pos: Vec3) -> Self {
        Self {
            pos,
            action: WaypointAction::None,
        }
    }
}

/// One leg of a plan: one mode, one vehicle (or none), one controller.
#[derive(Clone, PartialEq, Debug)]
pub struct NavLeg {
    pub mode: LegMode,
    pub vehicle: Option<EntityId>,
    pub seat: Option<u8>,
    pub role: Option<SeatRole>,
    pub start: Vec3,
    pub end: Vec3,
    /// The points to follow: refined geometry when [`Self::refined`], else the abstract route.
    pub points: Vec<LegWaypoint>,
    pub refined: bool,
    /// The transition that starts the leg (equal to the previous leg's `exit`).
    pub enter: LegTransition,
    /// The transition that ends it.
    pub exit: LegTransition,
    /// Planned start and arrival, seconds after the plan was made.
    pub t_start_s: f32,
    pub eta_s: f32,
    /// Danger accumulated on the leg (weighted seconds).
    pub danger: f32,
    /// Heading at the end, radians counter-clockwise from +X (vehicle legs).
    pub end_yaw: Option<f32>,
}

/// Identifies a plan held by a [`NavWorld`] (refinement, validity checks, release).
#[derive(Copy, Clone, Eq, PartialEq, Ord, PartialOrd, Hash, Debug)]
pub struct PlanId(pub u32);

/// A multimodal plan.
#[derive(Clone, PartialEq, Debug)]
pub struct NavPlan {
    pub id: PlanId,
    pub legs: Vec<NavLeg>,
    /// Arrival at the goal, seconds after `made_at`.
    pub eta_s: f32,
    /// Total weighted cost (seconds plus weighted danger).
    pub cost: f32,
    pub danger: f32,
    pub made_at: Tick,
}

/// Where and how the agent is when it asks for a plan.
#[derive(Copy, Clone, PartialEq, Debug)]
pub enum NavStart {
    Foot(Vec3),
    /// In a seat (a vehicle that is gone or destroyed means bailing out by its domain).
    InVehicle {
        vehicle: EntityId,
        seat: u8,
        pos: Vec3,
    },
    Swimming(Vec3),
    Falling {
        pos: Vec3,
        parachute: bool,
    },
}

impl NavStart {
    /// The agent's position.
    pub const fn position(self) -> Vec3 {
        match self {
            Self::Foot(p) | Self::Swimming(p) => p,
            Self::InVehicle { pos, .. } | Self::Falling { pos, .. } => pos,
        }
    }
}

/// What an agent may use (the host's or the decision layer's choice; NEM-VEH1 sets these per agent).
#[derive(Copy, Clone, Eq, PartialEq, Hash, Debug)]
pub struct NavAgentProfile {
    pub may_drive: bool,
    pub may_pilot: bool,
    pub modes: ModeSet,
}

impl Default for NavAgentProfile {
    fn default() -> Self {
        Self {
            may_drive: true,
            may_pilot: true,
            modes: ModeSet::ALL,
        }
    }
}

/// A plan request.
#[derive(Clone, PartialEq, Debug)]
pub struct NavPlanRequest {
    pub agent: AgentId,
    /// The agent's entity (seat occupancy and reservations are keyed by entity).
    pub entity: EntityId,
    pub faction: FactionId,
    pub start: NavStart,
    /// Reached on foot.
    pub goal: Vec3,
    pub now: Tick,
    pub profile: NavAgentProfile,
    /// Vehicles the agent may consider (`None`: every vehicle the backend knows that the faction may use).
    pub vehicles: Option<Vec<EntityId>>,
}

/// Why no plan.
#[derive(Copy, Clone, Eq, PartialEq, Hash, Debug)]
pub enum PlanError {
    /// The backend does not plan multimodally (use [`NavWorld::find_path`]).
    Unsupported,
    /// No navigation data near the start or the goal.
    OffMesh,
    /// No way within the modes, vehicles and limits.
    NoPath,
    /// The search budget ran out.
    WorkLimit,
}

/// Why a plan should be replanned.
#[derive(Copy, Clone, PartialEq, Debug)]
pub enum ReplanReason {
    /// The navigation data under the plan changed (a rebuilt tile, a compaction).
    WorldChanged,
    /// A vehicle the plan uses is gone or destroyed.
    VehicleGone(EntityId),
    /// A seat the plan needs is taken by someone else.
    SeatTaken { vehicle: EntityId, seat: u8 },
    /// The agent's seat reservation was lost or expired.
    ReservationLost { vehicle: EntityId, seat: u8 },
    /// A vehicle to board is this far from where the plan expected it, metres.
    VehicleMoved { vehicle: EntityId, metres: f32 },
    /// The backend no longer holds the plan.
    UnknownPlan,
}

/// Extra cost of being at a point in a mode, per mille of the time spent there (1000: one second there costs as
/// much as one more second of travel). This is how nemesis's threat knowledge, learned death zones, crowding,
/// lane preference and per-agent jitter reach a backend's planner. Implementations must be deterministic.
pub trait CostOverlay {
    fn cost_per_mille(&self, mode: LegMode, p: Vec3) -> u32;
}

/// No extra cost anywhere.
#[derive(Copy, Clone, Eq, PartialEq, Default, Debug)]
pub struct NoOverlay;

impl CostOverlay for NoOverlay {
    fn cost_per_mille(&self, _mode: LegMode, _p: Vec3) -> u32 {
        0
    }
}

/// A vehicle as the decision layer observes it this tick (pose, motion, health), for backends that track vehicles.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct NavVehicleState {
    pub entity: EntityId,
    pub faction: FactionId,
    pub domain: LocomotionDomain,
    pub position: Vec3,
    pub yaw_rad: f32,
    pub velocity: Vec3,
    pub alive: bool,
}

/// A perch's tactical role.
#[derive(Copy, Clone, Eq, PartialEq, Ord, PartialOrd, Hash, Debug)]
#[repr(u8)]
pub enum PerchRole {
    /// Long sightlines (100-300 m), height, low exposure.
    Sniper = 0,
    /// Machine-gun overwatch: shorter range, a wide arc over an objective or lane.
    MachineGun = 1,
    /// Anti-tank ambush: a view onto vehicle roads, cover, a short retreat.
    AntiTank = 2,
}

impl PerchRole {
    pub const fn from_u8(v: u8) -> Option<Self> {
        match v {
            0 => Some(Self::Sniper),
            1 => Some(Self::MachineGun),
            2 => Some(Self::AntiTank),
            _ => None,
        }
    }
}

/// A perch request.
#[derive(Clone, PartialEq, Debug)]
pub struct PerchQuery {
    /// Only perches within `radius` metres (plan) of this point, if set.
    pub center: Option<Vec3>,
    pub radius: f32,
    pub role: PerchRole,
    pub faction: FactionId,
    /// The front: objective positions with weights per mille (perches overlooking them score higher).
    pub front: Vec<(Vec3, u32)>,
}

/// A scored perch.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct NavPerch {
    /// Stable id within the backend (until the world is rebuilt under it).
    pub id: u32,
    pub pos: Vec3,
    /// Backend score for the requested role (higher is better; causeway: 0-1900).
    pub score: u32,
    /// Height advantage, metres.
    pub height: f32,
    /// Observers that can see a body there (lower is safer).
    pub exposure: u16,
}

/// A lane: one of a few distinct corridors from a spawn area to an objective.
#[derive(Clone, PartialEq, Debug)]
pub struct NavLane {
    pub id: u32,
    /// Rank among the pair's lanes (0 = cheapest).
    pub rank: u8,
    pub points: Vec<Vec3>,
    pub length: f32,
    /// Largest overlap with a better-ranked lane, per mille of its length.
    pub overlap_pm: u16,
    /// Still passable (no destroyed floor under it).
    pub open: bool,
}

/// A cover request.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct NavCoverQuery {
    pub center: Vec3,
    pub radius: f32,
    /// Only cover between the point and this threat.
    pub threat: Option<Vec3>,
    /// Full cover only (else half cover too).
    pub full_only: bool,
}

/// A cover point.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct NavCover {
    pub pos: Vec3,
    /// Unit direction (plan) towards the cover.
    pub dir: Vec3,
    pub height: f32,
    pub full: bool,
    /// Destructible cover (riskier).
    pub destructible: bool,
    /// Observers that see a body there.
    pub exposure: u16,
}

/// What a backend supports.
#[derive(Copy, Clone, Eq, PartialEq, Hash, Default, Debug)]
pub struct NavCaps {
    pub multimodal: bool,
    pub seats: bool,
    pub cover: bool,
    pub visibility: bool,
    pub exposure: bool,
    pub perches: bool,
    pub lanes: bool,
    pub events: bool,
}

/// What a navigation-world event changed.
#[derive(Copy, Clone, Eq, PartialEq, Hash, Default, Debug)]
pub struct NavChange {
    /// Navigation data changed: plans may be stale or better routes may exist (replan).
    pub world_changed: bool,
    /// A vehicle or seat changed (plans through it may need checking).
    pub vehicles_changed: bool,
}

/// A navigation-world change, as the host reports it (protocol 0.2 records it as `WorldEvent::Nav`).
#[derive(Clone, PartialEq, Debug)]
pub enum NavEvent {
    /// A destructible part changed state (0 = intact).
    PartState { object: u32, part: u16, state: u8 },
    /// An object collapsed into its ruin.
    ObjectCollapsed { object: u32 },
    /// A door, gate or lift opened or closed.
    LinkState { link: u32, open: bool },
    /// A dynamic blocker (a wreck, a parked vehicle) placed or moved: an upright cylinder.
    BlockerCylinder {
        id: u32,
        center: Vec3,
        radius: f32,
        height: f32,
    },
    /// A dynamic blocker removed.
    BlockerRemove { id: u32 },
    /// A seat's occupant changed (`None`: empty).
    SeatOccupancy {
        vehicle: EntityId,
        seat: u8,
        occupant: Option<EntityId>,
    },
    /// A vehicle was destroyed or removed.
    VehicleGone { vehicle: EntityId },
    /// A backend-specific event (kind `>= 0x8000`).
    Custom(NavEventRecord),
}

/// Kind tags of the well-known [`NavEvent`]s in a `NavEventRecord`.
pub mod nav_event_kind {
    pub const PART_STATE: u16 = 1;
    pub const OBJECT_COLLAPSED: u16 = 2;
    pub const LINK_STATE: u16 = 3;
    pub const BLOCKER_CYLINDER: u16 = 4;
    pub const BLOCKER_REMOVE: u16 = 5;
    pub const SEAT_OCCUPANCY: u16 = 6;
    pub const VEHICLE_GONE: u16 = 7;
    /// First backend-specific kind.
    pub const CUSTOM_FIRST: u16 = 0x8000;
}

impl NavEvent {
    /// The replay record (little-endian payload).
    pub fn to_record(&self) -> NavEventRecord {
        use nav_event_kind as k;
        let mut p = Vec::new();
        let kind = match self {
            Self::PartState {
                object,
                part,
                state,
            } => {
                p.extend_from_slice(&object.to_le_bytes());
                p.extend_from_slice(&part.to_le_bytes());
                p.push(*state);
                k::PART_STATE
            }
            Self::ObjectCollapsed { object } => {
                p.extend_from_slice(&object.to_le_bytes());
                k::OBJECT_COLLAPSED
            }
            Self::LinkState { link, open } => {
                p.extend_from_slice(&link.to_le_bytes());
                p.push(u8::from(*open));
                k::LINK_STATE
            }
            Self::BlockerCylinder {
                id,
                center,
                radius,
                height,
            } => {
                p.extend_from_slice(&id.to_le_bytes());
                for v in [center.x, center.y, center.z, *radius, *height] {
                    p.extend_from_slice(&v.to_bits().to_le_bytes());
                }
                k::BLOCKER_CYLINDER
            }
            Self::BlockerRemove { id } => {
                p.extend_from_slice(&id.to_le_bytes());
                k::BLOCKER_REMOVE
            }
            Self::SeatOccupancy {
                vehicle,
                seat,
                occupant,
            } => {
                p.extend_from_slice(&vehicle.to_raw().to_le_bytes());
                p.push(*seat);
                match occupant {
                    Some(o) => {
                        p.push(1);
                        p.extend_from_slice(&o.to_raw().to_le_bytes());
                    }
                    None => p.push(0),
                }
                k::SEAT_OCCUPANCY
            }
            Self::VehicleGone { vehicle } => {
                p.extend_from_slice(&vehicle.to_raw().to_le_bytes());
                k::VEHICLE_GONE
            }
            Self::Custom(rec) => return rec.clone(),
        };
        NavEventRecord { kind, payload: p }
    }

    /// Decodes a record; unknown kinds below `0x8000` and malformed payloads give `None`, kinds `>= 0x8000`
    /// come back as [`NavEvent::Custom`].
    pub fn from_record(rec: &NavEventRecord) -> Option<Self> {
        use nav_event_kind as k;
        if rec.kind >= k::CUSTOM_FIRST {
            return Some(Self::Custom(rec.clone()));
        }
        let mut r = PayloadReader {
            data: &rec.payload,
            pos: 0,
        };
        let ev = match rec.kind {
            k::PART_STATE => Self::PartState {
                object: r.u32()?,
                part: r.u16()?,
                state: r.u8()?,
            },
            k::OBJECT_COLLAPSED => Self::ObjectCollapsed { object: r.u32()? },
            k::LINK_STATE => Self::LinkState {
                link: r.u32()?,
                open: r.u8()? != 0,
            },
            k::BLOCKER_CYLINDER => Self::BlockerCylinder {
                id: r.u32()?,
                center: Vec3::new(r.f32()?, r.f32()?, r.f32()?),
                radius: r.f32()?,
                height: r.f32()?,
            },
            k::BLOCKER_REMOVE => Self::BlockerRemove { id: r.u32()? },
            k::SEAT_OCCUPANCY => {
                let vehicle = EntityId::from_raw(r.u64()?);
                let seat = r.u8()?;
                let occupant = match r.u8()? {
                    0 => None,
                    1 => Some(EntityId::from_raw(r.u64()?)),
                    _ => return None,
                };
                Self::SeatOccupancy {
                    vehicle,
                    seat,
                    occupant,
                }
            }
            k::VEHICLE_GONE => Self::VehicleGone {
                vehicle: EntityId::from_raw(r.u64()?),
            },
            _ => return None,
        };
        (r.pos == rec.payload.len()).then_some(ev)
    }

    /// The `WorldEvent` that carries it through `WorldStepInput` and replays.
    pub fn to_world_event(&self) -> WorldEvent {
        WorldEvent::Nav(self.to_record())
    }
}

struct PayloadReader<'a> {
    data: &'a [u8],
    pos: usize,
}

impl PayloadReader<'_> {
    fn take<const N: usize>(&mut self) -> Option<[u8; N]> {
        let end = self.pos.checked_add(N)?;
        let s = self.data.get(self.pos..end)?;
        let mut out = [0u8; N];
        out.copy_from_slice(s);
        self.pos = end;
        Some(out)
    }
    fn u8(&mut self) -> Option<u8> {
        Some(self.take::<1>()?[0])
    }
    fn u16(&mut self) -> Option<u16> {
        Some(u16::from_le_bytes(self.take()?))
    }
    fn u32(&mut self) -> Option<u32> {
        Some(u32::from_le_bytes(self.take()?))
    }
    fn u64(&mut self) -> Option<u64> {
        Some(u64::from_le_bytes(self.take()?))
    }
    fn f32(&mut self) -> Option<f32> {
        Some(f32::from_bits(self.u32()?))
    }
}

/// The posture a place on the navigation surface needs (see [`NavWorld::posture_at`]).
#[derive(Copy, Clone, Eq, PartialEq, Debug, Default)]
pub enum NavPosture {
    /// Room to stand.
    #[default]
    Stand,
    /// A ceiling too low to stand under: crouch.
    Crouch,
    /// A ceiling too low to crouch under: go prone.
    Prone,
}

/// The multi-domain navigation contract (see the module documentation).
pub trait NavWorld: core::fmt::Debug {
    /// Whether `point` is traversable for `domain`.
    fn is_traversable(&self, point: Vec3, domain: LocomotionDomain) -> bool;

    /// A single-domain path from `start` to `goal`, priced with `cost` where the backend supports overlays.
    fn find_path(
        &self,
        start: Vec3,
        goal: Vec3,
        domain: LocomotionDomain,
        cost: &dyn CostOverlay,
    ) -> Option<NavPath>;

    /// What the backend supports.
    fn capabilities(&self) -> NavCaps {
        NavCaps::default()
    }

    /// The nearest navigable point within `max_dist` metres.
    fn nearest(&self, _point: Vec3, _domain: LocomotionDomain, _max_dist: f32) -> Option<Vec3> {
        None
    }

    /// A straight move on the navigation surface: `None` if clear (or unsupported), else where it stops.
    fn raycast(&self, _from: Vec3, _to: Vec3, _domain: LocomotionDomain) -> Option<Vec3> {
        None
    }

    /// The lowest posture the surface at `point` leaves room for (round BOT-PERF-2): [`NavPosture::Crouch`] under a
    /// ceiling too low to stand, [`NavPosture::Prone`] under one too low to crouch. [`NavPosture::Stand`] where
    /// standing fits, off the surface, or when the backend does not know.
    fn posture_at(&self, _point: Vec3, _domain: LocomotionDomain) -> NavPosture {
        NavPosture::Stand
    }

    /// A multimodal plan (the first leg refined). The backend keeps the plan (for [`Self::refine_leg`] and
    /// [`Self::check_plan`]) until [`Self::release_plan`], and reserves the seats it boards for the request's
    /// entity.
    fn plan(
        &mut self,
        _req: &NavPlanRequest,
        _cost: &dyn CostOverlay,
    ) -> Result<NavPlan, PlanError> {
        Err(PlanError::Unsupported)
    }

    /// Refines a leg of a held plan (vehicle legs may be refined again from the agent's position, `from`).
    fn refine_leg(&mut self, _plan: PlanId, _leg: usize, _from: Option<Vec3>) -> Option<NavLeg> {
        None
    }

    /// Whether a held plan still holds for `entity` now.
    fn check_plan(&self, _plan: PlanId, _entity: EntityId, _now: Tick) -> Result<(), ReplanReason> {
        Ok(())
    }

    /// Forgets a plan and releases its seat reservations.
    fn release_plan(&mut self, _plan: PlanId, _entity: EntityId) {}

    /// Reserves a seat for `entity` until `until`; `false` if another agent holds it.
    fn reserve_seat(
        &mut self,
        _vehicle: EntityId,
        _seat: u8,
        _entity: EntityId,
        _now: Tick,
        _until: Tick,
    ) -> bool {
        false
    }

    /// Releases a seat reservation.
    fn release_seat(&mut self, _vehicle: EntityId, _seat: u8, _entity: EntityId) {}

    /// The vehicles' poses this tick (called once per tick before any planning).
    fn observe(&mut self, _now: Tick, _vehicles: &[NavVehicleState]) {}

    /// Applies a navigation-world event.
    fn apply_event(&mut self, _event: &NavEvent) -> NavChange {
        NavChange::default()
    }

    /// A counter that moves whenever the navigation data changes (plans made before may be stale or improvable).
    fn version(&self) -> u64 {
        0
    }

    /// Cover points.
    fn cover(&self, _q: &NavCoverQuery, _out: &mut Vec<NavCover>) {}

    /// Line of sight between two eye points (`None`: unsupported).
    fn visible(&self, _from: Vec3, _to: Vec3) -> Option<bool> {
        None
    }

    /// Exposure at a point, `0.0` (unseen) to `1.0` (the most exposed ground of the level).
    fn exposure(&self, _p: Vec3) -> Option<f32> {
        None
    }

    /// Perches for a role, best first.
    fn perches(&self, _q: &PerchQuery, _out: &mut Vec<NavPerch>) {}

    /// Whether a perch is still usable (its floor intact, its tile not rebuilt away).
    fn perch_valid(&self, _id: u32) -> bool {
        true
    }

    /// The lanes from the spawn area nearest `from` to the objective nearest `to`, in rank order.
    fn lanes(&self, _from: Vec3, _to: Vec3, _mode: LegMode, _out: &mut Vec<NavLane>) {}

    /// Local avoidance: a velocity near `pref_vel` that avoids `neighbours` (`None`: unsupported).
    fn avoid(
        &self,
        _me: (Vec3, Vec3, f32),
        _neighbours: &[(Vec3, Vec3, f32)],
        _pref_vel: Vec3,
        _max_speed: f32,
    ) -> Option<Vec3> {
        None
    }

    /// The flight floor at a point (round BOT-15): the height of the ground and anything solid on it (roofs, trees,
    /// masts) that an aircraft must stay above, from the backend's air layer. `None`: no air layer here (the pilot
    /// then keeps its clearance over where it took off and over the route's own heights).
    fn air_floor(&self, _x: f32, _y: f32) -> Option<f32> {
        None
    }
}

/// A [`NavBackend`] seen as a single-domain [`NavWorld`] (grid, waypoint graph, simple mesh): plans have one foot
/// leg; cost overlays are ignored.
#[derive(Clone, Debug)]
pub struct BackendWorld<B: NavBackend> {
    pub backend: B,
    next_plan: u32,
}

impl<B: NavBackend> BackendWorld<B> {
    pub fn new(backend: B) -> Self {
        Self {
            backend,
            next_plan: 1,
        }
    }
}

impl<B: NavBackend + core::fmt::Debug> NavWorld for BackendWorld<B> {
    fn is_traversable(&self, point: Vec3, domain: LocomotionDomain) -> bool {
        self.backend.is_traversable(point, domain)
    }

    fn find_path(
        &self,
        start: Vec3,
        goal: Vec3,
        domain: LocomotionDomain,
        _cost: &dyn CostOverlay,
    ) -> Option<NavPath> {
        self.backend.find_path(start, goal, domain)
    }

    fn plan(&mut self, req: &NavPlanRequest, cost: &dyn CostOverlay) -> Result<NavPlan, PlanError> {
        let NavStart::Foot(start) = req.start else {
            return Err(PlanError::Unsupported);
        };
        let path = self
            .find_path(start, req.goal, LocomotionDomain::Foot, cost)
            .ok_or(PlanError::NoPath)?;
        let id = PlanId(self.next_plan);
        self.next_plan = self.next_plan.wrapping_add(1).max(1);
        let end = path.waypoints.last().copied().unwrap_or(req.goal);
        Ok(NavPlan {
            id,
            legs: vec![NavLeg {
                mode: LegMode::Foot,
                vehicle: None,
                seat: None,
                role: None,
                start,
                end,
                points: path
                    .waypoints
                    .iter()
                    .copied()
                    .map(LegWaypoint::at)
                    .collect(),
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
}

/// A [`NavWorld`] seen as a [`NavBackend`] (for code written against `&dyn NavBackend`: squads, influence maps,
/// cover search).
#[derive(Copy, Clone, Debug)]
pub struct WorldAsBackend<'a>(pub &'a dyn NavWorld);

impl NavBackend for WorldAsBackend<'_> {
    fn is_traversable(&self, point: Vec3, domain: LocomotionDomain) -> bool {
        self.0.is_traversable(point, domain)
    }

    fn find_path(&self, start: Vec3, goal: Vec3, domain: LocomotionDomain) -> Option<NavPath> {
        self.0.find_path(start, goal, domain, &NoOverlay)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{WaypointFlags, WaypointGraph, WaypointId};

    fn graph() -> WaypointGraph {
        let mut g = WaypointGraph::new();
        g.add_node(WaypointId(0), Vec3::new(0.0, 0.0, 0.0), WaypointFlags::NONE);
        g.add_node(
            WaypointId(1),
            Vec3::new(10.0, 0.0, 0.0),
            WaypointFlags::NONE,
        );
        g.add_node(
            WaypointId(2),
            Vec3::new(10.0, 10.0, 0.0),
            WaypointFlags::NONE,
        );
        g.connect_bidirectional(WaypointId(0), WaypointId(1), 1.0, WaypointFlags::NONE);
        g.connect_bidirectional(WaypointId(1), WaypointId(2), 1.0, WaypointFlags::NONE);
        g
    }

    #[test]
    fn nav_events_roundtrip_through_records() {
        let events = [
            NavEvent::PartState {
                object: 200,
                part: 3,
                state: 1,
            },
            NavEvent::ObjectCollapsed { object: 7 },
            NavEvent::LinkState {
                link: 9,
                open: true,
            },
            NavEvent::BlockerCylinder {
                id: 4,
                center: Vec3::new(1.0, -2.0, 0.5),
                radius: 2.5,
                height: 3.0,
            },
            NavEvent::BlockerRemove { id: 4 },
            NavEvent::SeatOccupancy {
                vehicle: EntityId::new(5, 1),
                seat: 2,
                occupant: Some(EntityId::new(9, 0)),
            },
            NavEvent::SeatOccupancy {
                vehicle: EntityId::new(5, 1),
                seat: 0,
                occupant: None,
            },
            NavEvent::VehicleGone {
                vehicle: EntityId::new(5, 1),
            },
            NavEvent::Custom(NavEventRecord {
                kind: 0x8123,
                payload: vec![1, 2],
            }),
        ];
        for ev in events {
            let rec = ev.to_record();
            assert_eq!(NavEvent::from_record(&rec), Some(ev.clone()));
            assert_eq!(ev.to_world_event(), WorldEvent::Nav(rec));
        }
        // Malformed payloads and unknown low kinds are refused.
        assert_eq!(
            NavEvent::from_record(&NavEventRecord {
                kind: nav_event_kind::PART_STATE,
                payload: vec![1, 2],
            }),
            None
        );
        assert_eq!(
            NavEvent::from_record(&NavEventRecord {
                kind: 77,
                payload: Vec::new(),
            }),
            None
        );
    }

    #[test]
    fn backend_world_plans_one_foot_leg_and_wraps_back() {
        let mut w = BackendWorld::new(graph());
        let req = NavPlanRequest {
            agent: AgentId::new(0, 0),
            entity: EntityId::new(0, 0),
            faction: FactionId(1),
            start: NavStart::Foot(Vec3::new(0.0, 0.0, 0.0)),
            goal: Vec3::new(10.0, 10.0, 0.0),
            now: Tick(3),
            profile: NavAgentProfile::default(),
            vehicles: None,
        };
        let plan = w.plan(&req, &NoOverlay);
        let Ok(plan) = plan else {
            panic!("no plan: {plan:?}");
        };
        assert_eq!(plan.legs.len(), 1);
        assert_eq!(plan.legs[0].mode, LegMode::Foot);
        // The graph path: three nodes plus the goal itself.
        assert_eq!(plan.legs[0].points.len(), 4);
        assert_eq!(plan.made_at, Tick(3));
        // Not supported: vehicles, tactics.
        let in_vehicle = NavPlanRequest {
            start: NavStart::InVehicle {
                vehicle: EntityId::new(4, 0),
                seat: 0,
                pos: Vec3::ZERO,
            },
            ..req
        };
        assert_eq!(w.plan(&in_vehicle, &NoOverlay), Err(PlanError::Unsupported));
        assert_eq!(w.capabilities(), NavCaps::default());
        assert_eq!(w.visible(Vec3::ZERO, Vec3::ZERO), None);
        // And back to a NavBackend: the same path.
        let as_backend = WorldAsBackend(&w);
        let direct = graph().find_path(
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(10.0, 10.0, 0.0),
            LocomotionDomain::Foot,
        );
        assert_eq!(
            as_backend.find_path(
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(10.0, 10.0, 0.0),
                LocomotionDomain::Foot
            ),
            direct
        );
    }

    #[test]
    fn modes_map_to_domains() {
        for (i, m) in LegMode::ALL.iter().enumerate() {
            assert_eq!(LegMode::from_u8(i as u8), Some(*m));
            assert!(ModeSet::ALL.contains(*m));
        }
        assert!(ModeSet::FOOT_ONLY.contains(LegMode::Foot));
        assert!(!ModeSet::FOOT_ONLY.contains(LegMode::Heli));
        assert_eq!(LegMode::Heli.domain(), LocomotionDomain::RotaryAir);
        assert!(!LegMode::Parachute.in_vehicle());
        assert!(LegMode::Boat.in_vehicle());
    }
}
