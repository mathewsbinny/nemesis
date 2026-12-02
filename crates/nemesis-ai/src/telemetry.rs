//! Zero-cost-when-disabled structured decision and perception telemetry.

use nemesis_proto::{AgentId, CommandNodeId, OrderId, Tick, Vec3};

/// 3D debug line primitive for live in-engine playtest visualization.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct DebugLine {
    pub start: Vec3,
    pub end: Vec3,
    /// Packed RGBA8 color (`0xRRGGBBAA`).
    pub color_rgba: u32,
}

/// 3D debug sphere primitive for live in-engine playtest visualization.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct DebugSphere {
    pub center: Vec3,
    pub radius: f32,
    /// Packed RGBA8 color (`0xRRGGBBAA`).
    pub color_rgba: u32,
}

/// Per-tick reusable buffer of debug draw primitives (zero allocations when disabled).
#[derive(Clone, Default, Debug)]
pub struct DebugDrawBuffer {
    pub enabled: bool,
    pub lines: Vec<DebugLine>,
    pub spheres: Vec<DebugSphere>,
}

impl DebugDrawBuffer {
    pub fn clear(&mut self) {
        self.lines.clear();
        self.spheres.clear();
    }

    #[inline]
    pub fn line(&mut self, start: Vec3, end: Vec3, color_rgba: u32) {
        if self.enabled {
            self.lines.push(DebugLine {
                start,
                end,
                color_rgba,
            });
        }
    }

    #[inline]
    pub fn sphere(&mut self, center: Vec3, radius: f32, color_rgba: u32) {
        if self.enabled {
            self.spheres.push(DebugSphere {
                center,
                radius,
                color_rgba,
            });
        }
    }
}

/// Bitmask controlling which telemetry categories are recorded.
#[derive(Copy, Clone, Eq, PartialEq, Hash, Default, Debug)]
pub struct TelemetryMask(pub u32);

impl TelemetryMask {
    pub const NONE: Self = Self(0);
    pub const PERCEPTION: Self = Self(1 << 0);
    pub const DECISION: Self = Self(1 << 1);
    pub const NAVIGATION: Self = Self(1 << 2);
    pub const COMMAND: Self = Self(1 << 3);
    pub const ALL: Self =
        Self(Self::PERCEPTION.0 | Self::DECISION.0 | Self::NAVIGATION.0 | Self::COMMAND.0);

    #[inline]
    pub const fn contains(self, flag: Self) -> bool {
        (self.0 & flag.0) == flag.0
    }
}

/// Structured trace record explaining *why* an agent perceived, decided, or steered as it did.
#[derive(Clone, PartialEq, Debug)]
pub enum AgentTraceEvent {
    Perception {
        tick: Tick,
        agent: AgentId,
        contact_count: usize,
        has_visible_threat: bool,
    },
    UtilityDecision {
        tick: Tick,
        agent: AgentId,
        chosen: &'static str,
        scores: Vec<(&'static str, f32)>,
    },
    Navigation {
        tick: Tick,
        agent: AgentId,
        remaining_waypoints: usize,
        stuck: bool,
    },
    CommandOrder {
        tick: Tick,
        order_id: OrderId,
        issuer: CommandNodeId,
        recipient: CommandNodeId,
        mission_label: &'static str,
    },
}

/// Append-only in-memory telemetry sink for tests, debugging, and replay inspection.
#[derive(Clone, Default, Debug)]
pub struct TelemetryLog {
    mask: TelemetryMask,
    events: Vec<AgentTraceEvent>,
}

impl TelemetryLog {
    pub fn new(mask: TelemetryMask) -> Self {
        Self {
            mask,
            events: Vec::new(),
        }
    }

    #[inline]
    pub const fn mask(&self) -> TelemetryMask {
        self.mask
    }

    #[inline]
    pub fn is_enabled(&self, category: TelemetryMask) -> bool {
        self.mask.contains(category)
    }

    #[inline]
    pub fn push(&mut self, event: AgentTraceEvent) {
        self.events.push(event);
    }

    #[inline]
    pub fn events(&self) -> &[AgentTraceEvent] {
        &self.events
    }
}
