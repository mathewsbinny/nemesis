//! Zero-cost-when-disabled structured decision and perception telemetry.

use nemesis_proto::{AgentId, CommandNodeId, OrderId, Tick};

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
