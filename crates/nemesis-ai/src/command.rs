//! Recursive holonic `CommandNode` graph with deterministic tick-stamped Orders & Reports.

use std::collections::BTreeMap;

use nemesis_proto::{AgentId, CommandNodeId, EntityId, FactionId, OrderId, Tick, Vec3};

use crate::perception::ContactRecord;

/// Rules of engagement attached to an `Order`.
#[derive(Copy, Clone, Eq, PartialEq, Default, Debug)]
pub enum RulesOfEngagement {
    #[default]
    WeaponsFree,
    ReturnFireOnly,
    HoldFire,
}

/// Mission-command objective issued downward from a superior `CommandNode`.
#[derive(Copy, Clone, PartialEq, Debug)]
pub enum MissionType {
    HoldPosition(Vec3),
    MoveTo(Vec3),
    SuppressArea { target: Vec3, from_pos: Vec3 },
    FlankTarget { flank_pos: Vec3, target: Vec3 },
    AssaultObjective(Vec3),
}

/// Progress reported upward for an active `Order`.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub enum OrderProgress {
    Accepted,
    InProgress,
    Blocked,
    Completed,
    Failed,
}

/// Parameters for issuing a new `Order` via `CommandGraph::issue_order`.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct OrderRequest {
    pub issuer: CommandNodeId,
    pub recipient: CommandNodeId,
    pub delivery_tick: Tick,
    pub mission: MissionType,
    pub priority: f32,
    pub acceptable_risk: f32,
    pub roe: RulesOfEngagement,
}

/// Mission-command order flowing downward in the command graph.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct Order {
    pub id: OrderId,
    pub issuer: CommandNodeId,
    pub recipient: CommandNodeId,
    pub delivery_tick: Tick,
    pub mission: MissionType,
    pub priority: f32,
    /// `[0.0, 1.0]` modulating how strongly subordinates prioritize mission over self-preservation.
    pub acceptable_risk: f32,
    pub roe: RulesOfEngagement,
}

/// Structured report payload flowing upward from subordinate to superior.
#[derive(Copy, Clone, PartialEq, Debug)]
pub enum ReportKind {
    ContactSighted(ContactRecord),
    StatusUpdate {
        position: Vec3,
        health_ratio: f32,
        alive: bool,
    },
    OrderStatus {
        order_id: OrderId,
        progress: OrderProgress,
    },
}

/// Tick-stamped upward report.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct Report {
    pub sender: CommandNodeId,
    pub recipient: CommandNodeId,
    pub delivery_tick: Tick,
    pub kind: ReportKind,
}

/// Subordinate readiness snapshot maintained inside a superior's `SituationPicture`.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct SubordinateStatus {
    pub position: Vec3,
    pub health_ratio: f32,
    pub alive: bool,
    pub last_updated: Tick,
}

/// Scoped tactical picture owned by any `CommandNode` (fused strictly from upward reports).
#[derive(Clone, Default, Debug)]
pub struct SituationPicture {
    pub contacts: BTreeMap<EntityId, ContactRecord>,
    pub subordinates: BTreeMap<CommandNodeId, SubordinateStatus>,
}

impl SituationPicture {
    /// Merges a contact report if fresher or higher-confidence than existing knowledge.
    pub fn ingest_contact(&mut self, rec: ContactRecord) {
        match self.contacts.get_mut(&rec.entity_id) {
            Some(existing) => {
                if rec.last_sensed_tick >= existing.last_sensed_tick
                    || rec.confidence > existing.confidence
                {
                    *existing = rec;
                }
            }
            None => {
                self.contacts.insert(rec.entity_id, rec);
            }
        }
    }

    /// Prunes stale contacts older than `max_age_ticks`.
    pub fn prune(&mut self, current_tick: Tick, max_age_ticks: u64) {
        self.contacts
            .retain(|_, rec| current_tick.0.saturating_sub(rec.last_sensed_tick.0) <= max_age_ticks);
    }

    /// Returns the highest-threat known contact in this node's picture.
    pub fn primary_threat(&self) -> Option<&ContactRecord> {
        let mut best: Option<&ContactRecord> = None;
        for rec in self.contacts.values() {
            let better = match best {
                Some(b) => rec.threat_score > b.threat_score,
                None => true,
            };
            if better {
                best = Some(rec);
            }
        }
        best
    }
}

/// Recursive holon in the command graph (represents an individual, crew, squad, platoon, or commander).
#[derive(Clone, Debug)]
pub struct CommandNode {
    pub id: CommandNodeId,
    pub faction: FactionId,
    pub parent: Option<CommandNodeId>,
    pub subordinates: Vec<CommandNodeId>,
    /// If this node is a leaf agent, its bound `AgentId`.
    pub bound_agent: Option<AgentId>,
    /// If this node is a unit/squad, the designated leader agent (if physical).
    pub leader_agent: Option<AgentId>,
    pub active_order: Option<Order>,
    pub picture: SituationPicture,
}

/// Deterministic recursive command graph with tick-stamped order/report delivery and leader succession.
#[derive(Clone, Default, Debug)]
pub struct CommandGraph {
    next_node_index: u32,
    next_order_id: u64,
    nodes: BTreeMap<CommandNodeId, CommandNode>,
    agent_to_node: BTreeMap<AgentId, CommandNodeId>,
    pending_orders: Vec<Order>,
    pending_reports: Vec<Report>,
}

impl CommandGraph {
    pub fn new() -> Self {
        Self::default()
    }

    /// Creates a new unit/echelon `CommandNode` (e.g., Squad, Platoon, TaskForce, Commander).
    pub fn create_unit(
        &mut self,
        faction: FactionId,
        parent: Option<CommandNodeId>,
    ) -> CommandNodeId {
        let id = CommandNodeId::new(self.next_node_index, 0);
        self.next_node_index += 1;

        self.nodes.insert(
            id,
            CommandNode {
                id,
                faction,
                parent,
                subordinates: Vec::new(),
                bound_agent: None,
                leader_agent: None,
                active_order: None,
                picture: SituationPicture::default(),
            },
        );
        if let Some(p) = parent
            && let Some(parent_node) = self.nodes.get_mut(&p)
        {
            parent_node.subordinates.push(id);
        }
        id
    }

    /// Registers a leaf agent `CommandNode` and attaches it under `parent`.
    pub fn attach_agent(
        &mut self,
        agent_id: AgentId,
        faction: FactionId,
        parent: Option<CommandNodeId>,
    ) -> CommandNodeId {
        let id = CommandNodeId::new(self.next_node_index, 0);
        self.next_node_index += 1;

        self.nodes.insert(
            id,
            CommandNode {
                id,
                faction,
                parent,
                subordinates: Vec::new(),
                bound_agent: Some(agent_id),
                leader_agent: Some(agent_id),
                active_order: None,
                picture: SituationPicture::default(),
            },
        );
        self.agent_to_node.insert(agent_id, id);

        if let Some(p) = parent
            && let Some(parent_node) = self.nodes.get_mut(&p)
        {
            parent_node.subordinates.push(id);
            if parent_node.leader_agent.is_none() {
                parent_node.leader_agent = Some(agent_id);
            }
        }
        id
    }

    /// Dynamically reassigns a subordinate node to a new superior (supports ad-hoc task forces).
    pub fn reparent(&mut self, child: CommandNodeId, new_parent: Option<CommandNodeId>) {
        let old_parent = self.nodes.get(&child).and_then(|n| n.parent);
        if let Some(old_p) = old_parent
            && let Some(p_node) = self.nodes.get_mut(&old_p)
        {
            p_node.subordinates.retain(|&s| s != child);
        }
        if let Some(node) = self.nodes.get_mut(&child) {
            node.parent = new_parent;
        }
        if let Some(new_p) = new_parent
            && let Some(p_node) = self.nodes.get_mut(&new_p)
            && !p_node.subordinates.contains(&child)
        {
            p_node.subordinates.push(child);
        }
    }

    #[inline]
    pub fn node(&self, id: CommandNodeId) -> Option<&CommandNode> {
        self.nodes.get(&id)
    }

    #[inline]
    pub fn node_mut(&mut self, id: CommandNodeId) -> Option<&mut CommandNode> {
        self.nodes.get_mut(&id)
    }

    #[inline]
    pub fn node_for_agent(&self, agent_id: AgentId) -> Option<CommandNodeId> {
        self.agent_to_node.get(&agent_id).copied()
    }

    pub fn nodes(&self) -> impl Iterator<Item = &CommandNode> {
        self.nodes.values()
    }

    /// Enqueues a tick-stamped `Order` from `req.issuer` to `req.recipient`.
    pub fn issue_order(&mut self, req: OrderRequest) -> Order {
        self.next_order_id += 1;
        let order = Order {
            id: OrderId(self.next_order_id),
            issuer: req.issuer,
            recipient: req.recipient,
            delivery_tick: req.delivery_tick,
            mission: req.mission,
            priority: req.priority,
            acceptable_risk: req.acceptable_risk,
            roe: req.roe,
        };
        self.pending_orders.push(order);
        order
    }

    /// Enqueues a tick-stamped `Report` from `sender` to `recipient`.
    pub fn send_report(&mut self, report: Report) {
        self.pending_reports.push(report);
    }

    /// Delivers all pending reports and orders whose `delivery_tick <= current_tick`
    /// in deterministic order, and performs automatic leader succession where needed.
    pub fn pump_messages(&mut self, current_tick: Tick) {
        // 1. Deliver upward reports first so superiors have fresh SituationPictures.
        let mut remaining_reports = Vec::new();
        let reports = core::mem::take(&mut self.pending_reports);
        for rep in reports {
            if rep.delivery_tick <= current_tick {
                if let Some(target) = self.nodes.get_mut(&rep.recipient) {
                    match rep.kind {
                        ReportKind::ContactSighted(rec) => target.picture.ingest_contact(rec),
                        ReportKind::StatusUpdate {
                            position,
                            health_ratio,
                            alive,
                        } => {
                            target.picture.subordinates.insert(
                                rep.sender,
                                SubordinateStatus {
                                    position,
                                    health_ratio,
                                    alive,
                                    last_updated: current_tick,
                                },
                            );
                        }
                        ReportKind::OrderStatus { .. } => {}
                    }
                }
            } else {
                remaining_reports.push(rep);
            }
        }
        self.pending_reports = remaining_reports;

        // 2. Deliver downward orders.
        let mut remaining_orders = Vec::new();
        let orders = core::mem::take(&mut self.pending_orders);
        for ord in orders {
            if ord.delivery_tick <= current_tick {
                if let Some(target) = self.nodes.get_mut(&ord.recipient) {
                    target.active_order = Some(ord);
                }
            } else {
                remaining_orders.push(ord);
            }
        }
        self.pending_orders = remaining_orders;

        // 3. Prune stale contacts & run automatic leader succession for unit nodes.
        let node_ids: Vec<CommandNodeId> = self.nodes.keys().copied().collect();
        for nid in node_ids {
            if let Some(node) = self.nodes.get_mut(&nid) {
                node.picture.prune(current_tick, 180);
            }
            self.ensure_alive_leader(nid);
        }
    }

    /// Ensures a unit `CommandNode` promotes the next alive subordinate if its leader is down.
    pub fn ensure_alive_leader(&mut self, unit_id: CommandNodeId) {
        let (subordinates, current_leader, status_map) = match self.nodes.get(&unit_id) {
            Some(n) if n.bound_agent.is_none() => (
                n.subordinates.clone(),
                n.leader_agent,
                n.picture.subordinates.clone(),
            ),
            _ => return,
        };

        let leader_alive = current_leader.is_some_and(|lead| {
            self.agent_to_node
                .get(&lead)
                .and_then(|nid| status_map.get(nid))
                .is_none_or(|st| st.alive)
        });

        if leader_alive {
            return;
        }

        // Promote first eligible alive subordinate in deterministic order.
        let mut next_leader = None;
        for sub_id in subordinates {
            let sub_alive = status_map.get(&sub_id).is_none_or(|st| st.alive);
            if sub_alive
                && let Some(agent_id) = self.nodes.get(&sub_id).and_then(|n| n.bound_agent)
            {
                next_leader = Some(agent_id);
                break;
            }
        }

        if let Some(unit) = self.nodes.get_mut(&unit_id) {
            unit.leader_agent = next_leader;
        }
    }
}
