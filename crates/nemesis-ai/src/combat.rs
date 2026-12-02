//! Tactical combat reasoning, spatial cover sampling, and `TacticalAgentManager`.

use std::collections::BTreeMap;

use nemesis_core::{AgentController, AgentRecord, DeterministicRng, SpatialProxy, WorldView};
use nemesis_nav::{NavBackend, NavGrid2D, PathFollower};
use nemesis_proto::{Aabb, AgentCommand, AgentId, LocomotionDomain, Vec3};

use crate::channels::AgentIntents;
use crate::decision::{TaskNode, TaskStatus, UtilityArbitrator, UtilityScore};
use crate::perception::{BeliefState, SensorConfig};
use crate::telemetry::{AgentTraceEvent, TelemetryLog, TelemetryMask};

/// High-level tactical intentions arbitrated by Utility AI.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub enum TacticalIntent {
    TakeCover,
    EngageThreat,
    InvestigateContact,
    MoveToObjective,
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
    active_goal: Option<Vec3>,
    objective: Option<Vec3>,
}

impl PerAgentState {
    fn new(objective: Option<Vec3>) -> Self {
        Self {
            belief: BeliefState::new(),
            arbitrator: UtilityArbitrator::new(0.12),
            follower: PathFollower::new(0.8, 15),
            active_goal: None,
            objective,
        }
    }
}

/// First-party autonomous tactical controller combining perception, `NavGrid2D`,
/// Utility arbitration, hierarchical task execution, cover selection, and telemetry.
#[derive(Debug)]
pub struct TacticalAgentManager {
    bounds: Aabb,
    cell_size: f32,
    agent_radius: f32,
    plane_z: f32,
    sensor: SensorConfig,
    nav_grid: Option<NavGrid2D>,
    last_obstacle_count: usize,
    agents: BTreeMap<AgentId, PerAgentState>,
    default_objectives: BTreeMap<u32, Vec3>,
    telemetry: TelemetryLog,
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
            last_obstacle_count: usize::MAX,
            agents: BTreeMap::new(),
            default_objectives: BTreeMap::new(),
            telemetry: TelemetryLog::new(telemetry_mask),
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
        if let Some(path) = ctx.nav.find_path(ctx.my_pos, goal, ctx.domain) {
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

impl AgentController for TacticalAgentManager {
    fn decide(
        &mut self,
        agent: &AgentRecord,
        _rng: &mut DeterministicRng,
        world: &WorldView<'_>,
        is_budgeted_replan: bool,
    ) -> AgentCommand {
        self.ensure_nav_grid(world.spatial);
        let Some(nav) = self.nav_grid.as_ref() else {
            return AgentIntents::default().into_command(agent.agent_id, agent.entity_id);
        };

        let my_pos = world
            .components
            .transforms
            .get(agent.entity_id)
            .map_or(Vec3::ZERO, |t| t.position);
        let my_faction = world
            .components
            .factions
            .get(agent.entity_id)
            .copied()
            .unwrap_or(nemesis_proto::FactionId(0));
        let domain = world
            .components
            .domains
            .get(agent.entity_id)
            .copied()
            .unwrap_or(LocomotionDomain::Foot);
        let health_ratio = world
            .components
            .health
            .get(agent.entity_id)
            .map_or(1.0, |h| (h.current / h.max.max(1.0)).clamp(0.0, 1.0));

        let default_obj = self.default_objectives.get(&agent.agent_id.index()).copied();
        let st = self
            .agents
            .entry(agent.agent_id)
            .or_insert_with(|| PerAgentState::new(default_obj));

        // 1. Update non-omniscient BeliefState.
        st.belief
            .update(agent.entity_id, my_faction, &self.sensor, world);

        let primary = st.belief.primary_threat().copied();
        if self.telemetry.is_enabled(TelemetryMask::PERCEPTION) {
            self.telemetry.push(AgentTraceEvent::Perception {
                tick: world.tick,
                agent: agent.agent_id,
                contact_count: st.belief.contact_count(),
                has_visible_threat: primary.is_some_and(|p| p.currently_visible),
            });
        }

        // 2. Utility Arbitration ("What" to do).
        let recently_hit = st.belief.recently_damaged(world.tick, 45);
        let cover_pos = primary.and_then(|p| {
            find_cover_position(my_pos, p.last_known_pos, world.spatial, nav, domain, 25.0)
        });

        let take_cover_score = if cover_pos.is_some()
            && primary.is_some()
            && (health_ratio < 0.70 || recently_hit)
        {
            0.55 + (1.0 - health_ratio) * 0.75 + if recently_hit { 0.40 } else { 0.0 }
        } else {
            0.0
        };

        let engage_score = match primary {
            Some(p) if p.currently_visible => 0.75 + 0.25 * p.threat_score.min(1.0),
            _ => 0.0,
        };

        let investigate_score = match primary {
            Some(p) if !p.currently_visible && p.confidence > 0.2 => 0.55 * p.confidence,
            _ => 0.0,
        };

        let objective_score = if st.objective.is_some() { 0.35 } else { 0.05 };

        let candidates = [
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
                intent: TacticalIntent::InvestigateContact,
                label: "InvestigateContact",
                score: investigate_score,
            },
            UtilityScore {
                intent: TacticalIntent::MoveToObjective,
                label: "MoveToObjective",
                score: objective_score,
            },
        ];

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

        // Aim & Engagement channels (independent of movement).
        if let Some(threat) = primary {
            let aim_vec = (threat.last_known_pos - my_pos).normalize_or_zero();
            if aim_vec.length_sq() > 1e-6 {
                intents.aim.aim_dir = aim_vec;
            }
            if threat.currently_visible {
                intents.engagement.fire_primary = true;
            }
        }

        // Locomotion channel via composable Hierarchical Task tree.
        let (target_goal, desired_speed, crouch) = match chosen_intent {
            TacticalIntent::TakeCover => (cover_pos, 5.5, true),
            TacticalIntent::EngageThreat => {
                // Strafe/advance toward optimal engagement distance (12m) if too far.
                let goal = primary.and_then(|p| {
                    if my_pos.distance(p.last_known_pos) > 15.0 {
                        Some(p.last_known_pos)
                    } else {
                        None
                    }
                });
                (goal, 3.5, false)
            }
            TacticalIntent::InvestigateContact => (primary.map(|p| p.last_known_pos), 4.0, false),
            TacticalIntent::MoveToObjective => (st.objective, 4.5, false),
        };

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
            intents: &mut intents,
        };
        let _ = move_task.tick(&mut ctx);

        // If no threat is known, look in movement direction.
        if primary.is_none() && intents.locomotion.move_dir.length_sq() > 1e-6 {
            intents.aim.aim_dir = intents.locomotion.move_dir;
        }

        if self.telemetry.is_enabled(TelemetryMask::NAVIGATION) {
            self.telemetry.push(AgentTraceEvent::Navigation {
                tick: world.tick,
                agent: agent.agent_id,
                remaining_waypoints: st.follower.remaining_waypoints(),
                stuck: st.follower.is_stuck(),
            });
        }

        intents.into_command(agent.agent_id, agent.entity_id)
    }
}
