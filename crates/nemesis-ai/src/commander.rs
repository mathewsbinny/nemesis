//! The theatre commander's force allocation (round BOT-35): where each of the team's units goes, which units stay
//! back as a reserve, which regroup, and how much each order is worth, from what the team knows.
//!
//! Inputs obey behaviour rule 1 (never omniscient). The commander sees only:
//! - the objectives and their ownership (the game shows them to every player);
//! - the enemy contacts its units reported ([`crate::command::SituationPicture`]), never true positions;
//! - its team's influence map (stamped from those reports) and its opponent model (learned from objective events);
//! - its own units' reported strength and positions;
//! - the optional [`ModeState`]: tickets, time left, objective charges and flag counts, all shown to every player.
//!
//! Without a mode state the plan uses the [`Posture::Normal`] settings. Everything is deterministic: units and
//! objectives are visited in a fixed order and every tie breaks by id.

use nemesis_proto::{FactionId, Vec3, ZoneId};

use crate::command::{MissionType, RulesOfEngagement};
use crate::influence::InfluenceMap2D;
use crate::learning::OpponentModel;
use crate::perception::ContactRecord;
use crate::strategic::ZoneObjective;

/// The state of an objective's charge (Rush-style modes); `None` for objectives without one.
#[derive(Copy, Clone, Eq, PartialEq, Default, Debug)]
pub enum ChargeState {
    #[default]
    None,
    /// A charge is armed on the objective: its defenders must disarm it, its attackers must guard it.
    Armed,
    /// The objective is destroyed: it leaves the plan.
    Destroyed,
}

/// One objective's mode state, as the game shows it to every player.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub struct ObjectiveState {
    pub zone: ZoneId,
    pub charge: ChargeState,
}

/// One team's score, as the game shows it to every player. `None` fields are unknown or not used by the mode.
#[derive(Copy, Clone, Eq, PartialEq, Default, Debug)]
pub struct TeamScore {
    pub team: FactionId,
    /// Tickets left.
    pub tickets: Option<u32>,
    /// The team's starting tickets.
    pub tickets_max: Option<u32>,
    /// Flags (control points) the team holds.
    pub flags_held: Option<u32>,
    /// The team's score in a kill-target mode (Squad Deathmatch: its kills), as the scoreboard shows it.
    pub score: Option<u32>,
    /// The score that wins the round (Squad Deathmatch: 50).
    pub score_target: Option<u32>,
}

/// The game mode's state, reported by the host. Every field is information each player sees on the HUD or the
/// scoreboard. All of it is optional: an empty or absent mode state plans as before it existed.
#[derive(Clone, PartialEq, Default, Debug)]
pub struct ModeState {
    /// The host's name for the mode (for logs and later mode profiles; the plan does not branch on it).
    pub mode: String,
    pub teams: Vec<TeamScore>,
    /// Seconds left in the round, when the mode has a clock.
    pub time_left_s: Option<f32>,
    pub objectives: Vec<ObjectiveState>,
    /// Objectives left in the whole match for the attackers (Rush: the MCOMs not yet destroyed in this and the
    /// later stages). `Some(1)` means the last objective: both sides commit everything.
    pub objectives_remaining: Option<u32>,
    /// The attacking team in a mode with sides (Rush), when the host knows it; else the profile takes the team whose
    /// tickets the HUD shows (`crate::mode_profile::mode_side`).
    pub attackers: Option<FactionId>,
    /// A Hardcore server: no team spot markers or minimap cues (`crate::mode_profile::InfoRules`).
    pub hardcore: bool,
}

impl ModeState {
    /// `team`'s score, if reported.
    pub fn team(&self, team: FactionId) -> Option<&TeamScore> {
        self.teams.iter().find(|t| t.team == team)
    }

    /// Sets (or adds) `team`'s score.
    pub fn set_team(&mut self, score: TeamScore) {
        match self.teams.iter_mut().find(|t| t.team == score.team) {
            Some(t) => *t = score,
            None => {
                self.teams.push(score);
                self.teams.sort_by_key(|t| t.team);
            }
        }
    }

    /// `zone`'s charge state (`None` when not reported).
    pub fn charge(&self, zone: ZoneId) -> ChargeState {
        self.objectives
            .iter()
            .find(|o| o.zone == zone)
            .map_or(ChargeState::None, |o| o.charge)
    }

    /// Sets (or adds) one objective's state.
    pub fn set_objective(&mut self, state: ObjectiveState) {
        match self.objectives.iter_mut().find(|o| o.zone == state.zone) {
            Some(o) => *o = state,
            None => {
                self.objectives.push(state);
                self.objectives.sort_by_key(|o| o.zone);
            }
        }
    }

    /// The best ticket count among the other teams.
    fn enemy_tickets(&self, team: FactionId) -> Option<u32> {
        self.teams
            .iter()
            .filter(|t| t.team != team)
            .filter_map(|t| t.tickets)
            .max()
    }

    /// The most flags any other team holds.
    fn enemy_flags(&self, team: FactionId) -> Option<u32> {
        self.teams
            .iter()
            .filter(|t| t.team != team)
            .filter_map(|t| t.flags_held)
            .max()
    }
}

/// The team's overall stance, from the mode state.
#[derive(Copy, Clone, Eq, PartialEq, Default, Debug)]
pub enum Posture {
    /// No mode pressure (and the posture without a mode state).
    #[default]
    Normal,
    /// Own tickets are low or well behind: mass before assaulting, keep a bigger reserve, take less risk.
    Cautious,
    /// A big lead: garrison what the team holds, assault only with a full force, keep a bigger reserve.
    HoldLead,
    /// The last objective, or the clock running out while behind: no reserve, everyone to the decisive objective.
    AllIn,
}

/// The commander's allocation settings (personality-free defaults; strengths are in soldiers).
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct CommanderConfig {
    /// A reported contact counts toward an objective within this radius (metres).
    pub contact_radius_m: f32,
    /// The least strength sent to an objective that needs anything (soldiers).
    pub min_commit: f32,
    /// Friendly strength per estimated enemy to defend an objective.
    pub defend_ratio: f32,
    /// Friendly strength per estimated enemy to take an objective.
    pub attack_ratio: f32,
    /// `attack_ratio` when the posture is [`Posture::Cautious`].
    pub cautious_attack_ratio: f32,
    /// Enemies assumed on an enemy-held objective with no reports (soldiers).
    pub garrison_guess: f32,
    /// Strength left on each held objective under [`Posture::HoldLead`] (soldiers).
    pub lead_garrison: f32,
    /// An assault goes ahead only when the free units can bring this share of its need (Normal posture; the
    /// guarded postures need all of it).
    pub assault_min_share: f32,
    /// The reserve's share of the available units (Normal posture).
    pub reserve_share: f32,
    /// The reserve's share under Cautious and HoldLead.
    pub guarded_reserve_share: f32,
    /// A reserve is kept only with at least this many available units.
    pub min_units_for_reserve: usize,
    /// A unit below this share of its full strength regroups.
    pub depleted_ratio: f32,
    /// A unit reporting at least this many contacts is in heavy contact (the reserve reinforces it).
    pub heavy_contact_count: usize,
    /// Own tickets at or below this share of the starting tickets: Cautious.
    pub low_ticket_share: f32,
    /// Own tickets at or below this share of the enemy's: Cautious.
    pub behind_ratio: f32,
    /// Own tickets at or above this multiple of the enemy's: HoldLead.
    pub lead_ratio: f32,
    /// Holding this many more flags than any enemy team: HoldLead.
    pub lead_flags: u32,
    /// Seconds left under which a team behind goes all in (and a team ahead holds).
    pub last_stand_s: f32,
    /// Strength assumed for a unit with no reported members (soldiers).
    pub unit_default_strength: f32,
    /// Added to the score of an enemy-held objective with no reported enemy near it and no threat on the influence
    /// map (back-capping; round BOT-34's Conquest profile). 0 turns it off.
    pub quiet_enemy_bonus: f32,
    /// Strength kept on each held objective nobody threatens, under every posture (soldiers; round BOT-RUSH-2's
    /// Rush defenders: every M-COM in play gets a garrison). 0 turns it off (`lead_garrison` still applies under
    /// HoldLead).
    pub held_garrison: f32,
    /// An enemy objective with a charge armed on it (Rush attackers): the units sent there hold this far short of
    /// it, on their own side, and cover the charge until it goes off, instead of assaulting it (metres; 0 turns it
    /// off).
    pub guard_armed_m: f32,
}

impl Default for CommanderConfig {
    fn default() -> Self {
        Self {
            contact_radius_m: 50.0,
            min_commit: 3.0,
            defend_ratio: 1.2,
            attack_ratio: 1.5,
            cautious_attack_ratio: 2.0,
            garrison_guess: 2.0,
            lead_garrison: 2.0,
            assault_min_share: 0.5,
            reserve_share: 0.25,
            guarded_reserve_share: 0.34,
            min_units_for_reserve: 3,
            depleted_ratio: 0.4,
            heavy_contact_count: 3,
            low_ticket_share: 0.25,
            behind_ratio: 0.6,
            lead_ratio: 1.5,
            lead_flags: 2,
            last_stand_s: 60.0,
            unit_default_strength: 4.0,
            quiet_enemy_bonus: 0.0,
            held_garrison: 0.0,
            guard_armed_m: 18.0,
        }
    }
}

/// One unit the commander can task (a squad or platoon), as its own reports describe it.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct ForceUnit {
    /// The caller's key (a subordinate index, a game squad id).
    pub key: u32,
    /// The mean reported position of its live members.
    pub position: Option<Vec3>,
    /// Live strength (soldiers, wounded counting partly).
    pub strength: f32,
    /// Strength at full health with every member alive.
    pub full_strength: f32,
    /// Enemy contacts in the unit's own picture.
    pub contacts: usize,
    /// Their mean position.
    pub contact_centroid: Option<Vec3>,
}

/// What a unit is told to do.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub enum Tasking {
    /// Take an objective the team does not hold.
    Assault,
    /// Hold (defend) an objective the team holds.
    Hold,
    /// Wait at the rally objective as the commander's reserve.
    Reserve,
    /// Too depleted to fight: fall back to the nearest held objective and rebuild.
    Regroup,
}

/// One unit's task with its situational order values.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct UnitTask {
    pub key: u32,
    /// The objective, if the task is on one (a regroup without a held objective holds where it is).
    pub zone: Option<ZoneId>,
    pub position: Vec3,
    pub tasking: Tasking,
    pub priority: f32,
    pub acceptable_risk: f32,
    pub roe: RulesOfEngagement,
    /// Replace the unit's current order at once (a committed reserve, all in), not after the order hysteresis.
    pub urgent: bool,
}

impl UnitTask {
    /// The task as a command-graph mission.
    pub fn mission(&self) -> MissionType {
        match self.tasking {
            Tasking::Assault => MissionType::AssaultObjective(self.position),
            Tasking::Hold | Tasking::Reserve | Tasking::Regroup => {
                MissionType::HoldPosition(self.position)
            }
        }
    }
}

/// The commander's view of one objective.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct ZoneAssessment {
    pub zone: ZoneId,
    pub score: f32,
    /// Estimated enemies on or near it (reported contacts, plus learned pressure on held objectives).
    pub enemy_estimate: f32,
    /// Friendly strength it needs (soldiers).
    pub need: f32,
    /// Friendly strength the plan sends.
    pub committed: f32,
    /// A held objective under threat.
    pub threatened: bool,
}

/// The team plan of one replan.
#[derive(Clone, PartialEq, Default, Debug)]
pub struct TeamPlan {
    pub faction: FactionId,
    pub posture: Posture,
    /// The live objectives, highest score first.
    pub zones: Vec<ZoneAssessment>,
    /// One task per unit, in unit order.
    pub tasks: Vec<UnitTask>,
    /// The reserve was sent in this replan (a threatened held objective or heavy contact).
    pub reserve_committed: bool,
}

impl TeamPlan {
    /// The task of the unit with `key`.
    pub fn task(&self, key: u32) -> Option<&UnitTask> {
        self.tasks.iter().find(|t| t.key == key)
    }

    /// How many units have `tasking`.
    pub fn count(&self, tasking: Tasking) -> usize {
        self.tasks.iter().filter(|t| t.tasking == tasking).count()
    }

    /// The assessment of `zone`.
    pub fn zone(&self, zone: ZoneId) -> Option<&ZoneAssessment> {
        self.zones.iter().find(|z| z.zone == zone)
    }
}

/// Everything one replan reads (see the module rules: nothing here is ground truth).
#[derive(Copy, Clone, Debug)]
pub struct CommanderInput<'a> {
    pub faction: FactionId,
    pub objectives: &'a [ZoneObjective],
    /// The team's reported contacts (own-faction records are ignored).
    pub contacts: &'a [ContactRecord],
    pub influence: &'a InfluenceMap2D,
    pub opponent_model: Option<&'a OpponentModel>,
    pub units: &'a [ForceUnit],
    pub mode: Option<&'a ModeState>,
}

/// The team's posture from the mode state (`Normal` without one).
pub fn posture(faction: FactionId, mode: Option<&ModeState>, cfg: &CommanderConfig) -> Posture {
    let Some(m) = mode else {
        return Posture::Normal;
    };
    if m.objectives_remaining == Some(1) {
        return Posture::AllIn;
    }
    let own = m.team(faction);
    let own_tickets = own.and_then(|t| t.tickets);
    let enemy_tickets = m.enemy_tickets(faction);
    let flags_behind = matches!(
        (own.and_then(|t| t.flags_held), m.enemy_flags(faction)),
        (Some(o), Some(e)) if o < e
    );
    // Behind on tickets, or (in a mode without tickets) on flags.
    let behind = matches!((own_tickets, enemy_tickets), (Some(o), Some(e)) if o < e)
        || (flags_behind && own_tickets.is_none());
    let ahead_tickets = matches!(
        (own_tickets, enemy_tickets),
        (Some(o), Some(e)) if o as f32 >= e as f32 * cfg.lead_ratio && o > e
    );
    let ahead_flags = matches!(
        (own.and_then(|t| t.flags_held), m.enemy_flags(faction)),
        (Some(o), Some(e)) if o >= e + cfg.lead_flags
    );
    let clock_short = m.time_left_s.is_some_and(|s| s <= cfg.last_stand_s);
    if clock_short && behind {
        return Posture::AllIn;
    }
    let low_share = matches!(
        (own_tickets, own.and_then(|t| t.tickets_max)),
        (Some(o), Some(max)) if max > 0 && o as f32 <= max as f32 * cfg.low_ticket_share
    );
    let well_behind = matches!(
        (own_tickets, enemy_tickets),
        (Some(o), Some(e)) if e > 0 && o as f32 <= e as f32 * cfg.behind_ratio
    );
    if low_share || well_behind {
        return Posture::Cautious;
    }
    if ahead_tickets || ahead_flags || (clock_short && !behind && own_tickets.is_some()) {
        return Posture::HoldLead;
    }
    Posture::Normal
}

/// Scores `objectives` for `faction` with the mode state: destroyed objectives leave the list, armed charges
/// rise to the top, and the posture reweights held and enemy objectives (the guarded postures count reported
/// threat against objectives they would have to take). Without a mode state this is exactly
/// [`crate::strategic::rank_zones`].
pub fn rank_zones_in_mode(
    faction: FactionId,
    objectives: &[ZoneObjective],
    influence: &InfluenceMap2D,
    opponent_model: Option<&OpponentModel>,
    mode: Option<&ModeState>,
    posture: Posture,
) -> Vec<(ZoneObjective, f32)> {
    let mut scored: Vec<(ZoneObjective, f32)> = objectives
        .iter()
        .copied()
        .filter(|z| mode.is_none_or(|m| m.charge(z.zone_id) != ChargeState::Destroyed))
        .map(|z| {
            let threat = influence.sample_threat(z.position);
            let learned_pressure = opponent_model.map_or(0.0, |m| m.expected_pressure(z.zone_id));
            let ownership_weight = match z.owner {
                Some(owner) if owner == faction => {
                    if z.contested || threat > 0.3 || learned_pressure > 0.5 {
                        1.15 // Defend threatened or historically targeted friendly zone
                    } else if posture == Posture::HoldLead {
                        0.6 // Keep what wins the round
                    } else {
                        0.25 // Secure friendly zone
                    }
                }
                None => 1.0, // Neutral zone
                Some(_) => match posture {
                    Posture::Cautious => 0.6,
                    Posture::HoldLead => 0.5,
                    _ => 0.9, // Enemy-held zone
                },
            };
            let armed = mode.is_some_and(|m| m.charge(z.zone_id) == ChargeState::Armed);
            let charge_bonus = if armed { 1.0 } else { 0.0 };
            // Threat draws attention to an objective, except that the guarded postures shy away from objectives
            // they do not hold where the team reported strong resistance.
            let guarded = matches!(posture, Posture::Cautious | Posture::HoldLead);
            let threat_term = if guarded && z.owner != Some(faction) {
                -threat * 0.2
            } else {
                threat * 0.2
            };
            let score = z.strategic_value * ownership_weight
                + threat_term
                + learned_pressure * 0.3
                + charge_bonus;
            (z, score)
        })
        .collect();
    scored.sort_by(|a, b| {
        b.1.total_cmp(&a.1)
            .then_with(|| a.0.zone_id.cmp(&b.0.zone_id))
    });
    scored
}

/// Reported enemies near `pos`: each enemy contact within `radius` counts by its confidence.
fn contacts_near(faction: FactionId, contacts: &[ContactRecord], pos: Vec3, radius: f32) -> f32 {
    contacts
        .iter()
        .filter(|c| c.faction != Some(faction))
        .filter(|c| flat_distance(c.last_known_pos, pos) <= radius)
        .map(|c| c.confidence.clamp(0.0, 1.0))
        .fold(0.0, |acc, c| acc + c)
}

fn flat_distance(a: Vec3, b: Vec3) -> f32 {
    let dx = a.x - b.x;
    let dy = a.y - b.y;
    (dx * dx + dy * dy).sqrt()
}

/// Distance as a sort key: unknown positions sort last.
fn distance_key(from: Option<Vec3>, to: Vec3) -> f32 {
    from.map_or(f32::MAX, |p| flat_distance(p, to))
}

/// Plans the team: assesses every live objective, regroups depleted units, holds a reserve, allocates the rest by
/// force ratio, commits the reserve where needed, and sets each order's priority, risk and rules of engagement.
pub fn plan_forces(input: &CommanderInput<'_>, cfg: &CommanderConfig) -> TeamPlan {
    let faction = input.faction;
    let posture = posture(faction, input.mode, cfg);
    let mut ranked = rank_zones_in_mode(
        faction,
        input.objectives,
        input.influence,
        input.opponent_model,
        input.mode,
        posture,
    );
    if cfg.quiet_enemy_bonus > 0.0 {
        back_cap_bonus(&mut ranked, input, cfg);
    }
    nearest_first_on_ties(&mut ranked, input.units);
    let mut plan = TeamPlan {
        faction,
        posture,
        ..TeamPlan::default()
    };
    if ranked.is_empty() || input.units.is_empty() {
        return plan;
    }
    let charge = |zone: ZoneId| input.mode.map_or(ChargeState::None, |m| m.charge(zone));

    // 1. Assess each objective: the estimated enemy, whether a held one is threatened, and the strength it needs.
    let attack_ratio = if posture == Posture::Cautious {
        cfg.cautious_attack_ratio
    } else {
        cfg.attack_ratio
    };
    for &(z, score) in &ranked {
        let reported = contacts_near(faction, input.contacts, z.position, cfg.contact_radius_m);
        let pressure = input
            .opponent_model
            .map_or(0.0, |m| m.expected_pressure(z.zone_id));
        let own = z.owner == Some(faction);
        let enemy_estimate = if own {
            reported + 0.5 * pressure
        } else {
            reported
        };
        let armed = charge(z.zone_id) == ChargeState::Armed;
        let threatened = own
            && (z.contested
                || armed
                || reported >= 0.5
                || input.influence.sample_threat(z.position) > 0.3
                || pressure > 0.5);
        let need = if own {
            if threatened {
                let base = (enemy_estimate * cfg.defend_ratio).max(cfg.min_commit);
                if armed { base * 1.5 } else { base }
            } else if posture == Posture::HoldLead {
                cfg.lead_garrison.max(cfg.held_garrison)
            } else {
                cfg.held_garrison
            }
        } else if z.owner.is_none() {
            (enemy_estimate * attack_ratio).max(cfg.min_commit)
        } else {
            (enemy_estimate.max(cfg.garrison_guess) * attack_ratio).max(cfg.min_commit)
        };
        plan.zones.push(ZoneAssessment {
            zone: z.zone_id,
            score,
            enemy_estimate,
            need,
            committed: 0.0,
            threatened,
        });
    }
    let max_score = plan
        .zones
        .iter()
        .map(|z| z.score)
        .fold(f32::MIN, f32::max)
        .max(1e-3);
    let zone_obj = |zone: ZoneId| ranked.iter().find(|(z, _)| z.zone_id == zone).map(|r| r.0);

    // 2. All in: every unit, depleted or not, to the decisive (top-ranked) objective.
    if posture == Posture::AllIn {
        let (target, _) = ranked[0];
        let tasking = if target.owner == Some(faction) {
            Tasking::Hold
        } else {
            Tasking::Assault
        };
        for u in input.units {
            let mut task = UnitTask {
                key: u.key,
                zone: Some(target.zone_id),
                position: target.position,
                tasking,
                priority: 1.0,
                acceptable_risk: 0.85,
                roe: RulesOfEngagement::WeaponsFree,
                urgent: true,
            };
            guard_armed(&mut task, u, charge(target.zone_id), cfg);
            plan.tasks.push(task);
            plan.zones[0].committed += u.strength;
        }
        return plan;
    }

    let own_zones: Vec<ZoneObjective> = ranked
        .iter()
        .map(|r| r.0)
        .filter(|z| z.owner == Some(faction))
        .collect();
    // The rally objective: the held objective with the fewest reported enemies (then the least influence threat,
    // then the lowest id).
    let rally = own_zones.iter().copied().min_by(|a, b| {
        let ea = plan.zone(a.zone_id).map_or(0.0, |z| z.enemy_estimate);
        let eb = plan.zone(b.zone_id).map_or(0.0, |z| z.enemy_estimate);
        ea.total_cmp(&eb)
            .then_with(|| {
                input
                    .influence
                    .sample_threat(a.position)
                    .total_cmp(&input.influence.sample_threat(b.position))
            })
            .then_with(|| a.zone_id.cmp(&b.zone_id))
    });

    let mut tasks: Vec<Option<UnitTask>> = vec![None; input.units.len()];

    // 3. Regroup depleted units at the nearest held objective (or where they stand).
    let mut available: Vec<usize> = Vec::new();
    for (i, u) in input.units.iter().enumerate() {
        let depleted = u.full_strength > 0.0 && u.strength < cfg.depleted_ratio * u.full_strength;
        if !depleted {
            available.push(i);
            continue;
        }
        let nearest_own = own_zones.iter().copied().min_by(|a, b| {
            distance_key(u.position, a.position)
                .total_cmp(&distance_key(u.position, b.position))
                .then_with(|| a.zone_id.cmp(&b.zone_id))
        });
        let spot = match (nearest_own, u.position) {
            (Some(z), _) => Some((Some(z.zone_id), z.position)),
            (None, Some(p)) => Some((None, p)),
            (None, None) => None,
        };
        match spot {
            Some((zone, position)) => {
                tasks[i] = Some(UnitTask {
                    key: u.key,
                    zone,
                    position,
                    tasking: Tasking::Regroup,
                    priority: 0.3,
                    acceptable_risk: 0.15,
                    roe: RulesOfEngagement::ReturnFireOnly,
                    urgent: false,
                });
            }
            // Nowhere to fall back to: it keeps fighting.
            None => available.push(i),
        }
    }

    // 4. The reserve: the available units nearest the rally objective.
    let share = match posture {
        Posture::Cautious | Posture::HoldLead => cfg.guarded_reserve_share,
        _ => cfg.reserve_share,
    };
    let mut reserve: Vec<usize> = Vec::new();
    if let Some(r) = rally
        && available.len() >= cfg.min_units_for_reserve
    {
        let count = ((available.len() as f32 * share).floor() as usize).max(1);
        let mut by_rally = available.clone();
        by_rally.sort_by(|&a, &b| {
            distance_key(input.units[a].position, r.position)
                .total_cmp(&distance_key(input.units[b].position, r.position))
                .then_with(|| a.cmp(&b))
        });
        reserve = by_rally.into_iter().take(count).collect();
        available.retain(|i| !reserve.contains(i));
    }

    // 5. Force-ratio allocation over the ranking: the nearest free unit goes to each objective until its need is
    //    met. An assault the free units cannot bring enough strength to is skipped.
    let min_share = if posture == Posture::Normal {
        cfg.assault_min_share
    } else {
        1.0
    };
    let mut free = available.clone();
    for zi in 0..plan.zones.len() {
        let za = plan.zones[zi];
        if za.need <= 0.0 || free.is_empty() {
            continue;
        }
        let Some(z) = zone_obj(za.zone) else { continue };
        let own = z.owner == Some(faction);
        if !own {
            let free_strength: f32 = free.iter().map(|&i| input.units[i].strength).sum();
            if free_strength < za.need * min_share {
                continue;
            }
        }
        while plan.zones[zi].committed < za.need && !free.is_empty() {
            let (pos_in_free, _) = free
                .iter()
                .enumerate()
                .min_by(|(_, a), (_, b)| {
                    distance_key(input.units[**a].position, z.position)
                        .total_cmp(&distance_key(input.units[**b].position, z.position))
                        .then_with(|| a.cmp(b))
                })
                .unwrap_or((0, &0));
            let ui = free.remove(pos_in_free);
            plan.zones[zi].committed += input.units[ui].strength;
            tasks[ui] = Some(task_on(input.units[ui].key, z, faction, false));
        }
    }

    // 6. Units left over: under Normal they reinforce the objective with the lowest cover of its need (the top one
    //    if none needs anything); under the guarded postures they join the reserve when there is a rally point.
    for ui in free {
        if posture != Posture::Normal && rally.is_some() {
            reserve.push(ui);
            continue;
        }
        let pick = plan
            .zones
            .iter()
            .enumerate()
            .filter(|(_, z)| z.need > 0.0)
            .min_by(|(ia, a), (ib, b)| {
                (a.committed / a.need)
                    .total_cmp(&(b.committed / b.need))
                    .then_with(|| ia.cmp(ib))
            })
            .map_or(0, |(i, _)| i);
        let Some(z) = zone_obj(plan.zones[pick].zone) else {
            continue;
        };
        plan.zones[pick].committed += input.units[ui].strength;
        tasks[ui] = Some(task_on(input.units[ui].key, z, faction, false));
    }

    // 7. Commit the reserve: to the held objective under the heaviest threat, else to the objective nearest a unit
    //    in heavy contact. Otherwise it waits at the rally objective.
    let threatened_target = plan
        .zones
        .iter()
        .filter(|z| z.threatened)
        .max_by(|a, b| {
            (a.need - a.committed)
                .total_cmp(&(b.need - b.committed))
                .then_with(|| a.enemy_estimate.total_cmp(&b.enemy_estimate))
                .then_with(|| b.zone.cmp(&a.zone))
        })
        .map(|z| z.zone);
    let heavy_target = || {
        input
            .units
            .iter()
            .filter(|u| u.contacts >= cfg.heavy_contact_count)
            .filter_map(|u| u.contact_centroid)
            .next()
            .and_then(|c| {
                ranked
                    .iter()
                    .map(|r| r.0)
                    .min_by(|a, b| {
                        flat_distance(a.position, c)
                            .total_cmp(&flat_distance(b.position, c))
                            .then_with(|| a.zone_id.cmp(&b.zone_id))
                    })
                    .map(|z| z.zone_id)
            })
    };
    let commit_to = if reserve.is_empty() {
        None
    } else {
        threatened_target.or_else(heavy_target)
    };
    reserve.sort_unstable();
    for &ui in &reserve {
        let u = input.units[ui];
        match (commit_to.and_then(zone_obj), rally) {
            (Some(z), _) => {
                let zi = plan.zones.iter().position(|a| a.zone == z.zone_id);
                if let Some(zi) = zi {
                    plan.zones[zi].committed += u.strength;
                }
                tasks[ui] = Some(task_on(u.key, z, faction, true));
                plan.reserve_committed = true;
            }
            (None, Some(r)) => {
                tasks[ui] = Some(UnitTask {
                    key: u.key,
                    zone: Some(r.zone_id),
                    position: r.position,
                    tasking: Tasking::Reserve,
                    priority: 0.4,
                    acceptable_risk: 0.25,
                    roe: RulesOfEngagement::WeaponsFree,
                    urgent: false,
                });
            }
            (None, None) => {}
        }
    }

    // 7b. A charge armed on an enemy objective (Rush attackers): its units cover it from short of it.
    for (ui, t) in tasks.iter_mut().enumerate() {
        if let Some(t) = t.as_mut()
            && let Some(zone) = t.zone
        {
            guard_armed(t, &input.units[ui], charge(zone), cfg);
        }
    }

    // 8. Situational order values for the objective tasks.
    let posture_risk = match posture {
        Posture::Cautious => -0.15,
        Posture::HoldLead => -0.1,
        _ => 0.0,
    };
    for t in tasks.iter_mut().flatten() {
        match t.tasking {
            Tasking::Assault | Tasking::Hold => {
                let Some(za) = t.zone.and_then(|z| plan.zone(z)).copied() else {
                    continue;
                };
                let armed = charge(za.zone) == ChargeState::Armed;
                let urgent_zone = za.threatened || armed;
                let mut priority = 0.6
                    + 0.3 * (za.score / max_score).clamp(0.0, 1.0)
                    + if urgent_zone { 0.1 } else { 0.0 };
                if t.urgent {
                    priority += 0.1;
                }
                let ratio_term = if za.need > 0.0 {
                    (0.15 * (za.committed / za.need - 1.0)).clamp(-0.15, 0.15)
                } else {
                    0.0
                };
                let mut risk = 0.45 + ratio_term + posture_risk;
                if t.tasking == Tasking::Hold && za.threatened {
                    risk += 0.1;
                }
                if armed {
                    risk += if t.tasking == Tasking::Hold { 0.2 } else { 0.1 };
                }
                t.priority = priority.clamp(0.0, 1.0);
                t.acceptable_risk = risk.clamp(0.05, 0.95);
            }
            Tasking::Reserve | Tasking::Regroup => {
                t.acceptable_risk = (t.acceptable_risk + posture_risk).clamp(0.05, 0.95);
            }
        }
    }
    plan.tasks = tasks.into_iter().flatten().collect();
    plan
}

/// Back-capping (round BOT-34): enemy-held objectives nobody on the team reported an enemy near, with no threat on
/// the team's influence map, gain `cfg.quiet_enemy_bonus`; the ranking is sorted again (score, then id). Only the
/// team's own reports count, so an objective the enemy holds unseen still looks quiet, as it would to a player.
fn back_cap_bonus(
    ranked: &mut [(ZoneObjective, f32)],
    input: &CommanderInput<'_>,
    cfg: &CommanderConfig,
) {
    let faction = input.faction;
    for (z, score) in ranked.iter_mut() {
        let enemy_held = z.owner.is_some_and(|o| o != faction);
        if enemy_held
            && contacts_near(faction, input.contacts, z.position, cfg.contact_radius_m) <= 0.0
            && input.influence.sample_threat(z.position) <= 0.1
        {
            *score += cfg.quiet_enemy_bonus;
        }
    }
    ranked.sort_by(|a, b| {
        b.1.total_cmp(&a.1)
            .then_with(|| a.0.zone_id.cmp(&b.0.zone_id))
    });
}

/// Score difference under which two ranked objectives count as equal for [`nearest_first_on_ties`].
pub const TIE_SCORE: f32 = 0.05;

/// Objectives whose scores lie within [`TIE_SCORE`] of the first of their run go nearest-first from the mean
/// position of the team's units (then by id). Every neutral flag of a Conquest round scores the same, and with the
/// id order alone both teams sent their squads to the same lowest-numbered flags, one side marching past the
/// neutral flags on its own half to reach them (BOT-39, Wake). A team without unit positions keeps the id order.
fn nearest_first_on_ties(ranked: &mut [(ZoneObjective, f32)], units: &[ForceUnit]) {
    let pts: Vec<Vec3> = units.iter().filter_map(|u| u.position).collect();
    if pts.is_empty() {
        return;
    }
    let n = pts.len() as f32;
    let c = Vec3::new(
        pts.iter().map(|p| p.x).sum::<f32>() / n,
        pts.iter().map(|p| p.y).sum::<f32>() / n,
        pts.iter().map(|p| p.z).sum::<f32>() / n,
    );
    let mut i = 0;
    while i < ranked.len() {
        let top = ranked[i].1;
        let mut j = i + 1;
        while j < ranked.len() && top - ranked[j].1 < TIE_SCORE {
            j += 1;
        }
        ranked[i..j].sort_by(|a, b| {
            flat_distance(a.0.position, c)
                .total_cmp(&flat_distance(b.0.position, c))
                .then_with(|| a.0.zone_id.cmp(&b.0.zone_id))
        });
        i = j;
    }
}

/// An assault on an objective with a charge armed on it becomes a hold `cfg.guard_armed_m` short of it, on the
/// unit's side (round BOT-RUSH-2: the attackers cover their planted charge until it goes off; the defenders must
/// come to it to defuse it). A unit without a reported position holds on the objective.
fn guard_armed(task: &mut UnitTask, unit: &ForceUnit, charge: ChargeState, cfg: &CommanderConfig) {
    if task.tasking != Tasking::Assault || charge != ChargeState::Armed || cfg.guard_armed_m <= 0.0
    {
        return;
    }
    let obj = task.position;
    task.tasking = Tasking::Hold;
    if let Some(p) = unit.position {
        let away = Vec3::new(p.x - obj.x, p.y - obj.y, 0.0);
        let d = away.length();
        if d > 1e-3 {
            let k = cfg.guard_armed_m.min(d) / d;
            task.position = Vec3::new(obj.x + away.x * k, obj.y + away.y * k, obj.z);
        }
    }
}

/// An objective task (values are set in step 8).
fn task_on(key: u32, z: ZoneObjective, faction: FactionId, urgent: bool) -> UnitTask {
    UnitTask {
        key,
        zone: Some(z.zone_id),
        position: z.position,
        tasking: if z.owner == Some(faction) {
            Tasking::Hold
        } else {
            Tasking::Assault
        },
        priority: 0.0,
        acceptable_risk: 0.45,
        roe: RulesOfEngagement::WeaponsFree,
        urgent,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use nemesis_proto::{Aabb, EntityId, Tick};

    use crate::perception::ContactSource;

    fn influence() -> InfluenceMap2D {
        InfluenceMap2D::new(
            Aabb::new(
                Vec3::new(-200.0, -200.0, 0.0),
                Vec3::new(200.0, 200.0, 10.0),
            ),
            5.0,
        )
    }

    fn zone(id: u32, x: f32, owner: Option<u16>) -> ZoneObjective {
        ZoneObjective {
            zone_id: ZoneId(id),
            position: Vec3::new(x, 0.0, 0.0),
            owner: owner.map(FactionId),
            strategic_value: 1.0,
            contested: false,
        }
    }

    fn unit(key: u32, x: f32) -> ForceUnit {
        ForceUnit {
            key,
            position: Some(Vec3::new(x, -20.0, 0.0)),
            strength: 4.0,
            full_strength: 4.0,
            contacts: 0,
            contact_centroid: None,
        }
    }

    fn contact(id: u32, x: f32, faction: u16) -> ContactRecord {
        ContactRecord {
            entity_id: EntityId::new(id, 0),
            faction: Some(FactionId(faction)),
            last_known_pos: Vec3::new(x, 0.0, 0.0),
            last_known_vel: Vec3::ZERO,
            last_sensed_tick: Tick(1),
            confidence: 1.0,
            currently_visible: true,
            source: ContactSource::Visual,
            threat_score: 1.0,
        }
    }

    #[test]
    fn posture_follows_tickets_flags_clock_and_the_last_objective() {
        let cfg = CommanderConfig::default();
        let me = FactionId(1);
        assert_eq!(posture(me, None, &cfg), Posture::Normal);
        assert_eq!(
            posture(me, Some(&ModeState::default()), &cfg),
            Posture::Normal
        );
        let mut m = ModeState::default();
        m.set_team(TeamScore {
            team: FactionId(1),
            tickets: Some(40),
            tickets_max: Some(300),
            flags_held: None,
            ..TeamScore::default()
        });
        m.set_team(TeamScore {
            team: FactionId(2),
            tickets: Some(220),
            tickets_max: Some(300),
            flags_held: None,
            ..TeamScore::default()
        });
        assert_eq!(posture(me, Some(&m), &cfg), Posture::Cautious);
        assert_eq!(posture(FactionId(2), Some(&m), &cfg), Posture::HoldLead);
        m.time_left_s = Some(30.0);
        assert_eq!(posture(me, Some(&m), &cfg), Posture::AllIn);
        m.time_left_s = None;
        m.objectives_remaining = Some(1);
        assert_eq!(posture(FactionId(2), Some(&m), &cfg), Posture::AllIn);
    }

    /// BOT-39: with every flag neutral (equal scores) each team assaults the flags on its own side first.
    #[test]
    fn equal_neutral_flags_go_nearest_first_for_each_team() {
        let objectives = [
            zone(1, 150.0, None),
            zone(2, 100.0, None),
            zone(3, -100.0, None),
            zone(4, -150.0, None),
        ];
        let inf = influence();
        let first = |x: f32| {
            let units = [unit(0, x), unit(1, x)];
            let plan = plan_forces(
                &CommanderInput {
                    faction: FactionId(1),
                    objectives: &objectives,
                    contacts: &[],
                    influence: &inf,
                    opponent_model: None,
                    units: &units,
                    mode: None,
                },
                &CommanderConfig::default(),
            );
            plan.zones.iter().map(|z| z.zone.0).collect::<Vec<_>>()
        };
        assert_eq!(first(-190.0), [4, 3, 2, 1]);
        assert_eq!(first(190.0), [1, 2, 3, 4]);
        // a held flag still ranks under the neutral ones, wherever the team stands
        let objectives = [zone(1, -150.0, Some(1)), zone(2, 150.0, None)];
        let units = [unit(0, -190.0)];
        let ranked = {
            let mut r =
                rank_zones_in_mode(FactionId(1), &objectives, &inf, None, None, Posture::Normal);
            nearest_first_on_ties(&mut r, &units);
            r
        };
        assert_eq!(ranked[0].0.zone_id, ZoneId(2));
    }

    #[test]
    fn own_faction_contacts_never_count_as_enemies() {
        let objectives = [zone(1, 0.0, Some(1))];
        let contacts = [contact(1, 2.0, 1), contact(2, 3.0, 1)];
        let units = [unit(0, -10.0)];
        let inf = influence();
        let plan = plan_forces(
            &CommanderInput {
                faction: FactionId(1),
                objectives: &objectives,
                contacts: &contacts,
                influence: &inf,
                opponent_model: None,
                units: &units,
                mode: None,
            },
            &CommanderConfig::default(),
        );
        assert_eq!(plan.zones[0].enemy_estimate, 0.0);
        assert!(!plan.zones[0].threatened);
    }

    #[test]
    fn destroyed_objectives_leave_the_plan_and_armed_ones_lead_it() {
        let objectives = [zone(1, 0.0, Some(2)), zone(2, 50.0, Some(2))];
        let mut m = ModeState::default();
        m.set_objective(ObjectiveState {
            zone: ZoneId(1),
            charge: ChargeState::Destroyed,
        });
        let inf = influence();
        let ranked = rank_zones_in_mode(
            FactionId(1),
            &objectives,
            &inf,
            None,
            Some(&m),
            Posture::Normal,
        );
        assert_eq!(ranked.len(), 1);
        assert_eq!(ranked[0].0.zone_id, ZoneId(2));
    }
}
