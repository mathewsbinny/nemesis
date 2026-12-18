//! Mode profiles (rounds BOT-12 / BOT-34): how each game mode, and its state, changes how a team's commander, its
//! squads and its bots play, on top of the objective plan.
//!
//! The host names the mode in [`ModeState::mode`] (`"<era>/<mode key>"`, or the key alone) and reports what every
//! player sees: scores, the attacking side, charges, the objectives left, and whether the server is Hardcore. A
//! profile is a pure function of that report and the team asking, so it is deterministic and never reads anything
//! a human in that seat could not know (behaviour rule 1). It sets parameter bands only; every hard limit (reaction,
//! aim, sight) stays where the lower layers put it (rule 2).
//!
//! What a profile sets:
//! - the commander's allocation settings ([`CommanderConfig`]): reserve, force ratios, regroup threshold, back-capping;
//! - each bot's behaviour band ([`AgentBand`]): how readily it takes cover, investigates, follows its squad's order,
//!   and how tight its squad's leash is;
//! - the mode's information rules ([`InfoRules`]): whether team spot markers exist;
//! - whether the team hunts (a mode without objectives: Squad Deathmatch).

use nemesis_proto::FactionId;

use crate::commander::{CommanderConfig, ModeState};

/// The game mode, from the host's mode name.
#[derive(Copy, Clone, Eq, PartialEq, Ord, PartialOrd, Debug, Default)]
pub enum ModeFamily {
    /// Capture and hold flags against a ticket bleed (BFBC2, Vietnam, BF1943).
    Conquest,
    /// Attackers arm objectives stage by stage on limited tickets; defenders defuse and hold (BFBC2 Rush, Vietnam,
    /// BFBC1 Gold Rush).
    Rush,
    /// Rush with one squad a side and one objective a stage.
    SquadRush,
    /// Four squads, no objectives, first to the kill target.
    SquadDeathmatch,
    /// One capture area held by aircraft (BF1943 Coral Sea).
    AirSuperiority,
    /// Co-operative play against the game's own AI (Onslaught): the host does not drive the enemy with these bots.
    Coop,
    /// A mode the profile does not know: the defaults.
    #[default]
    Unknown,
}

impl ModeFamily {
    /// The family of a mode key (case-insensitive): DICE's ModeIDs (`conquest`, `goldrush`, `squadrush`, `tdm`) and
    /// the hosts' names.
    pub fn from_key(key: &str) -> Self {
        match key.trim().to_ascii_lowercase().as_str() {
            "conquest" | "cq" => Self::Conquest,
            "rush" | "goldrush" | "gold rush" => Self::Rush,
            "squadrush" | "squad rush" | "sqrush" => Self::SquadRush,
            "squaddeathmatch" | "squad deathmatch" | "sqdm" | "sdm" | "tdm" => {
                Self::SquadDeathmatch
            }
            "airsuperiority" | "air superiority" => Self::AirSuperiority,
            "coop" | "onslaught" => Self::Coop,
            _ => Self::Unknown,
        }
    }

    /// The family named by a mode state's `mode` (`"bc2/rush"` or `"rush"`).
    pub fn of(mode: &str) -> Self {
        Self::from_key(mode.rsplit('/').next().unwrap_or(mode))
    }

    /// Modes in which one side attacks and the other defends.
    pub const fn asymmetric(self) -> bool {
        matches!(self, Self::Rush | Self::SquadRush)
    }

    /// Modes played by whole squads as teams (small-team survival play).
    pub const fn squad_mode(self) -> bool {
        matches!(self, Self::SquadRush | Self::SquadDeathmatch)
    }
}

/// The era part of a mode name (`"bc2/rush"` -> `Some("bc2")`).
pub fn mode_era(mode: &str) -> Option<&str> {
    mode.split_once('/').map(|(era, _)| era)
}

/// The team's side in the mode.
#[derive(Copy, Clone, Eq, PartialEq, Debug, Default)]
pub enum ModeSide {
    Attacker,
    Defender,
    /// A symmetric mode (or the attacker is not known).
    #[default]
    Even,
}

/// The mode's state for the team, as its HUD shows it.
#[derive(Copy, Clone, Eq, PartialEq, Debug, Default)]
pub enum ModePhase {
    #[default]
    Normal,
    /// Low on tickets (Rush attackers: their lives), or behind: careful, regroup earlier.
    Pressed,
    /// A clear lead: hold what wins the round.
    Leading,
    /// The last objective, or the enemy about to win: everything into it.
    Desperate,
}

/// What the mode lets every player see beyond their own eyes and ears.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub struct InfoRules {
    /// Team spot markers (BFBC2's 3D spotting and its minimap marks). Off on Hardcore: a bot's spot then tells its
    /// team nothing, as a human's would not.
    pub spot_markers: bool,
    /// Minimap cues (unsuppressed fire, spotted enemies). Off on Hardcore. Read by hearing and probability maps when
    /// they use minimap cues (BOT-21 / BOT-27); nothing reads them yet.
    pub minimap: bool,
}

impl Default for InfoRules {
    fn default() -> Self {
        Self {
            spot_markers: true,
            minimap: true,
        }
    }
}

/// One bot's behaviour band for the mode: offsets and scales on the decision scores (0 / 1: no change).
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct AgentBand {
    /// Added to the take-cover score while under threat (fortify, careful play).
    pub cover_bias: f32,
    /// Scales the investigate score (hunting a lost contact).
    pub investigate_scale: f32,
    /// Added to the share of order compliance.
    pub compliance_bias: f32,
    /// Scales the squad's order area (a tight squad stays closer to its order).
    pub leash_scale: f32,
}

impl Default for AgentBand {
    fn default() -> Self {
        Self {
            cover_bias: 0.0,
            investigate_scale: 1.0,
            compliance_bias: 0.0,
            leash_scale: 1.0,
        }
    }
}

/// The profile one team plays with.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct ModeProfile {
    pub family: ModeFamily,
    pub side: ModeSide,
    pub phase: ModePhase,
    /// The commander's settings for this mode and phase.
    pub commander: CommanderConfig,
    pub agent: AgentBand,
    pub info: InfoRules,
    /// No objectives: squads hunt (reported contacts, else the host's search points).
    pub hunt: bool,
}

impl ModeProfile {
    /// The profile without a mode state: the base settings, nothing else changed.
    pub fn neutral(base: &CommanderConfig) -> Self {
        Self {
            family: ModeFamily::Unknown,
            side: ModeSide::Even,
            phase: ModePhase::Normal,
            commander: *base,
            agent: AgentBand::default(),
            info: InfoRules::default(),
            hunt: false,
        }
    }
}

/// Kills between two squads that count as a clear lead or deficit in a kill-target mode.
pub const SCORE_LEAD_KILLS: u32 = 10;
/// A squad this close to the kill target is about to win.
pub const SCORE_CLOSE_KILLS: u32 = 8;
/// Rush attackers at or under this share of their starting tickets play pressed.
pub const RUSH_PRESSED_SHARE: f32 = 0.35;

/// The team's side: from the reported attackers, else (Rush-style modes) the team whose tickets the HUD shows.
pub fn mode_side(m: &ModeState, family: ModeFamily, faction: FactionId) -> ModeSide {
    if !family.asymmetric() {
        return ModeSide::Even;
    }
    let attackers = m.attackers.or_else(|| {
        let mut with_tickets = m.teams.iter().filter(|t| t.tickets.is_some());
        match (with_tickets.next(), with_tickets.next()) {
            (Some(t), None) => Some(t.team),
            _ => None,
        }
    });
    match attackers {
        Some(a) if a == faction => ModeSide::Attacker,
        Some(_) => ModeSide::Defender,
        None => ModeSide::Even,
    }
}

/// The mode's phase for `faction` from what the HUD shows.
pub fn mode_phase(
    m: &ModeState,
    family: ModeFamily,
    side: ModeSide,
    faction: FactionId,
) -> ModePhase {
    if family.asymmetric() && m.objectives_remaining == Some(1) {
        return ModePhase::Desperate;
    }
    let own = m.team(faction);
    // Kill-target modes (Squad Deathmatch): the scores and the target.
    if let Some(own_score) = own.and_then(|t| t.score) {
        let best_other = m
            .teams
            .iter()
            .filter(|t| t.team != faction)
            .filter_map(|t| t.score)
            .max()
            .unwrap_or(0);
        let target = m.teams.iter().find_map(|t| t.score_target);
        if target.is_some_and(|t| best_other + SCORE_CLOSE_KILLS >= t) && best_other > own_score {
            return ModePhase::Desperate;
        }
        if own_score >= best_other + SCORE_LEAD_KILLS {
            return ModePhase::Leading;
        }
        if best_other >= own_score + SCORE_LEAD_KILLS {
            return ModePhase::Pressed;
        }
        return ModePhase::Normal;
    }
    let tickets = own.and_then(|t| t.tickets);
    let share = match (tickets, own.and_then(|t| t.tickets_max)) {
        (Some(t), Some(max)) if max > 0 => Some(t as f32 / max as f32),
        _ => None,
    };
    if side == ModeSide::Attacker {
        return if share.is_some_and(|s| s <= RUSH_PRESSED_SHARE) {
            ModePhase::Pressed
        } else {
            ModePhase::Normal
        };
    }
    // Ticket modes: ahead or behind on tickets.
    let enemy = m
        .teams
        .iter()
        .filter(|t| t.team != faction)
        .filter_map(|t| t.tickets)
        .max();
    match (tickets, enemy) {
        (Some(o), Some(e)) if e > 0 && o as f32 >= e as f32 * 1.5 && o > e => ModePhase::Leading,
        (Some(o), Some(e)) if o as f32 <= e as f32 * 0.6 => ModePhase::Pressed,
        _ if share.is_some_and(|s| s <= 0.25) => ModePhase::Pressed,
        _ => ModePhase::Normal,
    }
}

/// The profile `faction` plays with in `mode` (`None`: the neutral profile). `base` is the host's commander
/// configuration; the profile changes only the settings its mode cares about.
pub fn mode_profile(
    mode: Option<&ModeState>,
    faction: FactionId,
    base: &CommanderConfig,
) -> ModeProfile {
    let Some(m) = mode else {
        return ModeProfile::neutral(base);
    };
    let family = ModeFamily::of(&m.mode);
    let side = mode_side(m, family, faction);
    let phase = mode_phase(m, family, side, faction);
    let mut p = ModeProfile {
        family,
        side,
        phase,
        ..ModeProfile::neutral(base)
    };
    let c = &mut p.commander;
    let a = &mut p.agent;
    match family {
        ModeFamily::Conquest => {
            // Spread over the flags and take the ones nobody reported defending (back-capping).
            c.quiet_enemy_bonus = 0.2;
            c.assault_min_share = 0.4;
            if phase == ModePhase::Pressed {
                a.cover_bias = 0.1;
            }
        }
        ModeFamily::Rush | ModeFamily::SquadRush => match side {
            ModeSide::Attacker => {
                // Limited tickets: push with enough strength, regroup before a squad is spent.
                c.assault_min_share = 0.75;
                c.depleted_ratio = 0.5;
                c.low_ticket_share = RUSH_PRESSED_SHARE;
                match phase {
                    ModePhase::Pressed => {
                        c.depleted_ratio = 0.6;
                        c.cautious_attack_ratio = 2.2;
                        a.cover_bias = 0.15;
                    }
                    ModePhase::Desperate => {
                        a.cover_bias = -0.1;
                        a.compliance_bias = 0.15;
                    }
                    _ => {}
                }
            }
            ModeSide::Defender | ModeSide::Even => {
                // Fortify each objective, keep a roaming reserve, stay near what must not be armed: every M-COM in
                // play keeps a garrison even before anyone threatens it (round BOT-RUSH-2).
                c.defend_ratio = 1.5;
                c.min_commit = 2.0;
                c.held_garrison = 2.0;
                c.reserve_share = 0.34;
                c.min_units_for_reserve = 2;
                a.cover_bias = 0.1;
                a.leash_scale = 0.8;
                if phase == ModePhase::Desperate {
                    a.compliance_bias = 0.15;
                }
            }
        },
        ModeFamily::SquadDeathmatch => {
            p.hunt = true;
            c.min_units_for_reserve = usize::MAX;
            a.cover_bias = 0.15;
            a.investigate_scale = 1.2;
            match phase {
                ModePhase::Leading => {
                    a.cover_bias = 0.25;
                    a.investigate_scale = 0.8;
                }
                ModePhase::Desperate => {
                    a.cover_bias = 0.0;
                    a.investigate_scale = 1.5;
                }
                _ => {}
            }
        }
        ModeFamily::AirSuperiority => {
            // One area to hold: everyone to it, no reserve.
            c.min_units_for_reserve = usize::MAX;
            c.assault_min_share = 0.0;
        }
        ModeFamily::Coop | ModeFamily::Unknown => {}
    }
    if family.squad_mode() {
        // Small-team survival: no reserve (one squad a side), a tight squad.
        c.min_units_for_reserve = usize::MAX;
        a.leash_scale = a.leash_scale.min(0.6);
        a.cover_bias = a.cover_bias.max(0.1);
    }
    if m.hardcore {
        p.info = InfoRules {
            spot_markers: false,
            minimap: false,
        };
    }
    p
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::commander::TeamScore;

    const A: FactionId = FactionId(1);
    const B: FactionId = FactionId(2);

    fn rush(att_tickets: u32, remaining: Option<u32>) -> ModeState {
        let mut m = ModeState {
            mode: "bc2/rush".into(),
            objectives_remaining: remaining,
            ..ModeState::default()
        };
        m.set_team(TeamScore {
            team: A,
            tickets: Some(att_tickets),
            tickets_max: Some(100),
            ..TeamScore::default()
        });
        m.set_team(TeamScore {
            team: B,
            ..TeamScore::default()
        });
        m
    }

    #[test]
    fn families_come_from_the_mode_key() {
        assert_eq!(ModeFamily::of("bc2/conquest"), ModeFamily::Conquest);
        assert_eq!(ModeFamily::of("vietnam/rush"), ModeFamily::Rush);
        assert_eq!(ModeFamily::of("bc1/goldrush"), ModeFamily::Rush);
        assert_eq!(ModeFamily::of("bc2/squadrush"), ModeFamily::SquadRush);
        assert_eq!(
            ModeFamily::of("bc2/squaddeathmatch"),
            ModeFamily::SquadDeathmatch
        );
        assert_eq!(ModeFamily::of("tdm"), ModeFamily::SquadDeathmatch);
        assert_eq!(
            ModeFamily::of("pacific/airsuperiority"),
            ModeFamily::AirSuperiority
        );
        assert_eq!(ModeFamily::of("Rush"), ModeFamily::Rush);
        assert_eq!(ModeFamily::of("whatever"), ModeFamily::Unknown);
        assert_eq!(mode_era("bc1/rush"), Some("bc1"));
    }

    #[test]
    fn rush_sides_come_from_the_attackers_tickets_or_the_report() {
        let m = rush(80, None);
        assert_eq!(mode_side(&m, ModeFamily::Rush, A), ModeSide::Attacker);
        assert_eq!(mode_side(&m, ModeFamily::Rush, B), ModeSide::Defender);
        let mut m2 = m.clone();
        m2.attackers = Some(B);
        assert_eq!(mode_side(&m2, ModeFamily::Rush, B), ModeSide::Attacker);
        assert_eq!(mode_side(&m, ModeFamily::Conquest, A), ModeSide::Even);
    }

    #[test]
    fn rush_attackers_low_on_tickets_regroup_earlier_and_take_cover() {
        let base = CommanderConfig::default();
        let fresh = mode_profile(Some(&rush(90, None)), A, &base);
        let pressed = mode_profile(Some(&rush(20, None)), A, &base);
        assert_eq!(fresh.side, ModeSide::Attacker);
        assert_eq!(fresh.phase, ModePhase::Normal);
        assert_eq!(pressed.phase, ModePhase::Pressed);
        assert!(pressed.commander.depleted_ratio > fresh.commander.depleted_ratio);
        assert!(fresh.commander.depleted_ratio > base.depleted_ratio);
        assert!(pressed.agent.cover_bias > fresh.agent.cover_bias);
        let last = mode_profile(Some(&rush(20, Some(1))), A, &base);
        assert_eq!(last.phase, ModePhase::Desperate);
        assert!(last.agent.cover_bias < 0.0 && last.agent.compliance_bias > 0.0);
    }

    #[test]
    fn rush_defenders_fortify_and_keep_a_roaming_reserve() {
        let base = CommanderConfig::default();
        let d = mode_profile(Some(&rush(90, None)), B, &base);
        assert_eq!(d.side, ModeSide::Defender);
        assert!(d.commander.defend_ratio > base.defend_ratio);
        assert!(d.commander.reserve_share > base.reserve_share);
        assert!(d.commander.min_units_for_reserve < base.min_units_for_reserve);
        assert!(d.agent.cover_bias > 0.0 && d.agent.leash_scale < 1.0);
    }

    #[test]
    fn conquest_back_caps_and_squad_modes_play_tight() {
        let base = CommanderConfig::default();
        let cq = ModeState {
            mode: "bc2/conquest".into(),
            ..ModeState::default()
        };
        let p = mode_profile(Some(&cq), A, &base);
        assert!(p.commander.quiet_enemy_bonus > 0.0);
        assert!(!p.hunt);
        let sdm = ModeState {
            mode: "bc2/squaddeathmatch".into(),
            ..ModeState::default()
        };
        let s = mode_profile(Some(&sdm), A, &base);
        assert!(s.hunt);
        assert_eq!(s.commander.min_units_for_reserve, usize::MAX);
        assert!(s.agent.leash_scale <= 0.6 && s.agent.cover_bias > 0.0);
        let sqr = ModeState {
            mode: "bc2/squadrush".into(),
            ..ModeState::default()
        };
        assert!(mode_profile(Some(&sqr), A, &base).agent.leash_scale <= 0.6);
        assert_eq!(mode_profile(None, A, &base), ModeProfile::neutral(&base));
    }

    #[test]
    fn kill_scores_set_the_deathmatch_phase() {
        let base = CommanderConfig::default();
        let mut m = ModeState {
            mode: "bc2/squaddeathmatch".into(),
            ..ModeState::default()
        };
        for (team, score) in [(1u16, 30u32), (2, 18), (3, 10), (4, 44)] {
            m.set_team(TeamScore {
                team: FactionId(team),
                score: Some(score),
                score_target: Some(50),
                ..TeamScore::default()
            });
        }
        assert_eq!(
            mode_profile(Some(&m), FactionId(4), &base).phase,
            ModePhase::Leading
        );
        assert_eq!(
            mode_profile(Some(&m), FactionId(1), &base).phase,
            ModePhase::Desperate
        );
        let d = mode_profile(Some(&m), FactionId(1), &base);
        assert!(d.agent.investigate_scale > 1.2);
    }

    #[test]
    fn hardcore_turns_the_spot_markers_off() {
        let base = CommanderConfig::default();
        let mut m = ModeState {
            mode: "bc2/conquest".into(),
            ..ModeState::default()
        };
        assert!(mode_profile(Some(&m), A, &base).info.spot_markers);
        m.hardcore = true;
        let p = mode_profile(Some(&m), A, &base);
        assert!(!p.info.spot_markers && !p.info.minimap);
    }
}
