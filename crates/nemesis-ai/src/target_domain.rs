//! Target choice by vehicle domain (round BOT-TARGET-DOMAIN): a soldier on foot fights what his kit can hurt.
//!
//! BFBC2's own AI rates every weapon against four target classes: DICE's `WeaponData.Strengths` (the AI data of each
//! soldier weapon, `AI/Weapons`) has a value for `Infantry`, `LightArmour`, `HeavyArmour` and `Helicopter`, and a
//! vehicle's AI data (`ObjectData.StrengthType`) names the class it is; a seat's `EntryComponentData.IsShielded`
//! and the vehicle's `HasExposedSoldier` say whether its soldier can be shot. The target evaluation weighs the
//! weapon's strength against the target (`BehaviourTemplateData.TargetStrengthFactor`) with distance, danger and
//! "is attacking me" (`TargetDistanceFactor`, `TargetDangerFactor`, `TargetIsAttackingFactor`), and re-evaluates every
//! `UpdateInterval` 0.5 s. DICE's numbers (`AI/Weapons`, 47 `WeaponData`):
//!
//! | weapon (kit)                   | Infantry | LightArmour | HeavyArmour | Helicopter | range m  |
//! |--------------------------------|----------|-------------|-------------|------------|----------|
//! | assault rifle (Assault)        | 3        | 1.5         | 0.1         | 0.1        | 1.5-150  |
//! | SMG / carbine (Engineer)       | 5        | 2           | 0.1         | 0.1        | 1.5-150  |
//! | light machine gun (Medic)      | 6        | 3           | 0.1         | 0.1        | 1.5-150  |
//! | sniper rifle (Recon)           | 10       | 0.1         | 0           | 0.1        | 1.5-200  |
//! | AT launcher (Engineer)         | 2        | 8           | 5           | 4          | 8-5000   |
//! | 40 mm grenade launcher         | 2        | 4           | 1           | 0.15       | 12-75    |
//! | pistol                         | 2        | 0.01        | 0.01        | 0.1        | 1.5-100  |
//!
//! So a rifleman's bullets are worth a fiftieth of a rocket against a tank, and DICE's soldiers do not spend them
//! there: a soldier with no weapon of use against a target leaves it for another target, or takes cover from it.
//! How DICE combines the factors is not read; the weights below are ours, chosen so that among infantry the order is
//! the perception's own (the same weight for every soldier) and a weapon of no use never fires.

use nemesis_proto::LocomotionDomain;

use crate::domains::AgentRole;

/// What a target is to a weapon: DICE's `StrengthType` (`Infantry`, `LightArmour`, `HeavyArmour`, `Helicopter`).
#[derive(Copy, Clone, Eq, PartialEq, Ord, PartialOrd, Hash, Default, Debug)]
pub enum TargetClass {
    /// A soldier on foot, or one in an open seat (a gunner on an exposed mount).
    #[default]
    Infantry,
    /// Cars, quad bikes, boats.
    LightArmour,
    /// Tanks and tracked infantry fighting vehicles.
    HeavyArmour,
    /// Helicopters and aeroplanes.
    Air,
}

impl TargetClass {
    /// The class of a target moving in `domain`. A soldier in an open seat is `Infantry` whatever the vehicle (the
    /// host says so: [`crate::TacticalAgentManager::set_seat_class`]).
    #[must_use]
    pub const fn of_domain(domain: LocomotionDomain) -> Self {
        match domain {
            // A stationary gun's soldier sits behind a shield or in the open: the host says which (set_seat_class);
            // without it, the gun's crew counts as a soldier.
            LocomotionDomain::Foot | LocomotionDomain::Stationary => Self::Infantry,
            LocomotionDomain::Wheeled | LocomotionDomain::Naval | LocomotionDomain::Amphibious => {
                Self::LightArmour
            }
            LocomotionDomain::Tracked => Self::HeavyArmour,
            LocomotionDomain::RotaryAir | LocomotionDomain::FixedWingAir => Self::Air,
        }
    }

    /// An armoured or flying target.
    #[must_use]
    pub const fn is_vehicle(self) -> bool {
        !matches!(self, Self::Infantry)
    }

    /// How dangerous a target of this class is to a soldier on foot (our weight for DICE's `TargetDangerFactor`):
    /// a tank's gun (DICE: Infantry 3, LightArmour 10, HeavyArmour 10) outweighs a rifle.
    #[must_use]
    pub const fn danger(self) -> f32 {
        match self {
            Self::Infantry => 1.0,
            Self::LightArmour => 1.2,
            Self::HeavyArmour => 1.5,
            Self::Air => 1.4,
        }
    }

    /// A short name for logs.
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Infantry => "infantry",
            Self::LightArmour => "light_armour",
            Self::HeavyArmour => "heavy_armour",
            Self::Air => "air",
        }
    }
}

/// A weapon's AI strengths against each class (DICE's `WeaponData.Strengths`, 0 - 10).
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct Strengths {
    pub infantry: f32,
    pub light_armour: f32,
    pub heavy_armour: f32,
    pub air: f32,
}

impl Strengths {
    /// The strength against `class`.
    #[must_use]
    pub const fn against(&self, class: TargetClass) -> f32 {
        match class {
            TargetClass::Infantry => self.infantry,
            TargetClass::LightArmour => self.light_armour,
            TargetClass::HeavyArmour => self.heavy_armour,
            TargetClass::Air => self.air,
        }
    }
}

/// One weapon as the target choice sees it: DICE's strengths and range (`MinRange`, `MaxRange`).
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct ArmProfile {
    pub strengths: Strengths,
    pub min_range_m: f32,
    pub max_range_m: f32,
}

impl ArmProfile {
    /// Assault rifle (DICE `AI/Weapons`: AN-94, AUG).
    pub const ASSAULT_RIFLE: Self = Self::new(3.0, 1.5, 0.1, 0.1, 1.5, 150.0);
    /// SMG / carbine (AKS-74u).
    pub const SMG: Self = Self::new(5.0, 2.0, 0.1, 0.1, 1.5, 150.0);
    /// Light machine gun (PKM, Minimi, MG36).
    pub const LMG: Self = Self::new(6.0, 3.0, 0.1, 0.1, 1.5, 150.0);
    /// Sniper rifle (M95).
    pub const SNIPER: Self = Self::new(10.0, 0.1, 0.0, 0.1, 1.5, 200.0);
    /// Shoulder-fired anti-tank launcher (RPG-7, M136, Carl Gustaf).
    pub const AT_LAUNCHER: Self = Self::new(2.0, 8.0, 5.0, 4.0, 8.0, 5000.0);
    /// Pistol (M9, M1911).
    pub const PISTOL: Self = Self::new(2.0, 0.01, 0.01, 0.1, 1.5, 100.0);

    const fn new(inf: f32, light: f32, heavy: f32, air: f32, min: f32, max: f32) -> Self {
        Self {
            strengths: Strengths {
                infantry: inf,
                light_armour: light,
                heavy_armour: heavy,
                air,
            },
            min_range_m: min,
            max_range_m: max,
        }
    }

    /// Of use against `class` at `dist_m`: strong enough ([`MIN_USEFUL_STRENGTH`]) and in range.
    #[must_use]
    pub fn useful(&self, class: TargetClass, dist_m: f32) -> bool {
        self.strengths.against(class) >= MIN_USEFUL_STRENGTH
            && dist_m >= self.min_range_m
            && dist_m <= self.max_range_m
    }
}

/// Below this DICE strength a weapon is not used on a target (ours): every rifle against heavy armour or a
/// helicopter (0 - 0.1) is out; a rifle against light armour (1.5 - 3) stays in, as does every weapon against infantry.
pub const MIN_USEFUL_STRENGTH: f32 = 1.5;

/// Which of a soldier's weapons a target is fought with.
#[derive(Copy, Clone, Eq, PartialEq, Hash, Debug)]
pub enum Arm {
    /// The kit's primary weapon.
    Primary,
    /// The kit's anti-tank launcher.
    Launcher,
}

impl Arm {
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Primary => "primary",
            Self::Launcher => "launcher",
        }
    }
}

/// The weapons a kit fights with.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct KitArms {
    pub primary: ArmProfile,
    pub launcher: Option<ArmProfile>,
}

impl KitArms {
    /// A role's kit in BFBC2 (bfo's role-to-kit map: Rifleman = Assault, Engineer and AntiArmor = Engineer, Medic =
    /// Medic, Support = Recon). Only the Engineer carries an anti-tank launcher. The Assault kit's 40 mm grenade
    /// launcher (DICE: HeavyArmour 1, LightArmour 4) is not modelled here.
    #[must_use]
    pub const fn for_role(role: AgentRole) -> Self {
        match role {
            AgentRole::Rifleman => Self {
                primary: ArmProfile::ASSAULT_RIFLE,
                launcher: None,
            },
            AgentRole::Engineer | AgentRole::AntiArmor => Self {
                primary: ArmProfile::SMG,
                launcher: Some(ArmProfile::AT_LAUNCHER),
            },
            AgentRole::Medic => Self {
                primary: ArmProfile::LMG,
                launcher: None,
            },
            AgentRole::Support => Self {
                primary: ArmProfile::SNIPER,
                launcher: None,
            },
        }
    }

    /// The weapon to fight a `class` target at `dist_m` with, and its strength: the stronger of the useful ones
    /// (the primary on a tie). `launcher_ready` is false when the launcher is empty. `None`: nothing of use.
    ///
    /// The primary's range is left to sight and the ammunition rule (`LIMITED_AMMO_FIRE_M`), as before; the
    /// launcher keeps DICE's range (its 8 m minimum: a rocket arms in flight).
    #[must_use]
    pub fn arm_for(
        &self,
        class: TargetClass,
        dist_m: f32,
        launcher_ready: bool,
    ) -> Option<(Arm, f32)> {
        let p = self.primary.strengths.against(class);
        let primary = (p >= MIN_USEFUL_STRENGTH).then_some((Arm::Primary, p));
        let launcher = self
            .launcher
            .filter(|l| launcher_ready && l.useful(class, dist_m))
            .map(|l| (Arm::Launcher, l.strengths.against(class)));
        match (primary, launcher) {
            (Some(p), Some(l)) => Some(if l.1 > p.1 { l } else { p }),
            (p, l) => p.or(l),
        }
    }
}

/// The weight of a target the kit can hurt (ours, after DICE's `TargetStrengthFactor` and `TargetDangerFactor`):
/// the perception's threat score times this. The same for every soldier on foot with one weapon, so among infantry
/// the perception's order stands.
#[must_use]
pub fn target_weight(class: TargetClass, strength: f32) -> f32 {
    (0.5 + 0.05 * strength.clamp(0.0, 10.0)) * class.danger()
}

/// A visible armoured or flying target the kit cannot hurt, at most this far (m), drives a soldier into cover.
pub const ARMOUR_COVER_M: f32 = 120.0;
/// The cover score's bonus against such a target.
pub const ARMOUR_COVER_BONUS: f32 = 0.45;
/// The host's slot for the kit's anti-tank launcher (`desired_slot`): BFBC2's selectable gadget (kit slot 2,
/// `EiaGrenadeLauncher`).
pub const SLOT_LAUNCHER: u8 = 5;
/// Seconds from asking for the launcher to the first shot with it (raising it and settling the sight; ours).
pub const LAUNCHER_DRAW_S: f32 = 0.9;
/// Seconds between two rockets (reloading; ours).
pub const LAUNCHER_REFIRE_S: f32 = 4.0;

/// One agent's choice this tick, for tests and host logs.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct TargetChoice {
    /// The contact the agent fights, or watches when it can hurt nothing it knows of.
    pub target: nemesis_proto::EntityId,
    pub class: TargetClass,
    /// The weapon it fights with; `None`: no weapon of use (it holds fire, and takes cover from armour).
    pub arm: Option<Arm>,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_rifle_is_of_no_use_on_a_tank_and_a_launcher_is() {
        let rifle = KitArms::for_role(AgentRole::Rifleman);
        assert_eq!(rifle.arm_for(TargetClass::HeavyArmour, 50.0, true), None);
        assert_eq!(rifle.arm_for(TargetClass::Air, 50.0, true), None);
        assert_eq!(
            rifle.arm_for(TargetClass::LightArmour, 50.0, true),
            Some((Arm::Primary, 1.5))
        );
        assert_eq!(
            rifle.arm_for(TargetClass::Infantry, 50.0, true),
            Some((Arm::Primary, 3.0))
        );
        let eng = KitArms::for_role(AgentRole::Engineer);
        assert_eq!(
            eng.arm_for(TargetClass::HeavyArmour, 50.0, true),
            Some((Arm::Launcher, 5.0))
        );
        assert_eq!(eng.arm_for(TargetClass::HeavyArmour, 50.0, false), None);
        // Inside the launcher's minimum range nothing is of use.
        assert_eq!(eng.arm_for(TargetClass::HeavyArmour, 5.0, true), None);
        // Against infantry the SMG (5) beats the launcher (2).
        assert_eq!(
            eng.arm_for(TargetClass::Infantry, 30.0, true),
            Some((Arm::Primary, 5.0))
        );
        // A car: the launcher (8) over the SMG (2).
        assert_eq!(
            eng.arm_for(TargetClass::LightArmour, 30.0, true),
            Some((Arm::Launcher, 8.0))
        );
    }

    #[test]
    fn classes_follow_the_domain() {
        assert_eq!(
            TargetClass::of_domain(LocomotionDomain::Tracked),
            TargetClass::HeavyArmour
        );
        assert_eq!(
            TargetClass::of_domain(LocomotionDomain::Foot),
            TargetClass::Infantry
        );
        assert_eq!(
            TargetClass::of_domain(LocomotionDomain::RotaryAir),
            TargetClass::Air
        );
    }
}
