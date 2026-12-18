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
//!
//! Round BOT-TARGET-DOMAIN-2 adds:
//!
//! - **the Assault kit's 40 mm grenade launcher** (DICE `AI/Weapons` `DE33A1A1`, the AIData of every MP M203 / GP-30
//!   rifle, `wcUgl`: 2 / 4 / 1 / 0.15, 12 - 75 m, `Indirect`): fired at light armour (4 beats the rifle's 1.5), never
//!   at a tank (1, below [`MIN_USEFUL_STRENGTH`]);
//! - **the host's own reading of each kit weapon's DICE data** ([`KitArms`] from `SoldierWeaponData.AIData`, the
//!   role table only when it does not read);
//! - **a seat's guns** ([`SeatArms`]): each of a vehicle seat's guns carries DICE's `WeaponComponentData.AIData`
//!   (`AI/Weapons`: M1A2 main gun 3 / 10 / 10 / 5, its coaxial gun 10 / 5 / 1 / 1; a Humvee's HMG 10 / 5 / 1 / 1), so
//!   a seated soldier fires the gun of use against its target's class, on its own trigger ([`Arm::Primary`] =
//!   `EiaFire`, [`Arm::Secondary`] = `EiaAltFire`), and a gun of no use (the HMG at a tank) holds fire;
//! - **the AT mine's DICE data** ([`AtMineData`]): DICE's AI never lays mines (the mine's AIData is the all-zero
//!   `951DAC94`), so where a bot lays them is ours (`crate::mines`), but how many, how far apart and which traffic
//!   sets them off are DICE's.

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
    /// Every class, in DICE's `StrengthType` order.
    pub const ALL: [Self; 4] = [
        Self::Infantry,
        Self::LightArmour,
        Self::HeavyArmour,
        Self::Air,
    ];

    /// DICE's `StrengthType` value (0 Infantry, 1 LightArmour, 2 HeavyArmour, 3 Helicopter), as a vehicle seat's
    /// `ObjectData` holds it; `None` out of the enum.
    #[must_use]
    pub const fn from_dice(strength_type: u32) -> Option<Self> {
        match strength_type {
            0 => Some(Self::Infantry),
            1 => Some(Self::LightArmour),
            2 => Some(Self::HeavyArmour),
            3 => Some(Self::Air),
            _ => None,
        }
    }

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
    /// The Assault kit's 40 mm under-barrel grenade launcher (DICE `AI/Weapons` `DE33A1A1`: the AIData of every MP
    /// M203 / GP-30 variant, grenade, buckshot and smoke alike; `Indirect`).
    pub const UGL_40MM: Self = Self::new(2.0, 4.0, 1.0, 0.15, 12.0, 75.0);

    /// A weapon's profile from DICE's numbers (`WeaponData.Strengths`, `MinRange`, `MaxRange`), as a host reads them
    /// from the game: `None` unless every number is finite, each strength within DICE's 0 - 10 and the range ordered.
    #[must_use]
    pub fn from_dice(strengths: Strengths, min_range_m: f32, max_range_m: f32) -> Option<Self> {
        let s = [
            strengths.infantry,
            strengths.light_armour,
            strengths.heavy_armour,
            strengths.air,
        ];
        let ok = s.iter().all(|v| v.is_finite() && (0.0..=10.0).contains(v))
            && min_range_m.is_finite()
            && max_range_m.is_finite()
            && min_range_m >= 0.0
            && max_range_m >= min_range_m;
        ok.then_some(Self {
            strengths,
            min_range_m,
            max_range_m,
        })
    }

    /// Of no use against anything (DICE's all-zero AIData: a smoke launcher, a mine, a tool).
    #[must_use]
    pub fn inert(&self) -> bool {
        TargetClass::ALL
            .iter()
            .all(|&c| self.strengths.against(c) < MIN_USEFUL_STRENGTH)
    }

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
    /// The kit's primary weapon; in a seat, the seat's gun on `EiaFire`.
    Primary,
    /// The kit's launcher in its selectable-gadget slot: the Engineer's anti-tank launcher or the Assault's 40 mm
    /// grenade launcher.
    Launcher,
    /// In a seat, the seat's gun on `EiaAltFire` (a tank's coaxial gun).
    Secondary,
}

impl Arm {
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Primary => "primary",
            Self::Launcher => "launcher",
            Self::Secondary => "secondary",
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
    /// Medic, Support = Recon): the Engineer's anti-tank launcher and the Assault's 40 mm grenade launcher in the
    /// selectable-gadget slot. The fallback when the host cannot read the kit's own DICE data
    /// (`TacticalAgentManager::set_kit_arms`).
    #[must_use]
    pub const fn for_role(role: AgentRole) -> Self {
        match role {
            AgentRole::Rifleman => Self {
                primary: ArmProfile::ASSAULT_RIFLE,
                launcher: Some(ArmProfile::UGL_40MM),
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

/// A vehicle seat's guns as the target choice sees them (round BOT-TARGET-DOMAIN-2): the strongest DICE profile on
/// each trigger (`WeaponComponentData.AIData` of the seat's guns; `None`: no gun on that trigger, or one whose
/// AIData did not read).
#[derive(Copy, Clone, PartialEq, Debug, Default)]
pub struct SeatArms {
    /// The gun(s) on `EiaFire`.
    pub primary: Option<ArmProfile>,
    /// The gun(s) on `EiaAltFire`.
    pub secondary: Option<ArmProfile>,
}

impl SeatArms {
    /// The gun to fight a `class` target at `dist_m` with, and its strength: the stronger of the useful ones (strong
    /// enough and in DICE's range; `EiaFire` on a tie). `None`: no gun of use (it holds fire).
    #[must_use]
    pub fn arm_for(&self, class: TargetClass, dist_m: f32) -> Option<(Arm, f32)> {
        let pick = |p: Option<ArmProfile>, arm: Arm| {
            p.filter(|p| p.useful(class, dist_m))
                .map(|p| (arm, p.strengths.against(class)))
        };
        match (
            pick(self.primary, Arm::Primary),
            pick(self.secondary, Arm::Secondary),
        ) {
            (Some(p), Some(s)) => Some(if s.1 > p.1 { s } else { p }),
            (p, s) => p.or(s),
        }
    }

    /// Any gun at all.
    #[must_use]
    pub const fn armed(&self) -> bool {
        self.primary.is_some() || self.secondary.is_some()
    }
}

/// The Engineer's AT mine as DICE's data has it (PC `mp_common` `Objects/Weapons/Handheld/AT_Mine`: `AT_Mine`,
/// `AT_Mine_Firing`, its `ExplosionPackEntityData` and `ExplosionEntityData`; `VehicleEntityData` of every land
/// vehicle). Round BOT-TARGET-DOMAIN-2.
#[derive(Copy, Clone, PartialEq, Debug)]
pub struct AtMineData {
    /// `ExplosionPackEntityData.MaxCount`: mines one soldier has down at once.
    pub max_deployed: u32,
    /// `ExplosionEntityData.BlastRadius`, metres: a mine within it of another goes up with it.
    pub blast_radius_m: f32,
    /// `ExplosionPackEntityData.VehicleDetonationRadius`, metres: how close a vehicle must pass.
    pub detonation_radius_m: f32,
    /// `VehicleEntityData.MinSpeedForMineActivation`, m/s (5 on every BFBC2 land vehicle: M1A2, T90, BMD3, M3A3,
    /// Humvee, Cav, quad bike): slower traffic does not set a mine off.
    pub activation_speed_mps: f32,
    /// `WeaponFiringData.DeployTime`, seconds: from the mine in hand to the first throw.
    pub deploy_s: f32,
    /// `FiringFunctionData.InitialSpeed` (z), m/s: the throw's speed forward.
    pub throw_speed_mps: f32,
}

/// DICE's AT mine ([`AtMineData`]).
pub const AT_MINE: AtMineData = AtMineData {
    max_deployed: 6,
    blast_radius_m: 8.0,
    detonation_radius_m: 0.5,
    activation_speed_mps: 5.0,
    deploy_s: 0.5,
    throw_speed_mps: 5.0,
};
/// The host's slot for the kit's AT mines (`desired_slot`; the host finds the kit slot whose weapon is `wcATMine`).
pub const SLOT_AT_MINE: u8 = 6;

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
/// The host's slot for the kit's launcher (`desired_slot`): BFBC2's selectable gadget (kit slot 2,
/// `EiaGrenadeLauncher`; the host finds the slot whose weapon is `wcAt` or `wcUgl`).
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
        // A car within the 40 mm's 12 - 75 m: the grenade launcher (DICE 4) over the rifle (1.5); out of its range,
        // or with no grenades, the rifle.
        assert_eq!(
            rifle.arm_for(TargetClass::LightArmour, 50.0, true),
            Some((Arm::Launcher, 4.0))
        );
        assert_eq!(
            rifle.arm_for(TargetClass::LightArmour, 90.0, true),
            Some((Arm::Primary, 1.5))
        );
        assert_eq!(
            rifle.arm_for(TargetClass::LightArmour, 50.0, false),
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
    fn a_tanks_seat_fires_the_gun_of_use_and_an_hmg_holds_fire_at_a_tank() {
        let p = |s: [f32; 4], min, max| {
            ArmProfile::from_dice(
                Strengths {
                    infantry: s[0],
                    light_armour: s[1],
                    heavy_armour: s[2],
                    air: s[3],
                },
                min,
                max,
            )
        };
        // M1A2 driver: main gun B4404685 on EiaFire, coaxial 443AD95E on EiaAltFire.
        let tank = SeatArms {
            primary: p([3.0, 10.0, 10.0, 5.0], 0.0, 1000.0),
            secondary: p([10.0, 5.0, 1.0, 1.0], 0.0, 250.0),
        };
        assert_eq!(
            tank.arm_for(TargetClass::Infantry, 60.0),
            Some((Arm::Secondary, 10.0))
        );
        assert_eq!(
            tank.arm_for(TargetClass::HeavyArmour, 60.0),
            Some((Arm::Primary, 10.0))
        );
        assert_eq!(
            tank.arm_for(TargetClass::Air, 60.0),
            Some((Arm::Primary, 5.0))
        );
        // Infantry past the coaxial's 250 m: the main gun.
        assert_eq!(
            tank.arm_for(TargetClass::Infantry, 300.0),
            Some((Arm::Primary, 3.0))
        );
        // A Humvee's HMG: infantry and cars, never a tank.
        let hmg = SeatArms {
            primary: p([10.0, 5.0, 1.0, 1.0], 0.0, 250.0),
            secondary: None,
        };
        assert_eq!(hmg.arm_for(TargetClass::HeavyArmour, 60.0), None);
        assert_eq!(
            hmg.arm_for(TargetClass::LightArmour, 60.0),
            Some((Arm::Primary, 5.0))
        );
        // DICE's all-zero AIData (smoke, tools) is inert; numbers out of DICE's range do not read.
        assert!(p([0.0; 4], 0.0, 0.0).is_some_and(|a| a.inert()));
        assert!(p([11.0, 0.0, 0.0, 0.0], 0.0, 10.0).is_none());
        assert!(p([1.0, 0.0, 0.0, f32::NAN], 0.0, 10.0).is_none());
        assert!(p([1.0, 0.0, 0.0, 0.0], 10.0, 5.0).is_none());
        assert_eq!(TargetClass::from_dice(2), Some(TargetClass::HeavyArmour));
        assert_eq!(TargetClass::from_dice(4), None);
    }

    #[test]
    fn the_40mm_never_goes_at_a_tank() {
        let rifle = KitArms::for_role(AgentRole::Rifleman);
        assert_eq!(rifle.arm_for(TargetClass::HeavyArmour, 40.0, true), None);
        // Inside its 12 m minimum, a car is the rifle's.
        assert_eq!(
            rifle.arm_for(TargetClass::LightArmour, 8.0, true),
            Some((Arm::Primary, 1.5))
        );
        // Against infantry the rifle (3) beats the 40 mm (2).
        assert_eq!(
            rifle.arm_for(TargetClass::Infantry, 40.0, true),
            Some((Arm::Primary, 3.0))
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
