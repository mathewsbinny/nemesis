//! Phase 26 (round BOT-TARGET-DOMAIN): a soldier on foot fights what his kit can hurt, as BFBC2's own AI does.
//!
//! DICE rates each weapon against Infantry, LightArmour, HeavyArmour and Helicopter (`WeaponData.Strengths`): a
//! rifle is 3 against infantry and 0.1 against a tank, an anti-tank launcher 5 against a tank. So:
//! - a rifleman does not spend small-arms fire on a tank 50 m away; he watches it and takes cover from it, or
//!   fights infantry instead;
//! - an engineer takes his launcher out and fires it at the tank;
//! - both shoot infantry with their primary as before;
//! - a tank crewman who gets out is a rifle target on the next tick.

use nemesis_ai::{
    AgentRole, Arm, SLOT_LAUNCHER, SensorConfig, TacticalAgentManager, TargetChoice, TargetClass,
    TelemetryMask,
};
use nemesis_core::{NemesisRuntime, RuntimeConfig};
use nemesis_proto::{
    Aabb, ActionFlags, AgentId, EntityId, FactionId, HighLevelIntent, LocomotionDomain, ObstacleId,
    Tick, Vec3, WorldSeed, WorldStepOutput,
};
use nemesis_sim::SimArena;

const GROUND_Z: f32 = 1.0;
const BOT: AgentId = AgentId::new(0, 0);

fn bounds() -> Aabb {
    Aabb::new(Vec3::new(-100.0, -100.0, 0.0), Vec3::new(100.0, 100.0, 5.0))
}

struct World {
    arena: SimArena,
    runtime: NemesisRuntime,
    manager: TacticalAgentManager,
    tick: u64,
}

/// A bot of side 1 with `role` at the origin looking down +x; scripted enemies (not Nemesis agents) of side 2 at
/// the given places and domains.
fn world(role: AgentRole, enemies: &[(Vec3, LocomotionDomain)]) -> (World, Vec<EntityId>) {
    let mut arena = SimArena::new(bounds(), 1.0 / 30.0);
    arena.spawn_entity(
        FactionId(1),
        LocomotionDomain::Foot,
        Vec3::new(0.0, 0.0, GROUND_Z),
        100.0,
        true,
    );
    let ids = enemies
        .iter()
        .map(|&(p, d)| arena.spawn_entity(FactionId(2), d, p, 10_000.0, false))
        .collect();
    let runtime = NemesisRuntime::new(RuntimeConfig {
        seed: WorldSeed(2612),
        ..RuntimeConfig::default()
    });
    let mut manager = TacticalAgentManager::new(
        bounds(),
        1.0,
        0.5,
        GROUND_Z,
        SensorConfig::default(),
        TelemetryMask::NONE,
    );
    manager.set_agent_role(0, role);
    (
        World {
            arena,
            runtime,
            manager,
            tick: 0,
        },
        ids,
    )
}

fn at(x: f32, y: f32) -> Vec3 {
    Vec3::new(x, y, GROUND_Z)
}

impl World {
    fn step(&mut self) -> WorldStepOutput {
        self.tick += 1;
        let input = self.arena.build_step_input(Tick(self.tick));
        let o = self.runtime.step(&input, &mut self.manager);
        self.arena.apply_step_output(&o);
        o
    }
}

/// The bot's target choice; fails the test with `why` when it has none.
fn choice_of(w: &World, why: &str) -> TargetChoice {
    let Some(c) = w.manager.target_choice(BOT) else {
        panic!("no target choice: {why}");
    };
    c
}

/// What the bot's command did this tick: (fired, asked for the launcher, high-level intent).
fn act(o: &WorldStepOutput) -> (bool, bool, HighLevelIntent) {
    o.commands.iter().find(|c| c.agent_id == BOT).map_or(
        (false, false, HighLevelIntent::Idle),
        |c| {
            (
                c.actions.contains(ActionFlags::FIRE_PRIMARY),
                c.desired_slot == Some(SLOT_LAUNCHER),
                c.intent,
            )
        },
    )
}

#[test]
fn a_rifleman_does_not_fire_small_arms_at_a_tank_at_50_m() {
    let (mut w, ids) = world(
        AgentRole::Rifleman,
        &[(at(50.0, 0.0), LocomotionDomain::Tracked)],
    );
    // A wall beside the bot to hide behind.
    w.arena.add_obstacle(
        ObstacleId(1),
        Aabb::new(Vec3::new(3.0, 2.0, 0.0), Vec3::new(4.0, 6.0, 3.0)),
        true,
        true,
    );
    let mut shots = 0;
    let mut launcher = 0;
    let mut cover = 0;
    let mut watched = 0;
    for _ in 0..180 {
        let (fired, l, intent) = act(&w.step());
        shots += u32::from(fired);
        launcher += u32::from(l);
        cover += u32::from(intent == HighLevelIntent::TakeCover);
        // Behind the wall the tank may drop out of sight and memory; while it is known it is watched, unarmed.
        if let Some(c) = w.manager.target_choice(BOT) {
            assert_eq!(c.target, ids[0], "the tank is watched");
            assert_eq!(c.class, TargetClass::HeavyArmour);
            assert_eq!(c.arm, None, "no weapon of use");
            watched += 1;
        }
    }
    assert!(watched > 0, "the tank was seen");
    assert_eq!(shots, 0, "a rifleman spent {shots} shots on a tank");
    assert_eq!(launcher, 0, "a rifleman has no launcher");
    assert!(cover > 0, "the rifleman takes cover from the tank");
}

#[test]
fn a_rifleman_fights_infantry_rather_than_a_tank_he_cannot_hurt() {
    // The tank is nearer (and so the bigger threat to the perception); the soldier is the target.
    let (mut w, ids) = world(
        AgentRole::Rifleman,
        &[
            (at(35.0, 0.0), LocomotionDomain::Tracked),
            (at(45.0, 4.0), LocomotionDomain::Foot),
        ],
    );
    let mut shots = 0;
    for _ in 0..150 {
        shots += u32::from(act(&w.step()).0);
    }
    let choice = choice_of(&w, "a target");
    assert_eq!(choice.target, ids[1], "the soldier, not the tank");
    assert_eq!(choice.arm, Some(Arm::Primary));
    assert!(shots > 0, "the soldier is shot at");
}

#[test]
fn an_engineer_engages_a_tank_at_50_m_with_his_launcher() {
    let (mut w, ids) = world(
        AgentRole::Engineer,
        &[(at(50.0, 0.0), LocomotionDomain::Tracked)],
    );
    let mut rockets = 0;
    let mut first_ask = None;
    let mut bare_shots = 0;
    for t in 1..=180u32 {
        let (fired, l, _) = act(&w.step());
        if l && first_ask.is_none() {
            first_ask = Some(t);
        }
        match (fired, l) {
            (true, true) => rockets += 1,
            (true, false) => bare_shots += 1,
            _ => {}
        }
    }
    let choice = choice_of(&w, "the tank is known");
    assert_eq!(choice.target, ids[0]);
    assert_eq!(choice.class, TargetClass::HeavyArmour);
    assert_eq!(choice.arm, Some(Arm::Launcher));
    assert!(first_ask.is_some(), "the launcher is asked for");
    assert!(
        (1..=2).contains(&rockets),
        "rockets fired in 6 s: {rockets} (one, then the reload)"
    );
    assert_eq!(bare_shots, 0, "no SMG fire at the tank");
}

#[test]
fn an_engineer_without_rockets_holds_fire_on_a_tank() {
    let (mut w, _) = world(
        AgentRole::Engineer,
        &[(at(50.0, 0.0), LocomotionDomain::Tracked)],
    );
    w.manager.set_launcher_rounds(0, Some(0));
    let mut shots = 0;
    for _ in 0..150 {
        shots += u32::from(act(&w.step()).0);
    }
    assert_eq!(w.manager.target_choice(BOT).and_then(|c| c.arm), None);
    assert_eq!(shots, 0);
}

#[test]
fn riflemen_and_engineers_shoot_infantry_with_their_primary() {
    for role in [AgentRole::Rifleman, AgentRole::Engineer] {
        let (mut w, ids) = world(role, &[(at(30.0, 0.0), LocomotionDomain::Foot)]);
        let mut shots = 0;
        let mut launcher = 0;
        for _ in 0..120 {
            let (fired, l, _) = act(&w.step());
            shots += u32::from(fired);
            launcher += u32::from(l);
        }
        let choice = choice_of(&w, "a target");
        assert_eq!(choice.target, ids[0]);
        assert_eq!(choice.class, TargetClass::Infantry);
        assert_eq!(choice.arm, Some(Arm::Primary), "{role:?}");
        assert!(shots > 0, "{role:?} shoots the soldier");
        assert_eq!(launcher, 0, "{role:?} keeps his launcher for armour");
    }
}

#[test]
fn a_tank_crewman_who_gets_out_is_a_rifle_target_on_the_next_tick() {
    let (mut w, ids) = world(
        AgentRole::Rifleman,
        &[(at(40.0, 0.0), LocomotionDomain::Tracked)],
    );
    for _ in 0..90 {
        assert!(!act(&w.step()).0, "no fire at the tank");
    }
    assert_eq!(w.manager.target_choice(BOT).map(|c| c.arm), Some(None));
    // The crewman gets out where the tank stands: the next update says Foot.
    w.arena.set_domain(ids[0], LocomotionDomain::Foot);
    w.step();
    let choice = choice_of(&w, "still known");
    assert_eq!(choice.target, ids[0]);
    assert_eq!(
        choice.class,
        TargetClass::Infantry,
        "1 tick after getting out he is still armour"
    );
    assert_eq!(choice.arm, Some(Arm::Primary), "1 tick after getting out");
    let mut first = None;
    for t in 2..=60u32 {
        if act(&w.step()).0 && first.is_none() {
            first = Some(t);
        }
    }
    assert!(first.is_some(), "the crewman on foot is shot at");
}

#[test]
fn an_exposed_gunner_is_infantry_to_a_rifle() {
    // A soldier in a tank's open seat: the host marks the seat unshielded.
    let (mut w, ids) = world(
        AgentRole::Rifleman,
        &[(at(40.0, 0.0), LocomotionDomain::Tracked)],
    );
    w.manager
        .set_seat_class(ids[0], Some(TargetClass::Infantry));
    let mut shots = 0;
    for _ in 0..120 {
        shots += u32::from(act(&w.step()).0);
    }
    assert_eq!(
        w.manager.target_choice(BOT).map(|c| (c.class, c.arm)),
        Some((TargetClass::Infantry, Some(Arm::Primary)))
    );
    assert!(shots > 0, "the exposed gunner is shot at");
}
