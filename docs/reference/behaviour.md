---
title: Bot behaviour
type: reference
audience: developer
status: current
owner: ai
last-reviewed: 2026-12-12
---
# Bot behaviour

This document says how Nemesis bots must behave: the rules every behaviour obeys, what each layer does today, and
what each layer is planned to do. [AI layers](../explanation/ai-layers.md) describes how the code is organised;
[the protocol](protocol.md) describes what a host sends and receives. This document is the behaviour contract
that sits between them. The rules in section 1 are decisions [0004](../decisions/0004-bots-never-omniscient-never-perfect.md)
and [0005](../decisions/0005-squad-command-authority.md).

Nemesis is engine- and game-independent ([design principles](../explanation/design-principles.md)), so everything
here is written in terms of observations, events and commands. A host decides what those map to in its game. The
battlefield-opfor host's game-specific rules (eras, modes, user rulings) are in its own document,
`docs/engine/bots.md`.

Each section marks its parts **built** (in `main`, tested) or **planned** (specified, not yet built).

---

## 1. Behaviour rules

These rules hold for every layer, every difficulty and every game mode. A change that breaks one is a bug.

1. **Never omniscient.** A bot knows only what a human in its seat could know:
   - what it has seen, heard, or been told;
   - what the game shows every player (objective ownership, scores, the host's spot and minimap rules for that mode).

   It never reads true positions of unseen enemies, never sees through walls or opaque cover, and never knows the
   map-wide picture beyond those channels. This applies to commanders too.
2. **Never perfect.** Reaction time, aim and tactical judgement vary per bot and per difficulty, and are always
   bounded by human-like limits: no instant reactions, no frame-perfect tracking, no perfect recoil control, no
   flawless decisions. Higher difficulty moves a bot along that range; it never removes the limits.
3. **Honest difficulty.** Difficulty only changes reaction time, aim skill and tactical skill. It never grants extra
   information, health, damage or spawns.
4. **Deterministic.** The same inputs and seed give the same behaviour, so every match can be replayed and every
   behaviour can be tested in `nemesis-sim`.
5. **Human-first.** Bots exist to make offline play feel like playing with and against people. When a choice is
   between "optimal" and "plausible for a human player", choose plausible.

An honesty audit (planned, §10) turns rules 1–3 into a test that fails when any bot input is not observable to a
human in that seat.

---

## 2. Layers at a glance

| Layer | Owns | Section |
|---|---|---|
| Perception | what an agent sees and hears, and how sure it is | §3 |
| Knowledge sharing | how information moves between agents and up the chain | §4 |
| Individual combat | targeting, aim, firing, suppression | §5 |
| Movement | routes, cover, stance, combat movement | §6 |
| Squad | roles, fire and manoeuvre, requests | §7 |
| Commander | the team plan, force allocation, pacing | §8 |
| Personality | per-bot traits shaping every layer above | §9 |
| Difficulty and modes | parameter bands per difficulty and per game mode | §10 |
| Learning | what bots remember within and across sessions | §11 |
| Vehicles | seats, boarding, driving, guns, rides | §12 |

---

## 3. Perception

### 3.1 Sight — built
- Line of sight, field of view and range gate every observation. Rays pass only through see-through material;
  opaque cover blocks them.
- Seeing is not instant. Each observer–target pair fills a **detection meter** (the contact's **awareness**,
  0.0 -> 1.0; ROADMAP 11.3, round BOT-17-18). The fill time grows with distance and with the angle off the centre of
  view (a narrow central cone sees fastest), and shrinks with the target's exposure. A crouched or prone target fills
  it slower (rate x0.8 / x0.6, in the open too); a moving, sprinting or firing one faster (x1.25 / x1.5, x2). No cue
  makes it faster than the reaction to a fully exposed target in the central cone, about 0.1 s.
- A target whose meter passes 0.35 is **noticed**: a contact below full awareness the agent may turn to, never one
  it fires at or calls out.
- **Concealment.** A per-level concealment grid (ground cover height and density, foliage volumes) slows the meter:
  the target's stance against the grass height where it stands, and grass on the last 8 m of the sight line. It
  only applies within the human's grass draw distance (the host provides it), so hiding works the same in both
  directions.
- **Cues that cut concealment:** movement, sprinting, firing, a team spot marker on the target, and the target
  having just hit the observer.
- A contact unseen for about 1 s is **lost**: the meter drains over that second and the remembered contact's
  awareness keeps falling every tick until it is forgotten. The last-known position drives looking, searching and
  flanking only.
- **Engagement gate (ROADMAP 11.3 / 11.4).** Direct fire needs live sight and awareness 1.0
  (`ContactRecord::engageable`), on foot, in seats and in aircraft. Remembered, heard, hit-by and called-out contacts
  are never fired at; a squad's suppress order moves the agent to its firing spot but does not fire blind at the
  area (before round BOT-17-18: 3 s of fire at a lost contact's last-known place, and fire at a suppress order's
  area).
- **Seated sight (round BOT-45).** A seated agent looks from its seat: the host's measurement of the seat's gun or
  camera when it has one (`SeatEye`, `TacticalAgentManager::set_seat_eye`), else 1.8 m over its position (a seat is
  not a stance). Its view cone turns with the gun, not with the aim it wishes: a turret still traversing has not
  looked yet. The level's sight data holds the vehicle's own hull, the gun nest it sits in and what it has crushed,
  so a seated eye often starts inside solid (MP_005: every in-view pair from one parked tank was blocked at 0 m, at
  any eye height up to 3.5 m). The ray starts where it first leaves that solid, within 4 m
  (`DetectionConfig::hull_clear_m`); a ray to a seated target or a vehicle ends where it enters that hull. Solid
  that begins after open space still blocks: no seeing through walls. Soldiers on foot get no clearance.
- **Planned:** camouflage and lighting (uniform contrast against the background, shadow and light level, motion,
  weaker peripheral vision).

### 3.2 Hearing — partly built
- **Built:** a hearing range per agent. A heard contact's awareness is capped at 0.75 (`HEAR_AWARENESS_CAP`) and its
  place carries an error of 15% of the distance (at most 25 m, never zero): enough to turn and investigate, never to
  shoot. Being hit by an unseen attacker is treated the same (a damage direction, 20% error). Deterministic per
  observer, source and tick.
- **Planned:** sounds become fuzzy cues. Footsteps (by stance and speed), gunfire (suppressed or not), explosions
  and vehicles give a bearing and a rough range with error, not a position. The agent investigates (approaches,
  checks corners) and then forgets. Where the host's game shows every player a cue (for example, a minimap marker for
  unsuppressed fire), bots get the same cue under the same rule, and not where the mode hides it.

### 3.3 Belief and probability maps — partly built
- **Built:** each agent holds a belief state of contacts with confidence that decays over time.
- **Planned:** when a contact is lost, the team keeps an **occupancy map** (after Damián Isla's technique): the
  last-known point is spread over walkable space each tick at the target's plausible speed, cells a friendly agent can
  see are cleared, and searches go to the likeliest cells that can be checked. Sounds and callouts re-seed it. The
  target's true position is never used.

---

## 4. Knowledge sharing

- **Built:** a unit's situation picture is fused only from its members' reports; orders and reports travel through
  the command graph with tick-stamped delivery. A teammate's report reaches an agent at awareness 0.60 at most
  (`CALLOUT_AWARENESS_CAP`): orient and flank, never blind-fire.
- **Planned (no hive mind):** information reaches squadmates only through a **callout**, with a short delay, to
  agents in earshot or on the squad radio. Reports to the commander take longer. Knowledge decays. Callouts are also
  what the host plays as voice lines, so what the player hears is what the bots learn.

---

## 5. Individual combat

- **Built:** target selection by threat; an aimer with spread and settle time that grow with concealment; first-shot
  handling. No fire at lost, heard or reported contacts (§3.1 engagement gate).
- **Built — fire discipline (round BOT-40):**
  - the aim line runs from the shooter's eye (1.6 / 1.0 / 0.35 m standing / crouched / prone) to the target's body
    (1.2 / 0.8 / 0.25 m by the target's posture while it is seen), not from feet to feet;
  - past 12 m the bot raises its sights (the `ZOOM` action) and fires only after 0.3 s with them raised; closer in it
    fires from the hip;
  - lead uses real bullet speeds (320 to 480 m/s by tier, not 115 to 200), so moving targets are not over-led;
  - when the host reports the game's weapon state (`set_weapon_reading`: rounds in the magazine, reserve, capacity,
    magazine count, unlimited), the game's magazine replaces the bot's own count: an empty magazine is reloaded, a dry
    weapon holds fire, a magazine under 40 % is topped up after 2 s with no enemy in sight, and the ammunition ratio
    reaches the bot's requests;
  - with limited ammunition the bot does not fire past 75 m; with unlimited ammunition (or no report) the old range
    rules hold;
  - tests: `nemesis-sim` phase18.
  - a reading the host stops giving (a seat without a gun of its own) is dropped and the bot's own count takes
    over again, loaded (round BOT-45b; §12).
- **Built — human-like aim (round BOT-20; ROADMAP 11.5; `motor.rs` `Aimer`, `AimTraits`).** Every number is
  Nemesis tuning, not DICE data:
  - **per bot, per difficulty.** Each bot draws its traits from its seed inside its skill's band (about +-20-25 %):
    reaction, flick error, settle time, tracking lag, recoil compensation, lead error and sway. `AimTraits::clamped`
    holds every trait to the human caps whatever the skill, match form or momentum, so adaptive difficulty moves a
    bot only inside them: reaction at least 6 ticks (200 ms), settle at least 0.18 s, tracking lag at least 0.08 s,
    flick error at least 6 % of the turn, recoil compensation at most 85 %, lead error at least 10 %, sway at least
    0.014 rad, turn rate at most 6.5 rad/s in yaw and in pitch;
  - **reaction, tied to awareness (§3.1).** The aim does not move until the reaction after the contact is first
    noticed (+-2 ticks per acquisition); the first shot waits the reaction again after the contact becomes
    engageable (awareness 1.0), plus the concealment settle. A contact out of engagement for more than 15 ticks
    needs a new reaction;
  - **flick and settle.** The first turn misses by a share of its angle (overshooting about two times in three) and
    the error decays exponentially; the sway is a slow random walk (0.35 s), never zero, wider under suppression and
    concealment;
  - **tracking lag.** The aim follows the target's angle with a first-order lag, so error grows with the target's
    angular speed; the lead uses a per-acquisition lead factor with error;
  - **recoil.** The tracker's kick per round (0.012 rad until a host reads the weapon's own) is taken out only by the
    bot's compensation share; the rest climbs the aim and recovers over 0.3 s. Bursts by range: 6 rounds within
    15 m, 4 within 40 m, 2 beyond;
  - **flinch.** Being hit throws the aim 0.036-0.06 rad and it settles as after a flick;
  - **first-shot fairness.** An engagement's opening shots sway 1.8 times wider, fading over 0.5 s, so first shots
    tend to miss (this applies between bots too);
  - body-first aim (round BOT-40); headshots by skill are not built;
  - tests: `motor.rs` unit tests (traits and caps over every skill and form, reaction from full awareness, flick
    settles but never to zero, lag on a strafing target, the turn cap every tick, recoil, opening shots, flinch) and
    `nemesis-sim` phase23.
- **Built — target choice by vehicle domain (round BOT-TARGET-DOMAIN; `target_domain.rs`).** A soldier on foot
  fights what his kit can hurt, as BFBC2's own AI does (the user's ruling, 2026-12-12):
  - each kit's weapons carry DICE's AI strengths against four classes, infantry, light armour, heavy armour and
    aircraft (BFBC2's `WeaponData.Strengths`, `AI/Weapons`): assault rifle 3 / 1.5 / 0.1 / 0.1, SMG 5 / 2 / 0.1 /
    0.1, LMG 6 / 3 / 0.1 / 0.1, sniper rifle 10 / 0.1 / 0 / 0.1, anti-tank launcher 2 / 8 / 5 / 4 (from 8 m). Below
    1.5 a weapon is of no use against that class (ours);
  - a target's class comes from its domain while it is seen, and is remembered while it is not (never omniscient):
    `Foot` infantry, `Wheeled` / `Naval` / `Amphibious` light armour, `Tracked` heavy armour, air domains aircraft.
    The host may say what a seated soldier is (`set_seat_class`): its vehicle's class, or infantry in an open seat (a
    gunner on an exposed mount, DICE's unshielded entry). A seated `Foot` entity with no class from the host counts
    as light armour;
  - among the contacts the kit can hurt, the target is the perception's threat score times a weight that grows with
    the weapon's strength and the target's danger (ours, after DICE's `TargetStrengthFactor` and
    `TargetDangerFactor`); among infantry the perception's order is unchanged;
  - the weapon is the stronger useful one: an engineer (`Engineer`, `AntiArmor`) asks for his launcher
    (`desired_slot` `SLOT_LAUNCHER` = 5) against armour, fires it 0.9 s after asking and then every 4 s (ours), and
    holds fire when the host reports it empty (`set_launcher_rounds`);
  - armour he cannot hurt, in sight within 120 m, is watched (still the intent's target, still spotted) but never
    shot at: cover from it scores 0.45 more, and he neither engages nor investigates it; a target he can hurt in
    sight is fought instead;
  - `target_choice` reports each agent's target, class and weapon;
  - tests: `target_domain.rs` unit tests and `nemesis-sim` phase26 (a rifleman holds small-arms fire on a tank at
    50 m and takes cover; an engineer fires his launcher at it; both shoot infantry with their primary; a crewman who
    gets out is a rifle target on the next tick; an exposed gunner is infantry).
- **Built — the rest of the weapon-against-target rules (round BOT-TARGET-DOMAIN-2; `target_domain.rs`,
  `mines.rs`).**
  - The Assault kit (`Rifleman`) carries the 40 mm grenade launcher in the same slot (DICE `DE33A1A1`: 2 / 4 / 1 /
    0.15, 12 - 75 m): asked for and fired at light armour in its range (4 beats the rifle's 1.5), never at a tank (1).
  - The host may hand each agent's own kit data (`set_kit_arms`: each slot's `SoldierWeaponData.AIData`); without
    it the role's kit stands in.
  - A seated agent on the ground or the water with its seat's guns from the host (`set_seat_arms`: each gun's
    `WeaponComponentData.AIData`, the strongest per trigger) picks its target and gun as a soldier on foot does: the
    gun of use fires on its own trigger (`EiaFire` = `FIRE_PRIMARY`, `EiaAltFire` = `FIRE_SECONDARY`): a tank's
    coaxial gun (10 against infantry) at soldiers, its main gun (10 against armour) at a tank; a gun of no use (a
    Humvee's HMG, 1 against a tank) holds fire. Aircraft keep their pilots' rules. Without seat arms, as before.
  - An engineer with AT mines (`set_mine_rounds`) lays them where his team saw enemy ground vehicles drive at DICE's
    `MinSpeedForMineActivation` (5 m/s) or faster: two sightings of a 6 m cell make a route (ours); with nothing in
    sight, no support task or objective, he walks to the most used route within 80 m (ours), not within DICE's
    8 m blast radius of a spot his team mined, crouches 2 m short of it (DICE's 5 m/s throw), asks for the mines
    (`desired_slot` `SLOT_AT_MINE` = 6) and throws a stack of three across the track (ours) after DICE's 0.5 s draw,
    at most DICE's `MaxCount` 6 down. DICE's own AI lays no mines (the mine's AIData is all zero), so the where is
    ours and the what is DICE's.
  - tests: `target_domain.rs` and `mines.rs` unit tests and `nemesis-sim` phase27.
- **Planned — attack tokens.** Only a few agents fully commit to shooting one target at a time; the rest
  reposition, suppress or flank; a missed first shot gives away the shooter's direction. Acceptance: a human's
  time-to-death stays within the range seen in human-versus-human play.
- **Planned — use of destruction:** fire through penetrable cover by material, remove cover hiding a known enemy,
  bring down structures holding an objective, breach walls to open routes, leave structures about to collapse. The
  host supplies destruction state.

---

## 6. Movement

- **Built:** navigation through the host's `NavWorld` (polygon A* with deterministic tie-breaks, string pulling);
  steering with separation; cover-slot deconfliction; vantage points and perches; stuck-escape memory; legs that use
  the host's movement commands (including jumps and seats).
- **Built (BOT-44) — dynamic cover:** `TakeCover` queries the host's `NavWorld::cover` (baked points, which leave out
  cover whose destructible part has changed state) and, with no baked point within 12 m, samples navmesh border
  edges with ray and sight tests. A spot is scored by distance, exposure, height, destructibility and objective
  pressure, with a per-agent cover bias; spots are reserved per agent, so no two bots stack. A held spot is checked
  again every 15 ticks and at once when the world changes; destroyed or exposed cover is dropped. In cover: crouch
  behind half cover, stand to peek, step out past full cover to fire, no peeking while reloading or hurt, and a
  medic heals there. Leaves on recovery, quiet, pressure or a hold limit.
- **Built (BOT-44) — area costs and stuck ladder (ROADMAP 11.1 / 11.2):** fences 4x, steep slopes 3x, water 10x
  (foot); paths across a fence carry `breach_required`; timed `block_area` / `unblock_area`. A stuck agent at a
  breach swings melee (`ActionFlags::MELEE`), then side-steps and jumps, then blocks the area ahead and replans.
- **Built — moving like a player (round BOT-22; `moves.rs` `MoveStyle`; Nemesis tuning, not DICE data):**
  - **strafing in fights.** On foot with a visible threat within 45 m (`EngageThreat`, not in cover, not at a perch
    or an objective use), the bot alternates strafe legs and stops of 0.5-1.6 s; its share of strafing (0.4-0.8) is
    its own. It changes side seven times in ten, steps only onto walkable ground (`NavWorld::is_traversable` 1.5 m
    aside), and beyond 15 m a strafe leg also closes in along its route;
  - **backing off when hurt.** Below 35 % health with a threat in sight and no cover taken, it backs away, stepping
    aside;
  - **stance.** Standing still, it crouches when shooting at 20 m or more or under suppression of 0.45 or more; prone
    under 0.75 only where the host's game has a prone stance (`MoveTuning::allow_prone`; BFBC2, BFBC1 and BF1943 do
    not). A posture it chose itself is held at least 0.6 s; the cover state machine (BOT-44) and holds still set it
    at once;
  - **sprinting.** To a cover spot 5 m or more away, and on a walk of 15 m or more with nothing in sight; never below
    30 % health, reloading, firing or aiming down the sights;
  - **no robotic snapping.** The move direction turns at most 9 rad/s on foot (a stick, not a snap); stuck escapes,
    jumps, climbs and objective use keep their exact direction;
  - **cover** is BOT-44's (above), now with the sprint to the spot;
  - tests: `moves.rs` unit tests and `nemesis-sim` phase23 (strafes both ways and stops to shoot, no move or aim snap,
    a far fight crouches without bobbing, a long walk is sprinted and a contact ends it, replays).
- **Planned:** route variety (per-bot cost noise, flank lanes, learned danger) beyond the overlay's jitter.

---

## 7. Squad

- **Built:** fix-and-flank and role allocation; cover-slot deconfliction; game squads mirrored from the host. Only a
  squad's own leader can order it; a human leader's order overrides the team plan; a bot leader hands the lead to a
  human who joins (host switch). Each team has a request board (medic, ammo, repair, ride).
- **Built — communications (BOT-11):** a bot's spot (an enemy it sees that its team has not spotted, at most one
  every 3 s per bot, none on Hardcore), its new requests and its claims of requests ("let me heal") are events the
  host takes (`take_comms_events`). Spots the game shows a team (a human's, auto-spot) come back through
  `observe_spot` and count like the team's own. The host shows these the game's way or not at all (the display
  choice, BOT-14); the bots act the same either way: a sim run with bot leaders' orders shown and one without give
  identical state hashes.
- **Planned — fire and manoeuvre:**
  - a base of fire suppresses positions its members can see (no blind fire at remembered or reported places:
    §3.1 engagement gate; area ordnance and grenades may use them);
  - a manoeuvre element bounds between cover;
  - an overwatch covers whoever is moving;
  - timing is coordinated through callouts;
  - suppression pins targets.

---

## 8. Commander

The commander is a simulated team-level planner: not a bot, not a player character. It obeys rule 1: its picture
comes only from its team's reports, plus what the game shows everyone (objective ownership, and the mode state:
tickets, time left, objective charges, flag counts).

### 8.1 Built
- One theatre commander per team, above platoons (optional) and squads. It replans about once a second (game
  squads every third of a second, with the squads' 20 s order hysteresis). An objective owner report that does not
  change the owner is ignored, so hosts that re-send every owner each step do not break the hysteresis (round
  BOT-41; `nemesis-sim` phase13).
- **Commitment (round BOT-42).** Past the hysteresis, a squad still on its way to its order's objective (its live
  members' mean position more than 30 m from it) keeps the order unless the new objective scores at least 25 %
  higher, its own objective is gone (taken, lost, destroyed, or no longer a live objective in the plan), the new
  order is urgent, or 120 s have passed since the order (a squad that cannot get there). An arrived squad is
  re-tasked after the hysteresis as before. The commander's nearest-unit allocation used to trade two squads'
  flags every 20 s while they walked (MP_005); `GameSquadConfig::commit_margin` / `arrive_radius_m` /
  `commit_max_s`, `PlanContext`; `nemesis-sim` phase13
  `a_squad_on_its_way_keeps_its_flag_when_the_other_is_only_slightly_better`.
- **Urgent-defence hold (round BOT-16).** An urgent defend order (a reserve committed to a threatened own
  objective) is held for 45 s after the last tick the commander still asked for it urgently: while the threat
  flickers on and off, the squad is not re-tasked by the ordinary hysteresis. A new urgent order still replaces it
  at once. One MP_005 squad flipped between defending flag 1 and attacking flag 5 every 21-38 s;
  `GameSquadConfig::urgent_hold_s`, `GameSquad::urgent_seen_s`;
  `an_urgent_defence_is_held_while_the_threat_flickers`. Live on MP_005 a squad that had arrived on a plain
  (non-urgent) defence still went back to its attack after the 20 s hysteresis, so every defence now starts the
  same 45 s hold; a change of the flag's owner or an urgent order still replaces it at once
  (`a_plain_defence_is_held_for_the_hold_time`).
- It scores every objective from:
  - strategic value;
  - ownership (threatened friendly objectives score highest, then neutral, then enemy-held; safe friendly objectives
    barely count);
  - contested state;
  - threat around it, from the team's reported contacts;
  - the opponent model's learned enemy pressure;
  - with a mode state: destroyed objectives leave the list, an armed charge puts its objective first, and the
    posture reweights held and enemy objectives (below).
- **Force-ratio allocation** (round BOT-35). The commander estimates the enemy at each objective only from the
  contacts its units reported (within 50 m, weighted by confidence; held objectives add half the learned pressure).
  Each objective needs friendly strength: 1.2 per enemy to defend a threatened held objective, 1.5 per enemy to take
  one (an enemy-held objective with no reports is assumed to hold two), and at least three soldiers. Units count by
  their reported members (the dead count nothing, the wounded count partly). Going down the ranked list, the nearest
  free unit goes to each objective until its need is met; an assault the free units cannot bring at least half its
  need to is skipped. Units left over reinforce the objective covered least. Ties break by distance, then unit order.
  Game squads use the same planner, so the team has one plan.
- **Commander reserve** without platoons. With at least three units and a held objective to rally at (the one with
  the fewest reported enemies), a quarter of the units (a third when guarded, below) wait there. The reserve is
  committed at once (skipping the order hysteresis) to the threatened held objective with the largest shortfall,
  or, when a unit reports heavy contact (three or more contacts), to the objective nearest those contacts.
- **Regroup.** A unit below 40 % of its full strength falls back to the nearest held objective (or holds where it is)
  with low priority, low risk and return-fire-only rules, and rejoins the allocation once it is back to strength.
- **Mode state input** (optional). Without it the posture is Normal. With it:
  - **Cautious** (own tickets at most a quarter of the start, or at most 0.6 of the enemy's): attacks need 2 per
    enemy and the whole need up front, strongly defended objectives rank lower, left-over units join the reserve,
    and risk drops by 0.15.
  - **Hold lead** (tickets at least 1.5 times the enemy's, two more flags, or ahead with under a minute left): every
    held objective keeps a two-soldier garrison, assaults need their whole need, strongly defended objectives rank
    lower, left-over units join the reserve, and risk drops by 0.1.
  - **All in** (the last objective, or under a minute left while behind): no reserve and no regroup; every unit goes
    to the top objective with priority 1, risk 0.85, at once.
- **Situational orders.** Priority grows with the objective's score (0.6 to 0.9), plus 0.1 for a threatened or armed
  objective and 0.1 for a committed reserve. Acceptable risk starts at 0.45, rises up to 0.15 with spare strength
  and falls up to 0.15 when undermanned, rises 0.1 to hold a threatened objective and 0.2 to defend an armed charge,
  and follows the posture. Reserves wait at priority 0.4 and risk 0.25. Squads carry the risk and rules of
  engagement into their fire-and-flank orders.
- **Covering a planted charge** (round BOT-RUSH-2). A unit sent to an enemy objective with a charge armed on it holds
  `guard_armed_m` (18 m) short of it on its own side instead of assaulting it, so the attackers cover the charge
  until it goes off and the defenders must come to it to defuse it; when it is destroyed it leaves the plan and the
  next stage's objectives take its place.
- The platoon layer (main effort, supporting effort, a reserve committed when a squad reports heavy contact) still
  exists for hosts that create platoons.
- Tests: `nemesis-sim` phase16 (uneven pressure, the reserve, regroup, tickets, charges, a hidden enemy that never
  reaches the plan, identical replays); phase20 (round BOT-RUSH-2: a whole Rush stage against a scripted host that
  applies the game's use test: arm, cover the charge, advance, arm the next stage; a defuse; the defenders'
  garrisons and surge; a recorded state hash, `phase20_rush_stage`).

### 8.2 Known limits
- The enemy estimate counts reported contacts only; it has no notion of what the team cannot see (an unscouted
  objective is assumed lightly held), and no vehicle or kit weighting.
- Units are whole squads; the commander does not split or merge squads, and it does not plan per vehicle.
- The mode profiles (§10) are fixed tables per mode family and phase; they are not tuned from live play yet.
- The plan has no tempo: it reacts each replan, with no waves, surges or lulls (BOT-32).
- Order delivery is nearly instant (a few ticks); realistic delays are planned with §4.

### 8.3 Planned
- **Pacing director (BOT-32):** the commander shapes only its own team's tempo: regroup and push in waves, surge when
  the mode's state calls for it, and quiet lulls. It builds on the reserve, regroup and posture above. It never spawns
  enemies behind a player and never uses information its team does not have.

---

## 9. Personality — planned

Each bot gets traits seeded from its identity (deterministic for replays) and drawn from distributions set by
difficulty: aggression, patience, accuracy, reaction, risk tolerance, preferred kit and weapon, squad cohesion.
Traits weight every other layer, so a match holds rushers, careful flankers, medics who revive, and snipers who hold
a position.

An optional later step learns trait settings from the human's own play (routes, ranges, aggression, kit use), as
parameters for these systems, not as neural networks.

---

## 10. Difficulty, modes and the honesty audit

- **Planned: difficulty presets** set the trait and skill distributions of §5 and §9. An optional adaptive mode moves
  them within a band from the human's performance, never past rule 2's limits, and logs every adjustment.
- **Built (round BOT-MODES, BOT-34): mode profiles** (`mode_profile.rs`). The host names the mode in its mode state
  (`"era/key"`, for example `bc2/rush`); Nemesis maps the key to a family (Conquest, Rush including Gold Rush, Squad
  Rush, Squad Deathmatch including team deathmatch, Air Superiority, co-op, unknown), the team to a side (attacker,
  defender, even) and the match state to a phase:
  - **Normal**; **Pressed** (Rush attackers with at most 35 % of their tickets; a ticket mode at most 0.6 of the
    enemy's tickets or a quarter of its own start; a kill mode 10 or more kills behind); **Leading** (1.5 times the
    enemy's tickets, or 10 or more kills ahead); **Desperate** (the last objective of an attack-defend mode, or in a
    kill mode another team within 8 kills of the target and ahead).
  - Each profile gives the commander's settings (§8) and an agent band: a cover bias, an investigate scale, an
    order-compliance bias and a leash scale.
  - Conquest: back-capping a quiet enemy flag gets a small bonus (0.2).
  - Rush attackers: an assault needs three quarters of its strength up front, and squads regroup sooner (at half
    strength); pressed, they wait for more (2.2 per enemy) and take more cover; desperate, they take less cover and
    follow orders more closely.
  - Rush defenders: 1.5 per enemy to hold, at least two squads on a threatened M-COM, a two-soldier garrison on every
    M-COM in play even before anyone threatens it (`held_garrison`, round BOT-RUSH-2), a third of the units in
    reserve, more cover, a shorter leash. The reserve surges to an M-COM with a planted charge.
  - Squad modes (Squad Rush, Squad Deathmatch): no reserve, a short leash, more cover. Squad Deathmatch hunts
    (below). Air Superiority: no reserve.
  - The family without a mode state, and an unknown key, give the neutral profile (the §8 defaults).
- **Built: hunting** (`hunt.rs`), for modes with no objectives (Squad Deathmatch). Each squad goes to the cheapest
  cluster of enemies its team reported (distance plus 40 m per enemy, within 300 m; half that when leading, 1.6 times
  when desperate); with none, to the search point not swept for the longest, less the walk and the points other
  squads already took. The host gives the search points (from the level's team bases); a squad that passes a point
  sweeps it. Squads never read where an unreported enemy is.
- **Built: objective use** (`objective_use.rs`), the press-and-hold of a Rush M-COM. The host gives the M-COMs as use
  points (zone, position, the team that may use it, arm or defuse, hold time, and since round BOT-RUSH-2 the
  interaction's own use radius, use angle and forward axis when it can read them). One bot per point claims it: a bot
  of the using team on foot, with no enemy within 15 m, that is within 30 m of the point or whose objective is (and at
  most 90 m away); the nearest point first. A claim lapses when the bot stops asking for it, and after 45 s without
  success the bot is barred from that point for 30 s, so a teammate tries instead.
  - Without the interaction's values it walks to the point, stops within 1.3 m, faces it and holds interact.
  - With them it meets the game's own use test (BFBC2: within the use radius of the point, its flat facing within
    the use angle of the direction to the point one radius ahead on the interaction's forward axis): it stands half a
    radius behind the point on that axis (closer when the point lies above or below it), 0.35 m inside the radius,
    and faces along the axis.
  - It looks at the objective's middle (0.8 m up) while it holds; only the flat facing counts for the test. It holds
    for the hold time plus 0.5 s; when the point has not changed by then it lets go for 0.3 s and holds again (the
    game's hold restarts when the input is let go, and a press-only use needs a new press).
- **Built: information rules.** A mode state with `hardcore` set turns spot markers off: bots neither send nor read
  spots. The host sets it only when it reads the server's Hardcore setting (battlefield-opfor cannot read it yet).
- **Planned: honesty audit.** A test harness checks that every input reaching an agent is observable to a human in that seat
  under the current mode's rules, and fails on any hidden-information use.

---

## 11. Learning

- **Built:**
  - Tactical memory: kill zones, safe passages, human route heat, stuck escapes and perches per area. The host can
    save and reload it across matches.
  - A squad-tactic learner that keeps what works.
  - The commander's opponent model of where the enemy keeps pressing.
- **Planned:** learning on every map, with per-map success by route, adapting to a human's habits (for example,
  counter-sniping or flanking a repeated sniping spot) from what the bots themselves experienced. The storage can be
  reset by the player.

---

## 12. Vehicles

- **Built:** seat path (board natively first, choose a seat, respect per-seat AI restrictions); seat takeover by a
  human is a host option; stationary guns are claimed, manned and left; rides (a bot far from its objective requests
  one, a friendly driver answers).
- **Built (round BOT-16):** a seated agent with nothing to fight sweeps a level view at 0.5 rad/s
  (`Aimer::sweep`), as a player in a turret scans; it sees only what passes through its view cone. On MP_005 a
  seated bot saw a target in 2% of its samples against 15% on foot, because it stared where it last looked. The
  host turns the agent's aim into the seat's turret rotors (battlefield-opfor `turret.rs`).
- **Built (round BOT-45):** seated sight (3.1): the seat's eye and gun facing from the host, the ray leaving the
  hull. A seated agent aims from its seat eye (the gun's pivot): aimed from the hull's feet, a tank's gun 3 m up laid
  its shells over infantry at 15 m (MP_005 live: aim pitch +0.09 where the gun needed about -0.09). A seated crew
  that stops to fight is not stuck: BOT-38's stall rule (out after 15 s without 5 m of progress) restarts while the
  agent has a visible threat (MP_005 live: crews boarded, stopped to shoot and were all out 15 s later). Before it, BOT-16's MP_005 runs had 0 kills from vehicle seats and seated bots saw a target in 0-2% of
  samples.
- **Built (round BOT-45b):**
  - **Seated fire.** A bot in a seat without a gun of its own fires by the tracker's own model: the host gives no
    weapon reading there, and the tracker drops the last one (`WeaponTracker::forget_game`). Before, the rifle's
    last reading stayed; the shots counted in the seat emptied that magazine, a game magazine refills only on a new
    reading, and the bot never fired again (MP_005: a tank driver had targets in sight for minutes and 0 shots
    commanded). A seat with a gun of its own is read by the host like a hand weapon (a tank's gun: one round, the
    game's reload), so its fire follows the gun's magazine (scenario `phase19_seated_fire`).
  - **Armed seats keep their crew.** The host marks a seat whose gun is its own (`set_seat_gun`). Its driver stops
    at the end of a vehicle leg instead of getting out; an armed rider stays aboard while a teammate drives (no
    stall, no getting out at its own stop), as a player in a tank or on a gunner's ring does. Unarmed seats get out
    at their stop as before (`LegExecutor::set_seat_context`).
  - **Overwatch.** An armed driver stopped with nothing in sight for 45 s moves to a vantage point over its
    objective: the navigation world's machine-gun vantage points and two rings (35 m, 70 m) around the objective,
    moved onto the vehicle's ground, scored by how much of the objective and its surroundings they overlook from
    the gun's height, less exposure and distance; points used lately are skipped, so a crew that keeps seeing
    nothing works its way round (`overwatch.rs`). It never reads where an enemy is. MP_005: a tank sat on its flag
    among buildings for 27 minutes.
  - **Riders wait for a driver who is coming.** A rider whose vehicle has not moved since it got in waits up to
    45 s (`LegTuning::rider_wait_ticks`) before the stall rule applies; the navigation world drops a ride whose
    driver's seat nobody holds or is coming to (`check_plan`). Before, passengers left after 15 s while their driver
    was still walking to the vehicle.
- **Built (round BOT-MODES, BOT-45b live fixes):**
  - **Overwatch fires once the plan is gone.** A crew that lost its contact had its route cleared (the decision had no
    goal), so the driver no longer counted as driving and overwatch never started (MP_005 live: an armed tank parked
    208 s with no target). The leg executor now remembers the vehicle leg the agent boarded for (`seat_leg`), and a
    seated driver counts as a driver with or without a route.
  - **Seated with no goal.** A seated agent with no route keeps to the seat rules: a driver brakes; an armed seat, or
    a rider whose teammate drives, stays; anyone else gets out after the stall time (15 s). Before, an unarmed crew
    with no goal sat parked for minutes (MP_005 live: 562 s).
  - **Seated outside the plan (round BOT-MODES-2).** An agent the host reports seated while its plan is on foot (a
    seat the plan never took, or a vehicle the host reads as Foot) gets out once the vehicle has stood still for the
    stall time, and asks again until it is out; an armed seat keeps it (`LegStats::off_plan_seats`). MP_004 live: a
    crewed helicopter read as Foot sat parked 416 s while its foot plan steered nothing.
  - **Overwatch without a vehicle leg.** When neither the current leg nor the boarding leg says the vehicle's ground,
    the overwatch uses the host's domain for it (Wheeled, Tracked, Amphibious or Naval). Each tick it records why it
    did not move on (`Overwatch::why`, read by `TacticalAgentManager::overwatch_status`) for the host's telemetry:
    MP_005 live, an armed tank sat 344 s with no overwatch move and no line to say why.
- **Built (round BOT-15): flying and sailing** (`flight.rs`, wired into the leg executor). The pilot of a
  helicopter, plane or boat is fed by the occupant input path only: it sets the seat's axes (throttle or
  collective, yaw, pitch, roll, brake), the gear and the bomb release, as a player's pad would, and never writes to
  the vehicle. The host reads the vehicle's pose, speed and crew count once a tick (`CraftState`); the pilot sees no
  more than a player in the seat would. All tunings are estimates [E] to be confirmed live.
  - **Hands, not autopilot.** Each pilot has its own reaction lag (3-11 ticks), slew limit, gain error, a slow
    wander on every axis, a preferred terrain clearance (28-56 m), an attack cone and a stand-off distance, drawn
    from its seed and skill (`PilotHands`); a low skill is slower and looser. Gunfire from an armed pilot seat is
    held until the nose is inside the cone: a pilot does not spray while turning.
  - **Learnt controls.** The pilot learns in flight whether each of pitch, roll and yaw acts the way it expects
    (an axis flips after 10 clear disagreements and 4 times as many as agreements), and learns the collective that
    holds a hover. A game with an inverted axis is flown after a few seconds of wobble, as a player would adapt.
  - **Helicopters (BFBC2, Vietnam, BFBC1).** Wait on the pad for riders (up to the leg's wait), lift straight up,
    then transit at the preferred clearance over the highest ground ahead (`NavWorld::air_floor`, causeway's air
    fields; without them, the height it took off from, so it flies higher there), strafe from a stand-off ring in Setup / Run / Break passes
    when armed, orbit the objective at a distance for its gunners when not, and land at the leg's end: approach,
    slow descent, touch down, then the riders get out (`craft_down`).
  - **Planes (BF1943).** Ground roll holding the runway heading, rotate, climb out, gear up above 18 m; bank-to-turn
    on the route; loiter over the objective; attack runs alternate level bomb passes (release at the throw distance,
    70 m up) with strafing dives that pull out on a floor look-ahead; air targets are pursued. A pilot whose plane is
    below 20% health and more than 45 m up bails out with the parachute (the host gives no vehicle health yet, so
    this is off live). Planes do not land yet; they loiter.
  - **Boats (PBR, RHIB, BFBC1 boats, BF1943 LCVP).** Wait for riders (an LCVP for 4 riders or 20 s, other boats 2
    or 6 s), steer by pure pursuit on the water route, run onto the beach at the leg's end and hold a little
    throttle until grounded, then the riders get out; a boat that stops making way backs off and tries again. A
    bot driving a cradled LCVP asks the host for the same cradle release a human's throttle gets.
  - **No perfect flying.** Lag, wander and gain error stay on at every skill; the pilot only knows a target it or
    its crew sees (the agent's primary contact); a target more than 15 m above the air floor counts as an air
    target.
  - Tests: `flight.rs` unit tests on simple models (`flight_sim.rs`): a helicopter over a hill on six seeds takes
    off, transits and lands without touching the floor; an inverted roll is learnt; a plane takes off from a field
    and a carrier deck, bombs and strafes; a boat beaches with its riders; a stuck boat backs off.
- **Planned:** passenger boarding of moving vehicles, plane landing, vehicle health from the host (bail-out),
  combined arms (when to take, crew and leave each vehicle, escorts).

---

## 13. Testing

- Every behaviour has `nemesis-sim` scenarios with fixed seeds, and replays must be byte-identical.
- Behaviour acceptance uses measurable bands rather than single values: hit rates against distance and target
  speed, detection times against concealment, time-to-death for a human, and route variety across rounds.
- Live acceptance belongs to each host, at the game's full round lengths.
