---
title: 0005. Only a squad's own leader orders it, and a human leads when one joins
type: decision
audience: developer
status: accepted
owner: ai
last-reviewed: 2026-12-12
decided: 2026-12-05
---
# 0005. Only a squad's own leader orders it, and a human leads when one joins

## Context
Game squads mirror the host's squads under each team's commander. A human player may be in a squad with bots, as a
member or as its leader. Without a rule, the commander's team plan, another squad's leader and the human could all
give one squad orders, and a human leader would be overruled by bots, which no human team does.

## Decision
- Only a squad's own leader can order the squad.
- A human leader's order overrides the commander's team plan for that squad.
- A bot leader hands the lead to a human who joins its squad. The host can switch this off
  (`GameSquadConfig::hand_lead_to_human`).
- Each team has a request board (medic, ammunition, repair, ride) that any member can post to and that members claim
  one at a time.

## Consequences
- Bots follow the human's lead, as squadmates in a human team would; the team plan still drives squads led by bots.
- A squad's followers weigh the leader's order against their own survival, combat and kit duties.
- Hosts must report which entity leads each squad and pass the human leader's orders.
- Tested in `crates/nemesis-sim/tests/phase13_game_squads.rs`.

## Alternatives considered
- The commander orders every squad directly: rejected; it overrides human leaders.
- Any leader orders any squad: rejected; squads would receive conflicting orders.
