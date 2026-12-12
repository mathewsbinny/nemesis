---
title: 0004. Bots are never omniscient and never perfect, and difficulty is honest
type: decision
audience: developer
status: accepted
owner: ai
last-reviewed: 2026-12-12
decided: 2026-12-06
---
# 0004. Bots are never omniscient and never perfect, and difficulty is honest

## Context
Nemesis's bots exist to make offline play feel like playing with and against people. Game bots usually feel unfair
in two ways: they know where everyone is (they read the true world), and they aim and react better than any human.
Difficulty is often raised by giving them more health, damage or information. Each of these breaks the feeling of
playing people, and none can be noticed by a test unless the rule is written down.

## Decision
These rules hold for every layer, every difficulty and every game mode
([behaviour reference, section 1](../reference/behaviour.md#1-behaviour-rules)):
1. **Never omniscient.** A bot knows only what a human in its seat could know: what it has seen, heard or been told,
   and what the game shows every player. It never reads an unseen enemy's position or sees through opaque cover.
   This binds the commander too: its picture comes only from its team's reports and the public mode state.
2. **Never perfect.** Reaction time, aim and tactical judgement vary per bot and are always bounded by human limits.
3. **Honest difficulty.** Difficulty changes only reaction, aim skill and tactical skill, never information, health,
   damage or spawns.
4. **Deterministic** and **human-first**: the same inputs give the same behaviour, and a plausible human choice is
   preferred over an optimal one.

A change that breaks one of these rules is a bug.

## Consequences
- Perception is a detection meter limited by sight, range and concealment, not a lookup of the true world. The
  commander estimates enemies only from reported contacts, so an unscouted objective looks lightly held.
- Aim goes through an `Aimer` with reaction delay, turn-rate limits and spread.
- Hosts must not feed bots hidden information, and mode state carries only what every player sees.
- A planned honesty audit will test that every input reaching an agent is observable to a human in its seat.

## Alternatives considered
- Cheating bots tuned to "feel fair": rejected; players notice, and the cheat cannot be tested away.
- Difficulty by more health or damage: rejected; it changes the game, not the opponent.
