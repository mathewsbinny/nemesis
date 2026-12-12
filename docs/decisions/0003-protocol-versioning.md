---
title: 0003. The protocol has a major and minor version; minor versions only add
type: decision
audience: developer
status: accepted
owner: proto
last-reviewed: 2026-12-12
decided: 2026-12-04
---
# 0003. The protocol has a major and minor version; minor versions only add

## Context
Hosts link Nemesis by git revision or as a prebuilt library, and replays recorded with one version are replayed with
later ones to find where behaviour changed. The contract therefore changes under hosts and recordings that were built
for an older one. Protocol 0.2 (2026-12-04) was the first change: it added recorded navigation events. Versions 0.3
(entity flags for concealment cues) and 0.4 (action flags for countermeasures, landing gear and melee) followed.

## Decision
- `nemesis-proto` carries `CURRENT_PROTOCOL_VERSION`, a `(major, minor)` pair, currently **0.4**. It is written in
  every replay header and, packed as `(major << 16) | minor`, is the C ABI version.
- A minor version only adds what an older reader can ignore: new flag bits, new event variants, new optional
  interfaces. A major version is for anything else.
- Replay readers accept any minor version of their own major version and reject another major.
- The C ABI requires an exact match: `NemesisWorldConfig::abi_version` must equal `nemesis_abi_version()`, so a C host
  takes the value from the library and never hard-codes it.
- Every version is listed in `CHANGELOG.md`, and `crates/nemesis-proto/tests/wire_contract.rs` pins every value the
  version defines.

## Consequences
- A host written for 0.3 keeps working with 0.4 if it tests only the action bits it knows.
- A minor bump re-pins the wire-contract hashes, because the version is part of the replay header.
- The C ABI's exact match means a C host rebuilds against each new library; the struct-size check guards the layout.
- Removing or renumbering a flag, field or event needs a major version.

## Alternatives considered
- No version, and a fixed contract: rejected; the contract has changed three times in ten days.
- A schema format with field tags (FlatBuffers or similar): rejected for now; it would add a dependency to a crate
  that has none, and plain little-endian records with a version have been enough.
