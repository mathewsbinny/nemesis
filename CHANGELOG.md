# Changelog

Protocol changes to `nemesis-proto` (`CURRENT_PROTOCOL_VERSION`). A minor version only adds what older readers can
ignore; a major version is rejected by readers of another major. `crates/nemesis-proto/tests/wire_contract.rs` pins
every value listed here.

## Protocol 0.5 (round BOT-PROTO-05, 2026-12-11)

- `EntityUpdate` gains `faction: Option<FactionId>` and `domain: Option<LocomotionDomain>`: an entity's side and
  locomotion domain follow it on every update, not only its spawn (BOT-DETECT: a human who joined a side after its
  spawn stayed of no side; a human who boarded a vehicle stayed `Foot`). `None`, what a 0.4 host sends, keeps the
  value it had. The runtime applies both on ingest.
- Decision layer (`nemesis-ai`): a side is live. An agent drops its contact, detection meter and cues on anyone not
  hostile to it on the first tick (a human who joins its side), a squad picture drops them the same tick, a callout
  of someone now on the agent's side is not taken, and a teammate's hit (friendly fire) makes no contact. A target
  that leaves the agent's side is sensed as an enemy on the first tick. Concealment, stance and hull sight read the
  live domain (grass hides soldiers on foot only).
- Hosts: send a soldier's side and domain on every update. An autonomous agent's command node, squad and objective
  are bound to its side at registration, so a host re-adds an agent that changes side. An agent's domain also picks
  `nemesis-ai`'s simple air / naval controllers, so a host whose vehicles are driven through the leg executor (the
  bfo host, round BOT-15) leaves its agents' domain out (`None`).
- Wire: a replay frame whose updates carry a side or a domain ends in tag 2 (the hash option, then per update a
  presence byte, bit 0 side (u16), bit 1 domain (u8)) where 0.4 has the hash tag 0 / 1. A 0.4 reader refuses such
  a frame cleanly (`InvalidTag`, context `expected_state_hash`, the 0.2 rule for `Nav`); any other 0.5 frame is the
  0.4 layout, so 0.4 and 0.5 readers decode each other's streams when no update carries them. A stream headed
  older than 0.5 leaves them out.
- C ABI: `NemesisEntityUpdate` gains `faction_id` (u16), `locomotion_domain` (u8) and `identity_flags` (u8: bit 0
  side, bit 1 domain; 0 keeps both); an invalid domain is `NEMESIS_ERR_INVALID_ARGUMENT`. The struct grows (48 ->
  56 bytes on x64), and `nemesis_world_create` refuses a 0.4 C host by its ABI version, as before.
- Wire contract: version 0.5 and the header byte re-pinned (FNV 0x40b58c0fda9a6095 -> 0x964706732e190f3a, length
  301 unchanged); new `protocol_0_4_and_0_5_peers`.

## Protocol 0.4 (round BOT-PROTO-04, 2026-12-11)

- New `ActionFlags`: `FIRE_COUNTERMEASURE` (bit 16: the seat's countermeasure weapon, BFBC2's flares, BF1943's
  aircraft bombs; round BOT-15), `GEAR_UP` (bit 17: an aeroplane's landing gear held up; round BOT-15) and `MELEE`
  (bit 18: a melee swing that breaches a barrier the agent is stuck on; ROADMAP 11.2, round BOT-44).
- Compatibility: `AgentCommand`s are not part of the `.nemreplay` stream, so a 0.4 recording differs from a 0.3 one
  only in the header's minor version, and 0.3 and 0.4 readers decode each other's streams. A 0.3 host that tests the
  action bits it knows (`ActionFlags::contains`) ignores bits 16-18.
- The C ABI (`nemesis-ffi`) still requires `NemesisWorldConfig::abi_version` to equal `nemesis_abi_version()`
  exactly: a C host must take the value from the library, not hard-code `0x0000_0003`.
- Wire contract: bits 16-18 pinned; the replay header's version bytes and the whole-stream FNV-1a hash re-pinned (the
  version is in the header, so the stream bytes change with it).

## Protocol 0.3 (round BOT-17)

- New `EntityStateFlags`: `SPRINTING` (bit 5), `FIRING` (bit 6), `SPOTTED` (bit 7), concealment cues. Older readers
  ignore unknown flag bits.

## Protocol 0.2 (round CW12)

- New `WorldEvent::Nav` (replay tag 3): recorded navigation-world events. A 0.1 reader rejects a 0.2 stream only if it
  carries a `Nav` event.

## Protocol 0.1

- The first contract.
