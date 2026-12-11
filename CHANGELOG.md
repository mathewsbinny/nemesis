# Changelog

Protocol changes to `nemesis-proto` (`CURRENT_PROTOCOL_VERSION`). A minor version only adds what older readers can
ignore; a major version is rejected by readers of another major. `crates/nemesis-proto/tests/wire_contract.rs` pins
every value listed here.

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
