---
title: 0001. Nemesis is licensed MIT OR Apache-2.0
type: decision
audience: developer
status: proposed
owner: workspace
last-reviewed: 2026-12-12
decided: 2026-12-02
---
# 0001. Nemesis is licensed MIT OR Apache-2.0

## Context
Nemesis is meant to be used by any game, engine or simulator, open or closed, including through a C ABI linked into
someone else's binary. A copyleft licence would keep it out of many of those hosts. The Rust ecosystem's usual
choice for libraries is the dual MIT / Apache-2.0 licence: MIT is short and widely accepted, and Apache-2.0 adds an
explicit patent grant. The workspace manifest has declared `license = "MIT OR Apache-2.0"` since the first code
(2026-12-02), while the first README still called the licence undecided.

## Decision
- Every crate is licensed under MIT OR Apache-2.0, at the user's option, as `Cargo.toml`'s `[workspace.package]`
  declares.
- Contributions are accepted under the same terms.

## Consequences
- Any host may link Nemesis, statically or dynamically, without opening its own code.
- The repository must carry the two licence texts (`LICENSE-MIT`, `LICENSE-APACHE`) at its root; they are not there
  yet, so this record stays **proposed** until the maintainer adds them.
- A dependency added later must have a licence compatible with both.

## Alternatives considered
- MIT only: simpler, but without Apache-2.0's patent grant.
- A copyleft licence (GPL or LGPL): rejected, because it would keep Nemesis out of closed-source game hosts.
