# Contributing to Nemesis

Nemesis is long-lived infrastructure, so clarity, determinism and tests come before features. Read the
[design principles](docs/explanation/design-principles.md) and the [architecture](docs/explanation/architecture.md)
first.

## Rules
1. **Engine independence.** No game, engine SDK or title-specific asset in any crate
   ([decision 0002](docs/decisions/0002-engine-agnostic-scope.md)).
2. **Determinism.** In `nemesis-core`, `nemesis-nav`, `nemesis-ai` and `nemesis-sim`:
   - never read a clock (`std::time::Instant`, system time) in simulation logic;
   - never use thread or OS randomness; use the agent's or world's seeded stream;
   - never let `HashMap` / `HashSet` iteration order reach state or output.
3. **Bot honesty.** No behaviour may read information a human in the bot's seat could not have, or remove the human
   limits on reaction and aim ([decision 0004](docs/decisions/0004-bots-never-omniscient-never-perfect.md)).
4. **No speculative stubs.** No empty modules, unused traits or placeholder crates.
5. **Dependencies.** The workspace has none. A new one must justify its build time, size and maintenance in the pull
   request.
6. **Safety.** `unsafe` is forbidden by the workspace lints, except in `nemesis-ffi`, where every `unsafe` block has a
   `// SAFETY:` comment.
7. **Errors and types.** Typed `Result`s at API boundaries; no `unwrap()` / `expect()` in library code (clippy warns);
   newtypes for ids, ticks and units.

## Build and check
The toolchain is pinned in `rust-toolchain.toml` (1.100.0). CI (`.github/workflows/ci.yml`) runs:

```powershell
cargo fmt --all -- --check
cargo clippy --locked --workspace --all-targets -- -D warnings
cargo test --locked --workspace
cargo test --locked --workspace --target i686-pc-windows-msvc
```

The 32-bit run matters: hosts link Nemesis into 32-bit programs, and replays must be bit-identical there.

## Tests
Every change to behaviour comes with headless tests:
- unit tests for algorithms and state transitions;
- a `nemesis-sim` scenario for agent, squad or commander behaviour (`crates/nemesis-sim/tests/`);
- determinism: repeated runs give identical hashes. If a scenario's recorded hash changes on purpose, re-record it
  with a reason (`NEMESIS_BLESS_REASON`, see [simulation and replay](docs/explanation/simulation-and-replay.md#the-hash-ratchet));
- benchmark numbers before and after for changes to hot loops (`nemesis-bench`).

## Protocol changes
A change to `nemesis-proto` follows [decision 0003](docs/decisions/0003-protocol-versioning.md): bump
`CURRENT_PROTOCOL_VERSION` (minor for additions only), add a `CHANGELOG.md` entry, update
[the protocol reference](docs/reference/protocol.md) and pin the new values in
`crates/nemesis-proto/tests/wire_contract.rs`.

## Documentation
The docs follow one standard: [Diátaxis](https://diataxis.fr/) types plus decision records.
- Pages live in `docs/tutorials/`, `docs/how-to/`, `docs/reference/`, `docs/explanation/` or `docs/decisions/`, with
  lower-case kebab-case names. Decision records are `NNNN-title.md` and are listed in `docs/decisions/README.md`.
- Every page under `docs/` starts with YAML front matter (`title`, `type`, `audience`, `status`, `owner`,
  `last-reviewed`), and its one H1 equals the title.
- A page says what is true now. Anything not built is marked planned. A behaviour change updates
  [the behaviour reference](docs/reference/behaviour.md); a new lasting decision gets a decision record.
- No game-specific material: a host documents its own mapping.

`docs-check` (from battlefield-opfor's `tools/docs-check`) checks links, anchors, front matter, names and public-text
hygiene. CI installs it at a pinned commit (`DOCS_CHECK_REV` in `ci.yml`); to run it locally:

```powershell
cargo install --locked --git https://github.com/<owner>/battlefield-opfor --rev <DOCS_CHECK_REV> docs-check
docs-check --hygiene --deny-warnings docs README.md CONTRIBUTING.md CHANGELOG.md ROADMAP.md
```

## Commits and pull requests
- Small, focused pull requests; refactoring separate from behaviour changes.
- Imperative commit messages that say what changed and why.
