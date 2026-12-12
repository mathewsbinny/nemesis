# Contributing to Nemesis

> **Document Status**: Initial Conventions (Phase 0)

Thank you for your interest in **Nemesis**. Nemesis is designed as long-term foundational infrastructure for autonomous intelligence. We prioritize architectural clarity, determinism, testability, and maintainability over rapid feature accumulation.

---

## 1. Core Contribution Rules

1. **Preserve Engine Independence**: Never introduce dependencies on specific game engines, proprietary SDKs, or title-specific assets into Nemesis core crates.
2. **Preserve Determinism**: Any code inside `nemesis-core`, `nemesis-nav`, `nemesis-ai`, or `nemesis-sim` must be deterministic:
   - Never use `std::time::Instant` or system clocks in simulation logic.
   - Never use OS/thread-local randomness; always use the provided deterministic RNG stream.
   - Never iterate over `HashMap` / `HashSet` in ways that affect simulation state or output order.
3. **No Speculative Stubs**: Do not submit empty modules, unused traits, or placeholder crates merely to populate the repository. Introduce abstractions only when backed by concrete use cases and tests.
4. **Honest Documentation**: Clearly distinguish between *implemented & verified* functionality and *proposed* designs. Do not document unimplemented features as if they exist.
5. **Justify Dependencies**: Every new crate dependency must be justified in the PR description (compile time, binary size, maintenance health, and why it is needed).

---

## 2. Design & Architectural Changes

Before implementing a major subsystem, protocol change, or new crate:
1. Review [the architecture](docs/explanation/architecture.md) and [the design principles](docs/explanation/design-principles.md).
2. For non-trivial design decisions, write a short Architecture Decision Record (ADR) under `docs/adr/` documenting:
   - Context & problem statement
   - Considered options and trade-offs
   - Chosen decision and consequences
   - Open questions / reversibility

---

## 3. Rust Coding & Safety Standards *(Once Code Implementation Begins)*

- **Formatting & Linting**: All code must pass `cargo fmt --check` and `cargo clippy --workspace --all-targets -- -D warnings`.
- **Unsafe Code**:
  - Core crates (`nemesis-proto`, `nemesis-core`, `nemesis-nav`, `nemesis-ai`, `nemesis-sim`) should enforce `#![forbid(unsafe_code)]`.
  - `unsafe` is permitted only in `nemesis-ffi` (C ABI boundary) and audited transport layers (`nemesis-ipc`), with a `// SAFETY:` comment on every `unsafe` block.
- **Error Handling**: Use explicit, typed errors (`Result`) at API boundaries; avoid `unwrap()` / `expect()` in library code outside tests.
- **Strong Typing**: Use newtypes for IDs, ticks, and physical units rather than raw `u64`/`f32` where confusion is possible.

---

## 4. Testing Requirements

Every behavioral or architectural PR must include headless tests:
- **Unit tests** for algorithms, math, and state transitions.
- **Deterministic scenario tests** in `nemesis-sim` for agent, squad, or command behaviors.
- **Determinism regression check**: Verify that repeated runs produce identical state hashes.
- **Benchmarks**: Performance-sensitive changes to hot loops should include before/after benchmark numbers.

---

## 5. Commit & Pull Request Conventions

- Keep pull requests small, focused, and reviewable.
- Separate pure refactoring from behavioral changes whenever possible.
- Use clear, imperative commit messages describing *what* changed and *why*.
