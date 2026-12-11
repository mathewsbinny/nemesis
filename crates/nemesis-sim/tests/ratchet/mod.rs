//! The recorded state-hash ratchet (round BOT-CONTRACT1). The determinism tests compare two runs in one process;
//! this compares a scenario's final state against the value recorded in `tests/goldens/<scenario>.txt`, so a
//! behaviour change fails here first, not later as a re-recorded causeway golden.
//!
//! One-way: any change fails until it is re-recorded with a reason:
//! `NEMESIS_BLESS_REASON="<why>" cargo test -p nemesis-sim` (the reason is kept in the file).
//!
//! Values are recorded for Windows, the host's OS (x86_64 and i686 give the same bits there). The standard library's
//! transcendental functions come from the platform's C library, so other systems may differ in the last bit; they
//! print the value and do not compare it.

use std::path::PathBuf;

const OS_KEY: &str = "windows";

/// Compares (or, with `NEMESIS_BLESS_REASON`, re-records) a scenario's value.
pub fn check(scenario: &str, value: &str) {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests")
        .join("goldens")
        .join(format!("{scenario}.txt"));
    if !cfg!(windows) {
        eprintln!(
            "ratchet {scenario}: {value} (recorded for Windows only; not compared on {})",
            std::env::consts::OS
        );
        return;
    }
    let text = std::fs::read_to_string(&path).unwrap_or_default();
    let recorded = text
        .lines()
        .find_map(|l| l.strip_prefix(OS_KEY).map(|v| v.trim().to_string()));
    if recorded.as_deref() == Some(value) {
        return;
    }
    if let Ok(reason) = std::env::var("NEMESIS_BLESS_REASON") {
        let mut out: Vec<String> = if text.is_empty() {
            vec![
                format!(
                    "# nemesis state-hash ratchet: {scenario} (tests/ratchet/mod.rs; round BOT-CONTRACT1)"
                ),
                "# One-way: a change fails until re-recorded with NEMESIS_BLESS_REASON=\"<why>\"."
                    .to_string(),
            ]
        } else {
            text.lines()
                .filter(|l| !l.starts_with(OS_KEY))
                .map(str::to_string)
                .collect()
        };
        out.push(format!("# change: {}", reason.trim()));
        out.push(format!("{OS_KEY} {value}"));
        if let Some(dir) = path.parent() {
            let _ = std::fs::create_dir_all(dir);
        }
        let written = std::fs::write(&path, out.join("\n") + "\n");
        assert!(
            written.is_ok(),
            "cannot write {}: {written:?}",
            path.display()
        );
        return;
    }
    panic!(
        "state-hash ratchet {scenario}: recorded {recorded:?}, now {value:?} ({}). If the behaviour change is \
         intended, re-record with NEMESIS_BLESS_REASON=\"<why>\".",
        path.display()
    );
}
