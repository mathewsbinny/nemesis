//! The bot regression gate (round NM-AAA-5): runs every scripted scenario (`nemesis_sim::scenarios`), prints one
//! line per scenario, writes the per-round metrics report as JSON, and fails when a scenario that guards a fixed bug
//! fails a check. Open bugs' scenarios are reported, never gated.
//!
//! Usage:
//!   nemesis-regress [--out <report.json>] [--only <scenario-id>[,<id>...]]

use std::env;
use std::process::ExitCode;

use nemesis_sim::harness::{Status, report_json};
use nemesis_sim::scenarios;

fn main() -> ExitCode {
    let args: Vec<String> = env::args().collect();
    let arg = |name: &str| {
        args.iter()
            .position(|a| a == name)
            .and_then(|i| args.get(i + 1))
            .cloned()
    };
    let out = arg("--out");
    let only: Option<Vec<String>> =
        arg("--only").map(|s| s.split(',').map(str::to_string).collect());
    let mut outcomes = Vec::new();
    for (id, f) in scenarios::all() {
        if only.as_ref().is_some_and(|o| !o.iter().any(|x| x == id)) {
            continue;
        }
        let started = std::time::Instant::now();
        let o = f();
        let verdict = match (o.status, o.pass()) {
            (_, true) => "pass",
            (Status::Fixed, false) => "FAIL",
            (Status::Open, false) => "open",
        };
        println!(
            "{verdict:4} {id} ({:.1} s){}",
            started.elapsed().as_secs_f32(),
            if o.bugs.is_empty() {
                String::new()
            } else {
                format!(" [{}]", o.bugs.join(", "))
            }
        );
        if !o.pass() {
            print!("{}", o.failures());
        }
        outcomes.push(o);
    }
    let json = report_json(&outcomes);
    if let Some(path) = out
        && let Err(e) = std::fs::write(&path, &json)
    {
        eprintln!("cannot write {path}: {e}");
        return ExitCode::FAILURE;
    }
    let failed: Vec<&str> = outcomes
        .iter()
        .filter(|o| o.gate_fails())
        .map(|o| o.id)
        .collect();
    if failed.is_empty() {
        println!("gate: pass ({} scenarios)", outcomes.len());
        ExitCode::SUCCESS
    } else {
        println!("gate: FAIL ({})", failed.join(", "));
        ExitCode::FAILURE
    }
}
