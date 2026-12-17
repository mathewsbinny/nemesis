//! Bot step cost (round BOT-PERF-0): the `TacticalAgentManager` stepped on a synthetic arena with 0 / 8 / 16 / 31
//! bots in a standing fight (two lines, cover boxes between them, nobody dies), timed per frame.
//!
//! - `bot_step_cost_report` (ignored; run with `--release -- --ignored --nocapture`): one `bot-perf-sim {...}` JSON
//!   line per bot count with the median / p95 / p99 frame time, per bot, and (with the `nemesis-ai/prof` feature) the
//!   per-phase split.
//! - `bot_step_cost_stays_in_budget`: the regression gate, release builds only (a debug build is 10-30x slower):
//!   31 bots must step at a median under `BOT_PERF_BUDGET_US` (default 2,000 us, the budget: bots at most 2 ms of a
//!   server frame on the reference laptop, a Ryzen 7 8845HS) and a p99 under `BOT_PERF_P99_US` (default 60,000 us,
//!   a ratchet: the arena's grid routes still spike, round BOT-PERF-0 measured 37 ms). Skipped in debug builds and
//!   when `BOT_PERF_GATE=0`.
//!
//! The synthetic arena has no nav world, so causeway's queries (cover search, routes, sight) are not in these
//! figures: battlefield-opfor's `perf_tests` time the same loop on a real level's bake.

use std::time::Instant;

use nemesis_ai::{SensorConfig, TacticalAgentManager, TelemetryMask};
use nemesis_core::prof::{self, Phase};
use nemesis_core::{NemesisRuntime, RuntimeConfig};
use nemesis_proto::{Aabb, FactionId, LocomotionDomain, ObstacleId, Tick, Vec3, WorldSeed};
use nemesis_sim::SimArena;

const WARMUP: u64 = 90;
const FRAMES: u64 = 900;

struct Report {
    bots: usize,
    frame_us: Vec<f64>,
    phase_ns: [u64; Phase::ALL.len()],
}

fn percentile(sorted: &[f64], q: f64) -> f64 {
    if sorted.is_empty() {
        return 0.0;
    }
    let i = ((sorted.len() as f64 - 1.0) * q).round() as usize;
    sorted[i.min(sorted.len() - 1)]
}

fn run(bots: usize, frames: u64) -> Report {
    let bounds = Aabb::new(
        Vec3::new(-120.0, -120.0, 0.0),
        Vec3::new(120.0, 120.0, 10.0),
    );
    let mut arena = SimArena::new(bounds, 1.0 / 30.0);
    // Cover boxes in the middle ground.
    for i in 0..12u32 {
        let x = -55.0 + 10.0 * i as f32;
        let y = if i % 2 == 0 { -8.0 } else { 8.0 };
        arena.add_obstacle(
            ObstacleId(i + 1),
            Aabb::new(Vec3::new(x, y, 0.0), Vec3::new(x + 2.0, y + 1.0, 1.4)),
            true,
            true,
        );
    }
    for i in 0..bots {
        let team = (i % 2) as u16 + 1;
        let lane = (i / 2) as f32;
        let x = -45.0 + lane * 6.0;
        let y = if team == 1 { -40.0 } else { 40.0 };
        // Nobody dies: the fight goes on for the whole run (the costly case).
        arena.spawn_entity(
            FactionId(team),
            LocomotionDomain::Foot,
            Vec3::new(x, y, 1.0),
            1.0e9,
            true,
        );
    }
    let mut rt = NemesisRuntime::new(RuntimeConfig {
        seed: WorldSeed(8845),
        ..RuntimeConfig::default()
    });
    let mut mgr = TacticalAgentManager::new(
        bounds,
        1.0,
        0.5,
        1.0,
        SensorConfig::default(),
        TelemetryMask::NONE,
    );
    for i in 0..bots {
        mgr.set_objective(
            i as u32,
            Vec3::new(0.0, if i % 2 == 0 { 30.0 } else { -30.0 }, 1.0),
        );
    }
    let mut frame_us = Vec::with_capacity(frames as usize);
    let mut phase_ns = [0u64; Phase::ALL.len()];
    for t in 1..=WARMUP + frames {
        let input = arena.build_step_input(Tick(t));
        if t == WARMUP + 1 {
            let _ = prof::take();
        }
        let start = Instant::now();
        let out = rt.step(&input, &mut mgr);
        let us = start.elapsed().as_secs_f64() * 1e6;
        arena.apply_step_output(&out);
        if t > WARMUP {
            frame_us.push(us);
        }
    }
    for (acc, (ns, _)) in phase_ns.iter_mut().zip(prof::take()) {
        *acc = ns;
    }
    Report {
        bots,
        frame_us,
        phase_ns,
    }
}

fn line(r: &Report) -> String {
    let mut s = r.frame_us.clone();
    s.sort_by(f64::total_cmp);
    let n = s.len().max(1) as f64;
    let per_bot = |v: f64| if r.bots == 0 { 0.0 } else { v / r.bots as f64 };
    let phases: Vec<String> = Phase::ALL
        .iter()
        .map(|p| {
            format!(
                "\"{}\":{:.1}",
                p.name(),
                r.phase_ns[*p as usize] as f64 / 1000.0 / n
            )
        })
        .collect();
    format!(
        "bot-perf-sim {{\"bots\":{},\"frames\":{},\"median_us\":{:.1},\"p95_us\":{:.1},\"p99_us\":{:.1},\"max_us\":{:.1},\
         \"per_bot_median_us\":{:.2},\"per_bot_p95_us\":{:.2},\"prof\":{},\"phase_mean_us\":{{{}}}}}",
        r.bots,
        s.len(),
        percentile(&s, 0.5),
        percentile(&s, 0.95),
        percentile(&s, 0.99),
        s.last().copied().unwrap_or(0.0),
        per_bot(percentile(&s, 0.5)),
        per_bot(percentile(&s, 0.95)),
        prof::ENABLED,
        phases.join(",")
    )
}

#[test]
#[ignore = "benchmark: cargo test --release -p nemesis-sim --test perf_budget -- --ignored --nocapture"]
fn bot_step_cost_report() {
    for bots in [0usize, 8, 16, 31] {
        let r = run(bots, FRAMES);
        println!("{}", line(&r));
    }
}

#[test]
fn bot_step_cost_stays_in_budget() {
    if cfg!(debug_assertions) || std::env::var("BOT_PERF_GATE").is_ok_and(|v| v == "0") {
        eprintln!("bot-perf gate: debug build (or BOT_PERF_GATE=0); skipped");
        return;
    }
    let env_us = |name: &str, default: f64| {
        std::env::var(name)
            .ok()
            .and_then(|v| v.parse().ok())
            .unwrap_or(default)
    };
    let budget_us = env_us("BOT_PERF_BUDGET_US", 2000.0);
    let p99_us = env_us("BOT_PERF_P99_US", 60_000.0);
    let r = run(31, 600);
    let mut s = r.frame_us.clone();
    s.sort_by(f64::total_cmp);
    let (median, p99) = (percentile(&s, 0.5), percentile(&s, 0.99));
    eprintln!("{}", line(&r));
    assert!(
        median <= budget_us,
        "31 bots step at a median {median:.0} us, over the {budget_us:.0} us budget"
    );
    assert!(
        p99 <= p99_us,
        "31 bots step at p99 {p99:.0} us, over the {p99_us:.0} us ratchet"
    );
}
