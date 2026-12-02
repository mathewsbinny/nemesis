//! Standalone CLI inspector for `.nemreplay` recordings.
//!
//! Usage:
//!   nemesis-inspect <path-to-file.nemreplay> [--jsonl]

use std::env;
use std::fs;
use std::process::ExitCode;

use nemesis_proto::ReplayFile;

fn main() -> ExitCode {
    let args: Vec<String> = env::args().collect();
    if args.len() < 2 {
        eprintln!("Usage: nemesis-inspect <file.nemreplay> [--jsonl]");
        return ExitCode::FAILURE;
    }

    let path = &args[1];
    let jsonl = args.iter().any(|a| a == "--jsonl");

    let bytes = match fs::read(path) {
        Ok(b) => b,
        Err(e) => {
            eprintln!("Failed to read {path}: {e}");
            return ExitCode::FAILURE;
        }
    };

    let replay = match ReplayFile::decode(&bytes) {
        Ok(r) => r,
        Err(e) => {
            eprintln!("Failed to decode replay {path}: {e}");
            return ExitCode::FAILURE;
        }
    };

    if jsonl {
        for frame in &replay.frames {
            let hash_str = match frame.expected_state_hash {
                Some(h) => format!("\"{h:#018x}\""),
                None => "null".to_string(),
            };
            println!(
                "{{\"tick\":{},\"spawns\":{},\"updates\":{},\"despawns\":{},\"obstacles\":{},\"events\":{},\"state_hash\":{}}}",
                frame.input.tick.0,
                frame.input.spawns.len(),
                frame.input.updates.len(),
                frame.input.despawns.len(),
                frame.input.obstacle_deltas.len(),
                frame.input.events.len(),
                hash_str
            );
        }
    } else {
        println!(
            "Nemesis Replay: protocol {}.{}, seed={}, frames={}",
            replay.header.protocol_version.major,
            replay.header.protocol_version.minor,
            replay.header.seed.0,
            replay.frames.len()
        );
        let total_events: usize = replay.frames.iter().map(|f| f.input.events.len()).sum();
        let total_obstacles: usize = replay
            .frames
            .iter()
            .map(|f| f.input.obstacle_deltas.len())
            .sum();
        println!(
            "Capabilities: spatial_proxy={}, dynamic_obstacles={}, vehicles={}",
            replay.header.capabilities.provides_spatial_proxy,
            replay.header.capabilities.supports_dynamic_obstacles,
            replay.header.capabilities.supports_vehicles
        );
        println!("Totals: events={total_events}, obstacle_deltas={total_obstacles}");
    }

    ExitCode::SUCCESS
}
