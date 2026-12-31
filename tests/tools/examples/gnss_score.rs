//! CLI entry point: `gnss_score <job.json> <out.json>`.

#![forbid(unsafe_code)]

use iqsim_testtools::gnss::run_job;
use serde_json::Value;

fn run() -> Result<(), String> {
    let args: Vec<String> = std::env::args().collect();
    if args.len() != 3 {
        return Err("usage: gnss_score <job.json> <out.json>".to_string());
    }
    let job_path = &args[1];
    let out_path = &args[2];
    let job_str = std::fs::read_to_string(job_path)
        .map_err(|e| format!("failed to read job file '{job_path}': {e}"))?;
    let job_val: Value = serde_json::from_str(&job_str)
        .map_err(|e| format!("invalid JSON in job file '{job_path}': {e}"))?;
    let report = run_job(&job_val)?;
    let mut text = serde_json::to_string_pretty(&report)
        .map_err(|e| format!("failed to serialize output JSON: {e}"))?;
    text.push('\n');
    std::fs::write(out_path, text)
        .map_err(|e| format!("failed to write output file '{out_path}': {e}"))?;
    Ok(())
}

fn main() {
    if let Err(msg) = run() {
        eprintln!("gnss_score: {msg}");
        std::process::exit(1);
    }
}
