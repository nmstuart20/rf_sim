//! Stateful CPU orchestration and ordered block execution.
//! Per the plan section "Architecture", this crate connects resolved scenarios,
//! behavior, geometry, work-list construction, rendering, receiver state, and sinks.
//! It owns shared commit-boundary admission, event logging, and verified replay
//! without depending on transport adapters or hardware integration.
//!
//! Dependencies: iqsim-core, iqsim-units, iqsim-contracts, iqsim-scenario, iqsim-geo, iqsim-antenna, iqsim-terrain, iqsim-behavior, iqsim-waveform, iqsim-worklist, iqsim-render, iqsim-receiver, iqsim-io.

#![forbid(unsafe_code)]

pub mod antenna;
pub mod atmosphere;
pub mod bench;
pub mod bundle;
pub mod clocks;
pub mod dry_run;
pub mod estimate;
pub mod exports;
pub mod geometry;
pub mod gnss;
pub mod hil;
pub mod link;
pub mod offline;
pub mod partition;
pub mod path_delays;
pub mod pipeline;
pub mod plan;
pub mod propagation;
pub mod reflection;
pub mod relay;
pub mod rx;
pub mod scene;
mod sinks;
pub mod terrain;
pub mod trajectory;

pub use bundle::{BundleIndex, BundleReport, replay_bundle, verify_bundle, write_bundle};
pub use dry_run::{DryRunOptions, DryRunReport, dry_run};
pub use estimate::Profile;
pub use offline::{
    ATMOSPHERE_TRUTH_SCHEMA_VERSION, GNSS_TRUTH_SCHEMA_VERSION, GeometryLog, LIBRARY_ITEM_FORMAT,
    LoadedScenario, PathFitSummary, PreparedRun, RayFitSummary, ReplayReport, RunBackend, RunError,
    RunOptions, TRUTH_SCHEMA_VERSION, build_identity, check_realtime_budget, load_scenario,
    load_scenario_with, prepare_run, register_cuda_build, register_uhd_build, replay, replay_with,
    run_controlled, run_offline, run_realtime, truth_record,
};
pub use pipeline::{DeviceSet, Pipeline, PipelineResult, PipelineStatus};
pub use plan::{
    ResolveError, ResolvedLibrary, ResolvedLibraryItem, ResolvedScenario, RunPlan, StreamPlan,
    resolve,
};
