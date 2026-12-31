//! Machine profiles: what each unit of work costs on one machine.

use serde::{Deserialize, Serialize};

/// The `schema` of a machine profile.
pub const PROFILE_SCHEMA: &str = "iqsim-machine-profile/1";

macro_rules! rates {
    ($(#[$doc:meta])* $name:ident { $($(#[$fdoc:meta])* $field:ident = $default:expr,)* }) => {
        $(#[$doc])*
        #[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
        #[serde(deny_unknown_fields)]
        pub struct $name { $($(#[$fdoc])* pub $field: f64,)* }

        impl Default for $name {
            fn default() -> Self {
                Self { $($field: $default,)* }
            }
        }

        impl $name {
            fn fields(&self) -> Vec<(&'static str, f64)> {
                vec![$((stringify!($field), self.$field),)*]
            }
        }
    };
}

rates! {
    /// What a worker thread needs per unit, in nanoseconds, while every thread is busy. The
    /// default is an eight-core desktop processor (Intel Core i7-9700KF).
    HostRates {
        /// One evaluation of a navigation satellite's exact model.
        satellite_solve = 9_500.0,
        /// One evaluation of any other link's exact model.
        solve = 3_900.0,
        /// What one evaluation of a reflected ray costs beyond a direct one.
        reflected_solve = 11_000.0,
        /// One ground post that a propagation survey samples along a ray.
        ground_post = 200.0,
        /// The same on a smooth Earth, without terrain.
        smooth_post = 210.0,
        /// One ground post around which it searches for a reflection.
        searched_post = 1_200.0,
        /// Stage 1: one tap into one point of a sampled source.
        tap = 0.72,
        /// Stage 1: eight chips into one point.
        chip_sum = 3.6,
        /// Copying one point of a window into the work list.
        point = 0.67,
        /// Building one path segment.
        path = 3_800.0,
        /// Building one pulse, its behavior apart.
        pulse = 1_400.0,
        /// Rendering one path-sample of a CW emitter.
        cw_sample = 23.0,
        /// Rendering one path-sample of a sampled source, or of filtered chips.
        sampled_sample = 41.0,
        /// Rendering one path-sample of a pulse.
        pulse_sample = 110.0,
        /// Receiver or port conversion, one sample.
        receiver_sample = 0.97,
        /// Thermal noise, one tap for one sample.
        noise_tap = 0.97,
        /// Local oscillator, one sample.
        lo_sample = 100.0,
        /// The ordered stage of a receiver on the host, one sample.
        ordered_sample = 12.0,
        /// Decimation on the host, one tap for one output.
        decimation_tap = 0.82,
        /// The behavior stage, one pulse.
        behavior_pulse = 37_000.0,
        /// Delivery to a sink, one byte.
        sink_byte = 4.0,
    }
}

rates! {
    /// What one GPU needs, in nanoseconds, as seen by the worker that calls it. The default is
    /// an NVIDIA GeForce RTX 3060.
    GpuRates {
        /// Rendering one block of one stream, without its paths.
        render_call = 77_000.0,
        /// One path-sample of a CW emitter.
        cw_sample = 0.54,
        /// One path-sample of a sampled source, with the copy of its window.
        sampled_sample = 2.8,
        /// One path-sample of a pulse.
        pulse_sample = 66.0,
        /// Eight chips into one point.
        chip_group = 0.14,
        /// The receiver's parallel stages, one block of one stream.
        receiver_call = 19_000.0,
        /// The receiver's parallel stages, one sample.
        receiver_sample = 0.32,
        /// The receiver's ordered stage, one block of one stream.
        ordered_call = 61_000.0,
        /// The receiver's ordered stage, one sample.
        ordered_sample = 1.3,
        /// Copying one byte to the GPU.
        upload_byte = 0.16,
        /// Copying one byte from the GPU.
        download_byte = 0.17,
    }
}

/// One GPU of a [`Profile`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ProfileGpu {
    /// Device id (`cuda:0`).
    pub id: String,
    /// The GPU's name.
    pub name: String,
    /// Its memory, bytes.
    pub memory_bytes: u64,
    /// Its rates.
    pub ns: GpuRates,
}

/// What a machine can do, measured by `sim bench` (contracts §34).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Profile {
    /// [`PROFILE_SCHEMA`].
    pub schema: String,
    /// Processor cores.
    pub cores: usize,
    /// Worker threads the processor's rates were measured with.
    pub threads: usize,
    /// The processor's rates.
    pub ns: HostRates,
    /// The GPUs.
    pub gpus: Vec<ProfileGpu>,
}

impl Default for Profile {
    /// Documented rates for a machine nobody measured: eight cores, no GPU.
    fn default() -> Self {
        Self {
            schema: PROFILE_SCHEMA.into(),
            cores: 8,
            threads: 8,
            ns: HostRates::default(),
            gpus: Vec::new(),
        }
    }
}

impl Profile {
    /// Parses and checks a profile written by `sim bench`.
    pub fn parse(text: &str) -> Result<Self, String> {
        #[derive(Deserialize)]
        struct Header {
            schema: Option<String>,
        }
        let header: Header =
            serde_json::from_str(text).map_err(|e| format!("not a machine profile: {e}"))?;
        match header.schema.as_deref() {
            Some(PROFILE_SCHEMA) => {}
            Some(other) => {
                return Err(format!(
                    "the profile has schema {other:?}, but this build reads {PROFILE_SCHEMA:?}; write a new one with `sim bench --profile <file>`"
                ));
            }
            None => {
                return Err(format!(
                    "not a machine profile: it has no \"schema\": {PROFILE_SCHEMA:?}; write one with `sim bench --profile <file>`"
                ));
            }
        }
        let profile: Self =
            serde_json::from_str(text).map_err(|e| format!("invalid machine profile: {e}"))?;
        profile.check()?;
        Ok(profile)
    }

    /// Reads a profile from a file.
    pub fn read(path: &std::path::Path) -> Result<Self, String> {
        let text = std::fs::read_to_string(path)
            .map_err(|e| format!("cannot read the machine profile {}: {e}", path.display()))?;
        Self::parse(&text).map_err(|e| format!("{}: {e}", path.display()))
    }

    fn check(&self) -> Result<(), String> {
        for (name, n) in [("cores", self.cores), ("threads", self.threads)] {
            if !(1..=4096).contains(&n) {
                return Err(format!("{name} must be from 1 to 4096, not {n}"));
            }
        }
        let rates = |owner: &str, fields: Vec<(&'static str, f64)>| {
            fields.into_iter().try_for_each(|(name, x)| {
                if x.is_finite() && (0.0..=1e9).contains(&x) {
                    Ok(())
                } else {
                    Err(format!("{owner}: {name} must be from 0 to 1e9 ns, not {x}"))
                }
            })
        };
        rates("the processor", self.ns.fields())?;
        for (i, g) in self.gpus.iter().enumerate() {
            if self.gpus[..i].iter().any(|o| o.id == g.id) {
                return Err(format!("{} is listed twice", g.id));
            }
            rates(&g.id, g.ns.fields())?;
        }
        Ok(())
    }
}
