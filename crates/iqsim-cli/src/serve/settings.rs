//! Validated, server-wide editor settings. A draft can use the resulting resources
//! but cannot supply its own paths or sockets.

use super::{Renderer, Result, draft, positions::Positions, relief, renderers};
use crate::backend::{Refusal, select};
use iqsim_runtime::RunOptions;
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use std::path::PathBuf;
use std::sync::Arc;

#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(super) struct Settings {
    revision: u64,
    out: String,
    library: Vec<String>,
    terrain: Option<String>,
    navigation: Option<String>,
    live_iq: Option<String>,
    positions: Option<String>,
    profile: Option<String>,
    threads: usize,
    backend: String,
    partition: String,
    finalize: String,
}

pub(super) struct Config {
    settings: Settings,
    pub renderers: Vec<Renderer>,
    pub profile: Option<iqsim_runtime::Profile>,
    pub out: PathBuf,
    pub roots: Vec<PathBuf>,
    catalog: Value,
    pub terrain: Option<relief::Relief>,
    pub navigation: Option<draft::Navigation>,
    pub live: Option<draft::LiveIq>,
    pub positions: Option<Arc<Positions>>,
}

impl Settings {
    pub fn from_args(args: &crate::Args, threads: usize) -> Self {
        let value = |name| args.value(name).map(str::to_owned);
        Self {
            revision: 0,
            out: args.value("out").unwrap_or("iqsim-editor").into(),
            library: args
                .options
                .iter()
                .filter(|(k, _)| k == "library")
                .filter_map(|(_, s)| s.clone())
                .collect(),
            terrain: value("terrain"),
            navigation: value("navigation"),
            live_iq: value("live-iq"),
            positions: value("positions"),
            profile: value("profile"),
            threads,
            backend: args.value("backend").unwrap_or("auto").into(),
            partition: args.value("partition").unwrap_or("auto").into(),
            finalize: args.value("finalize").unwrap_or("owner").into(),
        }
    }

    pub fn options(&self, current: Option<&Config>) -> std::result::Result<RunOptions, Refusal> {
        if !(1..=256).contains(&self.threads) {
            return Err(Refusal::Usage(
                "--threads needs a number from 1 to 256".into(),
            ));
        }
        let partition = self.partition.parse().map_err(Refusal::Usage)?;
        let finalize = self.finalize.parse().map_err(Refusal::Usage)?;
        // Reuse open devices for unrelated changes, including scheduling policy.
        let backend = if let Some(old) = current.filter(|c| c.settings.backend == self.backend) {
            let mut backend = old.renderers[0].options.backend.clone();
            if let Some(b) = &mut backend {
                b.partition = partition;
                b.finalize = finalize;
            }
            backend
        } else {
            select(&self.backend, partition, finalize)?
        };
        Ok(RunOptions {
            threads: self.threads,
            backend,
        })
    }

    pub fn open(mut self, options: RunOptions, current: Option<&Config>) -> Result<Config> {
        for (name, file) in [("navigation", &self.navigation), ("profile", &self.profile)] {
            if let Some(path) = file
                && !std::path::Path::new(path).is_file()
            {
                return Err(format!("--{name} {path:?}: expected an existing file").into());
            }
        }
        let profile = crate::read_profile(self.profile.as_ref().map(Into::into))?;
        let navigation = self
            .navigation
            .as_deref()
            .map(draft::Navigation::open)
            .transpose()?;
        let live = self
            .live_iq
            .as_deref()
            .map(draft::LiveIq::parse)
            .transpose()?;
        let terrain = self
            .terrain
            .as_deref()
            .map(relief::Relief::open)
            .transpose()
            .map_err(|e| format!("--terrain: {e}"))?;
        for root in &self.library {
            if !std::path::Path::new(root).is_dir() {
                return Err(format!("--library {root:?}: expected a directory").into());
            }
        }
        let roots = crate::template_roots(&self.library);
        let catalog = draft::catalog(&roots).map_err(|e| format!("--library: {e}"))?;
        let positions = match self.positions.as_deref() {
            None => None,
            Some(addr) => {
                let listener = match current.and_then(|c| c.positions.as_ref()) {
                    Some(p) if p.addr.to_string() == addr => p.clone(),
                    _ => Positions::listen(addr)?,
                };
                // Reflect the actual port when asked to bind port zero.
                self.positions = Some(listener.addr.to_string());
                Some(listener)
            }
        };
        let out = PathBuf::from(&self.out);
        std::fs::create_dir_all(&out).map_err(|e| format!("--out {}: {e}", out.display()))?;
        Ok(Config {
            out: out.canonicalize()?,
            renderers: renderers(&self.backend, options),
            settings: self,
            profile,
            roots,
            catalog,
            terrain,
            navigation,
            live,
            positions,
        })
    }
}

impl Config {
    pub fn check_revision(&self, revision: u64) -> Result<()> {
        if self.settings.revision != revision {
            return Err("Editor settings have changed. Reload this page before continuing.".into());
        }
        Ok(())
    }

    pub fn replace(&self, mut settings: Settings) -> Result<Self> {
        self.check_revision(settings.revision)?;
        settings.revision += 1;
        let options = settings.options(Some(self)).map_err(|e| match e {
            Refusal::Usage(msg) | Refusal::Unavailable(msg) => msg,
        })?;
        settings.open(options, Some(self))
    }

    pub fn describe(&self) -> Value {
        json!({"settings":self.settings,"example_navigation":example_navigation(),
            "reference":draft::reference(),"library":self.catalog,"renderers":self.renderers,
            "terrain":self.terrain.as_ref().map(|t|t.center),
            "gps":self.navigation.as_ref().map(|n|&n.starter),
            "atmospheres":self.navigation.as_ref().map(|n|&n.atmospheres),"live":self.live.is_some(),
            "positions":self.settings.positions})
    }
}

// Find the same example in a package and in a development checkout.
fn example_navigation() -> Option<PathBuf> {
    let installed = std::env::current_exe()
        .ok()
        .and_then(|bin| bin.parent().map(|p| p.join("../share/iqsim/examples/gnss")));
    installed
        .into_iter()
        .chain([PathBuf::from(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../examples/gnss"
        ))])
        .map(|dir| dir.join("brdc1800_24n_subset.24n"))
        .find(|p| p.is_file())?
        .canonicalize()
        .ok()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn serve_defaults_and_device_validation() {
        let args = crate::Args::parse(
            &[
                "--library".into(),
                "first".into(),
                "--library".into(),
                "second".into(),
            ],
            &[],
        )
        .unwrap();
        let mut settings = Settings::from_args(&args, 8);
        assert_eq!(settings.library, ["first", "second"]);
        assert_eq!(settings.backend, "auto");
        assert!(
            settings.live_iq.is_none()
                && settings.positions.is_none()
                && settings.navigation.is_none()
        );
        settings.backend = "cpu".into();
        for threads in [0, 257] {
            settings.threads = threads;
            assert!(matches!(settings.options(None), Err(Refusal::Usage(_))));
        }
        settings.threads = 1;
        settings.partition = "wrong".into();
        assert!(matches!(settings.options(None), Err(Refusal::Usage(_))));
        settings.partition = "channels".into();
        settings.finalize = "wrong".into();
        assert!(matches!(settings.options(None), Err(Refusal::Usage(_))));
        settings.finalize = "host".into();
        assert!(settings.options(None).is_ok());
    }
}
