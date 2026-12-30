//! Replay bundles (contracts §22.4): a run's manifest with exactly the input files it
//! permits, in one directory that can be carried to an air-gapped machine and replayed
//! there by the same build.
//!
//! [`write_bundle`] copies the manifest, the event log (if any), the scenario source,
//! every recorded input asset and every library item into a new directory and writes
//! `bundle.json`, an index of every file with its length and SHA-256. The scenario and
//! its file inputs keep their layout relative to the deepest directory that holds all
//! of them (the recorded root), so the scenario's relative references resolve inside
//! the bundle. Library items go to `library/` laid out as a library root.
//!
//! The layout is a function of the manifest and the recorded root alone
//! (`plan_layout`), so [`verify_bundle`] requires the index to be exactly that
//! layout, and the bundle directory to hold exactly the indexed files: no other file,
//! no symbolic link, no special file.
//!
//! [`replay_bundle`] verifies the bundle, then replays the manifest with every recorded
//! input path read from its copy and library items taken only from `library/`. The
//! scenario resolved inside the bundle is compared with the run's record under the
//! recorded paths, so the manifest's identity (resolved-scenario hash, asset list,
//! output and truth hashes) is checked unchanged. Every input file the resolution read
//! must be one of the bundle's indexed files; anything else (an absolute path, a `..`
//! leading out of the bundle) fails the replay, and `write_bundle` refuses to make such
//! a bundle.

use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::io::{Read, Write};
use std::path::{Component, Path, PathBuf};

use iqsim_contracts::manifest::{AssetKind, RunManifest};
use iqsim_contracts::sha256_hex;
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};

use crate::offline::{
    PreparedReplay, ReplayReport, RunError, RunOptions, prepare_replay, render_replay,
};

/// `format` of a bundle index.
pub const BUNDLE_FORMAT: &str = "iqsim-replay-bundle/1";
/// File name of the bundle index.
pub const BUNDLE_INDEX: &str = "bundle.json";
/// Directory of the manifest and event log inside a bundle.
pub const BUNDLE_RUN_DIR: &str = "run";
/// Directory of the scenario and its file inputs inside a bundle.
pub const BUNDLE_FILES_DIR: &str = "files";
/// Directory of the library items inside a bundle (a library root).
pub const BUNDLE_LIBRARY_DIR: &str = "library";
/// The only event-log path a manifest may record (relative to the run's output).
const EVENT_LOG_PATH: &str = "run/events.jsonl";

/// What a bundled file is.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum BundleRole {
    /// The run manifest.
    Manifest,
    /// The durable event log of a controlled run.
    EventLog,
    /// The scenario source file.
    Scenario,
    /// A recorded input asset (IQ recording, grid, airframe).
    Asset,
    /// A library item.
    LibraryItem,
}

/// One file of a bundle.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BundleFile {
    /// What it is.
    pub role: BundleRole,
    /// The manifest's name for it (asset logical name, `<kind>/<name>` of a library
    /// item), or the role's name.
    pub logical_name: String,
    /// Path inside the bundle, `/`-separated, relative.
    pub path: String,
    /// Length, bytes.
    pub byte_len: u64,
    /// SHA-256, hex.
    pub sha256: String,
}

/// `bundle.json`.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BundleIndex {
    /// [`BUNDLE_FORMAT`].
    pub format: String,
    /// The run manifest's deterministic SHA-256 (what `sim run` and `sim replay` print).
    pub manifest_deterministic_sha256: String,
    /// The absolute directory the scenario and its inputs were recorded under; a
    /// recorded path `<root>/<rest>` is bundled at `files/<rest>`.
    pub recorded_root: String,
    /// Path of the scenario source inside the bundle.
    pub scenario: String,
    /// Every file, sorted by role, then path.
    pub files: Vec<BundleFile>,
}

/// What [`write_bundle`] produced.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BundleReport {
    /// The index written to `bundle.json`.
    pub index: BundleIndex,
    /// Total bytes of the bundled files.
    pub total_bytes: u64,
}

/// Maps recorded input paths to their bundle copies and back, and knows which files a
/// bundle replay may read. Paths are mapped as text: a recorded path is
/// `<recorded root>/<rest>`, its copy `<actual root>/<rest>`, where `<rest>` never
/// climbs above the root.
#[derive(Clone, Debug)]
pub(crate) struct Relocation {
    recorded_root: String,
    actual_root: String,
    /// Canonical paths of the indexed scenario and asset copies.
    allowed: BTreeSet<PathBuf>,
}

impl Relocation {
    /// `/rest` of `path` below `root` (component boundary), if it is below it.
    /// The part of `path` below `root` (`/…`), or `""` for the root itself (a terrain
    /// directory may be the bundle root, prompt 22).
    fn rest<'a>(path: &'a str, root: &str) -> Option<&'a str> {
        let root = root.trim_end_matches('/');
        let rest = path.strip_prefix(root)?;
        (rest.is_empty() || rest.starts_with('/')).then_some(rest)
    }

    /// The bundle file a recorded path is read from. A path whose `..` would climb
    /// above the recorded root is refused (in the bundle it would leave `files/`).
    pub(crate) fn to_actual(&self, recorded: &str) -> Result<PathBuf, String> {
        let rest = Self::rest(recorded, &self.recorded_root).ok_or_else(|| {
            format!(
                "{recorded} is outside the bundle's recorded root {}",
                self.recorded_root
            )
        })?;
        if climbs_out(rest) {
            return Err(format!(
                "{recorded} climbs above the bundle's recorded root {} with ..",
                self.recorded_root
            ));
        }
        Ok(PathBuf::from(format!("{}{rest}", self.actual_root)))
    }

    /// The recorded path of a file read inside the bundle; other paths are unchanged.
    pub(crate) fn to_recorded(&self, actual: &str) -> String {
        match Self::rest(actual, &self.actual_root) {
            Some(rest) => format!("{}{rest}", self.recorded_root.trim_end_matches('/')),
            None => actual.to_owned(),
        }
    }

    /// Whether the file the resolution read at `actual` is one of the bundle's indexed
    /// scenario or asset copies (textually below the files root, without climbing out,
    /// and canonically an indexed file), or a directory (the terrain directory, since
    /// prompt 22) that canonically holds one of them.
    pub(crate) fn is_bundled(&self, actual: &str) -> bool {
        Self::rest(actual, &self.actual_root).is_some_and(|rest| !climbs_out(rest))
            && fs::canonicalize(actual).is_ok_and(|real| {
                self.allowed.contains(&real)
                    || (real.is_dir() && self.allowed.iter().any(|f| f.starts_with(&real)))
            })
    }

    /// The bundle's files directory, as text.
    pub(crate) fn actual_root(&self) -> &str {
        &self.actual_root
    }
}

/// Whether a `/`-separated relative path's `..` components climb above its start.
fn climbs_out(rest: &str) -> bool {
    let mut depth: i64 = 0;
    for part in rest.split('/') {
        match part {
            "" | "." => {}
            ".." => {
                depth -= 1;
                if depth < 0 {
                    return true;
                }
            }
            _ => depth += 1,
        }
    }
    false
}

fn bundle_err(message: impl Into<String>) -> RunError {
    RunError::Replay(format!("bundle: {}", message.into()))
}

/// `path` with `.` removed and `..` applied lexically; `None` if it is relative or
/// climbs above the root.
fn normalize(path: &Path) -> Option<PathBuf> {
    if !path.is_absolute() {
        return None;
    }
    let mut out = PathBuf::from("/");
    for c in path.components() {
        match c {
            Component::RootDir | Component::CurDir => {}
            Component::ParentDir => {
                if !out.pop() {
                    return None;
                }
            }
            Component::Normal(n) => out.push(n),
            Component::Prefix(_) => return None,
        }
    }
    Some(out)
}

/// The deepest directory that holds every path (all normalized and absolute).
fn common_root(paths: &[PathBuf]) -> PathBuf {
    let mut root: Option<PathBuf> = None;
    for p in paths {
        let dir = p.parent().unwrap_or(Path::new("/")).to_path_buf();
        root = Some(match root {
            None => dir,
            Some(r) => {
                let mut common = PathBuf::new();
                for (a, b) in r.components().zip(dir.components()) {
                    if a != b {
                        break;
                    }
                    common.push(a.as_os_str());
                }
                common
            }
        });
    }
    root.unwrap_or_else(|| PathBuf::from("/"))
}

/// `/`-joined path of `rel` (normal UTF-8 components only).
fn slash_path(rel: &Path) -> Result<String, RunError> {
    let mut parts = Vec::new();
    for c in rel.components() {
        match c {
            Component::Normal(n) => parts.push(
                n.to_str()
                    .ok_or_else(|| bundle_err(format!("{} is not UTF-8", rel.display())))?
                    .to_owned(),
            ),
            _ => {
                return Err(bundle_err(format!(
                    "{} is not a plain relative path",
                    rel.display()
                )));
            }
        }
    }
    if parts.is_empty() {
        return Err(bundle_err("empty path"));
    }
    Ok(parts.join("/"))
}

/// A path as UTF-8 text, or an error: the relocation contract maps paths as text.
fn utf8(path: &Path) -> Result<&str, RunError> {
    path.to_str()
        .ok_or_else(|| bundle_err(format!("{} is not UTF-8", path.display())))
}

/// Streams `src` through SHA-256, copying it to `dest` when given (created new).
/// Returns (length, hex SHA-256). Memory use is bounded for any file size.
fn stream(src: &Path, mut dest: Option<&mut fs::File>) -> std::io::Result<(u64, String)> {
    let mut f = fs::File::open(src)?;
    let mut hasher = Sha256::new();
    let mut buf = vec![0u8; 1 << 20];
    let mut len = 0u64;
    loop {
        let n = f.read(&mut buf)?;
        if n == 0 {
            break;
        }
        hasher.update(&buf[..n]);
        if let Some(d) = dest.as_deref_mut() {
            d.write_all(&buf[..n])?;
        }
        len += n as u64;
    }
    Ok((len, hex::encode(hasher.finalize())))
}

/// Checks a file's length (when known) and SHA-256 without reading it into memory.
fn check_file(
    path: &Path,
    byte_len: Option<u64>,
    sha256: &str,
    what: &str,
) -> Result<u64, RunError> {
    let (len, sha) = stream(path, None)
        .map_err(|e| bundle_err(format!("{what} cannot be read ({}): {e}", path.display())))?;
    if byte_len.is_some_and(|l| l != len) || sha != sha256 {
        return Err(bundle_err(format!(
            "{what} ({}) differs from the run's record",
            path.display()
        )));
    }
    Ok(len)
}

/// One file of a bundle's layout, as the manifest determines it.
#[derive(Clone, Debug)]
struct Planned {
    role: BundleRole,
    logical_name: String,
    /// Path inside the bundle.
    rel: String,
    /// Where the run recorded it (`None` for the manifest and event log, which sit in
    /// the run directory).
    recorded: Option<String>,
    /// Length, if the manifest records it (the scenario source's is not recorded).
    byte_len: Option<u64>,
    sha256: String,
}

/// The layout of a bundle of `m` under `root` (or under the deepest directory holding
/// the scenario and every non-library asset), without the manifest's own entry.
/// Recorded paths that normalize to the same bundle path appear once per distinct
/// recorded path, with the same `rel`.
fn plan_layout(m: &RunManifest, root: Option<&Path>) -> Result<(PathBuf, Vec<Planned>), RunError> {
    let mut inputs = vec![(
        BundleRole::Scenario,
        "scenario".to_owned(),
        m.scenario.source_path.clone(),
        None,
        m.scenario.source_sha256.clone(),
    )];
    for a in m.assets.iter().filter(|a| a.kind != AssetKind::LibraryItem) {
        inputs.push((
            BundleRole::Asset,
            a.logical_name.clone(),
            a.resolved_path.clone(),
            Some(a.byte_len),
            a.sha256.clone(),
        ));
    }
    let mut normalized = Vec::new();
    for (_, name, recorded, _, _) in &inputs {
        let n = normalize(Path::new(recorded)).ok_or_else(|| {
            bundle_err(format!(
                "{name}: recorded path {recorded} is not an absolute path"
            ))
        })?;
        normalized.push(n);
    }
    let root = match root {
        Some(r) => r.to_path_buf(),
        None => common_root(&normalized),
    };
    utf8(&root)?;
    let mut planned = Vec::new();
    if let Some(log) = &m.event_log {
        if log.path != EVENT_LOG_PATH {
            return Err(bundle_err(format!(
                "event log path {:?} is not {EVENT_LOG_PATH}",
                log.path
            )));
        }
        planned.push(Planned {
            role: BundleRole::EventLog,
            logical_name: "event_log".to_owned(),
            rel: EVENT_LOG_PATH.to_owned(),
            recorded: None,
            byte_len: None,
            sha256: log.sha256.clone(),
        });
    }
    if let Some(rx) = &m.rx {
        for (name, sha, len) in [
            ("rx.sigmf-data", &rx.data_sha256, Some(rx.data_bytes)),
            ("rx.sigmf-meta", &rx.meta_sha256, None),
        ] {
            planned.push(Planned {
                role: BundleRole::Asset,
                logical_name: name.into(),
                rel: format!("run/{name}"),
                recorded: None,
                byte_len: len,
                sha256: sha.clone(),
            });
        }
    }
    let mut by_rel: BTreeMap<String, String> = BTreeMap::new();
    for ((role, name, recorded, len, sha), norm) in inputs.into_iter().zip(&normalized) {
        let below = norm.strip_prefix(&root).map_err(|_| {
            bundle_err(format!(
                "{name}: {recorded} is not below the recorded root {}",
                root.display()
            ))
        })?;
        let rel = format!("{BUNDLE_FILES_DIR}/{}", slash_path(below)?);
        // `..` in the recorded text must not climb above the root: in the bundle it
        // would leave `files/`.
        let rest = Relocation::rest(&recorded, utf8(&root)?);
        if rest.is_none_or(climbs_out) {
            return Err(bundle_err(format!(
                "{name}: {recorded} reaches its file through a directory above the recorded root {}, so it cannot be relocated; reference it by a plain relative path",
                root.display()
            )));
        }
        if let Some(previous) = by_rel.get(&rel)
            && *previous != sha
        {
            return Err(bundle_err(format!(
                "{name}: {recorded} is recorded with two different contents"
            )));
        }
        by_rel.insert(rel.clone(), sha.clone());
        planned.push(Planned {
            role,
            logical_name: name,
            rel,
            recorded: Some(recorded),
            byte_len: len,
            sha256: sha,
        });
    }
    for a in m.assets.iter().filter(|a| a.kind == AssetKind::LibraryItem) {
        let valid = a.logical_name.split_once('/').is_some_and(|(dir, name)| {
            iqsim_scenario::LibraryKind::from_dir(dir).is_some()
                && !name.is_empty()
                && name
                    .chars()
                    .all(|c| c.is_ascii_alphanumeric() || c == '_' || c == '-')
        });
        if !valid {
            return Err(bundle_err(format!(
                "library item name {:?} is not <kind>/<name>",
                a.logical_name
            )));
        }
        planned.push(Planned {
            role: BundleRole::LibraryItem,
            logical_name: a.logical_name.clone(),
            rel: format!("{BUNDLE_LIBRARY_DIR}/{}.toml", a.logical_name),
            recorded: Some(a.resolved_path.clone()),
            byte_len: Some(a.byte_len),
            sha256: a.sha256.clone(),
        });
    }
    Ok((root, planned))
}

/// The output directory: it must not exist, or be an empty directory.
fn create_empty_dir(out: &Path) -> Result<(), RunError> {
    if out.exists() {
        let mut entries =
            fs::read_dir(out).map_err(|e| bundle_err(format!("{}: {e}", out.display())))?;
        if entries.next().is_some() {
            return Err(bundle_err(format!(
                "{} exists and is not empty",
                out.display()
            )));
        }
    }
    fs::create_dir_all(out).map_err(|e| bundle_err(format!("{}: {e}", out.display())))
}

/// Copies `src` to the new file `dest` while hashing it; the copy is removed unless
/// the length (when known) and hash match.
fn copy_checked(
    src: &Path,
    dest: &Path,
    byte_len: Option<u64>,
    sha256: &str,
    what: &str,
) -> Result<u64, RunError> {
    if let Some(parent) = dest.parent() {
        fs::create_dir_all(parent).map_err(|e| bundle_err(format!("{}: {e}", parent.display())))?;
    }
    let mut file = fs::OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(dest)
        .map_err(|e| bundle_err(format!("{}: {e}", dest.display())))?;
    let result = stream(src, Some(&mut file))
        .map_err(|e| bundle_err(format!("{what} cannot be copied ({}): {e}", src.display())))
        .and_then(|(len, sha)| {
            if byte_len.is_some_and(|l| l != len) || sha != sha256 {
                Err(bundle_err(format!(
                    "{what} ({}) changed since the run",
                    src.display()
                )))
            } else {
                Ok(len)
            }
        });
    if result.is_err() {
        drop(file);
        let _ = fs::remove_file(dest);
    }
    result
}

/// Copies the run whose manifest is `manifest_path`, with every input it permits, into
/// the new directory `out` (which must not exist or be empty), writes `bundle.json`,
/// and checks that the bundle replays as recorded up to rendering.
///
/// Every recorded file is checked against the manifest while it is copied: the scenario
/// source, each asset (every distinct recorded path, even when two share one copy),
/// each library item (taken from the run's own `run/library` copy when it matches,
/// otherwise from its recorded path) and the event log. A run whose inputs changed
/// since it was recorded cannot be bundled, and neither can one that replay would
/// reject for an event log beside a manifest that records none.
pub fn write_bundle(manifest_path: &Path, out: &Path) -> Result<BundleReport, RunError> {
    let manifest_bytes = fs::read(manifest_path)
        .map_err(|e| bundle_err(format!("{}: {e}", manifest_path.display())))?;
    let text = String::from_utf8(manifest_bytes.clone())
        .map_err(|_| bundle_err("the manifest is not UTF-8"))?;
    let m = RunManifest::from_json(&text).map_err(RunError::Replay)?;
    let run_dir = manifest_path.parent().unwrap_or(Path::new("."));
    if m.event_log.is_none() && run_dir.join("events.jsonl").exists() {
        return Err(bundle_err(
            "an event log lies beside a manifest that records none (replay rejects this run)",
        ));
    }
    let (root, planned) = plan_layout(&m, None)?;

    create_empty_dir(out)?;
    let out_real =
        fs::canonicalize(out).map_err(|e| bundle_err(format!("{}: {e}", out.display())))?;
    utf8(&out_real)?;
    let mut files = vec![BundleFile {
        role: BundleRole::Manifest,
        logical_name: "manifest".to_owned(),
        path: format!("{BUNDLE_RUN_DIR}/manifest.json"),
        byte_len: manifest_bytes.len() as u64,
        sha256: sha256_hex(&manifest_bytes),
    }];
    let manifest_dest = out_real.join(&files[0].path);
    fs::create_dir_all(out_real.join(BUNDLE_RUN_DIR))
        .and_then(|()| fs::write(&manifest_dest, &manifest_bytes))
        .map_err(|e| bundle_err(format!("{}: {e}", manifest_dest.display())))?;
    let mut copied = BTreeSet::new();
    let mut scenario = String::new();
    for p in &planned {
        let dest = out_real.join(&p.rel);
        let what = match p.role {
            BundleRole::LibraryItem => format!("library item {}", p.logical_name),
            BundleRole::EventLog => "the event log".to_owned(),
            _ => p.logical_name.clone(),
        };
        let source = match (&p.recorded, p.role) {
            (None, BundleRole::Asset) => run_dir.join(&p.logical_name),
            (None, _) => run_dir.join("events.jsonl"),
            // The run's own byte copy first: it is what the run used.
            (Some(recorded), BundleRole::LibraryItem) => {
                let copy = run_dir
                    .join("library")
                    .join(format!("{}.toml", p.logical_name));
                if check_file(&copy, p.byte_len, &p.sha256, &what).is_ok() {
                    copy
                } else {
                    PathBuf::from(recorded)
                }
            }
            (Some(recorded), _) => PathBuf::from(recorded),
        };
        if p.role == BundleRole::Scenario {
            scenario = p.rel.clone();
        }
        let len = if copied.insert(p.rel.clone()) {
            let len = copy_checked(&source, &dest, p.byte_len, &p.sha256, &what)?;
            files.push(BundleFile {
                role: p.role,
                logical_name: p.logical_name.clone(),
                path: p.rel.clone(),
                byte_len: len,
                sha256: p.sha256.clone(),
            });
            len
        } else {
            // Another recorded path with the same copy: still check its own bytes.
            check_file(&source, p.byte_len, &p.sha256, &what)?
        };
        let _ = len;
    }
    fs::create_dir_all(out_real.join(BUNDLE_LIBRARY_DIR))
        .map_err(|e| bundle_err(format!("{}: {e}", out_real.display())))?;
    files.sort_by(|a, b| (a.role, &a.path).cmp(&(b.role, &b.path)));
    let total_bytes = files.iter().map(|f| f.byte_len).sum();
    let index = BundleIndex {
        format: BUNDLE_FORMAT.to_owned(),
        manifest_deterministic_sha256: m.deterministic_sha256(),
        recorded_root: utf8(&root)?.to_owned(),
        scenario,
        files,
    };
    let mut json = serde_json::to_string_pretty(&index).expect("index serializes");
    json.push('\n');
    fs::write(out_real.join(BUNDLE_INDEX), json)
        .map_err(|e| bundle_err(format!("{}: {e}", out_real.display())))?;

    // The bundle must replay by itself: open it as replay does now, rather than find
    // out on the air-gapped machine (for example an input named by an absolute path,
    // or reached through a symbolic link).
    open_bundle(&out_real).map_err(|e| {
        bundle_err(format!(
            "the bundle in {} does not resolve as the run did, so it cannot replay ({e}). Reference inputs by plain paths relative to the scenario, without symbolic links",
            out_real.display()
        ))
    })?;
    Ok(BundleReport { index, total_bytes })
}

/// Every regular file under `dir`, as `/`-separated relative paths; an error for a
/// symbolic link or any other non-file, non-directory entry.
fn walk(dir: &Path, base: &Path, out: &mut BTreeSet<String>) -> Result<(), RunError> {
    let entries = fs::read_dir(dir).map_err(|e| bundle_err(format!("{}: {e}", dir.display())))?;
    for entry in entries {
        let entry = entry.map_err(|e| bundle_err(format!("{}: {e}", dir.display())))?;
        let path = entry.path();
        let kind = fs::symlink_metadata(&path)
            .map_err(|e| bundle_err(format!("{}: {e}", path.display())))?
            .file_type();
        let rel = slash_path(path.strip_prefix(base).expect("under the bundle"))?;
        if kind.is_dir() {
            walk(&path, base, out)?;
        } else if kind.is_file() {
            out.insert(rel);
        } else {
            return Err(bundle_err(format!(
                "{rel} is a symbolic link or special file; a bundle holds plain files only"
            )));
        }
    }
    Ok(())
}

/// Reads and verifies a bundle: `bundle.json`, the manifest, and that the index is
/// exactly the layout the manifest determines under the recorded root and lists
/// exactly the plain files the directory holds, each with its length and SHA-256.
/// Returns the index and the canonical bundle directory.
pub fn verify_bundle(dir: &Path) -> Result<(BundleIndex, PathBuf), RunError> {
    let dir = fs::canonicalize(dir)
        .map_err(|e| bundle_err(format!("{} cannot be opened: {e}", dir.display())))?;
    utf8(&dir)?;
    // The whole tree first: plain files and directories only.
    let mut present = BTreeSet::new();
    walk(&dir, &dir, &mut present)?;
    let index_path = dir.join(BUNDLE_INDEX);
    if !present.remove(BUNDLE_INDEX) {
        return Err(bundle_err(format!(
            "no {BUNDLE_INDEX} in {}",
            dir.display()
        )));
    }
    let text = fs::read_to_string(&index_path)
        .map_err(|e| bundle_err(format!("{}: {e}", index_path.display())))?;
    let index: BundleIndex = serde_json::from_str(&text)
        .map_err(|e| bundle_err(format!("{}: {e}", index_path.display())))?;
    if index.format != BUNDLE_FORMAT {
        return Err(bundle_err(format!(
            "format {:?} is not {BUNDLE_FORMAT}",
            index.format
        )));
    }
    let root = Path::new(&index.recorded_root);
    if normalize(root).as_deref() != Some(root) {
        return Err(bundle_err(format!(
            "recorded root {} is not a normalized absolute path",
            index.recorded_root
        )));
    }
    let mut listed = BTreeSet::new();
    for f in &index.files {
        if slash_path(Path::new(&f.path)).ok().as_deref() != Some(f.path.as_str()) {
            return Err(bundle_err(format!(
                "{:?} is not a plain relative path",
                f.path
            )));
        }
        if !listed.insert(f.path.clone()) {
            return Err(bundle_err(format!("{} is listed twice", f.path)));
        }
    }
    if listed != present {
        let extra: Vec<_> = present.difference(&listed).cloned().collect();
        let missing: Vec<_> = listed.difference(&present).cloned().collect();
        return Err(bundle_err(format!(
            "the index does not list exactly the bundle's files (unlisted: {extra:?}; missing: {missing:?})"
        )));
    }
    for f in &index.files {
        check_file(&dir.join(&f.path), Some(f.byte_len), &f.sha256, &f.path)?;
    }
    // The manifest, then the layout it determines: the index must be exactly that.
    let manifest = index
        .files
        .iter()
        .filter(|f| f.role == BundleRole::Manifest)
        .collect::<Vec<_>>();
    let [manifest] = manifest.as_slice() else {
        return Err(bundle_err("the index must list exactly one manifest"));
    };
    let manifest_rel = format!("{BUNDLE_RUN_DIR}/manifest.json");
    if manifest.path != manifest_rel {
        return Err(bundle_err(format!("the manifest is at {}", manifest.path)));
    }
    let text = fs::read_to_string(dir.join(&manifest_rel))
        .map_err(|e| bundle_err(format!("{manifest_rel}: {e}")))?;
    let m = RunManifest::from_json(&text).map_err(RunError::Replay)?;
    let (_, planned) = plan_layout(&m, Some(root))?;
    let mut expected: BTreeMap<&str, &Planned> = BTreeMap::new();
    for p in &planned {
        expected.entry(p.rel.as_str()).or_insert(p);
    }
    let others: Vec<_> = index
        .files
        .iter()
        .filter(|f| f.role != BundleRole::Manifest)
        .collect();
    if others.len() != expected.len() {
        return Err(bundle_err(
            "the index does not list exactly the files the manifest permits",
        ));
    }
    for f in others {
        let Some(p) = expected.get(f.path.as_str()) else {
            return Err(bundle_err(format!(
                "{} is not a file the manifest permits",
                f.path
            )));
        };
        if p.role != f.role || p.sha256 != f.sha256 || p.byte_len.is_some_and(|l| l != f.byte_len) {
            return Err(bundle_err(format!(
                "{} differs from the manifest's record",
                f.path
            )));
        }
    }
    let scenario = planned
        .iter()
        .find(|p| p.role == BundleRole::Scenario)
        .expect("the layout has a scenario");
    if index.scenario != scenario.rel {
        return Err(bundle_err(format!(
            "the index names scenario {}, the manifest's is {}",
            index.scenario, scenario.rel
        )));
    }
    Ok((index, dir))
}

/// Verifies a bundle and every check replay makes before rendering.
fn open_bundle(dir: &Path) -> Result<PreparedReplay, RunError> {
    let (index, dir) = verify_bundle(dir)?;
    let manifest_path = dir.join(BUNDLE_RUN_DIR).join("manifest.json");
    let files_root = dir.join(BUNDLE_FILES_DIR);
    let mut allowed = BTreeSet::new();
    for f in index
        .files
        .iter()
        .filter(|f| matches!(f.role, BundleRole::Scenario | BundleRole::Asset))
    {
        let real = fs::canonicalize(dir.join(&f.path))
            .map_err(|e| bundle_err(format!("{}: {e}", f.path)))?;
        allowed.insert(real);
    }
    let relocation = Relocation {
        recorded_root: index.recorded_root.clone(),
        actual_root: utf8(&files_root)?.to_owned(),
        allowed,
    };
    let prepared = prepare_replay(
        &manifest_path,
        Some(&dir.join(BUNDLE_LIBRARY_DIR)),
        Some(&relocation),
    )?;
    if prepared.manifest.deterministic_sha256() != index.manifest_deterministic_sha256 {
        return Err(bundle_err(
            "the manifest's deterministic hash differs from the index",
        ));
    }
    Ok(prepared)
}

/// Replays the run in bundle `dir` ([`write_bundle`]): verifies the bundle, reads every
/// recorded input from its copy and library items only from the bundle, then
/// re-renders and compares as [`crate::replay`] does. The build must be the one that
/// made the run.
pub fn replay_bundle(dir: &Path, options: RunOptions) -> Result<ReplayReport, RunError> {
    let prepared = open_bundle(dir)?;
    render_replay(prepared, options)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn relocation(recorded: &str, actual: &str) -> Relocation {
        Relocation {
            recorded_root: recorded.to_owned(),
            actual_root: actual.to_owned(),
            allowed: BTreeSet::new(),
        }
    }

    #[test]
    fn normalize_applies_dots_lexically() {
        assert_eq!(
            normalize(Path::new("/a/./b/../c")),
            Some(PathBuf::from("/a/c"))
        );
        assert_eq!(normalize(Path::new("/..")), None);
        assert_eq!(normalize(Path::new("a/b")), None);
    }

    #[test]
    fn common_root_is_the_deepest_shared_directory() {
        let p = |s: &str| PathBuf::from(s);
        assert_eq!(common_root(&[p("/w/s.toml")]), p("/w"));
        assert_eq!(
            common_root(&[p("/w/ex/s.toml"), p("/w/ex/iq/a.data"), p("/w/air/b.toml")]),
            p("/w")
        );
        assert_eq!(common_root(&[p("/a/x"), p("/b/y")]), p("/"));
    }

    #[test]
    fn relocation_maps_text_both_ways() {
        let r = relocation("/w", "/tmp/b/files");
        assert_eq!(
            r.to_actual("/w/ex/../air/x.toml").unwrap(),
            PathBuf::from("/tmp/b/files/ex/../air/x.toml")
        );
        assert_eq!(r.to_recorded("/tmp/b/files/ex/./x"), "/w/ex/./x");
        assert_eq!(r.to_recorded("/elsewhere/x"), "/elsewhere/x");
        // A sibling with the same prefix text is not below the root.
        assert!(r.to_actual("/wx/a").is_err());
        assert_eq!(r.to_recorded("/tmp/b/filesx/a"), "/tmp/b/filesx/a");
        // `..` above the root would leave the bundle's files directory.
        assert!(r.to_actual("/w/../../etc/x").is_err());
        assert!(r.to_actual("/w/a/../../w/x").is_err());
        // The filesystem root as recorded root.
        let r = relocation("/", "/tmp/b/files");
        assert_eq!(
            r.to_actual("/a/b").unwrap(),
            PathBuf::from("/tmp/b/files/a/b")
        );
        assert_eq!(r.to_recorded("/tmp/b/files/a/b"), "/a/b");
    }

    #[test]
    fn climbing_is_counted_per_component() {
        assert!(!climbs_out("/a/../b"));
        assert!(!climbs_out("/a/./b/.."));
        assert!(climbs_out("/../a"));
        assert!(climbs_out("/a/../../a"));
    }

    #[test]
    fn slash_paths_are_plain() {
        assert_eq!(slash_path(Path::new("a/b.toml")).unwrap(), "a/b.toml");
        assert!(slash_path(Path::new("../a")).is_err());
        assert!(slash_path(Path::new("/a")).is_err());
        assert!(slash_path(Path::new("")).is_err());
    }

    #[test]
    fn ground_table_replay_preflight_and_relocation() {
        use iqsim_contracts::canonical_sha256;
        use serde_json::json;

        let root = std::env::temp_dir().join(format!("iqsim-ground-bundle-{}", std::process::id()));
        let _ = fs::remove_dir_all(&root);
        let input = root.join("input");
        let source = input.join("scenario.toml");
        let path = input.join("local/ground.json");
        fs::create_dir_all(path.parent().unwrap()).unwrap();
        let minimal = include_str!("../../../examples/minimal.toml");
        let table = r#"{"format":"iqsim-ground/1","rows":[
            {"frequency":"1 GHz","epsilon_r":4,"sigma_s_m":0.01},
            {"frequency":"1180 MHz","epsilon_r":6,"sigma_s_m":0.03}]}"#;
        fs::write(&path, table).unwrap();
        fs::write(
            &source,
            format!("{minimal}\n[propagation.reflection]\ntable={{path='local/ground.json'}}"),
        )
        .unwrap();
        let out = root.join("out");
        let m = crate::run_offline(&source, &out, RunOptions::default()).unwrap();
        let manifest = out.join("run/manifest.json");
        assert_eq!(m.assets.len(), 1);
        let a = &m.assets[0];
        assert_eq!(a.kind, AssetKind::GroundTable);
        assert_eq!(a.logical_name, "propagation.reflection.table");
        assert_eq!(a.format, "iqsim-ground/1");
        assert_eq!(a.sha256, sha256_hex(table.as_bytes()));
        assert_eq!(a.byte_len, table.len() as u64);
        let record = &m.scenario.resolved["propagation"]["reflection"]["ground"];
        assert_eq!(record["path"], a.resolved_path);
        assert_eq!(record["sha256"], a.sha256);
        assert_eq!(
            record["metadata"]["range_uhz"],
            json!([1_000_000_000_000_000_i64, 1_180_000_000_000_000_i64])
        );
        assert_eq!(
            a.metadata_sha256,
            Some(canonical_sha256(&record["metadata"]))
        );
        let preflight = || prepare_replay(&manifest, None, None);
        let mut edited = m.clone();
        edited.assets[0].metadata_sha256 = None;
        fs::write(&manifest, edited.to_json()).unwrap();
        assert!(matches!(preflight(), Err(RunError::Replay(e)) if e.contains("asset list")));
        fs::write(&manifest, m.to_json()).unwrap();
        preflight().unwrap();

        let direct_replay = crate::replay(&manifest, RunOptions::default()).unwrap();
        assert_eq!(direct_replay.outputs_matched, m.outputs.len());
        assert_eq!(direct_replay.deterministic_sha256, m.deterministic_sha256());

        let bundle = root.join("bundle");
        write_bundle(&manifest, &bundle).unwrap();
        fs::write(&path, table.replace(":4,", ":3,")).unwrap();
        assert!(
            matches!(preflight(), Err(RunError::Replay(e)) if e.contains("table") && e.contains("changed"))
        );
        assert_ne!(
            canonical_sha256(&json!(crate::load_scenario(&source).unwrap().resolved)),
            m.scenario.resolved_sha256
        );
        fs::remove_file(&path).unwrap();
        assert!(
            matches!(preflight(), Err(RunError::Replay(e)) if e.contains("table") && e.contains("missing"))
        );
        fs::remove_dir_all(input).unwrap();
        let moved = root.join("moved");
        fs::rename(bundle, &moved).unwrap();
        let prepared = open_bundle(&moved).unwrap();
        let r = prepared.resolved.propagation.unwrap().reflection.unwrap();
        assert_eq!(r.ground.at(1_090_000_000_000_000).unwrap().epsilon_r(), 5.0);
        let bundle_replay = replay_bundle(&moved, RunOptions::default()).unwrap();
        assert_eq!(bundle_replay.outputs_matched, m.outputs.len());
        assert_eq!(bundle_replay.deterministic_sha256, m.deterministic_sha256());
        let copy = moved.join("files/local/ground.json");
        fs::write(&copy, table.replace(":4,", ":3,")).unwrap();
        assert!(open_bundle(&moved).is_err());
        fs::remove_file(copy).unwrap();
        assert!(open_bundle(&moved).is_err());
        fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn ionex_replay_and_relocation() {
        let root = std::env::temp_dir().join(format!("iqsim-ionex-bundle-{}", std::process::id()));
        let _ = fs::remove_dir_all(&root);
        let input = root.join("input");
        let source = input.join("scenario.toml");
        let path = input.join("local/maps.26i");
        fs::create_dir_all(path.parent().unwrap()).unwrap();
        let maps = include_str!("../../iqsim-geo/tests/data/synthetic.ionex");
        let base = include_str!("../../../examples/minimal.toml");
        fs::write(&path, maps).unwrap();
        let text = format!("{base}\n[atmosphere.ionosphere]\nionex={{path='local/maps.26i'}}");
        let template = iqsim_scenario::instantiate_template(&text, &input, "demo").unwrap();
        assert!(template.contains(path.to_str().unwrap()));
        fs::write(&source, text).unwrap();
        let out = root.join("out");
        let m = crate::run_offline(&source, &out, RunOptions::default()).unwrap();
        let manifest = out.join("run/manifest.json");
        let [asset] = m.assets.as_slice() else {
            panic!()
        };
        assert_eq!(asset.kind, AssetKind::IonexMap);
        assert_eq!(asset.logical_name, "atmosphere.ionosphere.ionex");
        assert_eq!(asset.format, "ionex/1");
        assert_eq!(asset.byte_len, maps.len() as u64);
        assert_eq!(asset.sha256, sha256_hex(maps.as_bytes()));
        assert_eq!(
            m.scenario.resolved["atmosphere"]["ionosphere"]["path"],
            asset.resolved_path
        );
        let bundle = root.join("bundle");
        write_bundle(&manifest, &bundle).unwrap();
        fs::write(&path, maps.replace("Synthetic", "synthetic")).unwrap();
        assert!(
            matches!(crate::replay(&manifest,RunOptions::default()),Err(RunError::Replay(e)) if e.contains("changed") && e.contains("ionex"))
        );
        fs::remove_dir_all(input).unwrap();
        let moved = root.join("moved");
        fs::rename(bundle, &moved).unwrap();
        let replay = replay_bundle(&moved, RunOptions::default()).unwrap();
        assert_eq!(replay.outputs_matched, m.outputs.len());
        assert_eq!(replay.deterministic_sha256, m.deterministic_sha256());
        fs::remove_dir_all(root).unwrap();
    }
}
