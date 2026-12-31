//! Library items and their expansion into a scenario (contracts §20).
//!
//! A library item is a TOML file `<root>/<kind dir>/<name>.toml` on the library
//! search path. It holds `schema_version = 1`, an optional `description` and one table
//! named after its kind, which is a partial scenario table:
//!
//! | kind | directory | table | used by |
//! | --- | --- | --- | --- |
//! | platform template | `platforms/` | `[platform]` | `template = "<name>"` on a platform |
//! | antenna | `antennas/` | `[antenna]` | a mount, control-antenna or array-element name, or `preset` on an `[[antennas]]` entry |
//! | waveform preset | `waveforms/` | `[waveform]` | an emitter's `waveform = "<name>"` |
//! | receiver profile | `receivers/` | `[receiver]` | `profile = "<name>"` on a receiver |
//! | emitter preset | `emitters/` | `[emitter]` | `preset = "<name>"` on an emitter (interrogator and transponder presets) |
//!
//! Expansion merges each item under the table that references it, before the strict
//! typed parse, so every check that applies to a hand-written scenario applies to the
//! expanded one, and a diagnostic points into whichever file supplied the value
//! ([`Sources`]).
//!
//! **Merge rule.** The referencing table wins. Tables merge key by key, recursively.
//! Two non-empty arrays whose elements are all tables with a string `name` (mounts,
//! channels, a template's emitters) merge element by element by name: the library's
//! order first, then the scenario's new names in their order. Every other value
//! (scalars, other arrays, an empty array, a table against a scalar) is replaced by
//! the scenario's. So `mounts = []` clears a template's mounts.
//!
//! **Resolution order.** Only the scenario's `[library] paths` are searched, in order,
//! each relative to the scenario file's directory unless absolute. The first root that
//! has `<kind dir>/<name>.toml` wins; later ones are shadowed. A name declared in the
//! scenario itself (an `[[antennas]]` entry, the built-in `isotropic`, a built-in
//! waveform) is never looked up. Replay may substitute an explicit bundle for the
//! search path ([`LibrarySearch::Only`]).

use std::borrow::Cow;
use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::ops::Range;
use std::path::{Path, PathBuf};

use serde::Deserialize;
use toml::Spanned;
use toml::de::{DeArray, DeTable, DeValue};

use crate::diagnostic::{Diagnostic, Sources};
use crate::model::Scenario;

type Span = Range<usize>;
type Value<'t> = Spanned<DeValue<'t>>;
type Key<'t> = Spanned<Cow<'t, str>>;

/// The library file format version this build reads.
pub const LIBRARY_SCHEMA_VERSION: u32 = 1;

/// The built-in waveforms. Any other plain name is a waveform preset.
pub const BUILTIN_WAVEFORMS: [&str; 17] = [
    "relay",
    "dvb_s2",
    "am",
    "fm",
    "psk",
    "qam",
    "radar",
    "dme",
    "adsb",
    "mode_s_reply",
    "cw",
    "multitone",
    "sdr_rx",
    "iq_file",
    "pulse",
    "mode_ac_interrogation",
    "mode_ac_reply",
];

/// Passes before expansion gives up (each pass loads at least one new file, and an
/// item can only reference items of other kinds, so real chains are a few deep).
const MAX_PASSES: usize = 64;

/// The kinds of library item.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum LibraryKind {
    /// Airframe, mounts and default emitters of a platform.
    Platform,
    /// An antenna definition.
    Antenna,
    /// A built-in waveform with its parameters.
    Waveform,
    /// A receiver's clocks, LO and channels.
    Receiver,
    /// An emitter's frequency, power, behavior, waveform and behavior settings.
    Emitter,
}

impl LibraryKind {
    /// Every kind, in directory order.
    pub const ALL: [Self; 5] = [
        Self::Antenna,
        Self::Emitter,
        Self::Platform,
        Self::Receiver,
        Self::Waveform,
    ];

    /// The directory under a library root.
    pub fn dir(self) -> &'static str {
        match self {
            Self::Platform => "platforms",
            Self::Antenna => "antennas",
            Self::Waveform => "waveforms",
            Self::Receiver => "receivers",
            Self::Emitter => "emitters",
        }
    }

    /// The item table's name in the file.
    pub fn table(self) -> &'static str {
        match self {
            Self::Platform => "platform",
            Self::Antenna => "antenna",
            Self::Waveform => "waveform",
            Self::Receiver => "receiver",
            Self::Emitter => "emitter",
        }
    }

    /// What diagnostics call it.
    pub fn noun(self) -> &'static str {
        match self {
            Self::Platform => "platform template",
            Self::Antenna => "library antenna",
            Self::Waveform => "waveform preset",
            Self::Receiver => "receiver profile",
            Self::Emitter => "emitter preset",
        }
    }

    /// The kind stored in `dir`, if any.
    pub fn from_dir(dir: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|k| k.dir() == dir)
    }
}

/// A library file a scenario used, with its exact bytes.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct LibraryFile {
    /// Its kind.
    pub kind: LibraryKind,
    /// The name it was referenced by.
    pub name: String,
    /// Where it was found (search root joined with `<kind dir>/<name>.toml`).
    pub path: PathBuf,
    /// The file's bytes.
    pub bytes: Vec<u8>,
}

impl LibraryFile {
    /// `<kind dir>/<name>`: the manifest's logical name and the path in a bundle
    /// (without `.toml`).
    pub fn logical_name(&self) -> String {
        format!("{}/{}", self.kind.dir(), self.name)
    }
}

/// Where library items are looked up.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum LibrarySearch {
    /// The scenario's `[library] paths`, relative to the scenario file's directory.
    Scenario,
    /// Only these roots, ignoring the scenario's paths (replay from a bundle).
    Only(Vec<PathBuf>),
}

/// Whether `name` is a plain identifier (the only names library items have).
pub(crate) fn is_ident(name: &str) -> bool {
    crate::ident::check(name, false).is_ok()
}

// ---- loading: files on the search path ----

/// A library file looked up on the search path.
enum Stored {
    /// Not on the search path.
    Missing,
    /// Found but unreadable or not UTF-8.
    Failed { path: PathBuf, message: String },
    /// Found and added to the sources at `start`; later roots holding the same item
    /// (shadowed) are listed.
    Found {
        path: PathBuf,
        bytes: Vec<u8>,
        source: usize,
        shadowed: Vec<PathBuf>,
    },
}

#[derive(Default)]
struct Store {
    files: BTreeMap<(LibraryKind, String), Stored>,
}

impl Store {
    fn load(&mut self, kind: LibraryKind, name: &str, roots: &[PathBuf], sources: &mut Sources) {
        let mut stored = Stored::Missing;
        let file = |root: &PathBuf| root.join(kind.dir()).join(format!("{name}.toml"));
        for (i, root) in roots.iter().enumerate() {
            let path = file(root);
            if !path.is_file() {
                continue;
            }
            // The same file reached through another root (a root listed twice, or
            // one nested in another) shadows nothing.
            let real = |p: &PathBuf| fs::canonicalize(p).unwrap_or_else(|_| p.clone());
            let mut seen = vec![real(&path)];
            let mut shadowed = Vec::new();
            for other in roots[i + 1..].iter().map(file).filter(|p| p.is_file()) {
                let r = real(&other);
                if !seen.contains(&r) {
                    seen.push(r);
                    shadowed.push(other);
                }
            }
            stored = match fs::read(&path) {
                Err(e) => Stored::Failed {
                    message: format!("cannot be read: {e}"),
                    path,
                },
                Ok(bytes) => match String::from_utf8(bytes.clone()) {
                    Err(_) => Stored::Failed {
                        message: "is not UTF-8".to_owned(),
                        path,
                    },
                    Ok(text) => {
                        let source = sources.files().len();
                        sources.add(path.display().to_string(), text);
                        Stored::Found {
                            path,
                            bytes,
                            source,
                            shadowed,
                        }
                    }
                },
            };
            break;
        }
        self.files.insert((kind, name.to_owned()), stored);
    }
}

// ---- one expansion pass ----

/// A stored file as this pass sees it.
enum Parsed<'t> {
    Missing,
    Failed(String),
    /// Diagnostics not yet reported (the first lookup reports them).
    Bad(Vec<Diagnostic>),
    Ok(DeTable<'t>),
}

struct Catalog<'t> {
    roots: &'t [PathBuf],
    items: BTreeMap<(LibraryKind, String), Parsed<'t>>,
    /// Looked up, not yet loaded: the next pass needs them.
    requested: BTreeSet<(LibraryKind, String)>,
    /// Looked up and found (whatever their content).
    used: BTreeSet<(LibraryKind, String)>,
    diags: Vec<Diagnostic>,
    /// Length of the scenario file: a span below it is the scenario's.
    scenario_len: usize,
}

impl<'t> Catalog<'t> {
    fn build(store: &Store, sources: &'t Sources, roots: &'t [PathBuf]) -> Self {
        let mut items = BTreeMap::new();
        for (key, stored) in &store.files {
            let parsed = match stored {
                Stored::Missing => Parsed::Missing,
                Stored::Failed { path, message } => {
                    Parsed::Failed(format!("{} {message}", path.display()))
                }
                Stored::Found { source, .. } => {
                    let f = &sources.files()[*source];
                    parse_item(key.0, &f.text, f.start)
                }
            };
            items.insert(key.clone(), parsed);
        }
        Self {
            roots,
            items,
            requested: BTreeSet::new(),
            used: BTreeSet::new(),
            diags: Vec::new(),
            scenario_len: sources.files()[0].text.len(),
        }
    }

    fn has_roots(&self) -> bool {
        !self.roots.is_empty()
    }

    fn error(&mut self, span: Span, message: impl Into<String>) {
        self.diags.push(Diagnostic::new(span, message));
    }

    fn searched(&self) -> String {
        self.roots
            .iter()
            .map(|r| r.display().to_string())
            .collect::<Vec<_>>()
            .join(", ")
    }

    /// The item table of `kind` `name`, referenced at `at`.
    fn get(&mut self, kind: LibraryKind, name: &str, at: Span) -> Option<DeTable<'t>> {
        if let Err(why) = crate::ident::check(name, false) {
            self.error(
                at,
                format!("{} names are plain identifiers: {why}", kind.noun()),
            );
            return None;
        }
        if !self.has_roots() {
            self.error(
                at,
                format!(
                    "{} \"{name}\" cannot be looked up: the scenario has no [library] paths",
                    kind.noun()
                ),
            );
            return None;
        }
        let key = (kind, name.to_owned());
        let searched = self.searched();
        match self.items.get_mut(&key) {
            None => {
                self.requested.insert(key);
                None
            }
            Some(Parsed::Missing) => {
                self.error(
                    at,
                    format!(
                        "unknown {} \"{name}\": no {}/{name}.toml on the library path (searched {searched})",
                        kind.noun(),
                        kind.dir()
                    ),
                );
                None
            }
            Some(Parsed::Failed(message)) => {
                let message = format!("{} \"{name}\": {message}", kind.noun());
                self.used.insert(key);
                self.error(at, message);
                None
            }
            Some(Parsed::Bad(diags)) => {
                let diags = std::mem::take(diags);
                self.used.insert(key);
                self.diags.extend(diags);
                None
            }
            Some(Parsed::Ok(table)) => {
                let table = table.clone();
                self.used.insert(key);
                Some(table)
            }
        }
    }

    /// Reports each of `keys` that `item` (of `kind`) sets.
    fn forbid(&mut self, kind: LibraryKind, item: &DeTable<'t>, keys: &[(&str, &str)]) {
        for (key, why) in keys {
            if let Some((k, _)) = item.get_key_value(*key) {
                self.error(
                    k.span(),
                    format!("a {} cannot set `{key}`: {why}", kind.noun()),
                );
            }
        }
    }
}

/// Parses library file `text` (starting at `start` in the span space) and returns its
/// item table, checked against the file format.
fn parse_item(kind: LibraryKind, text: &str, start: usize) -> Parsed<'_> {
    let at_start = || start..start;
    let table = match DeTable::parse(text) {
        Ok(t) => t,
        Err(e) => {
            let mut d = Diagnostic::from_toml(&e);
            d.span = Some(
                d.span
                    .map_or_else(at_start, |s| s.start + start..s.end + start),
            );
            return Parsed::Bad(vec![d]);
        }
    };
    let mut diags = Vec::new();
    let mut item = None;
    let mut version = false;
    for (k, v) in shift_table(table.into_inner(), start) {
        let span = k.span();
        match k.get_ref().as_ref() {
            "schema_version" => {
                version = true;
                let ok = matches!(v.get_ref(), DeValue::Integer(i)
                    if i.radix() == 10 && i.as_str() == LIBRARY_SCHEMA_VERSION.to_string());
                if !ok {
                    diags.push(Diagnostic::new(
                        v.span(),
                        format!(
                            "this build reads library schema_version = {LIBRARY_SCHEMA_VERSION}"
                        ),
                    ));
                }
            }
            "description" => {
                if !v.get_ref().is_str() {
                    diags.push(Diagnostic::new(v.span(), "`description` is a string"));
                }
            }
            key if key == kind.table() => match v.into_inner() {
                DeValue::Table(t) => item = Some(t),
                _ => diags.push(Diagnostic::new(
                    span,
                    format!("`{key}` is a table of {} fields", kind.noun()),
                )),
            },
            key => {
                let message = match LibraryKind::ALL.into_iter().find(|o| o.table() == key) {
                    Some(other) => format!(
                        "this file defines a {} but is in {}/; move it to {}/",
                        other.noun(),
                        kind.dir(),
                        other.dir()
                    ),
                    None => format!(
                        "unknown key `{key}` in a library file (it has schema_version, description and a [{}] table)",
                        kind.table()
                    ),
                };
                diags.push(Diagnostic::new(span, message));
            }
        }
    }
    if !version {
        diags.push(Diagnostic::new(
            at_start(),
            format!("a library file needs schema_version = {LIBRARY_SCHEMA_VERSION}"),
        ));
    }
    match item {
        Some(t) if diags.is_empty() => Parsed::Ok(t),
        None if diags.is_empty() => Parsed::Bad(vec![Diagnostic::new(
            at_start(),
            format!("a file in {}/ needs a [{}] table", kind.dir(), kind.table()),
        )]),
        _ => Parsed::Bad(diags),
    }
}

fn shift_span(span: Span, by: usize) -> Span {
    span.start + by..span.end + by
}

fn shift<'t>(v: Value<'t>, by: usize) -> Value<'t> {
    let span = shift_span(v.span(), by);
    let inner = match v.into_inner() {
        DeValue::Array(a) => {
            let mut out = DeArray::new();
            for e in a {
                out.push(shift(e, by));
            }
            DeValue::Array(out)
        }
        DeValue::Table(t) => DeValue::Table(shift_table(t, by)),
        other => other,
    };
    Spanned::new(span, inner)
}

fn shift_table(t: DeTable<'_>, by: usize) -> DeTable<'_> {
    let mut out = DeTable::new();
    for (k, v) in t {
        let span = shift_span(k.span(), by);
        out.insert(Spanned::new(span, k.into_inner()), shift(v, by));
    }
    out
}

fn key<'t>(name: &'static str, span: Span) -> Key<'t> {
    Spanned::new(span, Cow::Borrowed(name))
}

fn string<'t>(text: String, span: Span) -> Value<'t> {
    Spanned::new(span, DeValue::String(Cow::Owned(text)))
}

fn as_str<'a>(v: &'a Value<'_>) -> Option<&'a str> {
    v.get_ref().as_str()
}

/// The `name` string of an array element, if it is a table with one.
fn element_name<'a>(v: &'a Value<'_>) -> Option<&'a str> {
    v.get_ref()
        .as_table()
        .and_then(|t| t.get("name"))
        .and_then(as_str)
}

fn named(a: &DeArray<'_>) -> bool {
    !a.is_empty() && a.iter().all(|e| element_name(e).is_some())
}

/// Merges library table `src` under `dst` (the module's merge rule).
fn merge_under<'t>(dst: &mut DeTable<'t>, src: &DeTable<'t>) {
    for (k, v) in src {
        match dst.get_mut(k.get_ref().as_ref()) {
            None => {
                dst.insert(k.clone(), v.clone());
            }
            Some(d) => merge_value(d, v),
        }
    }
}

fn merge_value<'t>(dst: &mut Value<'t>, src: &Value<'t>) {
    match (dst.get_mut(), src.get_ref()) {
        (DeValue::Table(d), DeValue::Table(s)) => merge_under(d, s),
        (DeValue::Array(d), DeValue::Array(s)) if named(d) && named(s) => {
            let mut out = DeArray::new();
            let mut taken = vec![false; d.len()];
            for se in s.iter() {
                let found = d
                    .iter()
                    .enumerate()
                    .find(|(i, de)| !taken[*i] && element_name(de) == element_name(se));
                match found {
                    Some((i, de)) => {
                        taken[i] = true;
                        let mut m = de.clone();
                        merge_value(&mut m, se);
                        out.push(m);
                    }
                    None => out.push(se.clone()),
                }
            }
            for (i, de) in d.iter().enumerate() {
                if !taken[i] {
                    out.push(de.clone());
                }
            }
            *d = out;
        }
        _ => {}
    }
}

/// Removes reference key `name` from `t` and returns the item it names with the
/// reference's span.
fn take_ref<'t>(
    t: &mut DeTable<'t>,
    name: &str,
    kind: LibraryKind,
    cat: &mut Catalog<'t>,
) -> Option<(DeTable<'t>, Span)> {
    let v = t.remove(name)?;
    let span = v.span();
    let Some(item) = as_str(&v) else {
        cat.error(span, format!("`{name}` names a {} (a string)", kind.noun()));
        return None;
    };
    let item = item.to_owned();
    cat.get(kind, &item, span.clone()).map(|t| (t, span))
}

/// Mutable array elements of `t[name]`, if it is an array.
fn elements_mut<'a, 't>(t: &'a mut DeTable<'t>, name: &str) -> Option<&'a mut DeArray<'t>> {
    match t.get_mut(name).map(Spanned::get_mut) {
        Some(DeValue::Array(a)) => Some(a),
        _ => None,
    }
}

fn elements<'a, 't>(t: &'a DeTable<'t>, name: &str) -> &'a [Value<'t>] {
    match t.get(name).map(Spanned::get_ref) {
        Some(DeValue::Array(a)) => a,
        _ => &[],
    }
}

/// `t.<sub>.path`, when `<sub>` is a table.
fn sub_path<'a, 't>(t: &'a DeTable<'t>, sub: &str) -> Option<&'a Value<'t>> {
    t.get(sub)?.get_ref().as_table()?.get("path")
}

/// Appends `items` to `list` (`DeArray` has `push` only).
fn append<'t>(list: &mut DeArray<'t>, items: Vec<Value<'t>>) {
    for e in items {
        list.push(e);
    }
}

const NO_FILES: &str = "library items cannot reference files yet (contracts §20)";

/// Expands every library reference in scenario table `root` (one pass).
fn expand<'t>(root: &mut DeTable<'t>, cat: &mut Catalog<'t>) {
    // Platform templates, then each platform's emitters become top-level emitters.
    let mut instantiated = Vec::new();
    if let Some(platforms) = elements_mut(root, "platforms") {
        for p in platforms.iter_mut() {
            let DeValue::Table(pt) = p.get_mut() else {
                continue;
            };
            let mut template_span = None;
            if let Some((item, span)) = take_ref(pt, "template", LibraryKind::Platform, cat) {
                cat.forbid(
                    LibraryKind::Platform,
                    &item,
                    &[
                        ("name", "the scenario names each platform"),
                        ("template", "templates do not nest"),
                        ("position", "the scenario places each platform"),
                    ],
                );
                if let Some(DeValue::Table(t)) = item.get("trajectory").map(Spanned::get_ref) {
                    cat.forbid(
                        LibraryKind::Platform,
                        t,
                        &[("tle", NO_FILES), ("omm", NO_FILES)],
                    );
                }
                if let Some(DeValue::Table(af)) = item.get("airframe").map(Spanned::get_ref) {
                    cat.forbid(LibraryKind::Platform, af, &[("path", NO_FILES)]);
                }
                for e in elements(&item, "emitters") {
                    if let DeValue::Table(et) = e.get_ref() {
                        cat.forbid(LibraryKind::Platform, et, &[("iq_file", NO_FILES)]);
                    }
                }
                merge_under(pt, &item);
                template_span = Some(span);
            }
            if let Some(list) = pt.remove("emitters") {
                instantiate(pt, list, template_span, &mut instantiated, cat);
            }
        }
    }
    if !instantiated.is_empty() {
        let span = instantiated[0].span();
        if !root.contains_key("emitters") {
            root.insert(
                key("emitters", span.clone()),
                Spanned::new(span.clone(), DeValue::Array(DeArray::new())),
            );
        }
        match elements_mut(root, "emitters") {
            Some(list) => append(list, instantiated),
            None => cat.error(span, "`emitters` is an array of tables"),
        }
    }

    // Emitter presets, then waveform presets.
    if let Some(emitters) = elements_mut(root, "emitters") {
        for e in emitters.iter_mut() {
            let DeValue::Table(et) = e.get_mut() else {
                continue;
            };
            if let Some((item, _)) = take_ref(et, "preset", LibraryKind::Emitter, cat) {
                cat.forbid(
                    LibraryKind::Emitter,
                    &item,
                    &[
                        ("name", "the scenario names each emitter"),
                        ("platform", "the scenario places each emitter"),
                        ("preset", "presets do not nest"),
                        ("iq_file", NO_FILES),
                    ],
                );
                merge_under(et, &item);
            }
            waveform_preset(et, cat);
        }
    }

    // Receiver profiles.
    if let Some(receivers) = elements_mut(root, "receivers") {
        for r in receivers.iter_mut() {
            let DeValue::Table(rt) = r.get_mut() else {
                continue;
            };
            if let Some((item, _)) = take_ref(rt, "profile", LibraryKind::Receiver, cat) {
                cat.forbid(
                    LibraryKind::Receiver,
                    &item,
                    &[
                        ("name", "the scenario names each receiver"),
                        ("platform", "the scenario places each receiver"),
                        ("profile", "profiles do not nest"),
                    ],
                );
                merge_under(rt, &item);
            }
        }
    }

    // Antenna presets on [[antennas]] entries.
    if let Some(antennas) = elements_mut(root, "antennas") {
        for a in antennas.iter_mut() {
            let DeValue::Table(at) = a.get_mut() else {
                continue;
            };
            if let Some((item, _)) = take_ref(at, "preset", LibraryKind::Antenna, cat) {
                forbid_antenna(&item, cat);
                merge_under(at, &item);
            }
        }
    }

    materialize_antennas(root, cat);
}

const ANTENNA_FORBIDDEN: [(&str, &str); 3] = [
    ("name", "the reference names the antenna"),
    ("preset", "presets do not nest"),
    ("path", NO_FILES),
];

fn forbid_antenna<'t>(item: &DeTable<'t>, cat: &mut Catalog<'t>) {
    cat.forbid(LibraryKind::Antenna, item, &ANTENNA_FORBIDDEN);
}

/// Turns a platform's `emitters` (template defaults merged with the scenario's
/// overrides) into top-level emitters named `<platform>_<name>`.
fn instantiate<'t>(
    pt: &DeTable<'t>,
    list: Value<'t>,
    template_span: Option<Span>,
    out: &mut Vec<Value<'t>>,
    cat: &mut Catalog<'t>,
) {
    let list_span = list.span();
    let Some(platform) = pt
        .get("name")
        .and_then(|n| as_str(n).map(|s| (s.to_owned(), n.span())))
    else {
        // The typed parse reports the missing name.
        return;
    };
    let DeValue::Array(entries) = list.into_inner() else {
        cat.error(list_span, "a platform's `emitters` is an array of tables");
        return;
    };
    for e in entries {
        let span = e.span();
        let DeValue::Table(mut et) = e.into_inner() else {
            cat.error(span, "a platform's `emitters` is an array of tables");
            continue;
        };
        if let Some((k, _)) = et.get_key_value("platform") {
            cat.error(
                k.span(),
                "an emitter listed on a platform is on that platform; remove `platform`",
            );
            continue;
        }
        let Some(name) = et.remove("name") else {
            cat.error(span, "an emitter listed on a platform needs a `name`");
            continue;
        };
        let Some(text) = as_str(&name).filter(|n| is_ident(n)) else {
            cat.error(
                name.span(),
                "a platform's emitter name is a plain identifier",
            );
            continue;
        };
        // A name from the scenario keeps its place; a template default is reported
        // at the `template` reference.
        let at = if name.span().end <= cat.scenario_len {
            name.span()
        } else {
            template_span.clone().unwrap_or(name.span())
        };
        let full = format!("{}_{text}", platform.0);
        et.insert(key("name", at.clone()), string(full, at));
        et.insert(
            key("platform", platform.1.clone()),
            string(platform.0.clone(), platform.1.clone()),
        );
        out.push(Spanned::new(span, DeValue::Table(et)));
    }
}

/// Applies the waveform preset an emitter's `waveform` names, if it is not built in.
fn waveform_preset<'t>(et: &mut DeTable<'t>, cat: &mut Catalog<'t>) {
    let Some(w) = et.get("waveform") else {
        return;
    };
    let span = w.span();
    let Some(name) = as_str(w).map(str::to_owned) else {
        return;
    };
    // Without a library the checks of a hand-written scenario report it; with one,
    // every other name is a preset name (and must be an identifier).
    if BUILTIN_WAVEFORMS.contains(&name.as_str()) || !cat.has_roots() {
        return;
    }
    let Some(item) = cat.get(LibraryKind::Waveform, &name, span.clone()) else {
        return;
    };
    const FIELDS: [&str; 9] = [
        "relay",
        "dvb_s2",
        "pulse",
        "multitone",
        "mode_s",
        "dme",
        "radar",
        "analog",
        "digital",
    ];
    let mut kind = None;
    for (k, v) in &item {
        match k.get_ref().as_ref() {
            "kind" => match as_str(v) {
                Some("iq_file") => cat.error(v.span(), NO_FILES),
                Some(b) if BUILTIN_WAVEFORMS.contains(&b) => {
                    kind = Some(string(b.to_owned(), v.span()))
                }
                _ => cat.error(
                    v.span(),
                    format!(
                        "a waveform preset's `kind` is a built-in waveform ({})",
                        BUILTIN_WAVEFORMS.join(", ")
                    ),
                ),
            },
            field if FIELDS.contains(&field) => {}
            other => cat.error(
                k.span(),
                format!("remove unsupported waveform preset field `{other}`"),
            ),
        }
    }
    let Some(kind) = kind else {
        if !item.contains_key("kind") {
            cat.error(span, format!("waveform preset \"{name}\" needs a `kind`"));
        }
        return;
    };
    et.insert(key("waveform", kind.span()), kind);
    for field in FIELDS {
        let Some(p) = item.get(field) else { continue };
        match et.get_mut(field) {
            Some(own) => merge_value(own, p),
            None => {
                et.insert(key(field, p.span()), p.clone());
            }
        }
    }
}

/// Adds an `[[antennas]]` entry for every antenna name that the scenario does not
/// declare, taken from the library (mount antennas, control antennas, then array
/// elements, in order of first reference).
fn materialize_antennas<'t>(root: &mut DeTable<'t>, cat: &mut Catalog<'t>) {
    if !cat.has_roots() {
        return;
    }
    let declared_names = |t: &DeTable<'t>| -> BTreeSet<String> {
        elements(t, "antennas")
            .iter()
            .filter_map(element_name)
            .map(str::to_owned)
            .collect()
    };
    let mut declared = declared_names(root);
    declared.insert(crate::validate::BUILTIN_ISOTROPIC.to_owned());
    let mut queue: Vec<(String, Span)> = Vec::new();
    let push = |queue: &mut Vec<(String, Span)>, v: Option<&Value<'t>>| {
        if let Some(v) = v
            && let Some(s) = as_str(v)
        {
            queue.push((s.to_owned(), v.span()));
        }
    };
    for p in elements(root, "platforms") {
        let Some(pt) = p.get_ref().as_table() else {
            continue;
        };
        for m in elements(pt, "mounts") {
            push(
                &mut queue,
                m.get_ref().as_table().and_then(|t| t.get("antenna")),
            );
        }
    }
    for e in elements(root, "emitters") {
        let ssr = e
            .get_ref()
            .as_table()
            .and_then(|t| t.get("ssr_interrogator"))
            .and_then(|s| s.get_ref().as_table());
        push(&mut queue, ssr.and_then(|t| t.get("control_antenna")));
    }
    for a in elements(root, "antennas") {
        push(
            &mut queue,
            a.get_ref().as_table().and_then(|t| t.get("element")),
        );
    }
    let mut added = Vec::new();
    let mut i = 0;
    while i < queue.len() {
        let (name, span) = queue[i].clone();
        i += 1;
        if declared.contains(&name) || !is_ident(&name) {
            continue;
        }
        declared.insert(name.clone());
        let Some(mut item) = cat.get(LibraryKind::Antenna, &name, span.clone()) else {
            continue;
        };
        forbid_antenna(&item, cat);
        push(&mut queue, item.get("element"));
        item.remove("name");
        item.insert(key("name", span.clone()), string(name, span.clone()));
        added.push(Spanned::new(span, DeValue::Table(item)));
    }
    if added.is_empty() {
        return;
    }
    let span = added[0].span();
    if !root.contains_key("antennas") {
        root.insert(
            key("antennas", span.clone()),
            Spanned::new(span.clone(), DeValue::Array(DeArray::new())),
        );
    }
    match elements_mut(root, "antennas") {
        Some(list) => append(list, added),
        None => cat.error(span, "`antennas` is an array of tables"),
    }
}

// ---- the expanded scenario as JSON ----

/// The expanded scenario tree as JSON (the run's saved configuration). Integers stay
/// exact; non-finite floats become strings.
fn to_json(v: &DeValue<'_>) -> serde_json::Value {
    use serde_json::Value as J;
    match v {
        DeValue::String(s) => J::String(s.to_string()),
        DeValue::Integer(i) => i64::from_str_radix(i.as_str(), i.radix())
            .map(J::from)
            .or_else(|_| u64::from_str_radix(i.as_str(), i.radix()).map(J::from))
            .unwrap_or_else(|_| J::String(i.as_str().to_owned())),
        DeValue::Float(f) => f
            .as_str()
            .parse::<f64>()
            .ok()
            .and_then(serde_json::Number::from_f64)
            .map_or_else(|| J::String(f.as_str().to_owned()), J::Number),
        DeValue::Boolean(b) => J::Bool(*b),
        DeValue::Datetime(d) => J::String(d.to_string()),
        DeValue::Array(a) => J::Array(a.iter().map(|e| to_json(e.get_ref())).collect()),
        DeValue::Table(t) => J::Object(
            t.iter()
                .map(|(k, v)| (k.get_ref().to_string(), to_json(v.get_ref())))
                .collect(),
        ),
    }
}

// ---- entry point ----

/// A scenario parsed, expanded, typed and validated.
#[derive(Debug)]
pub struct Loaded {
    /// The expanded scenario.
    pub scenario: Scenario,
    /// Every library file it used, sorted by kind directory and name.
    pub library: Vec<LibraryFile>,
    /// The expanded scenario tree as JSON, when a library item was used.
    pub expanded: Option<serde_json::Value>,
    /// Warnings about the library resolution: an item found in an earlier root that
    /// shadows the same item in a later one (contracts §20.2).
    pub warnings: Vec<Diagnostic>,
}

/// What [`load`] produced: the files it read (for rendering diagnostics) and the
/// scenario or every diagnostic.
#[derive(Debug)]
pub struct Load {
    /// The scenario file and every library file read.
    pub sources: Sources,
    /// The scenario, or the diagnostics that stop it.
    pub result: Result<Loaded, Vec<Diagnostic>>,
}

/// The search roots from the scenario's `[library] paths`.
fn scenario_roots(root: &DeTable<'_>, base: &Path, diags: &mut Vec<Diagnostic>) -> Vec<PathBuf> {
    let paths = root
        .get("library")
        .and_then(|l| l.get_ref().as_table())
        .map_or(&[][..], |t| elements(t, "paths"));
    let mut roots = Vec::new();
    for p in paths {
        let Some(text) = as_str(p) else {
            // The typed parse reports a non-string.
            continue;
        };
        let joined = base.join(text);
        match fs::canonicalize(&joined) {
            Ok(dir) if dir.is_dir() => roots.push(dir),
            _ => diags.push(Diagnostic::new(
                p.span(),
                format!(
                    "library path \"{text}\" is not a directory (looked for {})",
                    joined.display()
                ),
            )),
        }
    }
    roots
}

/// Parses scenario `source` (shown as `name`), expands its library references on the
/// search path, then deserializes and validates it. `base` is the scenario file's
/// directory, against which relative library paths are taken.
pub fn load(source: &str, name: &str, base: &Path, search: &LibrarySearch) -> Load {
    let mut sources = Sources::new(name, source);
    let fail = |sources, diags| Load {
        sources,
        result: Err(diags),
    };
    let root = match DeTable::parse(source) {
        Ok(t) => t,
        Err(e) => return fail(sources, vec![Diagnostic::from_toml(&e)]),
    };
    let mut diags = Vec::new();
    let roots = match search {
        LibrarySearch::Scenario => scenario_roots(root.get_ref(), base, &mut diags),
        LibrarySearch::Only(roots) => roots.clone(),
    };
    if !diags.is_empty() {
        return fail(sources, diags);
    }
    let mut store = Store::default();
    for _ in 0..MAX_PASSES {
        let outcome = {
            let mut cat = Catalog::build(&store, &sources, &roots);
            let span = root.span();
            let mut table = root.get_ref().clone();
            expand(&mut table, &mut cat);
            if cat.requested.is_empty() {
                Ok(finish(table, span, cat, &store))
            } else {
                Err(cat.requested)
            }
        };
        match outcome {
            Ok(mut result) => {
                if let Ok(loaded) = &mut result {
                    loaded.warnings = shadow_warnings(&loaded.library, &store, &sources);
                }
                if let Err(errors) = &mut result {
                    for d in errors {
                        section_help(d, root.get_ref());
                    }
                }
                return Load { sources, result };
            }
            Err(requested) => {
                for (kind, item) in requested {
                    store.load(kind, &item, &roots, &mut sources);
                }
            }
        }
    }
    fail(
        sources,
        vec![Diagnostic::new(
            0..0,
            "library expansion did not settle (too many nested references)",
        )],
    )
}

// Type errors occur before semantic validation. Locate the innermost key
// in the authored tree, including implicit parent tables and inline arrays.
pub(crate) fn section_help(d: &mut Diagnostic, root: &DeTable<'_>) {
    fn field<'a>(key: &'a str, v: &'a Value<'_>, pos: usize) -> Option<&'a str> {
        if let Some(t) = v.get_ref().as_table() {
            for (k, child) in t {
                if k.span().contains(&pos) {
                    return Some(k.get_ref());
                }
                if let Some(name) = field(k.get_ref(), child, pos) {
                    return Some(name);
                }
            }
        }
        v.span().contains(&pos).then_some(key)
    }
    if d.help.is_some() {
        return;
    }
    let Some(span) = &d.span else {
        return;
    };
    let key = |section| field(section, root.get(section)?, span.start);
    if let Some(key) = key("gnss") {
        d.help = Some(
            match key {
                "navigation" | "path" => {
                    "use navigation = { path = 'brdc1800.24n' } with a RINEX navigation file"
                }
                "satellites" | "satellite" => "name GPS satellites G01 to G32",
                "elevation_mask" => "give an angle from 0 to 90 deg, for example '5 deg'",
                "received_power" => "give a power, for example '-158.5 dBW'",
                "gps_utc_offset" => "set GPST minus UTC to an integer from 0 to 60 seconds",
                "random_clock_error" | "offset" => "give a time up to 1 ms, for example '10 ns'",
                "drift_ppb" => "give a number of parts per billion from -1000 to 1000",
                _ => "check the key and value against the gnss section in schema/scenario.schema.json",
            }
            .to_owned(),
        );
        return;
    }
    let Some(key) = key("atmosphere") else {
        return;
    };
    d.help = Some(match key {
        "model" => "choose 'refractivity' or 'saastamoinen'",
        "mapping" => "choose 'niell' or 'cosecant' for Saastamoinen, or omit mapping",
        "alpha" | "beta" | "klobuchar" | "broadcast" => "give klobuchar both alpha and beta arrays with four finite numbers each",
        "surface" | "pressure" | "temperature" | "relative_humidity" | "height" =>
            "supply station pressure in hPa, temperature in K or degC, relative_humidity from 0 to 1 and optional height in m",
        "ionex" | "path" => "use ionex = { path = 'maps.26i' } with a readable IONEX file",
        "shell_height" => "specify a distance from 200 to 1000 km for IONEX only",
        "gps_utc_offset" => "set GPST minus UTC to an integer from 0 to 60 seconds",
        _ => "check the key and value against the atmosphere section in schema/scenario.schema.json",
    }.to_owned());
}

/// Deserializes and validates an expanded tree.
fn finish(
    table: DeTable<'_>,
    span: Span,
    cat: Catalog<'_>,
    store: &Store,
) -> Result<Loaded, Vec<Diagnostic>> {
    if !cat.diags.is_empty() {
        return Err(cat.diags);
    }
    let expanded = (!cat.used.is_empty()).then(|| to_json(&DeValue::Table(table.clone())));
    let scenario = Scenario::deserialize(toml::de::Deserializer::from(Spanned::new(span, table)))
        .map_err(|e| vec![Diagnostic::from_toml(&e)])?;
    let diags = crate::validate(&scenario);
    if !diags.is_empty() {
        return Err(diags);
    }
    let mut library: Vec<LibraryFile> = cat
        .used
        .iter()
        .filter_map(|key| match store.files.get(key) {
            Some(Stored::Found { path, bytes, .. }) => Some(LibraryFile {
                kind: key.0,
                name: key.1.clone(),
                path: path.clone(),
                bytes: bytes.clone(),
            }),
            _ => None,
        })
        .collect();
    library.sort_by(|a, b| (a.kind.dir(), &a.name).cmp(&(b.kind.dir(), &b.name)));
    Ok(Loaded {
        scenario,
        library,
        expanded,
        warnings: Vec::new(),
    })
}

/// One warning per used item that shadows the same item in a later root, at the
/// start of the winning file.
fn shadow_warnings(library: &[LibraryFile], store: &Store, sources: &Sources) -> Vec<Diagnostic> {
    let mut out = Vec::new();
    for f in library {
        let Some(Stored::Found {
            source, shadowed, ..
        }) = store.files.get(&(f.kind, f.name.clone()))
        else {
            continue;
        };
        if shadowed.is_empty() {
            continue;
        }
        let start = sources.files()[*source].start;
        let others: Vec<String> = shadowed.iter().map(|p| p.display().to_string()).collect();
        out.push(
            Diagnostic::warning(
                start..start,
                format!(
                    "library item {} is taken from this root and shadows {} in a later [library] paths root",
                    f.logical_name(),
                    others.join(", ")
                ),
            )
            .with_help(
                "the first root on [library] paths wins (contracts §20.2); if the later copy is the one meant, reorder `paths` or rename one of the items",
            ),
        );
    }
    out
}

// ---- scenario templates (`sim new`) ----

/// The directory under a library root that holds scenario templates.
pub const SCENARIO_TEMPLATE_DIR: &str = "scenarios";

/// `text` as a TOML string: a literal string when it allows, else a basic string.
fn toml_string(text: &str) -> String {
    if !text.contains(['\'', '\n', '\r']) && !text.chars().any(char::is_control) {
        return format!("'{text}'");
    }
    let mut out = String::from("\"");
    for c in text.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if c.is_control() => out.push_str(&format!("\\u{:04X}", u32::from(c))),
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

/// A new scenario from scenario template `text`, read from `template_dir` (contracts
/// §20.4). Each relative `[library] paths` entry, which is relative to the template,
/// becomes the absolute directory it names, every other relative file path (geoid,
/// terrain, ground table, antenna pattern, airframe, IQ recording) becomes the absolute path it names, and
/// `metadata.name` becomes `name`. Everything else (comments, layout) is kept byte for byte. Fails if the template
/// does not parse or a library path is not a directory.
pub fn instantiate_template(
    text: &str,
    template_dir: &Path,
    name: &str,
) -> Result<String, Diagnostic> {
    let root = DeTable::parse(text).map_err(|e| Diagnostic::from_toml(&e))?;
    let root = root.get_ref();
    let mut edits: Vec<(Span, String)> = Vec::new();
    let paths = root
        .get("library")
        .and_then(|l| l.get_ref().as_table())
        .map_or(&[][..], |t| elements(t, "paths"));
    for p in paths {
        let Some(path) = as_str(p) else { continue };
        let joined = template_dir.join(path);
        let dir = fs::canonicalize(&joined)
            .ok()
            .filter(|d| d.is_dir())
            .ok_or_else(|| {
                Diagnostic::new(
                    p.span(),
                    format!(
                        "library path \"{path}\" is not a directory (looked for {})",
                        joined.display()
                    ),
                )
            })?;
        edits.push((p.span(), toml_string(&dir.display().to_string())));
    }
    // Other relative file paths are taken from the template's directory too.
    let mut files: Vec<&Value<'_>> = Vec::new();
    if let Some(world) = root.get("world").and_then(|w| w.get_ref().as_table()) {
        files.extend(sub_path(world, "geoid"));
    }
    files.extend(sub_path(root, "terrain"));
    if let Some(iono) = root
        .get("atmosphere")
        .and_then(|a| a.get_ref().as_table())
        .and_then(|a| a.get("ionosphere"))
        .and_then(|i| i.get_ref().as_table())
    {
        files.extend(sub_path(iono, "ionex"));
    }
    if let Some(gnss) = root.get("gnss").and_then(|g| g.get_ref().as_table()) {
        files.extend(sub_path(gnss, "navigation"));
    }
    if let Some(reflection) = root
        .get("propagation")
        .and_then(|p| p.get_ref().as_table())
        .and_then(|p| p.get("reflection"))
        .and_then(|r| r.get_ref().as_table())
    {
        files.extend(sub_path(reflection, "table"));
    }
    for a in elements(root, "antennas") {
        if let Some(t) = a.get_ref().as_table() {
            files.extend(t.get("path"));
        }
    }
    for p in elements(root, "platforms") {
        if let Some(t) = p.get_ref().as_table() {
            files.extend(sub_path(t, "airframe"));
            for e in elements(t, "emitters") {
                if let Some(et) = e.get_ref().as_table() {
                    files.extend(sub_path(et, "iq_file"));
                }
            }
        }
    }
    for e in elements(root, "emitters") {
        if let Some(t) = e.get_ref().as_table() {
            files.extend(sub_path(t, "iq_file"));
        }
    }
    for f in files {
        let Some(path) = as_str(f) else { continue };
        if Path::new(path).is_absolute() {
            continue;
        }
        let joined = template_dir.join(path);
        let full = fs::canonicalize(&joined).unwrap_or(joined);
        edits.push((f.span(), toml_string(&full.display().to_string())));
    }
    if let Some(n) = root
        .get("metadata")
        .and_then(|m| m.get_ref().as_table())
        .and_then(|m| m.get("name"))
        .filter(|n| n.get_ref().is_str())
    {
        edits.push((n.span(), toml_string(name)));
    }
    edits.sort_by_key(|(span, _)| std::cmp::Reverse(span.start));
    let mut out = text.to_owned();
    for (span, replacement) in edits {
        out.replace_range(span, &replacement);
    }
    Ok(out)
}
