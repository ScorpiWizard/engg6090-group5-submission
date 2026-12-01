//! robot.toml store: load, flatten to dotted keys, live `set`, save in place (comments kept,
//! backup of the old file), reload. Backed by `toml_edit`, so everything not touched by `set`
//! (comments, blank lines, key order, number style) survives a save byte for byte.
use std::path::{Path, PathBuf};
use std::time::SystemTime;

use anyhow::Context;
use serde_json::{Map, Value as Json};
use sha2::{Digest, Sha256};
use toml_edit::{DocumentMut, InlineTable, Item, Table, Value};

/// Installed location on the Pi.
pub const SYSTEM_ROBOT_TOML: &str = "/opt/g5/config/robot.toml";
/// Env override for the robot.toml path.
pub const ENV_ROBOT_TOML: &str = "G5_ROBOT_TOML";

#[derive(Debug)]
pub struct ParamStore {
    path: PathBuf,
    doc: DocumentMut,
    dirty: bool,
    /// The file text as last read from or written to disk.
    text_at_load: String,
}

impl ParamStore {
    pub fn load(path: &Path) -> anyhow::Result<Self> {
        let text =
            std::fs::read_to_string(path).with_context(|| format!("reading {}", path.display()))?;
        Self::from_str(path, &text)
    }

    /// Parse `text` as if it had been read from `path` (tests, or a copy held in memory).
    pub fn from_str(path: &Path, text: &str) -> anyhow::Result<Self> {
        let doc: DocumentMut = text
            .parse()
            .with_context(|| format!("parsing {}", path.display()))?;
        Ok(Self {
            path: path.to_path_buf(),
            doc,
            dirty: false,
            text_at_load: text.to_string(),
        })
    }

    pub fn path(&self) -> &Path {
        &self.path
    }

    /// Changed by `set` since the last load/save/reload.
    pub fn dirty(&self) -> bool {
        self.dirty
    }

    /// Current document text (what `save` would write).
    pub fn text(&self) -> String {
        self.doc.to_string()
    }

    /// Every leaf as a dotted key: `[tof.left] offset_mm` -> `"tof.left.offset_mm"`.
    /// Numbers, bools, strings and arrays (as JSON arrays); datetimes as strings; inline
    /// tables are flattened like tables; arrays of tables are skipped.
    pub fn values(&self) -> Map<String, Json> {
        let mut out = Map::new();
        visit_table(self.doc.as_table(), "", &mut |k, v| {
            out.insert(k, to_json(v));
        });
        out
    }

    /// All number and bool leaves in file order (bool -> 0.0 / 1.0). Arrays are skipped.
    pub fn numeric(&self) -> Vec<(String, f64)> {
        let mut out = Vec::new();
        visit_table(self.doc.as_table(), "", &mut |k, v| {
            if let Some(x) = scalar_f64(v) {
                out.push((k, x));
            }
        });
        out
    }

    /// Number or bool (0/1) at a dotted key.
    pub fn get_f64(&self, key: &str) -> Option<f64> {
        let parts: Vec<&str> = key.split('.').collect();
        find_in_table(self.doc.as_table(), &parts).and_then(scalar_f64)
    }

    /// Set an existing leaf. The key must exist (no new keys from the API) and the JSON type
    /// must match: integer keys take integer JSON only, float keys any number (written as a
    /// float, e.g. `245.0`), bools, strings, arrays element by element with the same length.
    /// The key's comment and spacing are kept. On error nothing changes.
    pub fn set(&mut self, key: &str, value: &Json) -> Result<(), String> {
        let parts: Vec<&str> = key.split('.').collect();
        let slot = find_in_table_mut(self.doc.as_table_mut(), &parts)
            .ok_or_else(|| format!("unknown key {key}"))?;
        let new = build(slot, value).map_err(|e| format!("{key}: {e}"))?;
        *slot = new;
        self.dirty = true;
        Ok(())
    }

    /// Write the document back to `path` atomically (tmp file + rename). The old file on disk
    /// is first copied to `<name>.bak-YYYYMMDD-HHMMSS` (UTC); its path is returned. No backup
    /// (and no write) when the disk already holds exactly this text; no backup when there was
    /// no file. A file edited on disk by someone else since load is still overwritten, but its
    /// text is in the backup.
    pub fn save(&mut self) -> anyhow::Result<Option<PathBuf>> {
        let new_text = self.doc.to_string();
        let on_disk = match std::fs::read_to_string(&self.path) {
            Ok(t) => Some(t),
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => None,
            Err(e) => return Err(e).with_context(|| format!("reading {}", self.path.display())),
        };
        if on_disk.as_deref() == Some(new_text.as_str()) {
            self.text_at_load = new_text;
            self.dirty = false;
            return Ok(None);
        }
        let backup = if on_disk.is_some() {
            let b = backup_path(&self.path, SystemTime::now());
            std::fs::copy(&self.path, &b)
                .with_context(|| format!("backup {} -> {}", self.path.display(), b.display()))?;
            Some(b)
        } else {
            None
        };
        write_atomic(&self.path, new_text.as_bytes())
            .with_context(|| format!("writing {}", self.path.display()))?;
        self.text_at_load = new_text;
        self.dirty = false;
        Ok(backup)
    }

    /// Re-read the file from disk, dropping unsaved changes. On error the store is unchanged.
    pub fn reload(&mut self) -> anyhow::Result<()> {
        let fresh = Self::load(&self.path)?;
        *self = fresh;
        Ok(())
    }

    /// The disk file no longer matches what was loaded/saved (someone edited it).
    pub fn changed_on_disk(&self) -> bool {
        std::fs::read_to_string(&self.path).ok().as_deref() != Some(self.text_at_load.as_str())
    }
}

/// Lowercase hex SHA-256 (also used by the recorder for the robot.toml copy).
pub fn sha256_hex(data: impl AsRef<[u8]>) -> String {
    use std::fmt::Write;
    let digest = Sha256::digest(data.as_ref());
    let mut s = String::with_capacity(64);
    for b in digest.iter() {
        let _ = write!(s, "{b:02x}");
    }
    s
}

/// Which robot.toml to use: `cli` (--config) if given; else env `G5_ROBOT_TOML` if set;
/// else `/opt/g5/config/robot.toml` if it exists; else the first existing `candidates` entry.
pub fn resolve_path(cli: Option<&Path>, candidates: &[PathBuf]) -> Option<PathBuf> {
    let env = std::env::var_os(ENV_ROBOT_TOML)
        .filter(|v| !v.is_empty())
        .map(PathBuf::from);
    resolve_path_with(cli, env, Path::new(SYSTEM_ROBOT_TOML), candidates)
}

/// `resolve_path` with the env value and system path passed in (testable).
pub fn resolve_path_with(
    cli: Option<&Path>,
    env: Option<PathBuf>,
    system: &Path,
    candidates: &[PathBuf],
) -> Option<PathBuf> {
    if let Some(p) = cli {
        return Some(p.to_path_buf());
    }
    if let Some(p) = env {
        return Some(p);
    }
    if system.is_file() {
        return Some(system.to_path_buf());
    }
    candidates.iter().find(|p| p.is_file()).cloned()
}

/// `<dir>/<name>.bak-YYYYMMDD-HHMMSS`, with `-2`, `-3`... if that already exists.
fn backup_path(path: &Path, now: SystemTime) -> PathBuf {
    let name = path
        .file_name()
        .map(|n| n.to_string_lossy().into_owned())
        .unwrap_or_else(|| "robot.toml".into());
    let base = format!("{name}.bak-{}", crate::recorder::stamp_utc(now));
    let mut p = path.with_file_name(&base);
    let mut n = 2;
    while p.exists() {
        p = path.with_file_name(format!("{base}-{n}"));
        n += 1;
    }
    p
}

/// Write via a temp file in the same directory, fsync, keep the old file's permissions, rename.
pub(crate) fn write_atomic(path: &Path, data: &[u8]) -> std::io::Result<()> {
    use std::io::Write;
    let name = path
        .file_name()
        .map(|n| n.to_string_lossy().into_owned())
        .unwrap_or_default();
    let tmp = path.with_file_name(format!(".{name}.tmp-{}", std::process::id()));
    let res = (|| {
        let mut f = std::fs::File::create(&tmp)?;
        f.write_all(data)?;
        f.sync_all()?;
        if let Ok(meta) = std::fs::metadata(path) {
            std::fs::set_permissions(&tmp, meta.permissions())?;
        }
        std::fs::rename(&tmp, path)?;
        // The rename itself must survive a power cut right after Save.
        if let Some(dir) = path.parent() {
            let dir = if dir.as_os_str().is_empty() {
                Path::new(".")
            } else {
                dir
            };
            std::fs::File::open(dir)?.sync_all()?;
        }
        Ok(())
    })();
    if res.is_err() {
        let _ = std::fs::remove_file(&tmp);
    }
    res
}

fn join(prefix: &str, key: &str) -> String {
    if prefix.is_empty() {
        key.to_string()
    } else {
        format!("{prefix}.{key}")
    }
}

fn visit_table(t: &Table, prefix: &str, f: &mut impl FnMut(String, &Value)) {
    for (k, item) in t.iter() {
        let key = join(prefix, k);
        match item {
            Item::Value(Value::InlineTable(it)) => visit_inline(it, &key, f),
            Item::Value(v) => f(key, v),
            Item::Table(sub) => visit_table(sub, &key, f),
            Item::ArrayOfTables(_) | Item::None => {}
        }
    }
}

fn visit_inline(t: &InlineTable, prefix: &str, f: &mut impl FnMut(String, &Value)) {
    for (k, v) in t.iter() {
        let key = join(prefix, k);
        match v {
            Value::InlineTable(it) => visit_inline(it, &key, f),
            v => f(key, v),
        }
    }
}

fn find_in_table<'a>(t: &'a Table, parts: &[&str]) -> Option<&'a Value> {
    let (first, rest) = parts.split_first()?;
    match (t.get(first)?, rest.is_empty()) {
        (Item::Value(v), true) => leaf(v),
        (Item::Value(Value::InlineTable(it)), false) => find_in_inline(it, rest),
        (Item::Table(sub), false) => find_in_table(sub, rest),
        _ => None,
    }
}

fn find_in_inline<'a>(t: &'a InlineTable, parts: &[&str]) -> Option<&'a Value> {
    let (first, rest) = parts.split_first()?;
    match (t.get(first)?, rest.is_empty()) {
        (v, true) => leaf(v),
        (Value::InlineTable(it), false) => find_in_inline(it, rest),
        _ => None,
    }
}

fn leaf(v: &Value) -> Option<&Value> {
    (!v.is_inline_table()).then_some(v)
}

fn find_in_table_mut<'a>(t: &'a mut Table, parts: &[&str]) -> Option<&'a mut Value> {
    let (first, rest) = parts.split_first()?;
    match (t.get_mut(first)?, rest.is_empty()) {
        (Item::Value(v), true) => leaf_mut(v),
        (Item::Value(Value::InlineTable(it)), false) => find_in_inline_mut(it, rest),
        (Item::Table(sub), false) => find_in_table_mut(sub, rest),
        _ => None,
    }
}

fn find_in_inline_mut<'a>(t: &'a mut InlineTable, parts: &[&str]) -> Option<&'a mut Value> {
    let (first, rest) = parts.split_first()?;
    match (t.get_mut(first)?, rest.is_empty()) {
        (v, true) => leaf_mut(v),
        (Value::InlineTable(it), false) => find_in_inline_mut(it, rest),
        _ => None,
    }
}

fn leaf_mut(v: &mut Value) -> Option<&mut Value> {
    if v.is_inline_table() { None } else { Some(v) }
}

fn scalar_f64(v: &Value) -> Option<f64> {
    match v {
        Value::Integer(i) => Some(*i.value() as f64),
        Value::Float(f) => Some(*f.value()),
        Value::Boolean(b) => Some(if *b.value() { 1.0 } else { 0.0 }),
        _ => None,
    }
}

fn to_json(v: &Value) -> Json {
    match v {
        Value::Integer(i) => Json::from(*i.value()),
        Value::Float(f) => serde_json::Number::from_f64(*f.value())
            .map(Json::Number)
            .unwrap_or(Json::Null),
        Value::Boolean(b) => Json::Bool(*b.value()),
        Value::String(s) => Json::String(s.value().clone()),
        Value::Datetime(d) => Json::String(d.value().to_string()),
        Value::Array(a) => Json::Array(a.iter().map(to_json).collect()),
        Value::InlineTable(t) => {
            Json::Object(t.iter().map(|(k, v)| (k.to_string(), to_json(v))).collect())
        }
    }
}

/// The replacement for `old` (same type, same decor), or why `new` does not fit.
fn build(old: &Value, new: &Json) -> Result<Value, String> {
    let mut v = match (old, new) {
        (Value::Integer(_), Json::Number(n)) => match n.as_i64() {
            Some(i) => Value::from(i),
            None => return Err(format!("integer key, got {n}")),
        },
        (Value::Float(_), Json::Number(n)) => match n.as_f64() {
            Some(x) if x.is_finite() => Value::from(x),
            _ => return Err(format!("bad number {n}")),
        },
        (Value::Boolean(_), Json::Bool(b)) => Value::from(*b),
        (Value::String(_), Json::String(s)) => Value::from(s.as_str()),
        (Value::Array(a), Json::Array(items)) => {
            if a.len() != items.len() {
                return Err(format!("array of {} values, got {}", a.len(), items.len()));
            }
            let mut arr = a.clone();
            for (i, item) in items.iter().enumerate() {
                let slot = arr.get_mut(i).ok_or("array index")?;
                *slot = build(slot, item).map_err(|e| format!("[{i}]: {e}"))?;
            }
            return Ok(Value::Array(arr));
        }
        (Value::Datetime(_), _) => return Err("datetime keys cannot be set".into()),
        (old, new) => {
            return Err(format!(
                "type mismatch: key is {}, got {}",
                old.type_name(),
                json_type(new)
            ));
        }
    };
    *v.decor_mut() = old.decor().clone();
    Ok(v)
}

fn json_type(v: &Json) -> &'static str {
    match v {
        Json::Null => "null",
        Json::Bool(_) => "bool",
        Json::Number(_) => "number",
        Json::String(_) => "string",
        Json::Array(_) => "array",
        Json::Object(_) => "object",
    }
}
