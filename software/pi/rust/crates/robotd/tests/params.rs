//! robot.toml store: flatten, typed set keeping comments, save + backup, reload.
use std::path::{Path, PathBuf};
use std::time::{SystemTime, UNIX_EPOCH};

use robotd::params::{ParamStore, resolve_path_with};
use serde_json::json;

const TOML: &str = r#"# robot.toml test copy
# header comment

[drive]
track_width_mm = 245.0      # mm | CAD rc5 | measure: P1
counts_per_rev_left = 1440  # counts | datasheet | measure: P2
motor_trim_left = 1.0       # ratio | estimate
name = "g5"                 # string key
enabled = true              # bool key
gains = [0.5, 2, 1.5]       # mixed array

# ToF sensors
[tof.left]
offset_mm = -12.5 # mm | measured 2026-11-20
x_mm = -60        # mm | CAD

[tof.front]
offset_mm = 3.0

[camera]
pose = { x = 0.0, y = 211.8 }  # inline table

[[arm.poses]]
name = "tuck"
"#;

fn tmpdir(name: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!(
        "robotd-params-{name}-{}-{}",
        std::process::id(),
        SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos()
    ));
    std::fs::create_dir_all(&d).unwrap();
    d
}

fn store() -> ParamStore {
    ParamStore::from_str(Path::new("/x/robot.toml"), TOML).unwrap()
}

#[test]
fn flatten_nested() {
    let s = store();
    let v = s.values();
    assert_eq!(v["drive.track_width_mm"], json!(245.0));
    assert_eq!(v["drive.counts_per_rev_left"], json!(1440));
    assert_eq!(v["drive.name"], json!("g5"));
    assert_eq!(v["drive.gains"], json!([0.5, 2, 1.5]));
    assert_eq!(v["tof.left.offset_mm"], json!(-12.5));
    assert_eq!(v["tof.left.x_mm"], json!(-60));
    assert_eq!(v["camera.pose.y"], json!(211.8));
    assert!(
        !v.keys().any(|k| k.starts_with("arm")),
        "arrays of tables skipped"
    );
    let keys: Vec<String> = s.numeric().into_iter().map(|(k, _)| k).collect();
    assert_eq!(
        keys,
        [
            "drive.track_width_mm",
            "drive.counts_per_rev_left",
            "drive.motor_trim_left",
            "drive.enabled",
            "tof.left.offset_mm",
            "tof.left.x_mm",
            "tof.front.offset_mm",
            "camera.pose.x",
            "camera.pose.y",
        ]
    );
    assert_eq!(s.get_f64("drive.enabled"), Some(1.0));
    assert_eq!(s.get_f64("tof.left.offset_mm"), Some(-12.5));
    assert_eq!(s.get_f64("drive.name"), None);
    assert_eq!(s.get_f64("tof.left"), None);
    assert!(!s.dirty());
}

#[test]
fn set_float_keeps_comment() {
    let mut s = store();
    s.set("drive.track_width_mm", &json!(250)).unwrap();
    assert!(s.dirty());
    let want = TOML.replace(
        "track_width_mm = 245.0      # mm",
        "track_width_mm = 250.0      # mm",
    );
    assert_eq!(s.text(), want);
    s.set("tof.left.offset_mm", &json!(-7.25)).unwrap();
    assert!(
        s.text()
            .contains("offset_mm = -7.25 # mm | measured 2026-11-20\n")
    );
    s.set("camera.pose.y", &json!(200.5)).unwrap();
    assert!(
        s.text()
            .contains("pose = { x = 0.0, y = 200.5 }  # inline table\n")
    );
}

#[test]
fn typing_rules() {
    let mut s = store();
    // int key: integers only
    assert!(s.set("drive.counts_per_rev_left", &json!(1440.5)).is_err());
    assert!(s.set("drive.counts_per_rev_left", &json!(1440.0)).is_err());
    s.set("drive.counts_per_rev_left", &json!(2048)).unwrap();
    assert!(s.text().contains("counts_per_rev_left = 2048  # counts"));
    // bool / string
    assert!(s.set("drive.enabled", &json!(1)).is_err());
    s.set("drive.enabled", &json!(false)).unwrap();
    assert!(s.set("drive.name", &json!(5)).is_err());
    s.set("drive.name", &json!("g5b")).unwrap();
    assert!(
        s.text()
            .contains("name = \"g5b\"                 # string key")
    );
    // arrays: same length, per-element type
    assert!(s.set("drive.gains", &json!([1, 2])).is_err());
    assert!(
        s.set("drive.gains", &json!([1, 2.5, 3])).is_err(),
        "[1] is an int"
    );
    s.set("drive.gains", &json!([1, 3, 2])).unwrap();
    assert!(
        s.text()
            .contains("gains = [1.0, 3, 2.0]       # mixed array")
    );
    // unknown keys and tables refused
    assert!(s.set("drive.new_key", &json!(1.0)).is_err());
    assert!(s.set("nope.x", &json!(1.0)).is_err());
    assert!(s.set("tof.left", &json!(1.0)).is_err());
    assert!(s.set("camera.pose", &json!(1.0)).is_err());
    assert!(s.set("arm.poses", &json!(1.0)).is_err());
    let v = s.values();
    assert_eq!(v["drive.counts_per_rev_left"], json!(2048));
    assert_eq!(v["drive.enabled"], json!(false));
}

#[test]
fn failed_set_changes_nothing() {
    let mut s = store();
    assert!(s.set("drive.gains", &json!([1, 2.5, 3])).is_err());
    assert_eq!(s.text(), TOML);
    assert!(!s.dirty());
}

#[test]
fn save_backup_reload() {
    let dir = tmpdir("save");
    let path = dir.join("robot.toml");
    std::fs::write(&path, TOML).unwrap();
    let mut s = ParamStore::load(&path).unwrap();
    assert_eq!(s.save().unwrap(), None, "unchanged -> no write, no backup");

    s.set("drive.motor_trim_left", &json!(0.97)).unwrap();
    let bak = s.save().unwrap().expect("backup");
    assert!(!s.dirty());
    let name = bak.file_name().unwrap().to_string_lossy().into_owned();
    assert!(name.starts_with("robot.toml.bak-"), "{name}");
    assert_eq!(name.len(), "robot.toml.bak-20261124-051203".len());
    assert_eq!(std::fs::read_to_string(&bak).unwrap(), TOML);
    let saved = std::fs::read_to_string(&path).unwrap();
    assert_eq!(
        saved,
        TOML.replace("motor_trim_left = 1.0", "motor_trim_left = 0.97")
    );
    // every comment line survives
    for l in TOML.lines().filter(|l| l.contains('#')) {
        let c = &l[l.find('#').unwrap()..];
        assert!(saved.contains(c), "lost comment {c}");
    }
    // second save in the same second -> distinct backup name
    s.set("drive.motor_trim_left", &json!(0.95)).unwrap();
    let bak2 = s.save().unwrap().expect("backup");
    assert_ne!(bak, bak2);

    // someone edits the file; reload picks it up and drops unsaved changes
    s.set("drive.track_width_mm", &json!(1.0)).unwrap();
    let edited = std::fs::read_to_string(&path)
        .unwrap()
        .replace("245.0", "246.5");
    std::fs::write(&path, &edited).unwrap();
    assert!(s.changed_on_disk());
    s.reload().unwrap();
    assert!(!s.dirty());
    assert_eq!(s.get_f64("drive.track_width_mm"), Some(246.5));
    assert_eq!(s.text(), edited);

    // a broken file: reload fails, store unchanged
    std::fs::write(&path, "[drive\nbroken").unwrap();
    assert!(s.reload().is_err());
    assert_eq!(s.get_f64("drive.track_width_mm"), Some(246.5));
    std::fs::remove_dir_all(&dir).unwrap();
}

#[test]
fn resolve_order() {
    let dir = tmpdir("resolve");
    let sys = dir.join("sys.toml");
    let repo = dir.join("repo.toml");
    let missing = dir.join("missing.toml");
    std::fs::write(&repo, "").unwrap();
    let cands = vec![missing.clone(), repo.clone()];
    let cli = dir.join("cli.toml");
    assert_eq!(resolve_path_with(Some(&cli), None, &sys, &cands), Some(cli));
    assert_eq!(
        resolve_path_with(None, Some(missing.clone()), &sys, &cands),
        Some(missing.clone())
    );
    assert_eq!(
        resolve_path_with(None, None, &sys, &cands),
        Some(repo.clone())
    );
    std::fs::write(&sys, "").unwrap();
    assert_eq!(resolve_path_with(None, None, &sys, &cands), Some(sys));
    assert_eq!(
        resolve_path_with(None, None, &missing, std::slice::from_ref(&missing)),
        None
    );
    std::fs::remove_dir_all(&dir).unwrap();
}

#[test]
fn sha256_known() {
    assert_eq!(
        robotd::params::sha256_hex("abc"),
        "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"
    );
}
