//! Run recorder: files, gzip, listing, non-blocking queue, UTC formatting.
use std::io::Read;
use std::path::PathBuf;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use robotd::recorder::{DISK_FULL, Recorder, StartInfo, iso_utc, stamp_utc};
use serde_json::{Value, json};

fn tmpdir(name: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!(
        "robotd-rec-{name}-{}-{}",
        std::process::id(),
        SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos()
    ));
    std::fs::create_dir_all(&d).unwrap();
    d
}

fn info(mode: &str) -> StartInfo {
    StartInfo {
        kind: "run".into(),
        mode: mode.into(),
        label: "test".into(),
        route: Some("default".into()),
        robot_toml_path: Some("/x/robot.toml".into()),
        robot_toml_text: Some("[drive]\ntrack_width_mm = 245.0 # mm\n".into()),
        route_toml_text: Some("[[inbound]]\nid = \"in1\"\n".into()),
    }
}

fn gunzip_lines(p: &std::path::Path) -> Vec<Value> {
    let mut s = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(p).unwrap())
        .read_to_string(&mut s)
        .unwrap();
    s.lines()
        .map(|l| serde_json::from_str(l).unwrap())
        .collect()
}

#[test]
fn iso_known_values() {
    let at = |ms: i64| {
        if ms >= 0 {
            UNIX_EPOCH + Duration::from_millis(ms as u64)
        } else {
            UNIX_EPOCH - Duration::from_millis((-ms) as u64)
        }
    };
    assert_eq!(iso_utc(at(0)), "1970-01-01T00:00:00.000Z");
    assert_eq!(iso_utc(at(951_782_400_123)), "2000-02-29T00:00:00.123Z");
    assert_eq!(iso_utc(at(1_795_497_123_123)), "2026-11-24T05:12:03.123Z");
    assert_eq!(iso_utc(at(-1)), "1969-12-31T23:59:59.999Z");
    assert_eq!(iso_utc(at(4_102_444_799_999)), "2099-12-31T23:59:59.999Z");
    assert_eq!(iso_utc(at(1_709_251_199_000)), "2024-02-29T23:59:59.000Z");
    assert_eq!(stamp_utc(at(1_795_497_123_123)), "20261124-051203");
}

#[test]
fn start_event_close() {
    let base = tmpdir("basic");
    let t0 = Instant::now() - Duration::from_secs(10);
    let rec = Recorder::new(&base, t0);
    let h = rec.start(info("auto")).unwrap();
    assert!(h.id().ends_with("-auto"), "{}", h.id());
    assert!(h.frames_dir().is_dir());
    let meta: Value =
        serde_json::from_str(&std::fs::read_to_string(h.dir().join("meta.json")).unwrap()).unwrap();
    assert_eq!(meta["result"], "running");
    assert_eq!(rec.list()[0].result, "running");

    h.event(json!({"t": "tel", "enc": [1, 2]}));
    h.event(json!({"t": "cmd", "ts": 1.5, "wall": "given"}));
    h.event(json!(42));
    h.set_meta("red_wait_s", json!(3.2));
    let dir = h.dir().to_path_buf();
    let s = h.close("done").unwrap();
    assert_eq!((s.events, s.dropped), (3, 0));
    assert!(!dir.join("events.jsonl").exists());
    assert_eq!(s.events_file, dir.join("events.jsonl.gz"));

    let lines = gunzip_lines(&s.events_file);
    assert_eq!(lines.len(), 3);
    let ts = lines[0]["ts"].as_f64().unwrap();
    assert!((10.0..11.0).contains(&ts), "ts {ts}");
    let wall = lines[0]["wall"].as_str().unwrap();
    assert!(wall.len() == 24 && wall.ends_with('Z'), "{wall}");
    assert_eq!(lines[1]["ts"], 1.5);
    assert_eq!(lines[1]["wall"], "given");
    assert_eq!(lines[2]["t"], "raw");
    assert_eq!(lines[2]["v"], 42);

    let meta: Value =
        serde_json::from_str(&std::fs::read_to_string(dir.join("meta.json")).unwrap()).unwrap();
    assert_eq!(meta["result"], "done");
    assert_eq!(meta["red_wait_s"], 3.2);
    assert_eq!(meta["events"], 3);
    assert_eq!(meta["route"], "default");
    assert_eq!(meta["robot_toml"]["path"], "/x/robot.toml");
    assert_eq!(
        meta["robot_toml"]["sha256"],
        robotd::params::sha256_hex("[drive]\ntrack_width_mm = 245.0 # mm\n")
    );
    assert!(meta["route_toml"].as_str().unwrap().contains("in1"));
    assert!(meta["git_rev"].as_str().is_some_and(|s| !s.is_empty()));
    assert!(meta["end_wall"].is_string());
    assert!(meta["bytes"].as_u64().unwrap() > 0);
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn list_order_and_interrupted() {
    let base = tmpdir("list");
    let rec = Recorder::new(&base, Instant::now());
    let a = rec.start(info("manual")).unwrap();
    let b = rec.start(info("manual")).unwrap();
    assert_eq!(b.id(), format!("{}-2", a.id()), "same second -> suffix");
    let a_id = a.id().to_string();
    let b_id = b.id().to_string();
    a.close("done").unwrap();
    drop(b); // never closed -> interrupted
    std::thread::sleep(Duration::from_millis(1100));
    let c = rec.start(info("auto")).unwrap();
    std::fs::create_dir(base.join("junk")).unwrap(); // no meta: skipped

    let l = rec.list();
    assert_eq!(l.len(), 3, "{l:?}");
    assert_eq!(l[0].id, c.id());
    assert_eq!(l[0].result, "running");
    assert_eq!(
        (l[1].id.as_str(), l[1].result.as_str()),
        (b_id.as_str(), "interrupted")
    );
    assert_eq!(
        (l[2].id.as_str(), l[2].result.as_str()),
        (a_id.as_str(), "done")
    );
    assert!(l[2].duration_s.is_some());
    assert!(l[1].duration_s.is_none());
    c.close("stopped").unwrap();
    assert_eq!(rec.list()[0].result, "stopped");

    // A fresh recorder (robotd restarted) sees nothing as running.
    let rec2 = Recorder::new(&base, Instant::now());
    assert!(rec2.list().iter().all(|r| r.result != "running"));
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn full_queue_drops_instead_of_blocking() {
    let base = tmpdir("full");
    let rec = Recorder::new(&base, Instant::now()).with_queue_cap(2);
    let h = rec.start(info("drive")).unwrap();
    let big = json!({"t": "tel", "pad": "x".repeat(4096)});
    const N: u64 = 20_000;
    let t = Instant::now();
    for _ in 0..N {
        h.event(big.clone());
    }
    let spent = t.elapsed();
    let s = h.close("done").unwrap();
    assert!(s.dropped > 0, "nothing dropped: {s:?}");
    assert_eq!(s.events + s.dropped, N);
    assert_eq!(gunzip_lines(&s.events_file).len() as u64, s.events);
    assert!(spent < Duration::from_secs(5), "event() blocked: {spent:?}");
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn flushes_while_open() {
    let base = tmpdir("flush");
    let rec = Recorder::new(&base, Instant::now());
    let h = rec.start(info("auto")).unwrap();
    h.event(json!({"t": "x"}));
    std::thread::sleep(Duration::from_millis(1300));
    let text = std::fs::read_to_string(h.dir().join("events.jsonl")).unwrap();
    assert_eq!(text.lines().count(), 1, "not flushed within ~1 s");
    h.close("done").unwrap();
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn size_cap_drops_oldest_frames() {
    let base = tmpdir("cap");
    let rec = Recorder::new(&base, Instant::now())
        .with_max_bytes(25_000)
        .with_cap_check(Duration::from_millis(100));
    let h = rec.start(info("auto")).unwrap();
    for i in 0..10 {
        std::fs::write(h.frames_dir().join(format!("{i:06}.jpg")), vec![0u8; 5000]).unwrap();
        std::thread::sleep(Duration::from_millis(5)); // distinct mtimes
    }
    h.event(json!({"t": "x"}));
    std::thread::sleep(Duration::from_millis(400));
    let mut left: Vec<String> = std::fs::read_dir(h.frames_dir())
        .unwrap()
        .map(|e| e.unwrap().file_name().to_string_lossy().into_owned())
        .collect();
    left.sort();
    assert_eq!(
        left,
        ["000006.jpg", "000007.jpg", "000008.jpg", "000009.jpg"]
    );
    h.event(json!({"t": "y"})); // events keep going
    let s = h.close("done").unwrap();
    assert_eq!((s.events, s.result.as_str()), (2, "done"));
    let meta: Value =
        serde_json::from_str(&std::fs::read_to_string(s.dir.join("meta.json")).unwrap()).unwrap();
    assert_eq!(meta["frames_pruned"], 6);
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn disk_full_stops_cleanly() {
    let base = tmpdir("full-disk");
    let rec = Recorder::new(&base, Instant::now());
    let h = rec.start(info("auto")).unwrap();
    h.event(json!({"t": "a"}));
    h.inject_write_error(std::io::ErrorKind::StorageFull);
    let t = Instant::now();
    while h.failed().is_none() {
        assert!(t.elapsed() < Duration::from_secs(2), "failure not reported");
        std::thread::sleep(Duration::from_millis(5));
    }
    assert_eq!(h.failed().as_deref(), Some(DISK_FULL));
    h.event(json!({"t": "b"})); // dropped, never blocks
    let s = h.close("done").unwrap();
    assert_eq!(s.result, DISK_FULL);
    assert_eq!((s.events, s.dropped), (1, 1));
    let l = rec.list();
    assert_eq!(l[0].result, DISK_FULL, "never interrupted");
    let meta: Value =
        serde_json::from_str(&std::fs::read_to_string(s.dir.join("meta.json")).unwrap()).unwrap();
    assert_eq!(meta["requested_result"], "done");
    std::fs::remove_dir_all(&base).unwrap();
}

mod glue {
    use super::*;
    use robotd::state::Shared;

    fn shared(base: &std::path::Path) -> std::sync::Arc<Shared> {
        let (sh, _rx) = Shared::new(robotd::config::Config::default());
        *sh.recorder.lock().unwrap() = Some(Recorder::new(base, Instant::now()));
        sh
    }

    fn wait_for(p: &std::path::Path) {
        let t = Instant::now();
        while !p.exists() {
            assert!(
                t.elapsed() < Duration::from_secs(20),
                "{} never appeared",
                p.display()
            );
            std::thread::sleep(Duration::from_millis(20));
        }
    }

    #[tokio::test]
    async fn stop_does_not_block_the_runtime() {
        let base = tmpdir("glue-stop");
        let sh = shared(&base);
        let mut push = sh.events.subscribe();
        let id = robotd::recglue::start(&sh, "run", "auto", "big", None, None).unwrap();
        let dir = base.join(&id);
        let pad = "y".repeat(1000);
        for _ in 0..5_000 {
            // ~5 MB; wait for the queue instead of dropping
            loop {
                let (w, d) = {
                    let g = sh.rec_active.lock().unwrap();
                    let h = g.as_ref().unwrap();
                    let before = h.counts();
                    h.event(json!({"t": "tel", "pad": pad}));
                    (before, h.counts())
                };
                if d.1 == w.1 {
                    break;
                }
                std::thread::sleep(Duration::from_millis(1));
            }
        }
        let t = Instant::now();
        robotd::recglue::stop(&sh, "done");
        let spent = t.elapsed();
        assert!(spent < Duration::from_millis(50), "stop took {spent:?}");
        assert!(sh.state().recording.is_none());
        let mut saw = false;
        while let Ok(ev) = push.try_recv() {
            if let robotd::state::Event::Push(v) = ev {
                if v["t"] == "recording" && v["dir"].is_null() {
                    saw = true;
                }
            }
        }
        assert!(saw, "no recording dir:null push");
        let gz = dir.join("events.jsonl.gz");
        tokio::task::spawn_blocking(move || wait_for(&gz))
            .await
            .unwrap();
        // meta is written after the gzip; wait for the final result
        let meta_p = dir.join("meta.json");
        let t = Instant::now();
        loop {
            let m: Value = serde_json::from_str(&std::fs::read_to_string(&meta_p).unwrap())
                .unwrap_or(Value::Null);
            if m["result"] == "done" {
                assert!(m["events"].as_u64().unwrap() >= 5_000);
                break;
            }
            assert!(
                t.elapsed() < Duration::from_secs(20),
                "meta result never written"
            );
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
        std::fs::remove_dir_all(&base).unwrap();
    }

    #[tokio::test]
    async fn disk_full_pushes_reason() {
        let base = tmpdir("glue-full");
        let sh = shared(&base);
        let mut push = sh.events.subscribe();
        let id = robotd::recglue::start(&sh, "drive", "manual", "x", None, None).unwrap();
        sh.rec_active
            .lock()
            .unwrap()
            .as_ref()
            .unwrap()
            .inject_write_error(std::io::ErrorKind::StorageFull);
        let idle = tokio::spawn(robotd::recglue::idle_task(sh.clone()));
        let t = Instant::now();
        let reason = loop {
            match tokio::time::timeout(Duration::from_secs(5), push.recv()).await {
                Ok(Ok(robotd::state::Event::Push(v)))
                    if v["t"] == "recording" && v["dir"].is_null() =>
                {
                    break v["reason"].clone();
                }
                Ok(_) => {}
                Err(_) => panic!("no stop push"),
            }
            assert!(t.elapsed() < Duration::from_secs(5));
        };
        assert_eq!(reason, "disk full");
        idle.abort();
        let meta_p = base.join(&id).join("meta.json");
        let t = Instant::now();
        loop {
            let m: Value = serde_json::from_str(&std::fs::read_to_string(&meta_p).unwrap())
                .unwrap_or(Value::Null);
            if m["result"] == DISK_FULL {
                break;
            }
            assert!(t.elapsed() < Duration::from_secs(10), "meta: {m}");
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
        std::fs::remove_dir_all(&base).unwrap();
    }
}
