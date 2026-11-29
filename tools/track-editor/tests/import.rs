use std::path::{Path, PathBuf};
use std::process::Command;

fn editor() -> Command {
    let mut c = Command::new(env!("CARGO_BIN_EXE_track-editor"));
    c.current_dir(env!("CARGO_MANIFEST_DIR"));
    c
}

fn root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

#[test]
fn an_unknown_track_is_refused() {
    let out = editor().args(["build", "no_such_track", "--no-edits"]).output().unwrap();
    assert!(!out.status.success());
    let err = String::from_utf8_lossy(&out.stderr);
    assert!(err.contains("no track or recipe") && err.contains("zandvoort"), "{err}");
    let out = editor().args(["build", "zandvoort", "--apply", "--out", "x"]).output().unwrap();
    assert!(!out.status.success() && String::from_utf8_lossy(&out.stderr).contains("one or the other"));
}

#[test]
fn build_writes_zandvoort_as_committed() {
    if !root().join("data/raw/zandvoort").is_dir() {
        eprintln!("skipped: data/raw/zandvoort is missing (track-editor fetch zandvoort)");
        return;
    }
    let tmp = std::env::temp_dir().join(format!("track-editor-build-{}", std::process::id()));
    let summary = tmp.join("summary.json");
    let out = editor()
        .args(["build", "zandvoort", "--out"])
        .arg(&tmp)
        .arg("--summary")
        .arg(&summary)
        .output()
        .unwrap();
    assert!(out.status.success(), "{}", String::from_utf8_lossy(&out.stderr));
    for ext in ["toml", "scenery.toml", "ground", "height", "far", "far.toml"] {
        let built = std::fs::read(tmp.join(format!("zandvoort.{ext}"))).unwrap();
        let committed = std::fs::read(root().join(format!("data/tracks/zandvoort.{ext}"))).unwrap();
        assert!(built == committed, "zandvoort.{ext} differs from data/tracks/");
    }
    let s: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(&summary).unwrap()).unwrap();
    assert_eq!(s["ok"], true);
    assert_eq!(s["recipe"], "data/tracks/import/zandvoort.toml");
    assert_eq!(s["edits_file"], "data/tracks/edits/zandvoort.edits.toml");
    let applied: Vec<&str> = s["edits"].as_array().unwrap().iter().filter(|e| e["status"] == "applied").filter_map(|e| e["id"].as_str()).collect();
    assert_eq!(applied, ["e6", "e7", "e8", "pit_lane", "r1", "r2"]);
    assert!(tmp.join("diagnostics/report.txt").is_file());
    let _ = std::fs::remove_dir_all(&tmp);
}

#[test]
fn fetch_dry_run_downloads_nothing() {
    if !root().join("data/raw/zandvoort").is_dir() {
        eprintln!("skipped: data/raw/zandvoort is missing");
        return;
    }
    let out = editor().args(["fetch", "data/tracks/import/zandvoort.toml", "--dry-run"]).current_dir(root()).output().unwrap();
    let text = String::from_utf8_lossy(&out.stdout);
    assert!(out.status.success(), "{}", String::from_utf8_lossy(&out.stderr));
    assert!(text.contains("raw/zandvoort/dtm_05m.tif") && text.contains("Nothing to download."), "{text}");
}
