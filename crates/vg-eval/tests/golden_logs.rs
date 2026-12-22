//! Golden-log guard for refactors: hashes every preset's seeded run output and compares the
//! hashes with `tests/golden/log_hashes.json`.
//!
//! Hashed per preset: the canonical `ExperimentLog` JSON with host wall-clock fields zeroed and
//! the echoed input `config` and the `upstream_pins` string removed (a schema or version change
//! is not a result change; `tests/upstream_pins.rs` checks the pins),
//! plus the pose-reach report (G1) or the E5 laser diagnostics. Floating-point results can
//! differ between platforms (system `libm`), so hashes are stored per platform key
//! (`<arch>-<os>`); a platform without recorded hashes is skipped with a message.
//!
//! ```bash
//! cargo test --release -p vg-eval --test golden_logs -- --ignored --nocapture
//! VG_BLESS=1 cargo test --release -p vg-eval --test golden_logs -- --ignored   # re-bless
//! ```
//!
//! A hash may change only in a commit that explains why and re-measures `docs/dev/results/`.

use std::collections::BTreeMap;
use std::path::PathBuf;
use std::sync::Mutex;
use std::sync::atomic::{AtomicUsize, Ordering};

use serde_json::Value;
use vg_eval::{
    ScenarioConfig, ScenarioId, list_scenarios, run_laser_scenario, run_pose_reach, run_scenario,
};

const WALL_KEYS: [&str; 3] = ["wall_step_ms", "total_wall_time_ms", "wall_time_ms"];
/// Per-stage timing keys: removed (not zeroed) so hashes of logs without them are unchanged.
const TIMING_KEYS: [&str; 3] = ["stage_wall_ms", "stage_wall_p50_ms", "stage_wall_p95_ms"];

fn golden_path() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/golden/log_hashes.json")
}

fn platform_key() -> String {
    format!("{}-{}", std::env::consts::ARCH, std::env::consts::OS)
}

fn scrub(v: &mut Value) {
    match v {
        Value::Object(map) => {
            map.retain(|k, _| !TIMING_KEYS.contains(&k.as_str()));
            for (k, child) in map.iter_mut() {
                if WALL_KEYS.contains(&k.as_str()) {
                    *child = Value::from(0.0);
                } else {
                    scrub(child);
                }
            }
        }
        Value::Array(items) => items.iter_mut().for_each(scrub),
        _ => {}
    }
}

fn fnv1a64(bytes: &[u8]) -> u64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for &b in bytes {
        h ^= u64::from(b);
        h = h.wrapping_mul(0x0100_0000_01b3);
    }
    h
}

fn canonical<T: serde::Serialize>(x: &T) -> String {
    let mut v = serde_json::to_value(x).expect("serialize");
    if let Value::Object(map) = &mut v {
        map.remove("config");
        map.remove("upstream_pins");
    }
    scrub(&mut v);
    serde_json::to_string(&v).expect("canonical json")
}

fn hash_preset(id: ScenarioId) -> String {
    let cfg = ScenarioConfig::preset(id);
    let text = if cfg.pose_reach.is_some() {
        let out = run_pose_reach(&cfg).expect("pose reach run");
        format!("{}|{}", canonical(&out.log), canonical(&out.report))
    } else if id.is_e5_laser() {
        let d = run_laser_scenario(&cfg).expect("laser run");
        format!(
            "{}|{}|{}|{}|{:016x}",
            canonical(&d.log),
            d.normal_flip_count,
            d.total_grazing_rejected,
            d.total_spatter_rejected,
            d.surface_pos_3d_rms_mm.to_bits()
        )
    } else {
        canonical(&run_scenario(&cfg).expect("scenario run"))
    };
    format!("{:016x}", fnv1a64(text.as_bytes()))
}

fn hash_all() -> BTreeMap<String, String> {
    let ids: Vec<ScenarioId> = list_scenarios().into_iter().map(|d| d.id).collect();
    let next = AtomicUsize::new(0);
    let out = Mutex::new(BTreeMap::new());
    let workers = std::thread::available_parallelism().map_or(1, std::num::NonZero::get);
    std::thread::scope(|scope| {
        for _ in 0..workers.min(ids.len()) {
            scope.spawn(|| {
                loop {
                    let i = next.fetch_add(1, Ordering::Relaxed);
                    let Some(&id) = ids.get(i) else { break };
                    let h = hash_preset(id);
                    out.lock().unwrap().insert(id.slug().to_owned(), h);
                }
            });
        }
    });
    out.into_inner().unwrap()
}

#[test]
#[ignore = "refactor guard: runs every preset; use --release and --ignored"]
fn every_preset_reproduces_its_golden_log_hash() {
    let current = hash_all();
    let path = golden_path();
    let mut file: BTreeMap<String, BTreeMap<String, String>> = std::fs::read_to_string(&path)
        .ok()
        .map(|t| serde_json::from_str(&t).expect("golden file parses"))
        .unwrap_or_default();
    let key = platform_key();

    if std::env::var_os("VG_BLESS").is_some() {
        file.insert(key.clone(), current);
        std::fs::create_dir_all(path.parent().unwrap()).unwrap();
        std::fs::write(
            &path,
            format!("{}\n", serde_json::to_string_pretty(&file).unwrap()),
        )
        .unwrap();
        eprintln!("blessed golden hashes for {key} in {}", path.display());
        return;
    }

    let Some(expected) = file.get(&key) else {
        eprintln!(
            "no golden hashes recorded for {key}; skipping (bless with VG_BLESS=1). Measured:\n{}",
            serde_json::to_string_pretty(&current).unwrap()
        );
        return;
    };
    let mut diffs = Vec::new();
    for (slug, h) in &current {
        match expected.get(slug) {
            Some(e) if e == h => {}
            Some(e) => diffs.push(format!("{slug}: {e} -> {h}")),
            None => diffs.push(format!("{slug}: new preset ({h})")),
        }
    }
    for slug in expected.keys() {
        if !current.contains_key(slug) {
            diffs.push(format!("{slug}: preset removed"));
        }
    }
    assert!(
        diffs.is_empty(),
        "golden log hashes changed on {key}:\n{}",
        diffs.join("\n")
    );
}
