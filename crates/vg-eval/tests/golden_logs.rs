//! Golden-log guard for refactors: compares the two hashes of every preset's seeded run
//! ([`vg_eval::golden`]) with `tests/golden/log_hashes.json`. A platform without recorded
//! hashes is skipped with a message.
//!
//! `vg-cli regress --check` makes the same comparison on the runs it measures; this test runs
//! the presets on all cores and nothing else, so it is the faster check during a refactor.
//!
//! ```bash
//! cargo test --release -p vg-eval --test golden_logs -- --ignored --nocapture
//! VG_BLESS=1 cargo test --release -p vg-eval --test golden_logs -- --ignored   # re-bless
//! ```
//!
//! A hash may change only in a commit that explains why and re-measures `docs/dev/results/`.

use std::path::PathBuf;
use std::sync::Mutex;
use std::sync::atomic::{AtomicUsize, Ordering};

use vg_eval::golden::{GoldenHashes, PlatformHashes, ScenarioRun};
use vg_eval::{ScenarioConfig, ScenarioId, list_scenarios};
use vg_sim::Cell;

fn golden_path() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/golden/log_hashes.json")
}

fn hash_all(cell: &Cell) -> PlatformHashes {
    let ids: Vec<ScenarioId> = list_scenarios().into_iter().map(|d| d.id).collect();
    let next = AtomicUsize::new(0);
    let out = Mutex::new(PlatformHashes::new());
    let workers = std::thread::available_parallelism().map_or(1, std::num::NonZero::get);
    std::thread::scope(|scope| {
        for _ in 0..workers.min(ids.len()) {
            scope.spawn(|| {
                loop {
                    let i = next.fetch_add(1, Ordering::Relaxed);
                    let Some(&id) = ids.get(i) else { break };
                    let h = ScenarioRun::run(cell, &ScenarioConfig::preset(id))
                        .and_then(|run| run.golden_hashes())
                        .expect("preset runs");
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
    let current = hash_all(Cell::built_in());
    let path = golden_path();
    let golden = GoldenHashes::load(&path).unwrap();
    let key = GoldenHashes::platform_key();

    if std::env::var_os("VG_BLESS").is_some() {
        golden.bless(&path, current).unwrap();
        eprintln!("blessed golden hashes for {key} in {}", path.display());
        return;
    }

    let measured = serde_json::to_string_pretty(&current).unwrap();
    let Some(diffs) = golden.compare(&current, |_| true) else {
        eprintln!(
            "no golden hashes recorded for {key}; skipping (bless with VG_BLESS=1). Measured:\n{measured}"
        );
        return;
    };
    assert!(
        diffs.is_empty(),
        "golden log hashes changed on {key}:\n{}\nMeasured:\n{measured}",
        diffs.join("\n")
    );
}
