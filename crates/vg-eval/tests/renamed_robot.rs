//! The names in a cell do not matter: the built-in cell with other names moves in exactly the
//! same way.
//!
//! The copy has another robot id, other names for every link, joint, capsule, camera, rig and the
//! table frame, its links and joints in the reverse order in the URDF, its visuals in the reverse
//! order in the manifest, and another folder with other file names. The joints of a manifest have to follow the arm from base to
//! tool, so their order stays. Code that knows a name, or relies on an order or a path, fails
//! here or changes the hash of a run.

use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};
use std::sync::Mutex;
use std::sync::atomic::{AtomicUsize, Ordering};

use serde_json::{Value, json};
use vg_core::{FidelityTier, StereoRigMode};
use vg_eval::golden::{GoldenHashes, PlatformHashes, RunHashes, ScenarioRun};
use vg_eval::{
    ScenarioConfig, ScenarioId, list_scenarios, run_replay_dataset, write_synthetic_replay_dataset,
};
use vg_sim::Cell;

const ASSETS: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../assets");
const ROBOT: &str = "arm-17";
const BENCH: &str = "ur5e-bench";

/// The text of a URDF without its comments.
fn without_comments(xml: &str) -> String {
    let mut parts = xml.split("<!--");
    let mut kept = parts.next().expect("text").to_owned();
    for part in parts {
        kept.push_str(part.split_once("-->").expect("the comment ends").1);
    }
    kept
}

/// The links and joints of a URDF as separate texts, each with its name.
fn elements(urdf: &str) -> Vec<(String, String)> {
    let text = without_comments(urdf);
    let mut found = Vec::new();
    let mut rest = text.as_str();
    while let Some(start) = ["<link name=", "<joint name="]
        .iter()
        .filter_map(|tag| rest.find(tag))
        .min()
    {
        rest = &rest[start..];
        let kind = rest[1..].split_whitespace().next().expect("tag");
        let head = rest.find('>').expect("the tag ends") + 1;
        let close = format!("</{kind}>");
        let end = if rest[..head].ends_with("/>") {
            head
        } else {
            rest.find(&close).expect("the element ends") + close.len()
        };
        let name = rest.split('"').nth(1).expect("name").to_owned();
        found.push((name, rest[..end].to_owned()));
        rest = &rest[end..];
    }
    found
}

/// Replace every string of `value` that is a key of `names`.
fn rename(value: &mut Value, names: &BTreeMap<String, String>) {
    match value {
        Value::String(s) => {
            if let Some(new) = names.get(s) {
                s.clone_from(new);
            }
        }
        Value::Array(items) => items.iter_mut().for_each(|v| rename(v, names)),
        Value::Object(fields) => fields.values_mut().for_each(|v| rename(v, names)),
        _ => {}
    }
}

fn read_json(path: &Path) -> Value {
    serde_json::from_str(&std::fs::read_to_string(path).expect("file")).expect("JSON")
}

/// Every built-in cell [`renamed`], by its name.
fn all_renamed(folder: &str, edit_urdf: impl Fn(String) -> String) -> BTreeMap<String, Cell> {
    let cell = |of: &str| {
        let folder = format!("{folder}-{of}");
        (of.to_owned(), renamed(of, &folder, &edit_urdf))
    };
    Cell::built_in_names().map(cell).collect()
}

/// The built-in cell `of` with its robot under other names, loaded from the folder `folder`.
/// `edit_urdf` changes the text of the URDF.
fn renamed(of: &str, folder: &str, edit_urdf: impl Fn(String) -> String) -> Cell {
    let old_robot = "ur5e";
    let assets = Path::new(ASSETS);
    let source = assets.join("robots").join(old_robot);
    let urdf = std::fs::read_to_string(source.join("robot.urdf")).expect("URDF");
    let parts = elements(&urdf);
    let mut names = BTreeMap::new();
    for (i, (name, _)) in parts.iter().enumerate() {
        names.insert(name.clone(), format!("part{i}"));
    }
    assert_eq!(names.len(), parts.len(), "each name is used once");
    assert!(names.len() > 20 && names.contains_key("tool0"));

    let body: Vec<String> = parts
        .iter()
        .rev()
        .map(|(_, text)| {
            names.iter().fold(text.clone(), |text, (old, new)| {
                text.replace(&format!("\"{old}\""), &format!("\"{new}\""))
            })
        })
        .collect();
    let urdf = format!("<robot name=\"{ROBOT}\">\n{}\n</robot>\n", body.join("\n"));
    let left: BTreeSet<&String> = names
        .keys()
        .filter(|old| urdf.contains(&format!("\"{old}\"")))
        .collect();
    assert!(left.is_empty(), "still named: {left:?}");

    let mut manifest = read_json(&source.join("robot.json"));
    for field in ["base_link", "tcp_link", "joints", "visuals"] {
        rename(&mut manifest[field], &names);
    }
    manifest["visuals"].as_array_mut().expect("list").reverse();
    manifest["id"] = json!(ROBOT);
    manifest["name"] = json!("An arm under another name");
    manifest["urdf"] = json!("description.urdf");

    let mut cell = read_json(&assets.join(format!("cells/{of}.json")));
    let scene = &mut cell["scene"];
    scene["robots"][0]["id"] = json!(ROBOT);
    scene["robots"][0]["manifest"] = json!("../machines/seventeen/arm.json");
    let mut items = BTreeMap::new();
    for list in ["frames", "rigs", "cameras"] {
        for item in scene[list].as_array_mut().expect("list") {
            let id = item["id"].as_str().expect("id").to_owned();
            items.insert(id, format!("item{}", items.len()));
            let parent = item["parent"].as_str().expect("parent").to_owned();
            if let Some(link) = parent.strip_prefix(&format!("{old_robot}/")) {
                item["parent"] = json!(format!("{ROBOT}/{}", names[link]));
            }
        }
    }
    assert!(items.contains_key("table") && items.contains_key("cam_eih"));
    for list in ["frames", "rigs", "cameras"] {
        rename(&mut cell["scene"][list], &items);
    }
    rename(&mut cell["roles"], &items);
    cell["roles"]["robot"] = json!(ROBOT);
    let capsules = cell["arm_capsules"].as_array_mut().expect("list");
    for (i, capsule) in capsules.iter_mut().enumerate() {
        capsule["name"] = json!(format!("part of the arm {i}"));
        rename(&mut capsule["from_link"], &names);
        rename(&mut capsule["to_link"], &names);
    }

    let root = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(folder);
    let (cells, machine) = (root.join("cells"), root.join("machines/seventeen"));
    std::fs::create_dir_all(&cells).expect("folder");
    std::fs::create_dir_all(&machine).expect("folder");
    std::fs::write(machine.join("description.urdf"), edit_urdf(urdf)).expect("written");
    std::fs::write(machine.join("arm.json"), manifest.to_string()).expect("written");
    let file = cells.join("renamed.json");
    std::fs::write(&file, cell.to_string()).expect("written");
    Cell::load(&file).expect("the renamed cell is valid")
}

fn hash(cell: &Cell, cfg: &ScenarioConfig) -> RunHashes {
    let run = ScenarioRun::run(cell, cfg).expect("runs");
    let id = run.log().cell.as_ref();
    assert_eq!(id, Some(cell.id()), "the log names the cell");
    run.golden_hashes().expect("hash")
}

/// Names of the runs whose hash in the cell of `cells` for them is not that of the built-in cell,
/// which is taken from `recorded` if it is there.
fn different(
    cells: &BTreeMap<String, Cell>,
    runs: &[(String, ScenarioConfig)],
    recorded: &PlatformHashes,
) -> Vec<String> {
    let next = AtomicUsize::new(0);
    let out = Mutex::new(Vec::new());
    let workers = std::thread::available_parallelism().map_or(1, std::num::NonZero::get);
    std::thread::scope(|scope| {
        for _ in 0..workers.min(runs.len()) {
            scope.spawn(|| {
                while let Some((name, cfg)) = runs.get(next.fetch_add(1, Ordering::Relaxed)) {
                    let built_in = recorded.get(name).cloned();
                    let own = cfg.own_cell().expect("a built-in cell");
                    let built_in = built_in.unwrap_or_else(|| hash(own, cfg));
                    if hash(&cells[&own.id().name], cfg) != built_in {
                        out.lock().unwrap().push(name.clone());
                    }
                }
            });
        }
    });
    let mut out = out.into_inner().unwrap();
    out.sort();
    out
}

fn presets(ids: impl IntoIterator<Item = ScenarioId>) -> Vec<(String, ScenarioConfig)> {
    ids.into_iter()
        .map(|id| (id.slug().to_owned(), ScenarioConfig::preset(id)))
        .collect()
}

/// Each way a run uses the robot: both cameras, laser, arm capsules in the image, a held plate
/// behind them, and each stereo pair. One simulated second of each, because every frame is slow.
fn short_runs() -> Vec<(String, ScenarioConfig)> {
    let mut runs = presets([
        ScenarioId::G1PoseReachNominal,
        ScenarioId::E1ExternalLineOpenLoop,
        ScenarioId::E4EyeInHandContourFollow,
        ScenarioId::E4PhotometricMetallicGlare,
        ScenarioId::E5OverheadGuidedLaserLock,
        ScenarioId::G8StaticGuideOccluded,
    ]);
    for (name, rig) in [
        ("wrist stereo", StereoRigMode::WristStereo),
        ("ceiling stereo", StereoRigMode::CeilingStereo),
    ] {
        let mut stereo = ScenarioConfig::preset(ScenarioId::G1PoseReachNominal);
        stereo.pose_reach_mut().unwrap().fidelity = FidelityTier::SyntheticImage;
        stereo.stereo_rig = rig;
        runs.push((name.to_owned(), stereo));
    }
    for (_, cfg) in &mut runs {
        cfg.duration_s = cfg.duration_s.min(1.0);
    }
    runs
}

#[test]
fn the_same_arm_under_other_names_moves_the_same() {
    let cells = all_renamed("renamed", |urdf| urdf);
    for built_in in Cell::all_built_in() {
        let cell = &cells[&built_in.id().name];
        assert_eq!(cell.spec().roles.robot, ROBOT);
        assert_ne!(cell.id(), built_in.id());
    }
    let differ = different(&cells, &short_runs(), &PlatformHashes::new());
    assert!(differ.is_empty(), "moved differently: {differ:?}");
}

/// A run written as a replay dataset and replayed, each time with the arm of `cell`. The hash of
/// the log, and the manifest with the poses and joint angles of the frames.
fn replay(cell: &Cell, folder: &str) -> (RunHashes, Value) {
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(folder);
    let mut cfg = ScenarioConfig::preset(ScenarioId::E4EyeInHandContourFollow);
    cfg.duration_s = 0.4;
    let manifest = write_synthetic_replay_dataset(cell, &dir, &cfg, 6).expect("written");
    let log = run_replay_dataset(cell, &manifest).expect("replayed");
    assert_eq!(log.cell.as_ref(), Some(cell.id()));
    let hash = ScenarioRun::Log(Box::new(log))
        .golden_hashes()
        .expect("hash");
    (hash, read_json(&manifest))
}

#[test]
fn a_replay_is_the_same_with_the_renamed_arm() {
    let cell = renamed(BENCH, "renamed-replay", |urdf| urdf);
    let built_in = replay(Cell::built_in(), "replay-built-in");
    assert_eq!(replay(&cell, "replay-renamed"), built_in);
}

/// The comparison above can fail: an upper arm that is 0.01 mm longer changes every run.
#[test]
fn an_arm_with_another_length_moves_differently() {
    let cells = all_renamed("longer", |urdf| {
        let longer = urdf.replace("xyz=\"-0.425 0 0\"", "xyz=\"-0.42501 0 0\"");
        assert_ne!(urdf, longer, "the length of the upper arm is in the URDF");
        longer
    });
    let runs = short_runs();
    let differ = different(&cells, &runs, &PlatformHashes::new());
    assert_eq!(differ.len(), runs.len(), "changed only: {differ:?}");
    let built_in = replay(Cell::built_in(), "longer-replay-built-in");
    assert_ne!(replay(&cells[BENCH], "longer-replay").0, built_in.0);
}

/// One whole preset for each way a run reads the robot. The arm's shadow in photometric images
/// and the stereo pairs, which no preset uses, are in [`short_runs`].
const CODE_PATHS: [ScenarioId; 13] = [
    // Tier A: a guidance law, contour following, and the random start poses of pose reach.
    ScenarioId::E0IbvsConverge,
    ScenarioId::E0LineFollowDisturbance,
    ScenarioId::G1PoseReachReference,
    // Tier B with the wrist camera: pose reach; contour with delay and lost images.
    ScenarioId::G1PoseReachNominal,
    ScenarioId::E3MultirateOcclusionRecovery,
    // A path from the external camera: a line, and a part with a prior.
    ScenarioId::E1ExternalLineOpenLoop,
    ScenarioId::E6PriorGuidedAcquisitionMoved,
    // Laser: start from the overhead view, and the overhead camera as a watchdog.
    ScenarioId::E5OverheadGuidedLaserLock,
    ScenarioId::E5CrossSensorCalibWatchdog,
    // The only preset with a constructor of its own for the cell.
    ScenarioId::E5GrazingRayGuard,
    // Object following: a moving object, and a survey of a crowded table.
    ScenarioId::G7DomeFastMotion,
    ScenarioId::G7ClutterLearned,
    // A static camera: parked arm, joint errors, drawn and predicted arm with a held plate.
    ScenarioId::G8StaticGuideJointError,
];

#[test]
#[ignore = "runs whole presets; use --release and --ignored"]
fn a_preset_of_every_code_path_runs_the_same_with_the_renamed_arm() {
    whole_presets_run_the_same("renamed-paths", CODE_PATHS);
}

#[test]
#[ignore = "runs every preset, before a release; use --release and --ignored"]
fn every_preset_runs_the_same_with_the_renamed_arm() {
    let all: Vec<_> = list_scenarios().into_iter().map(|d| d.id).collect();
    assert!(all.len() > 50);
    whole_presets_run_the_same("renamed-all", all);
}

fn whole_presets_run_the_same(folder: &str, ids: impl IntoIterator<Item = ScenarioId>) {
    let cells = all_renamed(folder, |urdf| urdf);
    let runs = presets(ids);
    let golden = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/golden/log_hashes.json");
    let mut golden = GoldenHashes::load(&golden).expect("golden hashes").0;
    let recorded = golden.remove(&GoldenHashes::platform_key());
    let differ = different(&cells, &runs, &recorded.unwrap_or_default());
    assert!(differ.is_empty(), "moved differently: {differ:?}");
}
