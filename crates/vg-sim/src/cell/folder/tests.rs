//! A server must open no file outside the cell folder, and must not tell about one.

use serde_json::{Value, json};

use super::*;
use crate::cell::BUILT_IN_CELL_JSON;

/// Text of the files outside the folder. No message may hold it.
const SECRET: &str = "{\"password\": \"swordfish\"}";

/// `<scratch>/inside` is laid out as the folder `assets`; `<scratch>/outside` holds a complete
/// second robot, so that only its place is wrong with it.
struct Scratch(PathBuf);

impl Scratch {
    fn new(name: &str) -> Self {
        let dir = format!("vg-cell-folder-{}-{name}", std::process::id());
        let scratch = Self(std::env::temp_dir().join(dir));
        let assets = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets");
        for robot in ["inside/robots/ur5e", "outside"] {
            for file in ["robot.json", "robot.urdf", "LICENSE"] {
                let text = std::fs::read_to_string(assets.join("robots/ur5e").join(file)).unwrap();
                scratch.write(&format!("{robot}/{file}"), &text);
            }
        }
        scratch.write("inside/cells/bench.json", BUILT_IN_CELL_JSON);
        scratch.write("outside/secret.json", SECRET);
        scratch.write("outside/base.glb", SECRET);
        scratch
    }

    fn write(&self, file: &str, text: &str) {
        let path = self.0.join(file);
        std::fs::create_dir_all(path.parent().unwrap()).unwrap();
        std::fs::write(path, text).unwrap();
    }

    fn edit(&self, file: &str, pointer: &str, value: Value) {
        let path = self.0.join(file);
        let mut json: Value =
            serde_json::from_str(&std::fs::read_to_string(&path).unwrap()).unwrap();
        *json.pointer_mut(pointer).unwrap() = value;
        self.write(file, &json.to_string());
    }

    fn manifest_of_the_cell(&self, path: &str) {
        self.edit(CELL, "/scene/robots/0/manifest", json!(path));
    }

    fn folder(&self) -> CellFolder {
        CellFolder::open(&self.0.join("inside")).unwrap()
    }

    /// The message for the cell `bench`, which must not tell about files outside the folder.
    fn error(&self) -> String {
        let error = self.folder().load("bench").err().unwrap().to_string();
        assert!(error.contains("cells/bench.json"), "{error}");
        assert!(!error.contains("swordfish"), "{error}");
        let scratch = self.0.canonicalize().unwrap();
        assert!(!error.contains(scratch.to_str().unwrap()), "{error}");
        error
    }

    fn refuses(&self, written: &str) {
        let error = self.error();
        let text = format!("`{written}` must be a relative path to a file in the cell folder");
        assert!(error.contains(&text), "{error}");
        assert!(error.contains("scene.robots[0].manifest"), "{error}");
    }
}

impl Drop for Scratch {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

const CELL: &str = "inside/cells/bench.json";
const ROBOT: &str = "inside/robots/ur5e/robot.json";

#[test]
fn a_cell_of_the_folder_is_the_cell_that_load_reads() {
    let scratch = Scratch::new("same");
    let folder = scratch.folder();
    assert_eq!(folder.names().unwrap(), ["bench"]);
    let cell = folder.load("bench").unwrap();
    assert_eq!(
        cell.id(),
        Cell::load(&scratch.0.join(CELL)).unwrap().id(),
        "both ways read the same files"
    );
    assert_eq!(cell.id().content_hash, Cell::built_in().id().content_hash);
}

#[test]
fn only_the_cell_files_are_listed() {
    let scratch = Scratch::new("names");
    scratch.write("inside/cells/.hidden.json", "{}");
    scratch.write("inside/cells/notes.txt", "");
    scratch.write("inside/cells/another.json", "{}");
    assert_eq!(scratch.folder().names().unwrap(), ["another", "bench"]);
    let empty = CellFolder::open(&scratch.0.join("outside")).unwrap();
    assert!(empty.names().unwrap().is_empty());
    assert!(CellFolder::open(&scratch.0.join("nowhere")).is_err());
}

#[test]
fn a_name_is_never_a_path() {
    let scratch = Scratch::new("name");
    let absolute = scratch.0.join("outside/secret");
    for name in [
        "../../outside/secret",
        "../cells/bench",
        "./bench",
        "bench.json",
        "",
        absolute.to_str().unwrap(),
    ] {
        let error = scratch.folder().load(name).err().unwrap().to_string();
        assert!(error.contains("there is no such cell"), "{error}");
    }
}

#[test]
fn a_path_out_of_the_folder_is_refused() {
    let scratch = Scratch::new("dots");
    // The robot outside is complete, and the unrestricted loader takes it.
    scratch.manifest_of_the_cell("../../outside/robot.json");
    assert!(Cell::load(&scratch.0.join(CELL)).is_ok());
    scratch.refuses("../../outside/robot.json");
    // A file that does not exist gets the same answer as one that does.
    for path in ["../../outside/secret.json", "../../outside/nothing.json"] {
        scratch.manifest_of_the_cell(path);
        scratch.refuses(path);
    }
    scratch.manifest_of_the_cell("../robots/ur5e/robot.json");
    scratch.edit(ROBOT, "/urdf", json!("../../../outside/robot.urdf"));
    scratch.refuses("../../../outside/robot.urdf");
}

#[test]
fn an_absolute_path_is_refused_even_into_the_folder() {
    let scratch = Scratch::new("absolute");
    let folder = scratch.0.canonicalize().unwrap();
    let error = |field: &str| {
        let error = scratch.folder().load("bench").err().unwrap().to_string();
        assert!(
            error.contains(field) && error.contains("relative"),
            "{error}"
        );
    };
    for robot in ["outside", "inside/robots/ur5e"] {
        let robot = folder.join(robot);
        scratch.edit(ROBOT, "/urdf", json!(robot.join("robot.urdf")));
        error("scene.robots[0].manifest");
        scratch.edit(ROBOT, "/urdf", json!("robot.urdf"));
        scratch.edit(ROBOT, "/visuals/0/mesh", json!(robot.join("base.glb")));
        error("visuals");
        scratch.edit(ROBOT, "/visuals/0/mesh", json!("base.glb"));
        scratch.manifest_of_the_cell(robot.join("robot.json").to_str().unwrap());
        error("scene.robots[0].manifest");
        scratch.manifest_of_the_cell("../robots/ur5e/robot.json");
    }
    assert!(scratch.folder().load("bench").is_ok());
}

#[cfg(unix)]
#[test]
fn a_symbolic_link_out_of_the_folder_is_refused() {
    use std::os::unix::fs::symlink;

    let scratch = Scratch::new("link");
    let robots = scratch.0.join("inside/robots");
    // A link to a file, to a folder, and to nothing.
    symlink(scratch.0.join("outside/robot.json"), robots.join("a.json")).unwrap();
    symlink(scratch.0.join("outside"), robots.join("b")).unwrap();
    symlink(scratch.0.join("outside/nothing"), robots.join("c.json")).unwrap();
    for path in [
        "../robots/a.json",
        "../robots/b/robot.json",
        "../robots/b/nothing.json",
        "../robots/c.json",
    ] {
        scratch.manifest_of_the_cell(path);
        scratch.refuses(path);
    }

    // The cell file itself, and the folder of the cells.
    let cells = scratch.0.join("inside/cells");
    symlink(scratch.0.join("outside/secret.json"), cells.join("s.json")).unwrap();
    let error = scratch.folder().load("s").err().unwrap().to_string();
    assert!(error.contains("must not lead out"), "{error}");
    assert!(!error.contains("swordfish"), "{error}");
    std::fs::remove_dir_all(&cells).unwrap();
    symlink(scratch.0.join("outside"), &cells).unwrap();
    assert!(scratch.folder().names().is_err());
    assert!(scratch.folder().load("secret").is_err());

    // A link that stays inside is fine.
    let scratch = Scratch::new("link-inside");
    symlink("ur5e", scratch.0.join("inside/robots/arm")).unwrap();
    scratch.manifest_of_the_cell("../robots/arm/robot.json");
    assert!(scratch.folder().load("bench").is_ok());
}

#[test]
fn a_missing_or_broken_file_is_named_as_the_cell_names_it() {
    let scratch = Scratch::new("missing");
    scratch.manifest_of_the_cell("../robots/ur5e/none.json");
    let error = scratch.error();
    let text = "scene.robots[0].manifest: `../robots/ur5e/none.json`: there is no such file";
    assert!(error.contains(text), "{error}");
    // A folder is no file.
    scratch.manifest_of_the_cell("../robots");
    assert!(scratch.error().contains("there is no such file"));

    std::fs::write(scratch.0.join("inside/robots/bytes.json"), [0xff, 0xfe]).unwrap();
    scratch.manifest_of_the_cell("../robots/bytes.json");
    assert!(scratch.error().contains("is not a text"));

    let large = std::fs::File::create(scratch.0.join("inside/robots/large.json")).unwrap();
    large.set_len(MAX_TEXT_BYTES + 1).unwrap();
    scratch.manifest_of_the_cell("../robots/large.json");
    assert!(scratch.error().contains("is larger than 16 MB"));
}

/// The manifest names the mesh files. The paths that the URDF names are not used at all.
#[test]
fn meshes_come_from_the_folder_and_only_from_the_manifest() {
    let scratch = Scratch::new("meshes");
    let mesh = |file: &str| {
        scratch.edit(ROBOT, "/visuals/0/mesh", json!(file));
    };
    for path in ["../../../outside/base.glb", "../../../outside/none.glb"] {
        mesh(path);
        scratch.refuses(path);
    }
    mesh("robot.urdf");
    let error = scratch.error();
    assert!(
        error.contains("visuals: `robot.urdf`: a mesh must"),
        "{error}"
    );

    mesh("meshes/base.glb");
    let urdf = scratch.0.join("inside/robots/ur5e/robot.urdf");
    let text = std::fs::read_to_string(&urdf).unwrap();
    let start = text.find("<mesh filename=\"").unwrap() + "<mesh filename=\"".len();
    let end = start + text[start..].find('"').unwrap();
    let named = "../../../outside/base.glb";
    std::fs::write(&urdf, format!("{}{named}{}", &text[..start], &text[end..])).unwrap();
    let folder = scratch.folder();
    let cell = folder.load("bench").unwrap();
    assert_eq!(folder.mesh(&cell, named), None);
    assert_eq!(folder.mesh(&cell, "robot.urdf"), None);
    assert_eq!(folder.mesh(&cell, "meshes/base.glb"), None, "not there yet");
    scratch.write("inside/robots/ur5e/meshes/base.glb", "glTF");
    let found = folder.mesh(&cell, "meshes/base.glb").unwrap();
    assert_eq!(std::fs::read_to_string(found).unwrap(), "glTF");
    assert!(
        folder
            .robot_license(&cell)
            .unwrap()
            .ends_with("ur5e/LICENSE")
    );
}

/// The mesh is looked up again for each request, so a link that is made later is refused as well.
#[cfg(unix)]
#[test]
fn a_mesh_replaced_by_a_link_out_of_the_folder_is_not_found() {
    use std::os::unix::fs::symlink;

    let scratch = Scratch::new("mesh-link");
    let folder = scratch.folder();
    let cell = folder.load("bench").unwrap();
    let mesh = cell.robot_manifest().visuals[0].mesh.clone();
    let path = scratch.0.join("inside/robots/ur5e").join(&mesh);
    std::fs::create_dir_all(path.parent().unwrap()).unwrap();
    symlink(scratch.0.join("outside/base.glb"), &path).unwrap();
    assert_eq!(folder.mesh(&cell, &mesh), None);
    let error = scratch.error();
    assert!(error.contains("must not lead out"), "{error}");

    // A link inside the folder could give any of its files the name LICENSE.
    let license = scratch.0.join("inside/robots/ur5e/LICENSE");
    for other in ["outside/LICENSE", "inside/robots/ur5e/robot.urdf"] {
        std::fs::remove_file(&license).unwrap();
        symlink(scratch.0.join(other), &license).unwrap();
        assert_eq!(folder.robot_license(&cell), None, "{other}");
    }
}

/// The stack of a worker thread of a server.
const WORKER_STACK: usize = 2 * 1024 * 1024;

/// A file that is only deep, not large, must not end the program: an overflow of the stack aborts
/// the process, and this test with it.
#[test]
fn no_nesting_overflows_the_stack_of_a_worker() {
    const DEEP: usize = 100_000;
    let nested = |open: &str, close: &str| open.repeat(DEEP) + &close.repeat(DEEP);
    let on_a_worker = |scratch: &Scratch| {
        std::thread::scope(|s| {
            let worker = std::thread::Builder::new().stack_size(WORKER_STACK);
            worker
                .spawn_scoped(s, || scratch.error())
                .unwrap()
                .join()
                .unwrap()
        })
    };
    let robot = "inside/robots/ur5e";
    let urdf = Scratch::new("deep-link");
    let text = std::fs::read_to_string(urdf.0.join(robot).join("robot.urdf")).unwrap();
    let elements = nested("<a>", "</a>");
    for parent in ["gazebo", "link name=\"deep\""] {
        let close = parent.split(' ').next().unwrap();
        let part = format!("<{parent}>{elements}</{close}></robot>");
        urdf.write(
            &format!("{robot}/robot.urdf"),
            &text.replace("</robot>", &part),
        );
        let error = on_a_worker(&urdf);
        let limit = "scene.robots[0].manifest: the URDF has more than 64 elements inside";
        assert!(error.contains(limit), "{error}");
    }
    // Text after the robot, and tags that are never closed.
    for part in [format!("</robot>{elements}"), "<a>".repeat(DEEP)] {
        urdf.write(
            &format!("{robot}/robot.urdf"),
            &text.replace("</robot>", &part),
        );
        assert!(on_a_worker(&urdf).contains("more than 64 elements"));
    }

    // `serde_json` has a limit of its own, for known fields, unknown ones and free ones.
    let json = Scratch::new("deep-json");
    for list in [
        nested("[", "]"),
        nested("{\"a\":", "}").replace(":}", ":0}"),
    ] {
        // The version is read first, before the type of any other field is known.
        json.write(CELL, &format!("{{\"format\": {list}}}"));
        let error = on_a_worker(&json);
        assert!(error.contains("recursion limit"), "{error}");
        for known in ["{", "\"projection\": {"] {
            let deep = BUILT_IN_CELL_JSON.replacen(known, &format!("{known}\"a\": {list},"), 1);
            assert_ne!(deep, BUILT_IN_CELL_JSON);
            json.write(CELL, &deep);
            on_a_worker(&json);
        }
        json.write(CELL, BUILT_IN_CELL_JSON);
        for field in ["a", "license", "visuals"] {
            json.write(
                &format!("{robot}/robot.json"),
                &format!("{{\"{field}\": {list}}}"),
            );
            let error = on_a_worker(&json);
            assert!(error.contains("scene.robots[0].manifest"), "{error}");
        }
        let manifest = std::fs::read_to_string(json.0.join("outside/robot.json")).unwrap();
        json.write(&format!("{robot}/robot.json"), &manifest);
    }
}

#[test]
fn a_robot_has_at_most_256_links_and_10000_elements() {
    let scratch = Scratch::new("links");
    let file = "inside/robots/ur5e/robot.urdf";
    let text = std::fs::read_to_string(scratch.0.join(file)).unwrap();
    let there = Cell::built_in().robot().links().len();
    let with = |links: usize| {
        let more: String = (there..links)
            .map(|i| {
                format!(
                    "<link name=\"x{i}\"/><joint name=\"j{i}\" type=\"fixed\">\
                     <parent link=\"tool0\"/><child link=\"x{i}\"/></joint>"
                )
            })
            .collect();
        scratch.write(file, &text.replace("</robot>", &(more + "</robot>")));
    };
    with(256);
    assert!(scratch.folder().load("bench").is_ok());
    let elements = |more: usize| {
        let there = text.matches("</").count() + text.matches("/>").count();
        let part = format!(
            "<gazebo>{}</gazebo></robot>",
            "<a/>".repeat(more - there - 1)
        );
        scratch.write(file, &text.replace("</robot>", &part));
    };
    elements(10_000);
    assert!(scratch.folder().load("bench").is_ok());
    elements(10_001);
    let error = scratch.error();
    assert!(error.contains("more than 10000 elements"), "{error}");
    with(257);
    let error = scratch.error();
    assert!(error.contains("more than 256 links"), "{error}");
}
