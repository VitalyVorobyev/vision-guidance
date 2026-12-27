# Running the Studio

The Studio is a web application that runs scenarios on a local Rust server and replays them. It shows the 3D cell, the image that perception worked from, and the measured values on one time axis. It displays what the Rust runner computes and computes no result itself.

## Start it

**Download.** The [releases page](https://github.com/VitalyVorobyev/vision-guidance/releases) has archives for Linux, Windows and macOS (Apple silicon). Unpack one, start `vg-server` (`vg-server.exe` on Windows) and open <http://127.0.0.1:8787>. The programs are not signed; `README.txt` in the archive says how to start them anyway.

**From source.** You need Rust (stable) and [Bun](https://bun.sh). From the repository root:

```bash
cd web && bun install && bun run build && cd ..
cargo run --release -p vg-server -- --static-dir web/dist    # open http://127.0.0.1:8787
```

The commands below are for the source version. With a download, start `vg-server` with the same options, but without `--static-dir`. The scripts are only in the repository.

**From another machine.** The server answers only the computer it runs on. To open the Studio from elsewhere, add `--host 0.0.0.0 --allow-host <name or address of this computer>`. There is no login, so do this only on a network you trust.

## Run a scenario

Choose a scenario with the scenario button in the header. The browser groups the scenarios by what they study, lets you search, and shows the goal, pass criteria and pipeline of each one before it runs. After you change settings, press **Run simulation**. The header shows the [evidence tier](preface.md#evidence-tiers-why-every-number-carries-a-label) of the run.

Both cameras are visible. The one that drives perception is large; the other is a corner inset that you can swap, fold or move.

The left rail selects a workspace:

- **Studio**: one run, with the 3D scene, the camera image, timeline charts and an inspector. The inspector's *Live* tab shows each stage of the pipeline at the playhead; its *Setup* tab holds the settings (*Scenario & workpiece*, *Control*, *Perturbations*).
- **Vision Lab**: the stored results of the [learned-model studies](ch11-learned-perception.md).
- **Editor**: changes the scene, cameras, timing, errors and control settings of any scenario, runs the result, and saves or exports it as JSON. The title you give a scenario (`custom_title` in the file) is its name wherever one of its runs is shown, and `vg-cli` prints it too. `id` stays the scenario that it comes from, which also appears beside the name. *All settings* lists every setting that the run reads, with an explanation, a mark on what differs from the scenario, and a reset. A saved or imported scenario with a setting that this version does not have is not opened at first: the Editor names the setting, and you correct it in the JSON or open the scenario without it.
- **Compare**: several runs side by side, with a mode that compares guidance laws.
- **Trials**: Monte Carlo batches with convergence-basin plots.
- **Sweep**: latency sweeps.

## Use your own 3D part

`scripts/import_workpiece_mesh.py` turns an STL or GLB file into a model that can be tracked. It needs [Blender](https://www.blender.org). Start the server with `--workpiece-dir <folder>`, and the part appears in the Editor under *3D Workpiece*.

```bash
python3 scripts/import_workpiece_mesh.py part.stl --slug my_part --out-dir my_parts
cargo run --release -p vg-server -- --static-dir web/dist --workpiece-dir my_parts
```

## Use your own robot cell

A cell file describes the robot, the cameras and the table; [The cell file](cell-file.md) explains its fields, how the Studio uses it and what the simulator can run. Start from the example with an ABB IRB 1200 and change its values:

```bash
mkdir -p my_cells/cells my_cells/robots
python3 scripts/fetch_robot.py abb_irb1200_5_90
cp -R assets/robots/abb_irb1200_5_90 my_cells/robots/
cp assets/cells/irb1200-bench.json my_cells/cells/my-cell.json
cargo run --release -p vg-server -- --static-dir web/dist --cell-dir my_cells
```

The cell appears in the *Cell* menu in the header.

## Link meshes of the UR5e

The 3D view draws the UR5e from its real link meshes (about 10 MB, BSD-3-Clause) when they are installed, and from simple shapes otherwise. To install them from an [`etendue`](https://github.com/VitalyVorobyev/etendue) checkout next to this repository, run `scripts/fetch-robot-meshes.sh`.

## Work on the web application

Run the server (`cargo run --release -p vg-server`) and the page (`cd web && bun run dev`) side by side. The page is then at port 5174 and passes `/api` on to the server.
