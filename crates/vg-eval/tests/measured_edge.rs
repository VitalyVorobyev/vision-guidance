//! What the edge tracker of the wrist camera measures on one image, against the true edge. Camera,
//! part and calibration are known exactly, so an error that remains is that of the measurement.

use nalgebra::{Isometry3, Point3, Translation3, UnitQuaternion, Vector3};
use vg_core::{DeterministicRng, wrap_angle_rad};
use vg_eval::image_runner::scene_shape_for_config;
use vg_eval::{ScenarioConfig, ScenarioId, scenario_workcell};
use vg_perception::{LocalTrackerConfig, track_local_edge};
use vg_sim::{Cell, RayCache, SceneShapeSpec, Workcell, render_planar_image};
use vision_metrology::{Point2f, curve::Curve};

/// Height of the camera above the edge (m).
const HEIGHT_M: f64 = 0.35;
/// Points of the outline on the arcs with radii of 16, 29 and 65 mm.
const ON_ARCS: [usize; 3] = [368, 248, 80];

/// The part of `e4_eye_in_hand_contour_follow` in the built-in cell.
struct Bench {
    cfg: ScenarioConfig,
    cell: Workcell,
    rays: RayCache,
    scene: SceneShapeSpec,
    world_se3_part: Isometry3<f64>,
    outline: Vec<[f64; 2]>,
    /// The true outline on the table (mm).
    prior: Curve,
}

impl Bench {
    fn new() -> Self {
        let cfg = ScenarioConfig::preset(ScenarioId::E4EyeInHandContourFollow);
        let cell = scenario_workcell(Cell::built_in(), &cfg).expect("a cell");
        let set = cell.assumed_calibration().inner();
        let rays = RayCache::build(&set.eye_in_hand.params, set.eye_in_hand.resolution);
        let scene = scene_shape_for_config(&cfg);
        let table_se3_part = cfg.initial_object_pose.to_isometry();
        let outline = scene.primary.sample_true_boundary_mm(400);
        let on_table = |p: &[f64; 2]| {
            let p = table_se3_part * Point3::new(p[0] / 1e3, p[1] / 1e3, 0.0);
            Point2f::new((p.x * 1e3) as f32, (p.y * 1e3) as f32)
        };
        Self {
            world_se3_part: set.world_se3_table * table_se3_part,
            rays: rays.expect("rays"),
            prior: Curve::closed(outline.iter().map(on_table).collect::<Vec<_>>())
                .expect("an outline"),
            outline,
            scene,
            cell,
            cfg,
        }
    }

    /// Error of the direction of the edge (deg), the mean of six images. The camera looks straight
    /// down at point `at` of the outline, and the tracker starts `along_mm` further along the edge.
    fn direction_error(&self, at: usize, along_mm: f64) -> f64 {
        let part = &self.scene.primary;
        let (edge, _, direction) = part.nearest_boundary_and_tangent_mm(self.outline[at]);
        let edge = Point3::new(edge[0] / 1e3, edge[1] / 1e3, 0.0);
        let direction = self.world_se3_part * Vector3::new(direction[0], direction[1], 0.0);
        let true_yaw = direction.y.atan2(direction.x);
        let camera = Isometry3::from_parts(
            Translation3::from((self.world_se3_part * edge).coords),
            UnitQuaternion::from_axis_angle(&Vector3::z_axis(), true_yaw)
                * UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::PI),
        ) * Translation3::new(0.0, 0.0, -HEIGHT_M);

        let on_table = self.cfg.initial_object_pose.to_isometry() * edge;
        let on_table = Point2f::new((on_table.x * 1e3) as f32, (on_table.y * 1e3) as f32);
        let start = self.prior.nearest(on_table, 3.0).expect("on the outline").s;

        let mut sum = 0.0;
        let images = 6;
        for seed in 0..images {
            let image = render_planar_image(
                &self.rays,
                self.cell.render_context(),
                &camera,
                &self.world_se3_part,
                &self.scene,
                &self.cfg.render,
                &mut DeterministicRng::new(5000 + seed),
            );
            let found = track_local_edge(
                &image,
                self.cell.assumed_calibration(),
                &camera,
                &self.prior,
                f64::from(start) + along_mm,
                None,
                &LocalTrackerConfig::default(),
            );
            let found = found.expect("an image").observation.expect("the edge");
            let [x, y] = found.tangent_world;
            sum += wrap_angle_rad(y.atan2(x) - true_yaw).to_degrees();
        }
        sum / images as f64
    }
}

/// The error of the direction runs as a saw tooth along a curved edge, because the tracker gives
/// the direction of the nearest piece of its polyline. The limit is at most a sixth of what the
/// presets allow for the yaw on curved edges (3 deg and more), so that the measurement does not use
/// it up.
#[test]
#[ignore = "known fault: the direction of the measured edge is off by up to 4.5 deg"]
fn the_direction_of_a_curved_edge_does_not_depend_on_where_the_tracker_starts() {
    let bench = Bench::new();
    let mut largest = 0.0_f64;
    for at in ON_ARCS {
        let errors = (0..=12).map(|k| bench.direction_error(at, 0.25 * f64::from(k)));
        let errors: Vec<f64> = errors.collect();
        println!("point {at}, start moved by 0 to 3 mm, deg: {errors:.2?}");
        largest = errors.iter().fold(largest, |m, e| m.max(e.abs()));
    }
    assert!(largest < 0.5, "{largest:.2} deg");
}
