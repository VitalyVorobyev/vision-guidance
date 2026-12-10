//! Posing a scene into a [`Frame`]: the surfaces of the workpieces, platforms and robot, their
//! primitives with pixel bounds under distortion, the analytic sphere caps, and the shadow
//! casters and masks.

use nalgebra::{Isometry3, Point3, Vector3};
use vg_core::{ObjectModel, ObjectPrimitive, RenderMesh};

use super::frame::{
    CAP_LUT_N, Frame, Geom, Prim, Surface, SurfaceKind, octa_decode, platform_faces,
};
use super::intersect::FastTri;
use super::shadow::{
    Caster, ConvexCaster, Occluder, Receiver, ShadowMask, platform_top_bounds, shadow_lights,
};
use super::{MeshScene, Renderer, photometric};
use crate::lighting::CellRenderContext;
use crate::mesh_occluders::{
    OccluderSurface, RobotShadow, RobotShadowCasters, box_mesh, capsule_mesh,
};

/// Platforms lose depth ties against objects resting on them by this margin (metres).
const PLATFORM_DEPTH_BIAS_M: f64 = 1e-6;

/// Fresnel reflectance at normal incidence per unit of the material's `specular` value.
const SPECULAR_F0_PER_UNIT: f64 = 0.08;

/// Primitives with a vertex nearer than this (camera z, metres) are tested over the whole image.
const NEAR_M: f64 = 1e-3;

/// Pixel bounding boxes are grown by this margin (pixels): sub-sample offsets and the bulge of
/// a straight edge between two edge samples under distortion.
const BBOX_MARGIN_PX: f64 = 2.0;

/// Edges are sampled through the distorted projection about every this many pixels.
const EDGE_SAMPLE_PX: f64 = 8.0;

/// Mesh vertices within this distance of a sphere-cap primitive belong to it (metres).
const SPHERE_TOL_M: f64 = 5e-6;

/// Where a mesh is posed for one frame: its object frame in the camera and table frames, and
/// the camera in the table frame.
#[derive(Clone, Copy)]
struct MeshPose<'a> {
    cam_se3_obj: &'a Isometry3<f64>,
    table_se3_obj: &'a Isometry3<f64>,
    table_se3_cam: &'a Isometry3<f64>,
}

impl Renderer<'_> {
    /// Pose the scene, build its primitives and shadow masks.
    pub(super) fn build_frame<'r>(
        &self,
        cell: &'r CellRenderContext,
        world_se3_cam: &Isometry3<f64>,
        scene: &MeshScene<'_>,
    ) -> Frame<'r> {
        let table_se3_world = cell.world_se3_table().inverse();
        let table_se3_cam = table_se3_world * world_se3_cam;
        let cam_se3_world = world_se3_cam.inverse();
        let eye_tab = Point3::from(table_se3_cam.translation.vector);
        let exposure_dn = cell.appearance().exposure_dn_per_albedo;
        let mut surfaces = Vec::new();
        let mut prims = Vec::new();
        // Shadow casters in the table frame, wound outwards, and what each belongs to.
        let mut occluders: Vec<Occluder> = Vec::new();
        // Workpieces receive the robot's exact shadows.
        let robot_casters = (scene.shadows && !scene.robot.is_empty())
            .then(|| RobotShadowCasters::new(&scene.robot, &table_se3_world, shadow_lights(cell)));
        let object_robot_shadow = robot_casters.as_ref().map(|_| RobotShadow::All);

        for inst in &scene.objects {
            let model = inst.model;
            let cam_se3_obj = cam_se3_world * inst.world_se3_object;
            let table_se3_obj = table_se3_world * inst.world_se3_object;
            let pose = MeshPose {
                cam_se3_obj: &cam_se3_obj,
                table_se3_obj: &table_se3_obj,
                table_se3_cam: &table_se3_cam,
            };
            let first_surface = surfaces.len();
            let obj_se3_cam = cam_se3_obj.inverse();
            surfaces.extend(model.materials.iter().enumerate().map(|(i, m)| {
                Surface {
                    albedo_dn: exposure_dn * m.albedo * inst.albedo_scale,
                    albedo: m.albedo * inst.albedo_scale,
                    roughness: m.roughness,
                    specular: m.specular,
                    kind: SurfaceKind::Object,
                    alpha: m.roughness * m.roughness,
                    f0: SPECULAR_F0_PER_UNIT * m.specular,
                    receiver: None,
                    robot_shadow: object_robot_shadow,
                    marking: inst
                        .marking
                        .filter(|k| k.material == i)
                        .map(|k| (k, obj_se3_cam)),
                }
            }));
            let verts_cam: Vec<Vector3<f64>> = model
                .positions_obj_m
                .iter()
                .map(|p| (cam_se3_obj * Point3::from(*p)).coords)
                .collect();
            if let Some(rm) = &model.render_mesh {
                self.push_render_mesh(
                    rm,
                    pose,
                    first_surface,
                    &mut prims,
                    scene.shadows.then_some((&mut occluders, Caster::Object)),
                    false,
                );
            }
            let on_cap = cap_faces(model);
            let flat_triangles = if model.render_mesh.is_some() {
                &[][..]
            } else {
                &model.triangles[..]
            };
            for (ti, tri) in flat_triangles.iter().enumerate() {
                let [ia, ib, ic] = tri.map(|i| i as usize);
                let [pa, pb, pc] = [ia, ib, ic].map(|i| model.positions_obj_m[i]);
                if scene.shadows {
                    occluders.push((
                        [pa, pb, pc].map(|p| table_se3_obj * Point3::from(p)),
                        Caster::Object,
                    ));
                }
                if on_cap[ti] {
                    continue;
                }
                let n_obj = (pb - pa).cross(&(pc - pa));
                let Some(n_obj) = n_obj.try_normalize(1e-18) else {
                    continue;
                };
                let (a, b, c) = (verts_cam[ia], verts_cam[ib], verts_cam[ic]);
                let mut n_tab = table_se3_obj.rotation * n_obj;
                let a_tab = table_se3_cam * Point3::from(a);
                if n_tab.dot(&(eye_tab - a_tab)) < 0.0 {
                    n_tab = -n_tab;
                }
                let surface = first_surface + usize::from(model.face_material[ti]);
                prims.push(self.tri_prim(a, b, c, n_tab, surface, 0.0));
            }
            for prim in &model.primitives {
                let ObjectPrimitive::SphereCap {
                    center_obj_m,
                    radius_m,
                    z_min_m,
                    material,
                } = prim;
                prims.push(self.cap_prim(
                    cell,
                    pose,
                    center_obj_m,
                    *radius_m,
                    *z_min_m,
                    first_surface + material,
                ));
            }
        }

        let mut platform_frames = Vec::new();
        for (spec, world_se3_object) in &scene.platforms {
            let cam_se3_obj = cam_se3_world * world_se3_object;
            let table_se3_obj = table_se3_world * world_se3_object;
            let corners = spec.corners_obj_m();
            let receiver = scene.shadows.then_some(platform_frames.len());
            platform_frames.push((table_se3_obj.inverse(), platform_top_bounds(spec)));
            let top = surfaces.len();
            let matte = |receiver| Surface {
                albedo_dn: exposure_dn * spec.albedo,
                albedo: spec.albedo,
                roughness: 1.0,
                specular: 0.0,
                kind: SurfaceKind::Platform,
                alpha: 1.0,
                f0: 0.0,
                receiver,
                robot_shadow: None,
                marking: None,
            };
            surfaces.push(matte(receiver));
            surfaces.push(matte(None));
            let centre = corners.iter().sum::<Vector3<f64>>() / 8.0;
            for (fi, face) in platform_faces().iter().enumerate() {
                let [pa, mut pb, mut pc] = face.map(|i| corners[i]);
                // Wind every face outwards.
                if (pb - pa)
                    .cross(&(pc - pa))
                    .dot(&((pa + pb + pc) / 3.0 - centre))
                    < 0.0
                {
                    std::mem::swap(&mut pb, &mut pc);
                }
                let Some(n_obj) = (pb - pa).cross(&(pc - pa)).try_normalize(1e-18) else {
                    continue;
                };
                if scene.shadows {
                    occluders.push((
                        [pa, pb, pc].map(|p| table_se3_obj * Point3::from(p)),
                        Caster::Platform,
                    ));
                }
                let [a, b, c] = [pa, pb, pc].map(|p| (cam_se3_obj * Point3::from(p)).coords);
                let mut n_tab = table_se3_obj.rotation * n_obj;
                let a_tab = table_se3_cam * Point3::from(a);
                if n_tab.dot(&(eye_tab - a_tab)) < 0.0 {
                    n_tab = -n_tab;
                }
                let surface = if fi < 2 { top } else { top + 1 };
                prims.push(self.tri_prim(a, b, c, n_tab, surface, PLATFORM_DEPTH_BIAS_M));
            }
        }

        // The robot: tessellated capsules and box, in the world frame, after the platforms.
        let robot_start = prims.len();
        let mut robot_hulls: Vec<ConvexCaster> = Vec::new();
        if !scene.robot.is_empty() {
            let occluder_surface = |s: &OccluderSurface, robot_shadow| Surface {
                albedo_dn: exposure_dn * s.albedo,
                albedo: s.albedo,
                roughness: s.roughness,
                specular: s.specular,
                kind: SurfaceKind::Robot,
                alpha: s.roughness * s.roughness,
                f0: SPECULAR_F0_PER_UNIT * s.specular,
                receiver: None,
                robot_shadow,
                marking: None,
            };
            let arm = surfaces.len();
            surfaces.push(occluder_surface(&scene.robot.arm_surface, None));
            let mut meshes: Vec<(RenderMesh, usize)> = scene
                .robot
                .capsules
                .iter()
                .map(|cap| (capsule_mesh(cap), arm))
                .collect();
            if let Some(held) = &scene.robot.held_box {
                let shadow = robot_casters.as_ref().map(|_| RobotShadow::CapsulesOnly);
                meshes.push((box_mesh(held), surfaces.len()));
                surfaces.push(occluder_surface(&held.surface, shadow));
            }
            let pose = MeshPose {
                cam_se3_obj: &cam_se3_world,
                table_se3_obj: &table_se3_world,
                table_se3_cam: &table_se3_cam,
            };
            for (mesh, surface) in &meshes {
                self.push_render_mesh(mesh, pose, *surface, &mut prims, None, true);
            }
            // Each capsule and the box is convex: its shadow from a panel sample is the
            // convex hull of its projected vertices.
            if scene.shadows {
                robot_hulls = meshes
                    .into_iter()
                    .map(|(mesh, _)| ConvexCaster {
                        pts: mesh
                            .positions_obj_m
                            .iter()
                            .map(|p| table_se3_world * Point3::from(*p))
                            .collect(),
                        tris: mesh.triangles,
                    })
                    .collect();
            }
        }
        let robot_prims = robot_start..prims.len();

        let mut masks = Vec::new();
        let mut table_mask = None;
        if scene.shadows && !(occluders.is_empty() && robot_hulls.is_empty()) {
            let lights = shadow_lights(cell);
            let objects: Vec<[Point3<f64>; 3]> = occluders
                .iter()
                .filter(|(_, caster)| *caster == Caster::Object)
                .map(|(t, _)| *t)
                .collect();
            let all: Vec<[Point3<f64>; 3]> = occluders.iter().map(|(t, _)| *t).collect();
            // Platform tops receive the shadows of the workpieces and the robot.
            let mut receivers: Vec<Receiver<'_>> = platform_frames
                .iter()
                .map(|(recv_se3_table, top)| {
                    (
                        *recv_se3_table,
                        0.0,
                        &objects[..],
                        &robot_hulls[..],
                        Some(*top),
                    )
                })
                .collect();
            table_mask = Some(receivers.len());
            receivers.push((
                Isometry3::identity(),
                -cell.thickness_m(),
                &all[..],
                &robot_hulls[..],
                None,
            ));
            masks = ShadowMask::build_all(&receivers, &lights, self.threads);
        }

        let photo = self.photometric.as_ref().map(|p_cfg| {
            photometric::PhotoFrame::build(
                self,
                p_cfg,
                cell,
                scene,
                &surfaces,
                &table_se3_world,
                world_se3_cam,
            )
        });
        Frame {
            cell,
            table_se3_cam,
            tab_rot_cam: table_se3_cam.rotation.to_rotation_matrix().into_inner(),
            eye_tab,
            exposure_dn,
            surfaces,
            prims,
            masks,
            table_mask,
            robot_casters,
            robot_prims,
            photo,
        }
    }

    /// The triangles of a model's render mesh, smooth-shaded with its vertex normals, and
    /// (with `occluders`) its shadow casters of the given kind. With `cull_behind`, triangles
    /// entirely behind the camera (which no ray can hit) get no primitive.
    fn push_render_mesh(
        &self,
        rm: &RenderMesh,
        pose: MeshPose<'_>,
        first_surface: usize,
        prims: &mut Vec<Prim>,
        mut occluders: Option<(&mut Vec<Occluder>, Caster)>,
        cull_behind: bool,
    ) {
        let MeshPose {
            cam_se3_obj,
            table_se3_obj,
            table_se3_cam,
        } = pose;
        let eye_tab = Point3::from(table_se3_cam.translation.vector);
        let verts_cam: Vec<Vector3<f64>> = rm
            .positions_obj_m
            .iter()
            .map(|p| (cam_se3_obj * Point3::from(*p)).coords)
            .collect();
        let normals_tab: Vec<Vector3<f64>> = rm
            .normals_obj
            .iter()
            .map(|n| table_se3_obj.rotation * n)
            .collect();
        for (ti, tri) in rm.triangles.iter().enumerate() {
            let [ia, ib, ic] = tri.map(|i| i as usize);
            let [pa, pb, pc] = [ia, ib, ic].map(|i| rm.positions_obj_m[i]);
            if let Some((occ, caster)) = occluders.as_mut() {
                occ.push((
                    [pa, pb, pc].map(|p| table_se3_obj * Point3::from(p)),
                    *caster,
                ));
            }
            let Some(n_obj) = (pb - pa).cross(&(pc - pa)).try_normalize(1e-18) else {
                continue;
            };
            let (a, b, c) = (verts_cam[ia], verts_cam[ib], verts_cam[ic]);
            if cull_behind && a.z <= 0.0 && b.z <= 0.0 && c.z <= 0.0 {
                continue;
            }
            let mut n_tab = table_se3_obj.rotation * n_obj;
            let mut vn = [normals_tab[ia], normals_tab[ib], normals_tab[ic]];
            if n_tab.dot(&(eye_tab - table_se3_cam * Point3::from(a))) < 0.0 {
                n_tab = -n_tab;
                vn = vn.map(|n| -n);
            }
            let surface = first_surface + usize::from(rm.face_material[ti]);
            let mut prim = self.tri_prim(a, b, c, n_tab, surface, 0.0);
            if let Geom::Tri { vn_tab, .. } = &mut prim.geom {
                *vn_tab = Some(vn);
            }
            prims.push(prim);
        }
    }

    fn tri_prim(
        &self,
        a: Vector3<f64>,
        b: Vector3<f64>,
        c: Vector3<f64>,
        n_tab: Vector3<f64>,
        surface: usize,
        bias: f64,
    ) -> Prim {
        let pts = [a, b, c];
        let fast = FastTri::new(&a, &b, &c);
        Prim {
            nbox: normalised_box(&pts),
            pbox: fast.and_then(|_| self.pixel_box(&pts, &[(0, 1), (1, 2), (2, 0)])),
            geom: Geom::Tri {
                a,
                b,
                c,
                n_tab,
                vn_tab: None,
                fast: fast.unwrap_or(FastTri::EMPTY),
            },
            surface,
            bias,
        }
    }

    fn cap_prim(
        &self,
        cell: &CellRenderContext,
        pose: MeshPose<'_>,
        centre_obj: &Vector3<f64>,
        radius: f64,
        z_min: f64,
        surface: usize,
    ) -> Prim {
        let MeshPose {
            cam_se3_obj,
            table_se3_cam,
            ..
        } = pose;
        // Bounding box of the cap in the object frame.
        let half = if centre_obj.z >= z_min {
            radius
        } else {
            (radius * radius - (z_min - centre_obj.z).powi(2))
                .max(0.0)
                .sqrt()
        };
        let z_top = centre_obj.z + radius;
        let corners: Vec<Vector3<f64>> = (0..8)
            .map(|k| {
                let p = Point3::new(
                    centre_obj.x + if k & 1 == 0 { -half } else { half },
                    centre_obj.y + if k & 2 == 0 { -half } else { half },
                    if k & 4 == 0 { z_min } else { z_top },
                );
                (cam_se3_obj * p).coords
            })
            .collect();
        let edges = [
            (0, 1),
            (1, 3),
            (3, 2),
            (2, 0),
            (4, 5),
            (5, 7),
            (7, 6),
            (6, 4),
            (0, 4),
            (1, 5),
            (2, 6),
            (3, 7),
        ];
        let centre_cam = (cam_se3_obj * Point3::from(*centre_obj)).coords;
        let up_cam = cam_se3_obj.rotation * Vector3::z();
        let origin_cam = cam_se3_obj.translation.vector;
        // Irradiance table at the middle of the cap.
        let mid_obj = Point3::new(centre_obj.x, centre_obj.y, 0.5 * (z_min + z_top));
        let mid_tab = table_se3_cam * (cam_se3_obj * mid_obj);
        let step = 2.0 / (CAP_LUT_N - 1) as f64;
        let mut lut = Vec::with_capacity(CAP_LUT_N * CAP_LUT_N);
        for j in 0..CAP_LUT_N {
            for i in 0..CAP_LUT_N {
                let n = octa_decode(-1.0 + i as f64 * step, -1.0 + j as f64 * step);
                lut.push(cell.irradiance_oriented(&mid_tab, &n));
            }
        }
        Prim {
            nbox: normalised_box(&corners),
            pbox: self.pixel_box(&corners, &edges),
            geom: Geom::Cap {
                centre_cam,
                radius,
                up_cam,
                origin_cam,
                z_min,
                lut,
            },
            surface,
            bias: 0.0,
        }
    }

    /// Pixel bounds of the image of a convex polytope given by camera-frame points and the
    /// edges of its outline candidates: edges are sampled in normalised coordinates (where
    /// they are straight), projected through the distortion model, and the box is grown by
    /// [`BBOX_MARGIN_PX`]. A point too close to the camera makes the whole image the box.
    fn pixel_box(&self, pts: &[Vector3<f64>], edges: &[(usize, usize)]) -> Option<[usize; 4]> {
        let (w, h) = (self.cache.width(), self.cache.height());
        let full = Some([0, w - 1, 0, h - 1]);
        if pts.iter().any(|p| p.z < NEAR_M) {
            return full;
        }
        let fx = self.cache.intrinsics()[0];
        let mut lo = [f64::INFINITY; 2];
        let mut hi = [f64::NEG_INFINITY; 2];
        let mut add = |xn: f64, yn: f64| -> bool {
            let r = xn.hypot(yn);
            let s = if r > self.r_lim { self.r_lim / r } else { 1.0 };
            match self.camera.project_point(&Point3::new(xn * s, yn * s, 1.0)) {
                Some(px) => {
                    lo = [lo[0].min(px.x), lo[1].min(px.y)];
                    hi = [hi[0].max(px.x), hi[1].max(px.y)];
                    true
                }
                None => false,
            }
        };
        let norm: Vec<[f64; 2]> = pts.iter().map(|p| [p.x / p.z, p.y / p.z]).collect();
        for n in &norm {
            if !add(n[0], n[1]) {
                return full;
            }
        }
        for &(i, j) in edges {
            let (a, b) = (norm[i], norm[j]);
            let len_px = (b[0] - a[0]).hypot(b[1] - a[1]) * fx;
            let segs = (len_px / EDGE_SAMPLE_PX).ceil().clamp(1.0, 64.0) as usize;
            for s in 1..segs {
                let t = s as f64 / segs as f64;
                if !add(a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])) {
                    return full;
                }
            }
        }
        let u0 = (lo[0] - BBOX_MARGIN_PX).floor().max(0.0);
        let v0 = (lo[1] - BBOX_MARGIN_PX).floor().max(0.0);
        let u1 = (hi[0] + BBOX_MARGIN_PX).ceil().min(w as f64 - 1.0);
        let v1 = (hi[1] + BBOX_MARGIN_PX).ceil().min(h as f64 - 1.0);
        (u0 <= u1 && v0 <= v1).then_some([u0 as usize, u1 as usize, v0 as usize, v1 as usize])
    }
}

/// Which triangles of `model` its sphere-cap primitives replace.
fn cap_faces(model: &ObjectModel) -> Vec<bool> {
    let mut on_cap = vec![false; model.triangles.len()];
    for prim in &model.primitives {
        let ObjectPrimitive::SphereCap {
            center_obj_m,
            radius_m,
            material,
            ..
        } = prim;
        for (ti, tri) in model.triangles.iter().enumerate() {
            if usize::from(model.face_material[ti]) == *material
                && tri.iter().all(|&i| {
                    ((model.positions_obj_m[i as usize] - center_obj_m).norm() - radius_m).abs()
                        < SPHERE_TOL_M
                })
            {
                on_cap[ti] = true;
            }
        }
    }
    on_cap
}

/// Bounds of camera-frame points in normalised coordinates (unbounded if one is near or
/// behind the camera).
fn normalised_box(pts: &[Vector3<f64>]) -> [f64; 4] {
    if pts.iter().any(|p| p.z < NEAR_M) {
        return [
            f64::NEG_INFINITY,
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::INFINITY,
        ];
    }
    pts.iter().fold(
        [
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::INFINITY,
            f64::NEG_INFINITY,
        ],
        |b, p| {
            let (x, y) = (p.x / p.z, p.y / p.z);
            [b[0].min(x), b[1].max(x), b[2].min(y), b[3].max(y)]
        },
    )
}
