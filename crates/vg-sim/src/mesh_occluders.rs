//! The robot arm and a held tool plate as occluders of the tier B mesh renderer (`F16`).
//!
//! [`RobotOccluders`] lists UR5e link capsules ([`ArmCapsule`], the shapes of the photometric
//! path) and an optional box held by the robot (a flat calibration plate, say), each with a
//! grey [`OccluderSurface`]. [`crate::mesh_render::render_mesh_scene`] tessellates them into
//! triangles ([`capsule_mesh`], [`box_mesh`]) and draws them like the workpieces: they hide
//! what is behind them, are shaded by the cell's panel light, and, with
//! [`crate::MeshScene::shadows`], cast the panel's shadows. [`robot_occluders`] builds the list
//! for a [`Workcell`] at a joint state.
//!
//! The shadow test used on curved receivers ([`RobotShadowCasters`]) works on the exact
//! capsules and box rather than their tessellation: the panel samples that a segment from the
//! shaded point reaches without crossing an occluder are the lit share.

use nalgebra::{Isometry3, Point3, Vector3};
use serde::{Deserialize, Serialize};
use vg_core::RenderMesh;

use crate::photometric::{ArmCapsule, build_ur5e_arm_capsules};
use crate::workcell::Workcell;

/// Segments around a capsule's axis in its tessellation.
pub const CAPSULE_SEGMENTS: usize = 32;
/// Latitude steps of each hemispherical end of a capsule's tessellation.
pub const CAPSULE_CAP_RINGS: usize = 4;

/// Name of the UR5e capsule that ends at the tool flange (see [`robot_occluders`]).
const END_EFFECTOR: &str = "end_effector";

/// The grey surface of an occluder, in the Blender convention of
/// [`vg_core::ObjectMaterial`]: the GGX roughness is `α = roughness²` and the normal-incidence
/// Fresnel reflectance is `0.08 · specular`.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct OccluderSurface {
    /// Diffuse albedo in `[0, 1]`.
    pub albedo: f64,
    /// Perceptual roughness in `(0, 1]`.
    pub roughness: f64,
    /// Specular level (`0.5` ↔ 4 % at normal incidence; `0` = matte).
    pub specular: f64,
}

impl OccluderSurface {
    /// Grey, semi-glossy UR5e links (simulation value, not measured; dark enough not to
    /// saturate 0.4 m above the table at the cell's exposure).
    pub const UR5E_ARM: Self = Self {
        albedo: 0.3,
        roughness: 0.45,
        specular: 0.5,
    };
    /// A matte calibration plate (simulation value, not measured; its back does not saturate
    /// 0.4 m above the table at the cell's exposure).
    pub const TARGET_PLATE: Self = Self {
        albedo: 0.35,
        roughness: 0.9,
        specular: 0.2,
    };
}

impl Default for OccluderSurface {
    fn default() -> Self {
        Self::UR5E_ARM
    }
}

/// A box in the world, such as a plate held by the robot.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HeldBox {
    /// Half extents along the box frame's X, Y, Z (metres).
    pub half_extents_m: [f64; 3],
    /// Pose of the box centre in the world.
    pub world_se3_box: Isometry3<f64>,
    /// Its surface (all six faces).
    pub surface: OccluderSurface,
}

/// A box held at a fixed pose relative to the UR5e flange (`tool0`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HeldPlateSpec {
    /// Half extents along the plate frame's X, Y, Z (metres).
    pub half_extents_m: [f64; 3],
    /// Pose of the plate centre in the `tool0` frame.
    pub tool0_se3_plate: Isometry3<f64>,
    /// Its surface.
    pub surface: OccluderSurface,
}

/// The robot in a mesh scene: arm capsules and an optional held box. The default is empty,
/// which renders exactly like a scene without a robot.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct RobotOccluders {
    /// World-frame link capsules (e.g. [`build_ur5e_arm_capsules`]).
    pub capsules: Vec<ArmCapsule>,
    /// Surface of every capsule.
    pub arm_surface: OccluderSurface,
    /// A box held by the robot (a flat target plate), if any.
    pub held_box: Option<HeldBox>,
}

impl RobotOccluders {
    /// No capsule and no box.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.capsules.is_empty() && self.held_box.is_none()
    }
}

/// The robot occluders of `cell` at joint state `q`: the UR5e link capsules of
/// [`build_ur5e_arm_capsules`] (upper arm, forearm, wrist body, end effector) with the
/// [`OccluderSurface::UR5E_ARM`] surface, and `plate` held at `tool0 · tool0_se3_plate`.
///
/// The end-effector capsule runs from `wrist_2_link` to `tool0`; its rounded end would reach
/// one radius (34 mm) past the flange and through a plate mounted on it, so here it is
/// shortened by its radius and ends at the flange. An empty `q` (a log step without a joint
/// state) gives no capsules and no plate. Uses the true kinematics: simulation only.
#[must_use]
pub fn robot_occluders(
    cell: &Workcell,
    q: &[f64],
    plate: Option<&HeldPlateSpec>,
) -> RobotOccluders {
    if q.is_empty() {
        return RobotOccluders::default();
    }
    let links = cell.link_poses_world(q);
    let mut capsules = build_ur5e_arm_capsules(&links);
    for cap in &mut capsules {
        if cap.name == END_EFFECTOR {
            let axis = cap.b_world - cap.a_world;
            let len = axis.norm();
            if len > cap.radius_m {
                cap.b_world = cap.a_world + axis * ((len - cap.radius_m) / len);
            }
        }
    }
    let world_se3_tool0 = links
        .iter()
        .find(|l| l.name == "tool0")
        .map(|l| l.world_se3_link);
    let held_box = plate.zip(world_se3_tool0).map(|(p, tool0)| HeldBox {
        half_extents_m: p.half_extents_m,
        world_se3_box: tool0 * p.tool0_se3_plate,
        surface: p.surface,
    });
    RobotOccluders {
        capsules,
        arm_surface: OccluderSurface::UR5E_ARM,
        held_box,
    }
}

/// Unit vectors `(u, v)` completing the unit `w` to a right-handed frame `(u, v, w)`.
fn perpendicular_basis(w: &Vector3<f64>) -> (Vector3<f64>, Vector3<f64>) {
    let helper = if w.x.abs() < 0.9 {
        Vector3::x()
    } else {
        Vector3::y()
    };
    let u = (helper - w * w.dot(&helper)).normalize();
    (u, w.cross(&u))
}

/// Turn every triangle whose normal points towards `inside(centroid)` (a point inside the
/// solid near that face), so all are counter-clockwise seen from outside.
fn wind_outwards(
    positions: &[Vector3<f64>],
    triangles: &mut [[u32; 3]],
    inside: impl Fn(&Vector3<f64>) -> Vector3<f64>,
) {
    for tri in triangles {
        let [a, b, c] = tri.map(|i| positions[i as usize]);
        let centroid = (a + b + c) / 3.0;
        if (b - a).cross(&(c - a)).dot(&(centroid - inside(&centroid))) < 0.0 {
            tri.swap(1, 2);
        }
    }
}

/// A world-frame triangle mesh of a capsule: [`CAPSULE_SEGMENTS`] around the axis and
/// [`CAPSULE_CAP_RINGS`] latitude steps per hemisphere (`4·rings·segments` triangles), with the
/// exact surface normals at the vertices (smooth shading). Vertices lie on the capsule, so
/// the mesh is inscribed in it (at most `r·(1 − cos(π/32)) ≈ 0.5 %` of the radius inside).
#[must_use]
pub fn capsule_mesh(cap: &ArmCapsule) -> RenderMesh {
    let (n, m) = (CAPSULE_SEGMENTS, CAPSULE_CAP_RINGS);
    let (a, b) = (cap.a_world.coords, cap.b_world.coords);
    let r = cap.radius_m.max(1e-4);
    let w = (b - a).try_normalize(1e-9).unwrap_or_else(Vector3::z);
    let (u, v) = perpendicular_basis(&w);
    let mut positions = Vec::with_capacity(2 + 2 * m * n);
    let mut normals = Vec::with_capacity(positions.capacity());
    let mut push = |centre: &Vector3<f64>, normal: Vector3<f64>| {
        positions.push(centre + normal * r);
        normals.push(normal);
    };
    push(&a, -w);
    // Rings from the south pole to the north pole: `m` on the hemisphere at `a` (the last
    // one its equator), then `m` on the hemisphere at `b` (the first one its equator).
    for k in 0..2 * m {
        let (centre, phi) = if k < m {
            (
                &a,
                -std::f64::consts::FRAC_PI_2 * (1.0 - (k + 1) as f64 / m as f64),
            )
        } else {
            (&b, std::f64::consts::FRAC_PI_2 * (k - m) as f64 / m as f64)
        };
        for j in 0..n {
            let theta = std::f64::consts::TAU * j as f64 / n as f64;
            let radial = u * theta.cos() + v * theta.sin();
            push(centre, radial * phi.cos() + w * phi.sin());
        }
    }
    push(&b, w);
    let ring = |k: usize, j: usize| (1 + k * n + j % n) as u32;
    let north = (1 + 2 * m * n) as u32;
    let mut triangles = Vec::with_capacity(4 * m * n);
    for j in 0..n {
        triangles.push([0, ring(0, j + 1), ring(0, j)]);
        for k in 0..2 * m - 1 {
            triangles.push([ring(k, j), ring(k, j + 1), ring(k + 1, j + 1)]);
            triangles.push([ring(k, j), ring(k + 1, j + 1), ring(k + 1, j)]);
        }
        triangles.push([ring(2 * m - 1, j), ring(2 * m - 1, j + 1), north]);
    }
    // The point of the axis segment nearest a face lies inside the capsule.
    let ab = b - a;
    let len2 = ab.norm_squared().max(1e-18);
    wind_outwards(&positions, &mut triangles, |p| {
        a + ab * ((p - a).dot(&ab) / len2).clamp(0.0, 1.0)
    });
    RenderMesh {
        face_material: vec![0; triangles.len()],
        positions_obj_m: positions,
        normals_obj: normals,
        triangles,
    }
}

/// A world-frame triangle mesh of a box: 12 triangles, four vertices per face carrying the
/// face normal (flat shading).
#[must_use]
pub fn box_mesh(b: &HeldBox) -> RenderMesh {
    let h = Vector3::from(b.half_extents_m);
    let mut positions = Vec::with_capacity(24);
    let mut normals = Vec::with_capacity(24);
    let mut triangles = Vec::with_capacity(12);
    for axis in 0..3 {
        for sign in [-1.0, 1.0] {
            let mut n_box = Vector3::zeros();
            n_box[axis] = sign;
            let (i, j) = ((axis + 1) % 3, (axis + 2) % 3);
            let base = positions.len() as u32;
            for (si, sj) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
                let mut p = n_box.component_mul(&h);
                p[i] = si * h[i];
                p[j] = sj * h[j];
                positions.push((b.world_se3_box * Point3::from(p)).coords);
                normals.push(b.world_se3_box.rotation * n_box);
            }
            triangles.push([base, base + 1, base + 2]);
            triangles.push([base, base + 2, base + 3]);
        }
    }
    let centre = b.world_se3_box.translation.vector;
    wind_outwards(&positions, &mut triangles, |_| centre);
    RenderMesh {
        face_material: vec![0; triangles.len()],
        positions_obj_m: positions,
        normals_obj: normals,
        triangles,
    }
}

/// Exact robot shadow casters in the table frame, for the per-point panel visibility of
/// surfaces that have no planar shadow mask (workpieces and the held box's faces).
#[derive(Clone, Debug)]
pub(crate) struct RobotShadowCasters {
    /// Panel samples (table frame), the same as the shadow masks use.
    lights: Vec<Point3<f64>>,
    /// Capsules in the table frame.
    capsules: Vec<CapsuleCaster>,
    /// The held box.
    held_box: Option<BoxCaster>,
}

/// The held box: `box_se3_table`, its half extents and the panel samples in its frame.
#[derive(Clone, Debug)]
struct BoxCaster {
    box_se3_table: Isometry3<f64>,
    half_extents: Vector3<f64>,
    lights_box: Vec<Vector3<f64>>,
}

/// A capsule `a b` of squared radius `r2`, with its bounding sphere (`centre`, squared
/// radius `bound2`) for a quick rejection.
#[derive(Clone, Debug)]
struct CapsuleCaster {
    a: Vector3<f64>,
    b: Vector3<f64>,
    r2: f64,
    centre: Vector3<f64>,
    bound2: f64,
}

impl CapsuleCaster {
    /// Whether the segment `p s` passes within the capsule.
    fn blocks(&self, p: &Vector3<f64>, s: &Vector3<f64>) -> bool {
        // Distance from the bounding sphere's centre to the segment first.
        let d = s - p;
        let t = ((self.centre - p).dot(&d) / d.norm_squared().max(1e-18)).clamp(0.0, 1.0);
        (p + d * t - self.centre).norm_squared() < self.bound2
            && segments_closer_than(p, s, &self.a, &self.b, self.r2)
    }
}

/// Which robot casters shadow a surface.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum RobotShadow {
    /// Capsules and the held box (workpiece faces).
    All,
    /// Capsules only (the held box's own faces: a convex box does not shadow itself).
    CapsulesOnly,
}

impl RobotShadowCasters {
    pub(crate) fn new(
        robot: &RobotOccluders,
        table_se3_world: &Isometry3<f64>,
        lights_tab: Vec<Point3<f64>>,
    ) -> Self {
        Self {
            capsules: robot
                .capsules
                .iter()
                .map(|c| {
                    let r = c.radius_m.max(1e-4);
                    let (a, b) = (
                        (table_se3_world * c.a_world).coords,
                        (table_se3_world * c.b_world).coords,
                    );
                    let bound = 0.5 * (b - a).norm() + r;
                    CapsuleCaster {
                        a,
                        b,
                        r2: r * r,
                        centre: 0.5 * (a + b),
                        bound2: bound * bound * (1.0 + 1e-9) + 1e-12,
                    }
                })
                .collect(),
            held_box: robot.held_box.as_ref().map(|b| {
                let box_se3_table = (table_se3_world * b.world_se3_box).inverse();
                BoxCaster {
                    lights_box: lights_tab
                        .iter()
                        .map(|s| (box_se3_table * s).coords)
                        .collect(),
                    box_se3_table,
                    half_extents: Vector3::from(b.half_extents_m),
                }
            }),
            lights: lights_tab,
        }
    }

    /// Share of the panel samples visible from the table-frame point `p`.
    pub(crate) fn visibility(&self, p: &Point3<f64>, which: RobotShadow) -> f64 {
        if self.lights.is_empty() {
            return 1.0;
        }
        let blocked = self.blocked_lights(p, which).count_ones();
        1.0 - f64::from(blocked) / self.lights.len() as f64
    }

    /// The panel samples (bit `i` = sample `i`, at most 64) whose segment to the table-frame
    /// point `p` crosses a capsule or, with [`RobotShadow::All`], the held box.
    pub(crate) fn blocked_lights(&self, p: &Point3<f64>, which: RobotShadow) -> u64 {
        let held_box = self
            .held_box
            .as_ref()
            .filter(|_| which == RobotShadow::All)
            .map(|b| ((b.box_se3_table * p).coords, b));
        let mut bits = 0_u64;
        for (li, s) in self.lights.iter().enumerate().take(64) {
            if self.capsules.iter().any(|c| c.blocks(&p.coords, &s.coords))
                || held_box.as_ref().is_some_and(|(p_box, b)| {
                    segment_hits_box(p_box, &b.lights_box[li], &b.half_extents)
                })
            {
                bits |= 1 << li;
            }
        }
        bits
    }
}

/// Whether the segments `p0 p1` and `a b` come closer than `√r2` (closest points of two
/// segments, Ericson, *Real-Time Collision Detection*, 5.1.9).
fn segments_closer_than(
    p0: &Vector3<f64>,
    p1: &Vector3<f64>,
    a: &Vector3<f64>,
    b: &Vector3<f64>,
    r2: f64,
) -> bool {
    let d1 = p1 - p0;
    let d2 = b - a;
    let r = p0 - a;
    let (aa, ee, f) = (d1.norm_squared(), d2.norm_squared(), d2.dot(&r));
    let (s, t) = if aa <= 1e-18 && ee <= 1e-18 {
        (0.0, 0.0)
    } else if aa <= 1e-18 {
        (0.0, (f / ee).clamp(0.0, 1.0))
    } else {
        let c = d1.dot(&r);
        if ee <= 1e-18 {
            ((-c / aa).clamp(0.0, 1.0), 0.0)
        } else {
            let bb = d1.dot(&d2);
            let denom = aa * ee - bb * bb;
            let mut s = if denom > 1e-18 {
                ((bb * f - c * ee) / denom).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let mut t = (bb * s + f) / ee;
            if t < 0.0 {
                t = 0.0;
                s = (-c / aa).clamp(0.0, 1.0);
            } else if t > 1.0 {
                t = 1.0;
                s = ((bb - c) / aa).clamp(0.0, 1.0);
            }
            (s, t)
        }
    };
    ((p0 + d1 * s) - (a + d2 * t)).norm_squared() < r2
}

/// Whether the segment `p0 p1` (box frame) crosses the box `|x_i| ≤ h_i` (slab test).
fn segment_hits_box(p0: &Vector3<f64>, p1: &Vector3<f64>, h: &Vector3<f64>) -> bool {
    let d = p1 - p0;
    let (mut t0, mut t1) = (0.0_f64, 1.0_f64);
    for i in 0..3 {
        if d[i].abs() < 1e-15 {
            if p0[i].abs() > h[i] {
                return false;
            }
            continue;
        }
        let inv = 1.0 / d[i];
        let (mut ta, mut tb) = ((-h[i] - p0[i]) * inv, (h[i] - p0[i]) * inv);
        if ta > tb {
            std::mem::swap(&mut ta, &mut tb);
        }
        t0 = t0.max(ta);
        t1 = t1.min(tb);
        if t0 > t1 {
            return false;
        }
    }
    true
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::workcell::DEFAULT_INITIAL_Q;
    use nalgebra::{Translation3, UnitQuaternion};

    fn capsule() -> ArmCapsule {
        ArmCapsule {
            name: "test".into(),
            a_world: Point3::new(0.1, -0.2, 0.3),
            b_world: Point3::new(0.4, 0.1, 0.5),
            radius_m: 0.04,
        }
    }

    /// Signed volume of a closed mesh (positive when every face is wound outwards).
    fn volume(m: &RenderMesh) -> f64 {
        m.triangles
            .iter()
            .map(|t| {
                let [a, b, c] = t.map(|i| m.positions_obj_m[i as usize]);
                a.dot(&b.cross(&c)) / 6.0
            })
            .sum()
    }

    #[test]
    fn capsule_mesh_is_closed_outward_and_on_the_surface() {
        let cap = capsule();
        let mesh = capsule_mesh(&cap);
        assert_eq!(
            mesh.triangles.len(),
            4 * CAPSULE_CAP_RINGS * CAPSULE_SEGMENTS
        );
        let (a, b) = (cap.a_world.coords, cap.b_world.coords);
        let ab = b - a;
        for (p, n) in mesh.positions_obj_m.iter().zip(&mesh.normals_obj) {
            let t = ((p - a).dot(&ab) / ab.norm_squared()).clamp(0.0, 1.0);
            let axis = a + ab * t;
            assert!(((p - axis).norm() - cap.radius_m).abs() < 1e-12);
            assert!((n - (p - axis) / cap.radius_m).norm() < 1e-9);
        }
        // Every edge is shared by two faces in opposite directions (closed, consistent).
        let mut edges = std::collections::BTreeMap::new();
        for t in &mesh.triangles {
            for k in 0..3 {
                *edges.entry((t[k], t[(k + 1) % 3])).or_insert(0) += 1;
            }
        }
        for (&(i, j), &count) in &edges {
            assert_eq!(count, 1);
            assert_eq!(edges.get(&(j, i)), Some(&1), "edge {i}-{j} unmatched");
        }
        // Inscribed: a little less than the capsule's volume, wound outwards.
        let r = cap.radius_m;
        let exact = std::f64::consts::PI * r * r * (ab.norm() + 4.0 * r / 3.0);
        let v = volume(&mesh);
        assert!(v > 0.9 * exact && v < exact, "{v} vs {exact}");
    }

    #[test]
    fn box_mesh_is_closed_and_outward() {
        let b = HeldBox {
            half_extents_m: [0.06, 0.045, 0.003],
            world_se3_box: Isometry3::from_parts(
                Translation3::new(0.3, -0.1, 0.4),
                UnitQuaternion::from_euler_angles(0.3, -0.2, 1.1),
            ),
            surface: OccluderSurface::TARGET_PLATE,
        };
        let mesh = box_mesh(&b);
        assert_eq!(mesh.triangles.len(), 12);
        let v = volume(&mesh);
        assert!((v - 8.0 * 0.06 * 0.045 * 0.003).abs() < 1e-12, "{v}");
    }

    #[test]
    fn segment_tests_agree_with_sampling() {
        let cap = capsule();
        let (a, b) = (cap.a_world.coords, cap.b_world.coords);
        let r2 = cap.radius_m * cap.radius_m;
        let h = Vector3::new(0.05, 0.03, 0.02);
        let caster = RobotShadowCasters::new(
            &RobotOccluders {
                capsules: vec![cap.clone()],
                ..RobotOccluders::default()
            },
            &Isometry3::identity(),
            Vec::new(),
        )
        .capsules
        .remove(0);
        let mut rng = vg_core::DeterministicRng::new(5);
        let mut v = || {
            Vector3::new(
                rng.uniform_range(-0.2, 0.6),
                rng.uniform_range(-0.4, 0.3),
                rng.uniform_range(0.1, 0.7),
            )
        };
        let (mut hits_cap, mut hits_box) = (0, 0);
        for _ in 0..2000 {
            let (p0, p1) = (v(), v());
            // Dense sampling of the segment: misses only grazing contacts.
            let near_cap = (0..=4000).any(|k| {
                let p = p0 + (p1 - p0) * (f64::from(k) / 4000.0);
                let t = ((p - a).dot(&(b - a)) / (b - a).norm_squared()).clamp(0.0, 1.0);
                (p - (a + (b - a) * t)).norm_squared() < r2 * 0.98
            });
            let exact = segments_closer_than(&p0, &p1, &a, &b, r2);
            assert_eq!(caster.blocks(&p0, &p1), exact);
            if near_cap {
                assert!(exact);
                hits_cap += 1;
            }
            let far_cap = !(0..=4000).any(|k| {
                let p = p0 + (p1 - p0) * (f64::from(k) / 4000.0);
                let t = ((p - a).dot(&(b - a)) / (b - a).norm_squared()).clamp(0.0, 1.0);
                (p - (a + (b - a) * t)).norm_squared() < r2 * 1.02
            });
            assert!(!far_cap || !segments_closer_than(&p0, &p1, &a, &b, r2));
            let q0 = p0 - Vector3::new(0.2, -0.05, 0.4);
            let q1 = p1 - Vector3::new(0.2, -0.05, 0.4);
            let in_box = (0..=4000).any(|k| {
                let p = q0 + (q1 - q0) * (f64::from(k) / 4000.0);
                (0..3).all(|i| p[i].abs() <= h[i])
            });
            assert!(!in_box || segment_hits_box(&q0, &q1, &h));
            hits_box += usize::from(in_box);
            let far_box = !(0..=4000).any(|k| {
                let p = q0 + (q1 - q0) * (f64::from(k) / 4000.0);
                (0..3).all(|i| p[i].abs() <= h[i] * 1.02)
            });
            assert!(!far_box || !segment_hits_box(&q0, &q1, &h));
        }
        assert!(hits_cap > 100 && hits_box > 20, "{hits_cap} {hits_box}");
    }

    #[test]
    fn workcell_occluders_end_at_the_flange_and_carry_the_plate() {
        let cell = Workcell::new(&Default::default()).unwrap();
        let plate = HeldPlateSpec {
            half_extents_m: [0.06, 0.045, 0.003],
            tool0_se3_plate: Isometry3::translation(0.0, 0.0, 0.003),
            surface: OccluderSurface::TARGET_PLATE,
        };
        let occ = robot_occluders(&cell, &DEFAULT_INITIAL_Q, Some(&plate));
        assert_eq!(occ.capsules.len(), 4);
        let tool0 = cell.resolve_true_poses(&DEFAULT_INITIAL_Q).world_se3_tcp;
        let ee = occ
            .capsules
            .iter()
            .find(|c| c.name == END_EFFECTOR)
            .unwrap();
        // The rounded end stops at the flange.
        let tip = ee.b_world + (ee.b_world - ee.a_world).normalize() * ee.radius_m;
        assert!((tip - Point3::from(tool0.translation.vector)).norm() < 1e-9);
        let held = occ.held_box.unwrap();
        let expected = tool0 * plate.tool0_se3_plate;
        assert!(
            (held.world_se3_box.translation.vector - expected.translation.vector).norm() < 1e-12
        );
        assert!(robot_occluders(&cell, &[], Some(&plate)).is_empty());
        assert!(RobotOccluders::default().is_empty());
    }
}
