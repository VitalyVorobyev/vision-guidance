//! What one exposure instant is made of once posed: surfaces, primitives, shadow masks and
//! robot casters ([`Frame`]), and where a shaded ray lands on a primitive.

use std::ops::Range;

use nalgebra::{Isometry3, Matrix3, Point3, Vector3};

use super::StripeMarking;
use super::intersect::{FastTri, ray_plane_barycentric};
use super::photometric;
use super::shadow::ShadowMask;
use crate::lighting::CellRenderContext;
use crate::mesh_occluders::{RobotShadow, RobotShadowCasters};

/// Side of the octahedral lookup table of the direct irradiance on a sphere cap.
pub(super) const CAP_LUT_N: usize = 65;

/// What a surface belongs to (read by the photometric model).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum SurfaceKind {
    /// A workpiece material: receives the per-light shadow maps.
    Object,
    /// A platform face.
    Platform,
    /// A robot link or the held box.
    Robot,
}

/// Material of a group of faces in one frame.
#[derive(Clone, Copy, Debug)]
pub(super) struct Surface {
    /// `exposure_dn_per_albedo · albedo · albedo_scale`.
    pub(super) albedo_dn: f64,
    /// The material as given (Blender convention), read by the photometric model:
    /// `albedo · albedo_scale`, perceptual roughness and specular level.
    pub(super) albedo: f64,
    pub(super) roughness: f64,
    pub(super) specular: f64,
    pub(super) kind: SurfaceKind,
    /// GGX roughness `α`.
    pub(super) alpha: f64,
    /// Fresnel reflectance at normal incidence (`0` = matte).
    pub(super) f0: f64,
    /// Index of the shadow mask this surface receives, if any.
    pub(super) receiver: Option<usize>,
    /// Robot casters whose exact shadows this surface receives, if any.
    pub(super) robot_shadow: Option<RobotShadow>,
    /// Stripe marking and the camera-to-object transform it is evaluated in.
    pub(super) marking: Option<(StripeMarking, Isometry3<f64>)>,
}

#[derive(Clone, Debug)]
pub(super) enum Geom {
    /// Camera-frame triangle with its face normal in the table frame, turned towards the
    /// camera.
    Tri {
        a: Vector3<f64>,
        b: Vector3<f64>,
        c: Vector3<f64>,
        n_tab: Vector3<f64>,
        /// Vertex normals in the table frame (turned with the face) for smooth shading, on
        /// the triangles of a model's render mesh; `None`: flat shading with `n_tab`.
        vn_tab: Option<[Vector3<f64>; 3]>,
        fast: FastTri,
    },
    /// Analytic sphere cap: the part of the sphere with object `z ≥ z_min`.
    Cap {
        centre_cam: Vector3<f64>,
        radius: f64,
        /// Object `+Z` in the camera frame.
        up_cam: Vector3<f64>,
        /// Object origin in the camera frame.
        origin_cam: Vector3<f64>,
        z_min: f64,
        /// Direct irradiance over normals (octahedral table).
        lut: Vec<f64>,
    },
}

#[derive(Clone, Debug)]
pub(super) struct Prim {
    pub(super) geom: Geom,
    pub(super) surface: usize,
    pub(super) bias: f64,
    /// Bounds of the primitive in normalised coordinates `[x0, x1, y0, y1]`.
    pub(super) nbox: [f64; 4],
    /// Inclusive pixel bounds `[u0, u1, v0, v1]`, `None` when off-image.
    pub(super) pbox: Option<[usize; 4]>,
}

/// Everything about one exposure instant.
pub(super) struct Frame<'r> {
    pub(super) cell: &'r CellRenderContext,
    pub(super) table_se3_cam: Isometry3<f64>,
    /// Rotation of `table_se3_cam` as a matrix (faster per pixel than the quaternion).
    pub(super) tab_rot_cam: Matrix3<f64>,
    pub(super) eye_tab: Point3<f64>,
    pub(super) exposure_dn: f64,
    pub(super) surfaces: Vec<Surface>,
    pub(super) prims: Vec<Prim>,
    pub(super) masks: Vec<ShadowMask>,
    /// Mask of the tabletop, if shadows are on.
    pub(super) table_mask: Option<usize>,
    /// Exact robot casters for surfaces without a mask, if shadows are on and there is a robot.
    pub(super) robot_casters: Option<RobotShadowCasters>,
    /// The robot's primitives (read by the tests).
    #[cfg_attr(not(test), allow(dead_code))]
    pub(super) robot_prims: Range<usize>,
    /// Light rig, materials and per-light shadow maps of the photometric model (`None`: lit).
    pub(super) photo: Option<photometric::PhotoFrame>,
}

/// Where on a primitive a shaded ray lands: barycentric weights `(w0, w1, w2)` on a
/// triangle, or the sphere cap.
pub(super) enum HitWeights {
    Tri([f64; 3]),
    Cap,
}

/// The point (camera frame) and shading normal (table frame, Phong-interpolated on a render
/// mesh) of primitive `prim` along the normalised ray `d = (xn, yn, 1)`.
pub(super) fn surface_hit(
    frame: &Frame<'_>,
    prim: &Prim,
    d: &Vector3<f64>,
) -> (Vector3<f64>, Vector3<f64>, HitWeights) {
    match &prim.geom {
        Geom::Tri {
            a,
            b,
            c,
            n_tab,
            vn_tab,
            ..
        } => {
            let (t, w1, w2) = ray_plane_barycentric(a, b, c, d);
            let (w1, w2) = (w1.clamp(0.0, 1.0), w2.clamp(0.0, 1.0));
            let w0 = (1.0 - w1 - w2).max(0.0);
            // Smooth shading interpolates the vertex normals (Phong).
            let n = vn_tab.map_or(*n_tab, |vn| {
                (vn[0] * w0 + vn[1] * w1 + vn[2] * w2)
                    .try_normalize(1e-12)
                    .unwrap_or(*n_tab)
            });
            (d * t, n, HitWeights::Tri([w0, w1, w2]))
        }
        Geom::Cap {
            centre_cam, radius, ..
        } => {
            let a = d.norm_squared();
            let b = d.dot(centre_cam);
            let disc = b * b - a * (centre_cam.norm_squared() - radius * radius);
            let p = if disc >= 0.0 {
                d * ((b - disc.sqrt()) / a)
            } else {
                // Numerically just outside the silhouette: the nearest sphere point.
                let q = d * (b / a);
                centre_cam + (q - centre_cam).normalize() * *radius
            };
            let n_tab = frame.tab_rot_cam * ((p - centre_cam) / *radius);
            (p, n_tab, HitWeights::Cap)
        }
    }
}

/// The five visible faces of a platform slab as triangles over
/// [`PlatformSpec::corners_obj_m`](crate::PlatformSpec::corners_obj_m): the top first, then the four sides (no bottom).
pub(super) fn platform_faces() -> [[usize; 3]; 10] {
    let mut faces = [[0; 3]; 10];
    faces[0] = [0, 1, 2];
    faces[1] = [0, 2, 3];
    for i in 0..4 {
        let j = (i + 1) % 4;
        faces[2 + 2 * i] = [4 + i, 4 + j, j];
        faces[3 + 2 * i] = [4 + i, j, i];
    }
    faces
}

/// Octahedral map of a unit vector to `[-1, 1]²`.
fn octa_encode(n: &Vector3<f64>) -> [f64; 2] {
    let s = n.x.abs() + n.y.abs() + n.z.abs();
    let (x, y) = (n.x / s, n.y / s);
    if n.z >= 0.0 {
        [x, y]
    } else {
        let sign = |v: f64| if v >= 0.0 { 1.0 } else { -1.0 };
        [(1.0 - y.abs()) * sign(x), (1.0 - x.abs()) * sign(y)]
    }
}

/// Inverse of [`octa_encode`].
pub(super) fn octa_decode(u: f64, v: f64) -> Vector3<f64> {
    let z = 1.0 - u.abs() - v.abs();
    let sign = |a: f64| if a >= 0.0 { 1.0 } else { -1.0 };
    let (x, y) = if z >= 0.0 {
        (u, v)
    } else {
        ((1.0 - v.abs()) * sign(u), (1.0 - u.abs()) * sign(v))
    };
    Vector3::new(x, y, z).normalize()
}

/// Bilinear lookup of an octahedral table at unit vector `n`.
#[inline]
pub(super) fn octa_lookup(lut: &[f64], n: &Vector3<f64>) -> f64 {
    let [u, v] = octa_encode(n);
    let scale = 0.5 * (CAP_LUT_N - 1) as f64;
    let fx = ((u + 1.0) * scale).clamp(0.0, (CAP_LUT_N - 1) as f64);
    let fy = ((v + 1.0) * scale).clamp(0.0, (CAP_LUT_N - 1) as f64);
    let (i0, j0) = (
        (fx as usize).min(CAP_LUT_N - 2),
        (fy as usize).min(CAP_LUT_N - 2),
    );
    let (tx, ty) = (fx - i0 as f64, fy - j0 as f64);
    let at = |i: usize, j: usize| lut[j * CAP_LUT_N + i];
    let top = at(i0, j0) * (1.0 - tx) + at(i0 + 1, j0) * tx;
    let bottom = at(i0, j0 + 1) * (1.0 - tx) + at(i0 + 1, j0 + 1) * tx;
    top * (1.0 - ty) + bottom * ty
}
