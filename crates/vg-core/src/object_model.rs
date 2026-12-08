//! Nominal CAD models of the workpiece assets used for 3D object detection, tracking and
//! following (G7, ADR 0016).
//!
//! A model is *nominal geometry without a pose*: like `PartModel`, it is task knowledge that
//! perception and control may use. The simulator renders the same asset through its own
//! (optionally perturbed) copy, so perception never sees the exact geometry that drew the image
//! unless the scenario says so.
//!
//! The simplified models are generated analytically from each asset's `geometry.json` by
//! `scripts/build_workpiece_models.py` and committed as `assets/workpieces/<id>/model.json`
//! (schema `vg-object-model/1`, integer micrometres). The full-resolution GLBs next to them are
//! for display only.
//!
//! Besides the built-in assets, a [`crate::WorkpieceLibrary`] can load a model of the same
//! schema at runtime from a local, uncommitted directory (`<dir>/<slug>/model.json`); see
//! [`crate::WorkpieceRef`].

use std::collections::BTreeMap;
use std::sync::{Arc, OnceLock};

use nalgebra::{Isometry3, Point3, Translation3, UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};

use crate::error::{CoreError, Result};
use crate::workpiece::WorkpieceRef;

/// Model file schema identifier.
pub const OBJECT_MODEL_SCHEMA: &str = "vg-object-model/1";

/// A built-in workpiece asset with a committed simplified model. A model loaded at runtime
/// from a local directory is named by [`WorkpieceRef::Local`] instead.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum WorkpieceAssetId {
    /// Stepped satin plate with four through-holes and a spherical grey-green cap.
    DomeFixture,
    /// Flat two-tone bead snowflake (fused plastic beads on a hexagonal grid).
    BeadSnowflake,
}

impl WorkpieceAssetId {
    /// Every asset, in a stable order.
    pub const ALL: [Self; 2] = [Self::DomeFixture, Self::BeadSnowflake];

    /// Directory name under `assets/workpieces/`.
    #[must_use]
    pub const fn slug(self) -> &'static str {
        match self {
            Self::DomeFixture => "dome_fixture",
            Self::BeadSnowflake => "bead_snowflake",
        }
    }

    /// Human-readable name.
    #[must_use]
    pub const fn title(self) -> &'static str {
        match self {
            Self::DomeFixture => "dome fixture",
            Self::BeadSnowflake => "bead snowflake",
        }
    }

    /// Parse a directory name.
    #[must_use]
    pub fn from_slug(slug: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|id| id.slug() == slug)
    }

    pub(crate) const fn model_json(self) -> &'static str {
        match self {
            Self::DomeFixture => include_str!("../../../assets/workpieces/dome_fixture/model.json"),
            Self::BeadSnowflake => {
                include_str!("../../../assets/workpieces/bead_snowflake/model.json")
            }
        }
    }
}

/// Surface material of a group of faces (relative units, used by the renderer and for edge
/// polarity).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ObjectMaterial {
    /// Material name from the asset (`materials.json`).
    pub name: String,
    /// Diffuse albedo in `[0, 1]`.
    pub albedo: f64,
    /// Microfacet roughness in `(0, 1]`.
    pub roughness: f64,
    /// Specular strength relative to the diffuse term.
    pub specular: f64,
}

/// Why an edge chain produces an image edge.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EdgeKind {
    /// Sharp geometric crease (plate outline, step outline).
    Crease,
    /// Rim of a hole or aperture.
    Rim,
    /// Boundary between two materials on one surface.
    Albedo,
}

/// Which side of an albedo edge carries the brighter material, relative to the chain direction
/// seen from the object's `+Z`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum BrightSide {
    /// Brighter material on the left of the chain direction.
    Left,
    /// Brighter material on the right.
    Right,
}

/// A polyline of model edges in the object frame.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct EdgeChain {
    /// Edge class.
    pub kind: EdgeKind,
    /// Whether the last point connects back to the first.
    pub closed: bool,
    /// Polarity of an albedo edge (`None` for geometric edges, whose contrast depends on
    /// lighting and background).
    pub bright_side: Option<BrightSide>,
    /// Chain vertices in the object frame (metres).
    pub points_obj_m: Vec<Vector3<f64>>,
}

impl EdgeChain {
    /// Straight segments of the chain.
    pub fn segments(&self) -> impl Iterator<Item = (Vector3<f64>, Vector3<f64>)> + '_ {
        let n = self.points_obj_m.len();
        let count = if self.closed && n > 2 {
            n
        } else {
            n.saturating_sub(1)
        };
        (0..count).map(move |i| (self.points_obj_m[i], self.points_obj_m[(i + 1) % n]))
    }
}

/// An analytic surface patch whose image outline is not a model edge (for example the
/// silhouette of a spherical cap).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum ObjectPrimitive {
    /// Part of a sphere above the plane `z = z_min_m` (object frame).
    SphereCap {
        /// Sphere centre (object frame, metres).
        center_obj_m: Vector3<f64>,
        /// Sphere radius (metres).
        radius_m: f64,
        /// The cap is the part of the sphere with `z >= z_min_m`.
        z_min_m: f64,
        /// Material index of the cap faces.
        material: usize,
    },
}

/// Rotational symmetry of the model about the object `+Z` axis through the origin.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum ObjectSymmetry {
    /// No exact symmetry. `near_cyclic` names an approximate symmetry order that a detector
    /// must disambiguate (for example the snowflake's six arms, broken by one short tip).
    None {
        /// Approximate cyclic order, if any.
        #[serde(default)]
        near_cyclic: Option<u32>,
    },
    /// Exact `n`-fold symmetry: rotating by `360°/n` about `+Z` maps the model onto itself.
    Cyclic {
        /// Symmetry order (`n ≥ 2`).
        n: u32,
    },
}

impl ObjectSymmetry {
    /// Number of indistinguishable poses (`1` without exact symmetry).
    #[must_use]
    pub const fn order(self) -> u32 {
        match self {
            Self::None { .. } => 1,
            Self::Cyclic { n } => n,
        }
    }
}

/// A simplified, pose-free workpiece model in the object frame (origin on the underside,
/// `+Z` up).
#[derive(Clone, Debug, PartialEq)]
pub struct ObjectModel {
    /// Asset identifier (built-in or local slug).
    pub id: WorkpieceRef,
    /// Materials referenced by `face_material` and primitives.
    pub materials: Vec<ObjectMaterial>,
    /// Mesh vertices (object frame, metres).
    pub positions_obj_m: Vec<Vector3<f64>>,
    /// Triangles as vertex indices, counter-clockwise seen from outside.
    pub triangles: Vec<[u32; 3]>,
    /// Material index per triangle.
    pub face_material: Vec<u16>,
    /// Tagged edge chains for tracking.
    pub edges: Vec<EdgeChain>,
    /// Analytic primitives (silhouette generators).
    pub primitives: Vec<ObjectPrimitive>,
    /// Named landmark points (object frame, metres).
    pub landmarks: BTreeMap<String, Vector3<f64>>,
    /// Rotational symmetry.
    pub symmetry: ObjectSymmetry,
}

#[derive(Deserialize)]
struct RawPrimitive {
    #[serde(rename = "type")]
    kind: String,
    center_um: [i64; 3],
    radius_um: i64,
    z_min_um: i64,
    material: usize,
}

#[derive(Deserialize)]
struct RawEdge {
    kind: EdgeKind,
    closed: bool,
    #[serde(default)]
    bright_side: Option<BrightSide>,
    points_um: Vec<[i64; 3]>,
}

#[derive(Deserialize)]
struct RawModel {
    schema: String,
    object_id: WorkpieceRef,
    materials: Vec<ObjectMaterial>,
    positions_um: Vec<[i64; 3]>,
    triangles: Vec<[u32; 3]>,
    face_material: Vec<u16>,
    edges: Vec<RawEdge>,
    primitives: Vec<RawPrimitive>,
    landmarks_um: BTreeMap<String, [i64; 3]>,
    symmetry: ObjectSymmetry,
}

#[allow(clippy::cast_precision_loss)]
fn um(p: [i64; 3]) -> Vector3<f64> {
    Vector3::new(p[0] as f64, p[1] as f64, p[2] as f64) * 1e-6
}

impl ObjectModel {
    /// Parse a `vg-object-model/1` document.
    ///
    /// # Errors
    /// Returns [`CoreError::DegenerateGeometry`] for malformed JSON, a wrong schema, indices
    /// out of range or a material table that does not cover every face.
    pub fn from_json(text: &str) -> Result<Self> {
        let bad = |m: String| CoreError::DegenerateGeometry(m);
        let raw: RawModel =
            serde_json::from_str(text).map_err(|e| bad(format!("object model JSON: {e}")))?;
        if raw.schema != OBJECT_MODEL_SCHEMA {
            return Err(bad(format!(
                "unsupported object model schema {}",
                raw.schema
            )));
        }
        let n_vert = raw.positions_um.len();
        if raw.face_material.len() != raw.triangles.len() {
            return Err(bad(
                "face_material length differs from triangle count".into()
            ));
        }
        if raw
            .triangles
            .iter()
            .flatten()
            .any(|&i| i as usize >= n_vert)
        {
            return Err(bad("triangle index out of range".into()));
        }
        if raw
            .face_material
            .iter()
            .any(|&m| usize::from(m) >= raw.materials.len())
        {
            return Err(bad("face material index out of range".into()));
        }
        let mut primitives = Vec::with_capacity(raw.primitives.len());
        for p in raw.primitives {
            match p.kind.as_str() {
                "sphere_cap" => primitives.push(ObjectPrimitive::SphereCap {
                    center_obj_m: um(p.center_um),
                    radius_m: um([p.radius_um, 0, 0]).x,
                    z_min_m: um([0, 0, p.z_min_um]).z,
                    material: p.material,
                }),
                other => return Err(bad(format!("unknown primitive type {other}"))),
            }
        }
        Ok(Self {
            id: raw.object_id,
            materials: raw.materials,
            positions_obj_m: raw.positions_um.into_iter().map(um).collect(),
            triangles: raw.triangles,
            face_material: raw.face_material,
            edges: raw
                .edges
                .into_iter()
                .map(|e| EdgeChain {
                    kind: e.kind,
                    closed: e.closed,
                    bright_side: e.bright_side,
                    points_obj_m: e.points_um.into_iter().map(um).collect(),
                })
                .collect(),
            primitives,
            landmarks: raw
                .landmarks_um
                .into_iter()
                .map(|(k, v)| (k, um(v)))
                .collect(),
            symmetry: raw.symmetry,
        })
    }

    /// The committed model of a built-in asset (parsed once).
    ///
    /// # Panics
    /// Panics only if a committed `model.json` is malformed, which the tests rule out.
    #[must_use]
    pub fn builtin(id: WorkpieceAssetId) -> &'static Self {
        Self::builtin_cell(id)
    }

    /// Shared handle to the committed model of a built-in asset (parsed once).
    ///
    /// # Panics
    /// As [`Self::builtin`].
    #[must_use]
    pub fn builtin_arc(id: WorkpieceAssetId) -> Arc<Self> {
        Arc::clone(Self::builtin_cell(id))
    }

    fn builtin_cell(id: WorkpieceAssetId) -> &'static Arc<Self> {
        static DOME: OnceLock<Arc<ObjectModel>> = OnceLock::new();
        static SNOWFLAKE: OnceLock<Arc<ObjectModel>> = OnceLock::new();
        let cell = match id {
            WorkpieceAssetId::DomeFixture => &DOME,
            WorkpieceAssetId::BeadSnowflake => &SNOWFLAKE,
        };
        cell.get_or_init(|| {
            Arc::new(Self::from_json(id.model_json()).expect("committed object model parses"))
        })
    }

    /// Rotations `object_se3_object'` about `+Z` that map the model onto itself (identity
    /// first).
    #[must_use]
    pub fn symmetry_transforms(&self) -> Vec<Isometry3<f64>> {
        let n = self.symmetry.order();
        (0..n)
            .map(|k| {
                let angle = std::f64::consts::TAU * f64::from(k) / f64::from(n);
                Isometry3::from_parts(
                    Translation3::identity(),
                    UnitQuaternion::from_axis_angle(&Vector3::z_axis(), angle),
                )
            })
            .collect()
    }

    /// Pose of the display GLB in the object frame (`object_se3_glb`). The GLBs are Y-up:
    /// `glb = (x, z, −y)` in object coordinates, so this is `Rx(+90°)`.
    #[must_use]
    pub fn object_se3_glb() -> Isometry3<f64> {
        Isometry3::from_parts(
            Translation3::identity(),
            UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::FRAC_PI_2),
        )
    }

    /// Axis-aligned bounds `(min, max)` of the mesh (object frame, metres).
    #[must_use]
    pub fn bounds(&self) -> (Vector3<f64>, Vector3<f64>) {
        let mut lo = Vector3::repeat(f64::INFINITY);
        let mut hi = Vector3::repeat(f64::NEG_INFINITY);
        for p in &self.positions_obj_m {
            lo = lo.inf(p);
            hi = hi.sup(p);
        }
        (lo, hi)
    }

    /// Height of the highest model point above the underside (metres).
    #[must_use]
    pub fn height_m(&self) -> f64 {
        self.bounds().1.z
    }

    /// Centre of the bounding box (object frame), a convenient aim point for a camera.
    #[must_use]
    pub fn center_obj_m(&self) -> Point3<f64> {
        let (lo, hi) = self.bounds();
        Point3::from((lo + hi) * 0.5)
    }

    /// Radius of the smallest origin-centred sphere that holds the mesh.
    #[must_use]
    pub fn bounding_radius_m(&self) -> f64 {
        self.positions_obj_m
            .iter()
            .map(Vector3::norm)
            .fold(0.0, f64::max)
    }

    /// Total length of all edge chains of one kind (metres).
    #[must_use]
    pub fn edge_length_m(&self, kind: EdgeKind) -> f64 {
        self.edges
            .iter()
            .filter(|e| e.kind == kind)
            .flat_map(EdgeChain::segments)
            .map(|(a, b)| (b - a).norm())
            .sum()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;

    #[test]
    fn builtin_models_parse_and_have_tracking_edges() {
        for id in WorkpieceAssetId::ALL {
            let m = ObjectModel::builtin(id);
            assert_eq!(m.id, id);
            assert!(m.triangles.len() > 500, "{id:?} has a usable mesh");
            assert!(
                m.triangles.len() < 5_000,
                "{id:?} stays within the triangle budget"
            );
            assert!(
                m.edge_length_m(EdgeKind::Crease) > 0.2,
                "{id:?} has crease edges"
            );
            assert_eq!(WorkpieceAssetId::from_slug(id.slug()), Some(id));
        }
        let dome = ObjectModel::builtin(WorkpieceAssetId::DomeFixture);
        assert_eq!(dome.symmetry, ObjectSymmetry::Cyclic { n: 4 });
        assert_relative_eq!(dome.height_m(), 0.044, epsilon = 2e-6);
        assert_eq!(dome.primitives.len(), 1);
        let snow = ObjectModel::builtin(WorkpieceAssetId::BeadSnowflake);
        assert_eq!(snow.symmetry.order(), 1);
        assert!(snow.edge_length_m(EdgeKind::Albedo) > 0.05);
        assert!(
            snow.edges
                .iter()
                .filter(|e| e.kind == EdgeKind::Albedo)
                .all(|e| e.bright_side.is_some()),
            "every albedo edge has a polarity"
        );
    }

    #[test]
    fn dome_symmetry_maps_holes_and_edges_onto_themselves() {
        let dome = ObjectModel::builtin(WorkpieceAssetId::DomeFixture);
        let holes: Vec<Vector3<f64>> = ["H1", "H2", "H3", "H4"]
            .iter()
            .map(|k| dome.landmarks[*k])
            .collect();
        for s in dome.symmetry_transforms() {
            for h in &holes {
                let moved = s.transform_vector(h);
                assert!(
                    holes.iter().any(|g| (g - moved).norm() < 1e-6),
                    "hole maps onto a hole"
                );
            }
            for p in dome.positions_obj_m.iter().step_by(7) {
                let moved = s.transform_vector(p);
                let nearest = dome
                    .positions_obj_m
                    .iter()
                    .map(|q| (q - moved).norm())
                    .fold(f64::INFINITY, f64::min);
                assert!(nearest < 2e-6, "vertex maps onto a vertex ({nearest})");
            }
        }
    }

    #[test]
    fn mesh_faces_point_outwards() {
        // Sum of (centroid · area-normal) is positive for an outward-facing surface around the
        // object's vertical axis plus top faces.
        for id in WorkpieceAssetId::ALL {
            let m = ObjectModel::builtin(id);
            let c = m.center_obj_m().coords;
            let mut flux = 0.0;
            let mut up_area = 0.0;
            for t in &m.triangles {
                let [a, b, d] = t.map(|i| m.positions_obj_m[i as usize]);
                let n = (b - a).cross(&(d - a)) * 0.5;
                flux += ((a + b + d) / 3.0 - c).dot(&n);
                up_area += n.z;
            }
            assert!(flux > 0.0, "{id:?}: outward flux {flux}");
            assert!(up_area > 0.0, "{id:?}: projected top area {up_area}");
        }
    }

    #[test]
    fn malformed_models_are_rejected() {
        assert!(ObjectModel::from_json("{}").is_err());
        let text = WorkpieceAssetId::DomeFixture
            .model_json()
            .replace(OBJECT_MODEL_SCHEMA, "vg-object-model/99");
        assert!(ObjectModel::from_json(&text).is_err());
    }
}
