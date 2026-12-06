//! Physical appearance of the workcell shared by the tier B renderer and the Studio's 3D view:
//! the overhead light, the worktable surface and the workpiece material (ADR 0012).
//!
//! Every value here is a property of the simulated cell, not of a camera. The renderer turns
//! it into grey levels with [`crate::raster::Shading::Lit`]; the Studio draws the same light,
//! table texture and part material, so the 3D scene and the synthetic image show one cell.

use nalgebra::{Isometry3, Translation3, UnitQuaternion};
use serde::{Deserialize, Serialize};

/// A rectangular Lambertian area light (a ceiling panel) that emits along its `-Z` axis.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct AreaLight {
    /// Pose of the panel centre in the table frame (`table_se3_light`, metres). The panel
    /// lies in the light's XY plane and faces its `-Z` axis.
    pub table_se3_light: Isometry3<f64>,
    /// Full panel size along the light's X and Y axes (metres).
    pub size_m: [f64; 2],
    /// Stratified sample grid over the panel used for soft shadows and side walls (fixed
    /// sample positions, no randomness).
    pub samples: [usize; 2],
}

impl Default for AreaLight {
    fn default() -> Self {
        Self {
            // 1.3 m above the table, offset towards +Y so the specular reflection of the
            // panel is not centred on the part under the overhead camera.
            table_se3_light: Isometry3::from_parts(
                Translation3::new(0.0, 0.18, 1.3),
                UnitQuaternion::identity(),
            ),
            size_m: [0.8, 0.6],
            samples: [4, 4],
        }
    }
}

/// The worktable top: a matte dark surface with fine grain and faint scratches.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TableMaterial {
    /// Seed of the deterministic albedo texture.
    pub texture_seed: u64,
    /// Relative albedo variation of the grain (fraction, about ±).
    pub grain_contrast: f64,
    /// Number of faint scratches on the top.
    pub scratches: usize,
    /// Largest scratch length (mm). Short scratches cannot pass for a long part edge.
    pub max_scratch_len_mm: f64,
    /// Largest relative albedo change along a scratch (fraction).
    pub scratch_contrast: f64,
}

impl Default for TableMaterial {
    fn default() -> Self {
        Self {
            texture_seed: 0x7AB1E,
            grain_contrast: 0.06,
            scratches: 120,
            max_scratch_len_mm: 40.0,
            scratch_contrast: 0.04,
        }
    }
}

/// The workpiece: a flat brushed-metal plate of uniform thickness.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PartMaterial {
    /// Plate thickness (mm). The top face is the work plane; the table is `thickness` below.
    pub thickness_mm: f64,
    /// Seed of the deterministic brushed texture.
    pub texture_seed: u64,
    /// Relative albedo variation of the brush streaks (fraction, about ±).
    pub brush_contrast: f64,
    /// Peak specular reflection of the panel on the top face (DN, before noise).
    pub specular_peak_dn: f64,
    /// GGX roughness `alpha` along the brush (object X) and across it (object Y).
    pub roughness: [f64; 2],
}

impl Default for PartMaterial {
    fn default() -> Self {
        Self {
            thickness_mm: 3.0,
            texture_seed: 0xB2054,
            brush_contrast: 0.008,
            specular_peak_dn: 25.0,
            roughness: [0.18, 0.40],
        }
    }
}

/// The whole cell's appearance.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CellAppearance {
    /// Overhead panel light.
    pub light: AreaLight,
    /// Share of the irradiance at the table centre that comes from the room (diffuse
    /// ambient) rather than directly from the panel.
    pub ambient_frac: f64,
    /// Grey level per unit albedo at the nominal irradiance. Used only to translate the
    /// renderer's `bg_dn`/`fg_dn` into an albedo for the 3D view.
    pub exposure_dn_per_albedo: f64,
    /// Albedo of the floor around the table.
    pub floor_albedo: f64,
    /// Worktable top.
    pub table: TableMaterial,
    /// Workpiece material.
    pub part: PartMaterial,
}

impl Default for CellAppearance {
    fn default() -> Self {
        Self {
            light: AreaLight::default(),
            ambient_frac: 0.25,
            exposure_dn_per_albedo: 320.0,
            floor_albedo: 0.35,
            table: TableMaterial::default(),
            part: PartMaterial::default(),
        }
    }
}
