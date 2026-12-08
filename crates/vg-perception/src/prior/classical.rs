//! Classical providers: Otsu component, taught shape-descriptor selection, and outline
//! matching against a taught `ShapeModel`.

use std::num::NonZeroUsize;
use std::time::Instant;

use serde::{Deserialize, Serialize};
use vision_metrology::contour::Connectivity;
use vision_metrology::matching::{
    Contrast, Refinement, ShapeMatcher, ShapeModel, ShapeModelBuilder, ShapeModelConfig,
    ShapeSearchConfig,
};
use vision_metrology::segment::{boundaries_of_mask, otsu_threshold, threshold_binary};
use vision_metrology::{Image, Point2f, Rect2f};

use crate::error::{PerceptionError, Result};
use crate::segment::{
    ccw_closed_curve, is_unclipped_outer, largest_by_area, largest_unclipped_outer,
    otsu_boundary_loops, rdp_vertices,
};
use crate::util::point_in_polygon;

use super::preprocess::{
    FlattenConfig, GlareSuppressConfig, clamp_image_above, flatten_illumination, morph_dilate,
    threshold_mask_with_optional_glare,
};
use super::provider::{PriorProposal, RegionPriorProvider, TaskPrompt};

/// Pure-Rust classical Otsu + connected-components prior baseline.
#[derive(Clone, Debug)]
pub struct ClassicalOtsuProvider {
    /// Minimum outer-loop area in pixels.
    pub min_area_px: f64,
    /// RDP simplification tolerance in pixels.
    pub rdp_eps_px: f32,
    /// Optional fixed threshold instead of Otsu.
    pub threshold_override: Option<u8>,
    /// When `true` (default) and the prompt carries a pixel hint, fail unless a component
    /// contains the hint. When `false`, fall back to the largest component.
    pub strict_hint: bool,
    /// Optional illumination flattening applied to a copy of the image before the
    /// threshold (`None`, the default, thresholds the image as is).
    pub flatten: Option<FlattenConfig>,
    /// Optional saturation-aware glare suppression (`None` keeps plain binary Otsu).
    pub glare_suppress: Option<GlareSuppressConfig>,
}

impl Default for ClassicalOtsuProvider {
    fn default() -> Self {
        Self {
            min_area_px: 150.0,
            rdp_eps_px: 0.9,
            threshold_override: None,
            strict_hint: true,
            flatten: None,
            glare_suppress: None,
        }
    }
}

impl RegionPriorProvider for ClassicalOtsuProvider {
    fn name(&self) -> &str {
        "classical_otsu"
    }

    fn propose(&self, image: &Image<u8>, prompt: &TaskPrompt) -> Result<PriorProposal> {
        let t0 = Instant::now();
        let flattened = self.flatten.map(|cfg| flatten_illumination(image, &cfg));
        let image = flattened.as_ref().unwrap_or(image);
        let mask =
            threshold_mask_with_optional_glare(image, self.threshold_override, self.glare_suppress);
        let loops = boundaries_of_mask(&mask, Connectivity::C8);
        let candidates: Vec<_> = loops
            .iter()
            .filter(|l| is_unclipped_outer(l, self.min_area_px))
            .collect();

        if candidates.is_empty() {
            return Err(PerceptionError::NoValidFeature(
                "ClassicalOtsuProvider found no unclipped outer loop".to_owned(),
            ));
        }

        let selected = if let Some(hint) = prompt.reference_hint_px {
            let containing = candidates
                .iter()
                .copied()
                .find(|l| point_in_polygon(hint, &l.points));
            if self.strict_hint && containing.is_none() {
                return Err(PerceptionError::NoValidFeature(format!(
                    "ClassicalOtsuProvider: no component contains the hint [{:.1}, {:.1}]",
                    hint[0], hint[1]
                )));
            }
            containing
                .unwrap_or_else(|| largest_by_area(candidates.iter().copied()).expect("non-empty"))
        } else {
            largest_by_area(candidates.iter().copied()).expect("non-empty")
        };

        let staircase = ccw_closed_curve(selected.points.clone())?;
        let boundary_px: Vec<[f32; 2]> = rdp_vertices(&staircase, self.rdp_eps_px)
            .iter()
            .map(|p| [p.x, p.y])
            .collect();
        Ok(PriorProposal {
            provider: self.name().to_owned(),
            model_version: if self.flatten.is_some() {
                "flatten-otsu-c8-v1"
            } else {
                "otsu-c8-v1"
            }
            .to_owned(),
            license: "MIT-OR-Apache-2.0".to_owned(),
            wall_ms: t0.elapsed().as_secs_f64() * 1000.0,
            confidence: 0.85,
            boundary_px,
            closed: prompt.target_closed,
        })
    }
}

/// Rotation- and translation-invariant descriptor of a closed pixel polygon, used by
/// [`ShapeSelectOtsuProvider`] to pick one connected component among several.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct ShapeDescriptor {
    /// Enclosed area (px²).
    pub area_px: f64,
    /// Isoperimetric compactness `4πA / P²` of the RDP-simplified polygon (1 for a disc).
    pub compactness: f64,
    /// First Hu moment invariant `(μ20 + μ02) / A²` of the polygon region.
    pub hu1: f64,
}

impl ShapeDescriptor {
    /// Compute the descriptor of a closed polygon given as ordered vertices.
    /// Returns `None` for a degenerate polygon.
    #[must_use]
    pub fn of_polygon(points: &[Point2f]) -> Option<Self> {
        let n = points.len();
        if n < 3 {
            return None;
        }
        // Green's theorem polygon moments about the origin, then shifted to the centroid.
        let (mut a2, mut cx6, mut cy6, mut ixx12, mut iyy12, mut perim) =
            (0.0_f64, 0.0_f64, 0.0_f64, 0.0_f64, 0.0_f64, 0.0_f64);
        let x0 = f64::from(points[0].x);
        let y0 = f64::from(points[0].y);
        for i in 0..n {
            let (ax, ay) = (f64::from(points[i].x) - x0, f64::from(points[i].y) - y0);
            let j = (i + 1) % n;
            let (bx, by) = (f64::from(points[j].x) - x0, f64::from(points[j].y) - y0);
            let cross = ax * by - bx * ay;
            a2 += cross;
            cx6 += (ax + bx) * cross;
            cy6 += (ay + by) * cross;
            ixx12 += (ay * ay + ay * by + by * by) * cross;
            iyy12 += (ax * ax + ax * bx + bx * bx) * cross;
            perim += (bx - ax).hypot(by - ay);
        }
        let area = 0.5 * a2;
        if area.abs() < 1e-9 || perim < 1e-9 {
            return None;
        }
        let cx = cx6 / (6.0 * area);
        let cy = cy6 / (6.0 * area);
        // Second moments about the centroid (signs follow the winding; divide by signed area).
        let mu02 = ixx12 / 12.0 - area * cy * cy;
        let mu20 = iyy12 / 12.0 - area * cx * cx;
        let hu1 = (mu20 + mu02) / (area * area) * area.signum();
        Some(Self {
            area_px: area.abs(),
            compactness: 4.0 * std::f64::consts::PI * area.abs() / (perim * perim),
            hu1,
        })
    }

    /// Dissimilarity to `reference`: sum of absolute log-ratios of area, compactness and
    /// first Hu invariant. Zero for identical shapes at identical scale.
    #[must_use]
    pub fn distance(&self, reference: &Self) -> f64 {
        (self.area_px / reference.area_px).ln().abs()
            + (self.compactness / reference.compactness).ln().abs()
            + (self.hu1 / reference.hu1).ln().abs()
    }
}

/// Classical shape-prior component selection: Otsu threshold, connected components, then
/// the unclipped outer loop whose [`ShapeDescriptor`] is closest to one taught from a single
/// reference image of the part.
///
/// This is the strongest cheap classical alternative to a learned "which object is the
/// part?" step. It uses no learned model, no CAD template and no truth: the reference
/// descriptor is measured from a teach image by the same threshold operator.
#[derive(Clone, Debug)]
pub struct ShapeSelectOtsuProvider {
    /// Descriptor taught from the reference image.
    pub reference: ShapeDescriptor,
    /// Minimum outer-loop area in pixels.
    pub min_area_px: f64,
    /// RDP simplification tolerance in pixels (also used before measuring the perimeter).
    pub rdp_eps_px: f32,
    /// Reject the best candidate when its descriptor distance exceeds this bound.
    pub max_distance: f64,
    /// Optional illumination flattening applied before the threshold, in teaching and in use.
    pub flatten: Option<FlattenConfig>,
    /// Optional saturation-aware glare suppression during inference (`None` keeps plain Otsu).
    pub glare_suppress: Option<GlareSuppressConfig>,
}

fn simplified_loop(points: &[Point2f], eps: f32) -> Result<Vec<Point2f>> {
    Ok(rdp_vertices(&ccw_closed_curve(points.to_vec())?, eps))
}

impl ShapeSelectOtsuProvider {
    /// Default RDP tolerance (px).
    pub const DEFAULT_RDP_EPS_PX: f32 = 0.9;
    /// Default acceptance bound on the descriptor distance.
    pub const DEFAULT_MAX_DISTANCE: f64 = 0.45;

    /// Teach the reference descriptor from an image that shows the part alone: the largest
    /// unclipped Otsu component is taken as the part.
    pub fn teach(reference_image: &Image<u8>, flatten: Option<FlattenConfig>) -> Result<Self> {
        let flattened = flatten.map(|cfg| flatten_illumination(reference_image, &cfg));
        let reference_image = flattened.as_ref().unwrap_or(reference_image);
        let loops = otsu_boundary_loops(reference_image, 0);
        let best = largest_unclipped_outer(&loops, 0.0).ok_or_else(|| {
            PerceptionError::NoValidFeature(
                "ShapeSelectOtsuProvider::teach found no unclipped outer loop".to_owned(),
            )
        })?;
        let poly = simplified_loop(&best.points, Self::DEFAULT_RDP_EPS_PX)?;
        let reference = ShapeDescriptor::of_polygon(&poly).ok_or_else(|| {
            PerceptionError::NoValidFeature("degenerate reference polygon".to_owned())
        })?;
        Ok(Self {
            reference,
            min_area_px: 150.0,
            rdp_eps_px: Self::DEFAULT_RDP_EPS_PX,
            max_distance: Self::DEFAULT_MAX_DISTANCE,
            flatten,
            glare_suppress: None,
        })
    }
}

impl RegionPriorProvider for ShapeSelectOtsuProvider {
    fn name(&self) -> &str {
        "classical_otsu_shape_select"
    }

    fn propose(&self, image: &Image<u8>, prompt: &TaskPrompt) -> Result<PriorProposal> {
        let t0 = Instant::now();
        let flattened = self.flatten.map(|cfg| flatten_illumination(image, &cfg));
        let image = flattened.as_ref().unwrap_or(image);
        let mask = threshold_mask_with_optional_glare(image, None, self.glare_suppress);
        let loops = boundaries_of_mask(&mask, Connectivity::C8);
        let mut best: Option<(f64, Vec<Point2f>)> = None;
        for l in &loops {
            if !is_unclipped_outer(l, self.min_area_px) {
                continue;
            }
            let poly = simplified_loop(&l.points, self.rdp_eps_px)?;
            let Some(desc) = ShapeDescriptor::of_polygon(&poly) else {
                continue;
            };
            let d = desc.distance(&self.reference);
            if d.is_finite() && best.as_ref().is_none_or(|(bd, _)| d < *bd) {
                best = Some((d, poly));
            }
        }
        let (distance, poly) = best.ok_or_else(|| {
            PerceptionError::NoValidFeature(
                "ShapeSelectOtsuProvider found no unclipped outer loop".to_owned(),
            )
        })?;
        if distance > self.max_distance {
            return Err(PerceptionError::NoValidFeature(format!(
                "ShapeSelectOtsuProvider: best component is too unlike the reference \
                 (distance {distance:.3} > {:.3})",
                self.max_distance
            )));
        }
        Ok(PriorProposal {
            provider: self.name().to_owned(),
            model_version: match (self.flatten.is_some(), self.glare_suppress.is_some()) {
                (true, true) => "flatten-otsu-glare-c8-area-compactness-hu1-v1",
                (true, false) => "flatten-otsu-c8-area-compactness-hu1-v1",
                (false, true) => "otsu-glare-c8-area-compactness-hu1-v1",
                (false, false) => "otsu-c8-area-compactness-hu1-v1",
            }
            .to_owned(),
            license: "MIT-OR-Apache-2.0".to_owned(),
            wall_ms: t0.elapsed().as_secs_f64() * 1000.0,
            confidence: (1.0 - distance / self.max_distance).clamp(0.0, 1.0) as f32,
            boundary_px: poly.iter().map(|p| [p.x, p.y]).collect(),
            closed: prompt.target_closed,
        })
    }
}

/// Classical glare-robust outline matching taught from one clean reference image (`Q1a`).
///
/// Builds a full 360-degree `ShapeModel` masked to the taught Otsu component so background
/// texture cannot dilute model points, and searches illumination-flattened scenes whose
/// glare-saturated pixels are soft-clamped so glare highlights neither inflate contrast
/// thresholds nor dominate normalized edge dot products.
#[derive(Clone, Debug)]
pub struct OutlineMatchPriorProvider {
    shape_model: ShapeModel,
    ref_contour_px: Vec<Point2f>,
    /// Optional illumination flattening applied before edge extraction.
    pub flatten: Option<FlattenConfig>,
    /// Optional pixel clamp applied before `ShapeMatcher` search so glare saturates softly.
    pub glare_cap_dn: Option<u8>,
    /// Minimum similarity score required to accept a match (`[0, 1]`).
    pub min_score: f32,
    /// Minimum normalized gradient contrast as a fraction of the search image dynamic range.
    pub search_min_contrast_frac: f32,
    /// When `true` and a click hint is provided, require a match containing the hint.
    pub strict_hint: bool,
}

impl OutlineMatchPriorProvider {
    /// Default RDP simplification tolerance (px) for the taught outline contour.
    pub const DEFAULT_RDP_EPS_PX: f32 = 0.9;

    /// Teach a 360-degree `ShapeModel` from one clean reference image showing the part alone.
    pub fn teach(
        reference_image: &Image<u8>,
        flatten: Option<FlattenConfig>,
        glare_cap_dn: Option<u8>,
    ) -> Result<Self> {
        let flattened = flatten.map(|cfg| flatten_illumination(reference_image, &cfg));
        let ref_img = flattened.as_ref().unwrap_or(reference_image);
        let mask = threshold_binary(ref_img, otsu_threshold(ref_img));
        let loops = boundaries_of_mask(&mask, Connectivity::C8);
        let best = largest_unclipped_outer(&loops, 0.0).ok_or_else(|| {
            PerceptionError::NoValidFeature(
                "OutlineMatchPriorProvider::teach found no unclipped outer loop".to_owned(),
            )
        })?;
        let poly = simplified_loop(&best.points, Self::DEFAULT_RDP_EPS_PX)?;

        let (mut min_u, mut min_v) = (f32::INFINITY, f32::INFINITY);
        let (mut max_u, mut max_v) = (f32::NEG_INFINITY, f32::NEG_INFINITY);
        for p in &poly {
            min_u = min_u.min(p.x);
            min_v = min_v.min(p.y);
            max_u = max_u.max(p.x);
            max_v = max_v.max(p.y);
        }
        let w = ref_img.width();
        let h = ref_img.height();
        let pad = 8.0_f32;
        let x0 = (min_u - pad).max(2.0);
        let y0 = (min_v - pad).max(2.0);
        let x1 = (max_u + pad).min(w as f32 - 2.0);
        let y1 = (max_v + pad).min(h as f32 - 2.0);
        let roi = Rect2f {
            x: x0,
            y: y0,
            width: (x1 - x0).max(16.0),
            height: (y1 - y0).max(16.0),
        };

        // Dilate the Otsu foreground mask by 5 px so all boundary edgels stay inside the mask
        // while any distant tabletop texture stays outside.
        let dilated_mask = morph_dilate(mask.data(), w, h, 5);
        let inclusion = Image::from_vec(w, h, dilated_mask).expect("matching buffer size");

        let mut cfg = ShapeModelConfig {
            min_contrast: Contrast::FractionOfRange(0.10),
            angle_range: (-std::f32::consts::PI, std::f32::consts::PI),
            ..ShapeModelConfig::default()
        };
        cfg.tuning.num_levels = NonZeroUsize::new(3);
        let mut builder = ShapeModelBuilder::new();
        let inclusion_view = inclusion.as_view();
        let shape_model =
            builder.build_with_mask(ref_img.as_view(), roi, Some(&inclusion_view), &cfg)?;

        Ok(Self {
            shape_model,
            ref_contour_px: poly,
            flatten,
            glare_cap_dn,
            min_score: 0.45,
            search_min_contrast_frac: 0.05,
            strict_hint: true,
        })
    }
}

impl RegionPriorProvider for OutlineMatchPriorProvider {
    fn name(&self) -> &str {
        "classical_outline_match"
    }

    fn propose(&self, image: &Image<u8>, prompt: &TaskPrompt) -> Result<PriorProposal> {
        let t0 = Instant::now();
        let flattened = self.flatten.map(|cfg| flatten_illumination(image, &cfg));
        let img = flattened.as_ref().unwrap_or(image);
        let clamped = self.glare_cap_dn.map(|cap| clamp_image_above(img, cap));
        let search_img = clamped.as_ref().unwrap_or(img);

        let mut search_cfg = ShapeSearchConfig {
            min_score: self.min_score,
            max_matches: NonZeroUsize::new(6),
            max_overlap: 0.5,
            min_contrast: Contrast::FractionOfRange(self.search_min_contrast_frac),
            refinement: Refinement::LeastSquares,
            ..ShapeSearchConfig::default()
        };
        search_cfg.tuning.greediness = 0.45;
        let mut matcher = ShapeMatcher::new();
        let matches = matcher.find(search_img.as_view(), &self.shape_model, &search_cfg);
        if matches.is_empty() {
            return Err(PerceptionError::NoValidFeature(
                "OutlineMatchPriorProvider found no shape match above min_score".to_owned(),
            ));
        }

        let candidates: Vec<(f32, Vec<Point2f>)> = matches
            .iter()
            .map(|m| {
                let pts = self
                    .ref_contour_px
                    .iter()
                    .map(|&p| m.pose * p)
                    .collect::<Vec<_>>();
                (m.score, pts)
            })
            .collect();

        let (score, chosen) = if let Some(hint) = prompt.reference_hint_px {
            let containing = candidates
                .iter()
                .find(|(_, pts)| point_in_polygon(hint, pts));
            if let Some((s, pts)) = containing {
                (*s, pts.clone())
            } else if self.strict_hint {
                return Err(PerceptionError::NoValidFeature(format!(
                    "OutlineMatchPriorProvider: no match contains hint [{:.1}, {:.1}]",
                    hint[0], hint[1]
                )));
            } else {
                candidates[0].clone()
            }
        } else {
            candidates[0].clone()
        };

        Ok(PriorProposal {
            provider: self.name().to_owned(),
            model_version: "flatten-shapematcher-360-v1".to_owned(),
            license: "MIT-OR-Apache-2.0".to_owned(),
            wall_ms: t0.elapsed().as_secs_f64() * 1000.0,
            confidence: score.clamp(0.0, 1.0),
            boundary_px: chosen.iter().map(|p| [p.x, p.y]).collect(),
            closed: prompt.target_closed,
        })
    }
}
