//! What was found in an image of a part, for display.

use vg_core::{OverlayPoint2D, OverlayPolyline2D, OverlaySnapshot2D};
use vg_perception::ObjectTrackOutcome;

/// Most lines of the fitted model in one overlay.
const MAX_SEGMENTS: usize = 400;
/// Most edge points in one overlay.
const MAX_POINTS: usize = 200;

/// The fitted edges of the model, and the edge points that fit and that do not.
pub(super) fn fit(found: &ObjectTrackOutcome, [width, height]: [u32; 2]) -> OverlaySnapshot2D {
    let seen = &found.overlay;
    let segments = seen.model_segments.iter().take(MAX_SEGMENTS);
    let some_of = |points: &[[f32; 2]], valid: bool| -> Vec<OverlayPoint2D> {
        let stride = points.len().div_ceil(MAX_POINTS / 2).max(1);
        let chosen = points.iter().step_by(stride);
        chosen
            .map(|&[u, v]| OverlayPoint2D { u, v, valid })
            .collect()
    };
    let mut points = some_of(&seen.inliers, true);
    points.extend(some_of(&seen.outliers, false));
    OverlaySnapshot2D {
        width,
        height,
        polylines: segments
            .map(|segment| line("model_fit", segment.to_vec(), false))
            .collect(),
        points,
    }
}

pub(super) fn line(label: &str, points: Vec<[f32; 2]>, closed: bool) -> OverlayPolyline2D {
    OverlayPolyline2D {
        label: label.to_owned(),
        points,
        closed,
    }
}
