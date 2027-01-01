//! What the perceiver of a contour tells the guide.

use nalgebra::{Isometry3, Point3};
use vg_core::projection::pixel_in_view;
use vg_core::{
    CameraCalibration, LocalEdgeObservation, ObservationEnvelope, OverlaySnapshot2D,
    StereoDiagnostics,
};

/// Something that happened in the perception of a contour and that the observation does not say.
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub enum ContourNotice {
    /// What the status `Ambiguous` of the observation means. The guide adds it to the reason of a
    /// hold or a stop.
    Ambiguity {
        /// The explanation, for the operator.
        why: String,
    },
    /// The two eyes of the stereo pair disagree as after a pitch error between them, so the
    /// calibration must be wrong. The guide stops the arm. Every update says it while it lasts.
    CalibrationFault {
        /// What was measured, for the operator.
        detail: String,
        /// The limit that the disagreement is above (px).
        limit_px: f64,
    },
    /// The edge was lost and found again in the image of the same camera, in a wider search.
    FoundAgain,
    /// The edge was found again where the fixed camera proposed it. [`ContourUpdate::track`] changes.
    Relocalized {
        /// Score of the proposal, from 0 to 1.
        score: f64,
        /// How far the stored contour moved (mm).
        shift_mm: f64,
    },
}

/// The result of one image or image pair, to be handed to [`ContourGuide::push_update`].
///
/// [`ContourGuide::push_update`]: crate::ContourGuide::push_update
#[derive(Clone, Debug)]
#[non_exhaustive]
pub struct ContourUpdate {
    /// The measured edge, with a status and without a payload if it was not measured. Its arrival time
    /// is the time stamp of the image until the guide gets it.
    pub observation: ObservationEnvelope<LocalEdgeObservation>,
    /// Which start of the track the observation belongs to. It changes whenever the perceiver takes up
    /// the edge anew at another place, and every update says it, so the guide learns of it also if the
    /// host left some updates out. The first number of a perceiver is made from the time stamp of its
    /// first image, so two perceivers have the same one only if they began with the same image.
    pub track: u64,
    /// What else happened.
    pub notices: Vec<ContourNotice>,
    /// If the edge was not measured, what the status does not say: where it was expected, for a run
    /// that guides a tool, or why the image could not be used. The guide adds it to the reason of the
    /// hold or the stop that the loss causes.
    pub loss: Option<String>,
    /// The image with the stored contour and the measured points, of the left eye for a pair.
    pub overlay: Option<OverlaySnapshot2D>,
    /// How the two eyes agree, for an image pair.
    pub stereo: Option<StereoDiagnostics>,
}

impl ContourUpdate {
    /// An update with nothing but an observation, for a host with a perception of its own.
    ///
    /// Such a host only has to set the time stamp. It may give any number (`seq`), because the guide
    /// numbers the observations itself. It changes [`Self::track`] when its next edge has nothing to do
    /// with the one before.
    #[must_use]
    pub const fn new(observation: ObservationEnvelope<LocalEdgeObservation>) -> Self {
        Self {
            observation,
            track: 0,
            notices: Vec::new(),
            loss: None,
            overlay: None,
            stereo: None,
        }
    }

    /// Say where the edge was expected in the image: its point nearest to the tip of the tool is `edge`
    /// (world, m). `cameras` are those that look for it, each with its assumed pose in the world. The
    /// guide adds the text to the reason of the hold or the stop that the loss causes.
    #[must_use]
    pub fn expecting(
        mut self,
        edge: &Point3<f64>,
        cameras: &[(&CameraCalibration, Isometry3<f64>)],
    ) -> Self {
        let view = |(camera, world_se3_cam): &(&CameraCalibration, Isometry3<f64>)| {
            let point = world_se3_cam.inverse_transform_point(edge);
            pixel_in_view(&camera.params, camera.resolution, &point, 0.0)
        };
        let views: Result<Vec<_>, _> = cameras.iter().map(view).collect();
        self.loss = match views.as_deref() {
            Ok([[x, y], ..]) => Some(format!(
                "the edge under the tip was expected at ({x:.0}, {y:.0}) px, inside the image, and \
                 not found there"
            )),
            Ok([]) => None,
            Err(why) => Some(format!(
                "the edge under the tip was expected outside the image: {why}"
            )),
        };
        self
    }
}
