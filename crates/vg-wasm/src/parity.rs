//! Fixed cases of the native-vs-WebAssembly parity check (`book/check-demo-parity.sh`).
//!
//! The same list is evaluated natively (`cargo run -p vg-wasm --example parity_native`) and
//! in WebAssembly (`parityCases()` plus the public API, from Node), and the two JSON
//! documents are compared number by number.

use serde::{Deserialize, Serialize};
use vg_control::GuidanceLawKind;

use crate::api::{DlsSweepOptions, PoseReachOptions};

/// One parity case: a name and the options of an API call.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum ParityCase {
    /// `pose_reach_run`.
    PoseReach {
        /// Case name.
        name: String,
        /// Options.
        options: PoseReachOptions,
    },
    /// `dls_sweep`.
    Dls {
        /// Case name.
        name: String,
        /// Options.
        options: DlsSweepOptions,
    },
}

/// The fixed scenario/seed list.
#[must_use]
pub fn parity_cases() -> Vec<ParityCase> {
    let mut cases = Vec::new();
    for law in GuidanceLawKind::ALL {
        // The preset itself, per law.
        cases.push(ParityCase::PoseReach {
            name: format!("reference/{}", law.slug()),
            options: PoseReachOptions {
                law,
                ..PoseReachOptions::default()
            },
        });
        // Hand-eye error, delay and the filter (where it applies).
        cases.push(ParityCase::PoseReach {
            name: format!("handeye_delay_filter/{}", law.slug()),
            options: PoseReachOptions {
                law,
                seed: 1003,
                use_filter: true,
                handeye_error_mm: [2.0, -1.5, 3.0],
                handeye_yaw_deg: 1.0,
                delay_ms: 60.0,
                ..PoseReachOptions::default()
            },
        });
        // Wide start box: large rotations, camera retreat, singularity guard, safe stops.
        cases.push(ParityCase::PoseReach {
            name: format!("wide_start/{}", law.slug()),
            options: PoseReachOptions {
                law,
                seed: 1109,
                use_filter: law.supports_estimator(),
                start_xy_mm: 60.0,
                start_z_mm: [-40.0, 120.0],
                start_yaw_deg: 170.0,
                start_tilt_deg: 12.0,
                duration_s: 8.0,
                ..PoseReachOptions::default()
            },
        });
    }
    cases.push(ParityCase::Dls {
        name: "dls/default".to_owned(),
        options: DlsSweepOptions::default(),
    });
    let wrist = {
        let d = DlsSweepOptions::default();
        let mut q_end = d.q_start;
        q_end[4] = 0.0;
        DlsSweepOptions {
            q_end,
            twist: [0.03, 0.0, 0.0, 0.0, 0.3, 0.0],
            lambda_max: 0.02,
            samples: 120,
            ..d
        }
    };
    cases.push(ParityCase::Dls {
        name: "dls/wrist".to_owned(),
        options: wrist,
    });
    cases
}

/// A case together with its result.
#[derive(Clone, Debug, Serialize)]
pub struct ParityResult<T> {
    /// Case name.
    pub name: String,
    /// API result.
    pub result: T,
}
