//! [`ApiError`]: the JSON error body (`error`, optional `validation_errors`) and its status.

use axum::Json;
use axum::http::StatusCode;
use axum::response::{IntoResponse, Response};
use vg_eval::OverrideError;

/// Typed HTTP API error wrapper.
pub struct ApiError {
    pub(crate) status: StatusCode,
    pub(crate) error: String,
    pub(crate) validation_errors: Option<Vec<String>>,
}

impl ApiError {
    pub(crate) fn bad_request(msg: impl Into<String>) -> Self {
        Self {
            status: StatusCode::BAD_REQUEST,
            error: msg.into(),
            validation_errors: None,
        }
    }

    pub(crate) fn validation(errors: Vec<String>) -> Self {
        Self {
            status: StatusCode::BAD_REQUEST,
            error: errors.join("; "),
            validation_errors: Some(errors),
        }
    }

    pub(crate) fn not_found(msg: impl Into<String>) -> Self {
        Self {
            status: StatusCode::NOT_FOUND,
            error: msg.into(),
            validation_errors: None,
        }
    }

    pub(crate) fn bad_gateway(msg: impl Into<String>) -> Self {
        Self {
            status: StatusCode::BAD_GATEWAY,
            error: msg.into(),
            validation_errors: None,
        }
    }

    pub(crate) fn internal(err: impl std::fmt::Display) -> Self {
        Self {
            status: StatusCode::INTERNAL_SERVER_ERROR,
            error: err.to_string(),
            validation_errors: None,
        }
    }
}

impl IntoResponse for ApiError {
    fn into_response(self) -> Response {
        match self.validation_errors {
            Some(errs) => (
                self.status,
                Json(serde_json::json!({ "error": self.error, "validation_errors": errs })),
            )
                .into_response(),
            None => (
                self.status,
                Json(serde_json::json!({ "error": self.error })),
            )
                .into_response(),
        }
    }
}

impl From<OverrideError> for ApiError {
    fn from(err: OverrideError) -> Self {
        match err {
            OverrideError::Invalid(errors) => Self::validation(errors),
            OverrideError::NotApplicable(msg) => Self::bad_request(msg),
        }
    }
}
