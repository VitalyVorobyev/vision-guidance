//! [`ApiError`]: the JSON error body (`error`, optional `validation_errors`) and its status, and
//! [`ApiJson`], the body extractor that answers a malformed request with it.

use std::collections::HashMap;

use axum::Json;
use axum::body::{Body, Bytes};
use axum::extract::rejection::JsonRejection;
use axum::extract::{FromRequest, Request};
use axum::http::StatusCode;
use axum::response::{IntoResponse, Response};
use serde::de::{DeserializeOwned, IgnoredAny};
use vg_eval::{ConfigError, OverrideError, refuse_unknown_fields};
use vg_sim::SimError;

use crate::cells::problems;
use crate::wire::ConfigPayloadRequest;

/// Typed HTTP API error wrapper.
pub struct ApiError {
    pub(crate) status: StatusCode,
    pub(crate) error: String,
    /// One per problem, with the setting at fault.
    pub(crate) validation_errors: Option<Vec<ConfigError>>,
}

impl ApiError {
    pub(crate) fn bad_request(msg: impl Into<String>) -> Self {
        Self {
            status: StatusCode::BAD_REQUEST,
            error: msg.into(),
            validation_errors: None,
        }
    }

    pub(crate) fn validation(errors: Vec<ConfigError>) -> Self {
        Self {
            status: StatusCode::BAD_REQUEST,
            error: ConfigError::join(&errors),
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

    /// The request is well-formed, but its cell or its configuration cannot be run.
    pub(crate) fn unprocessable(msg: impl Into<String>) -> Self {
        Self {
            status: StatusCode::UNPROCESSABLE_ENTITY,
            error: msg.into(),
            validation_errors: None,
        }
    }

    /// An error of the simulator: 422 with every problem when the cell or the configuration is
    /// at fault, 500 otherwise.
    pub(crate) fn from_sim(err: &SimError) -> Self {
        match err {
            SimError::Cell { file, .. } => {
                Self::problems_of(&format!("the cell file {file} cannot be used"), err)
            }
            SimError::UnsupportedCell(_) => {
                Self::problems_of("the simulator cannot run this cell", err)
            }
            SimError::InvalidConfig(_) | SimError::Unsupported(_) => {
                Self::unprocessable(err.to_string())
            }
            _ => Self::internal(err),
        }
    }

    fn problems_of(what: &str, err: &SimError) -> Self {
        let problems = problems(err);
        Self {
            error: format!("{what}: {}", problems.join("; ")),
            validation_errors: Some(
                problems
                    .into_iter()
                    .map(ConfigError::of_no_setting)
                    .collect(),
            ),
            ..Self::unprocessable("")
        }
    }

    /// The error of a run; the status as [`Self::from_sim`].
    pub(crate) fn from_run(err: &anyhow::Error) -> Self {
        err.downcast_ref::<SimError>()
            .map_or_else(|| Self::internal(format!("{err:#}")), Self::from_sim)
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

impl From<vg_core::MissingRole> for ApiError {
    fn from(missing: vg_core::MissingRole) -> Self {
        Self::bad_request(missing.to_string())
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

/// A JSON request body. Unlike [`Json`], a body that cannot be read is refused with an
/// [`ApiError`], so every error of the API has the same shape. So is one whose `config` has settings
/// that this version does not know, or cannot be checked for them: the types ignore them, and a
/// handler could not tell.
pub(crate) struct ApiJson<T>(pub(crate) T);

impl<T, S> FromRequest<S> for ApiJson<T>
where
    T: DeserializeOwned,
    S: Send + Sync,
{
    type Rejection = ApiError;

    async fn from_request(req: Request, state: &S) -> Result<Self, Self::Rejection> {
        let (parts, body) = req.into_parts();
        let body = Request::from_parts(parts.clone(), body);
        let body = Bytes::from_request(body, state).await;
        let body = body.map_err(JsonRejection::from)?;
        let again = Request::from_parts(parts, Body::from(body.clone()));
        let Json(value) = Json::<T>::from_request(again, state).await?;
        check_config_in(&body)?;
        Ok(Self(value))
    }
}

/// Check the configuration in a request, if it has one. The request must then be readable as a
/// [`ConfigPayloadRequest`]: `/api/live` takes other requests too, and would drop the configuration.
fn check_config_in(body: &[u8]) -> Result<(), ApiError> {
    if body.trim_ascii_start().starts_with(b"[") {
        // The fields of a type can also be read from a list of their values.
        return Err(ApiError::unprocessable(
            "the request must be an object with named fields, not a list",
        ));
    }
    // A map takes a key given twice, which the types below refuse.
    let fields = serde_json::from_slice::<HashMap<String, IgnoredAny>>(body);
    if fields.is_ok_and(|fields| !fields.contains_key("config")) {
        return Ok(());
    }
    let Json(_) = Json::<ConfigPayloadRequest>::from_bytes(body)?;
    let Json(sent) = Json::<ConfigPayloadRequest<serde_json::Value>>::from_bytes(body)?;
    if sent.ignore_unknown_fields {
        return Ok(());
    }
    refuse_unknown_fields(&sent.config).map_err(ApiError::validation)
}

/// `config.dt_s: invalid type: string "a", expected f64 at line 1 column 90`, after axum's own
/// words: the field path is useful, the position in the compacted body is not.
fn unusable_field(text: &str) -> &str {
    let detail = text.split_once(": ").map_or(text, |(_, d)| d);
    detail.rsplit_once(" at line ").map_or(detail, |(d, _)| d)
}

/// Read `value`; the error names the field, as for a request.
pub(crate) fn read_json<T: DeserializeOwned>(value: &serde_json::Value) -> Result<T, String> {
    Json::<T>::from_bytes(value.to_string().as_bytes())
        .map(|Json(read)| read)
        .map_err(|e| unusable_field(&e.body_text()).to_owned())
}

impl From<JsonRejection> for ApiError {
    fn from(rejection: JsonRejection) -> Self {
        let status = rejection.status();
        let text = rejection.body_text();
        let error = match &rejection {
            JsonRejection::JsonDataError(_) => {
                let field = unusable_field(&text);
                // A refusal of the configuration as a whole can name the settings itself, with
                // their paths.
                let names_settings = |why: &&str| {
                    why.split([',', ' '])
                        .next()
                        .is_some_and(|w| w.contains('.'))
                };
                let own_words = field.strip_prefix("config: ").filter(names_settings);
                own_words.map_or_else(
                    || format!("the request has a missing or unusable field: {field}"),
                    str::to_owned,
                )
            }
            _ => text,
        };
        Self {
            status,
            error,
            validation_errors: None,
        }
    }
}
