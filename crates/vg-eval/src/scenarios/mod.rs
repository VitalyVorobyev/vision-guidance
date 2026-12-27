//! Built-in scenario catalog and serializable experiment configurations.
//!
//! | Module | Holds |
//! |---|---|
//! | `id` | [`ScenarioId`], slugs and [`ScenarioId::LEGACY_SLUGS`], [`ScenarioFamily`], [`ScenarioCategory`] |
//! | `registry` | [`SCENARIOS`]: one [`ScenarioSpec`] per built-in scenario (slug, family, category, texts, preset) |
//! | `config` | [`ScenarioConfig`] and its sub-configurations |
//! | `task` | [`Task`]: what a run does, with the settings that only this task has |
//! | `read` | [`ReadConfig`]: a configuration as it is read, also from files of older versions |
//! | `presets` | preset constructors, one module per experiment family |
//! | `validate` | [`ScenarioConfig::validate`] |
//! | `overrides` | [`ScenarioOverrides`]: the run-request knobs shared by the server, CLI and wasm |
//! | `schema` | `scenario_schema`: JSON Schema of the configuration, behind the feature `schema` |
//! | `unknown` | [`unknown_fields`]: fields of a configuration that this version does not know |
//! | `title` | [`title_in_one_line`]: the name that a user gives a scenario |
//! | `stop_event` | [`ScenarioConfig::stop_events`]: when a run that loses its view has to stop |
//! | `catalog` | [`list_scenarios`], descriptors, pipeline and [`ScenarioConfig::scheduled_events`] |

mod catalog;
mod config;
mod content;
mod id;
mod older_cell;
mod overrides;
mod presets;
mod read;
mod registry;
#[cfg(feature = "schema")]
mod schema;
mod search_limits;
mod stop_event;
mod task;
mod title;
mod unknown;
mod unread;
mod validate;

#[cfg(test)]
mod tests;

pub use catalog::{
    GuidanceLawInfo, KnownFailure, PipelineStage, PipelineStageKind, RunDescription,
    ScenarioDescriptor, ScenarioEvent, ScenarioEventKind, guidance_law_catalog, list_scenarios,
};
pub use config::{
    AcceptanceGate, BEFORE_EVENT_S, ControllerMode, ExternalPriorMode, LaserRunConfig,
    LaserSensorMode, PlanarContourSpec, ScenarioConfig, SeamKind, SeamSpec, SetPointController,
    SetPointSpec, ShapePreset,
};
pub use content::ContentRef;
pub use id::{ScenarioCategory, ScenarioFamily, ScenarioId};
pub use older_cell::StatedCell;
pub(crate) use overrides::set_controller;
pub use overrides::{OverrideError, ScenarioOverrides};
pub use read::{LoggedConfig, ReadConfig};
pub use registry::{SCENARIOS, ScenarioSpec};
#[cfg(feature = "schema")]
pub use schema::scenario_schema;
pub(crate) use search_limits::check_search;
pub use stop_event::{StopEvent, TravelLimit, UnknownStop};
pub use task::{Task, TaskKind};
pub use title::{can_be_in_a_line, title_in_one_line};
#[cfg(feature = "schema")]
pub use unknown::refuse_unknown_fields;
pub use unknown::{UnknownField, UnknownFields, unknown_fields};
pub(crate) use validate::gate_errors;
pub use validate::{ConfigError, MAX_RUN_STEPS};

/// Format a quantity with at most two decimals, keeping at least one (`1.0`, `0.55`).
pub(crate) fn fmt_num(v: f64) -> String {
    let s = format!("{v:.2}");
    match s.strip_suffix('0') {
        Some(trimmed) => trimmed.to_owned(),
        None => s,
    }
}
