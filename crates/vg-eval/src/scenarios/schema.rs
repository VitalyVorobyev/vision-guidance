//! JSON Schema of a [`ScenarioConfig`], from which the Studio builds a form.
//!
//! The form shows the first paragraph of a field's comment to the user. So that paragraph says in
//! plain words what the setting does, with its unit; links and reasons go into the next one.

use schemars::generate::SchemaSettings;
use schemars::transform::RecursiveTransform;
use serde_json::Value;

use super::ScenarioConfig;

/// The schema (draft 2020-12), without the ranges of the numbers.
///
/// The number field of `@vitavision/forms` drops a value outside a range of the schema when the
/// user leaves the field, and its message with it. Without a range the value stays, and the
/// message of [`ScenarioConfig::validate`] says what is allowed.
///
/// The settings are in alphabetical order: that of the structs needs `preserve_order` of
/// `serde_json`, which holds for the whole build and so also for the logs whose hash is compared.
/// A form gives its groups an order of its own.
#[must_use]
pub fn scenario_schema() -> Value {
    let no_ranges = RecursiveTransform(|schema: &mut schemars::Schema| {
        // `format` too: `uint32` alone already means "at least 0" there.
        for key in ["minimum", "maximum", "format"] {
            schema.remove(key);
        }
    });
    let settings = SchemaSettings::draft2020_12().with_transform(no_ranges);
    let schema = settings
        .into_generator()
        .into_root_schema_for::<ScenarioConfig>();
    schema.to_value()
}
