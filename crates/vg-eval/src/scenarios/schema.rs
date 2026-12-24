//! JSON Schema of a [`ScenarioConfig`], from which the Studio builds a form.
//!
//! The form shows the first paragraph of a field's comment to the user. So that paragraph says in
//! plain words what the setting does, with its unit; links and reasons go into the next one.

use schemars::generate::SchemaSettings;
use schemars::transform::RecursiveTransform;
use serde_json::{Value, json};

use super::ScenarioConfig;

/// Endings of the names of settings and the unit that each stands for. The first match counts.
const UNITS: [(&str, &str); 22] = [
    ("_w_m2", "W/m²"),
    ("_mm_s2", "mm/s²"),
    ("_deg_s2", "°/s²"),
    ("_mm_s", "mm/s"),
    ("_deg_s", "°/s"),
    ("_rad_s", "rad/s"),
    ("_m_s", "m/s"),
    ("_per_mm", "1/mm"),
    ("_mm2", "mm²"),
    ("_mm", "mm"),
    ("_deg", "°"),
    ("_rad", "rad"),
    ("_px", "px"),
    ("_dn", "DN"),
    ("_nm", "nm"),
    ("_ms", "ms"),
    ("_ppm", "ppm"),
    ("_pct", "%"),
    ("_hz", "Hz"),
    ("_w", "W"),
    ("_s", "s"),
    ("_m", "m"),
];

/// Writes the unit of every number that has one in its name to `x-unit`, which the form shows in
/// the field, and the name without it to `title`.
fn name_units(schema: &mut schemars::Schema) {
    let properties = schema.get_mut("properties").and_then(Value::as_object_mut);
    for (key, setting) in properties.into_iter().flatten() {
        let is = |kind: &Value| kind == "number" || kind == "integer";
        let number = match &setting["type"] {
            Value::Array(kinds) => kinds.iter().any(is),
            kind => is(kind),
        };
        let unit = UNITS
            .iter()
            .find_map(|(end, unit)| Some((key.strip_suffix(end)?, *unit)));
        if let (true, Some((name, unit))) = (number, unit) {
            let words = name.replace('_', " ");
            let title = words[..1].to_uppercase() + &words[1..];
            setting["title"] = title.into();
            setting["x-unit"] = unit.into();
        }
    }
}

/// Writes the `default` of every setting that a configuration leaves out where it is zero, off or
/// empty. The generator omits those, and a form could not show the value in use.
fn state_omitted_defaults(schema: &mut schemars::Schema) {
    let required = schema.get("required").cloned().unwrap_or_default();
    let is_required = |key: &str| {
        let mut names = required.as_array().into_iter().flatten();
        names.any(|name| name == key)
    };
    let properties = schema.get_mut("properties").and_then(Value::as_object_mut);
    for (key, setting) in properties.into_iter().flatten() {
        if is_required(key) || setting.get("default").is_some() {
            continue;
        }
        let zero = match setting["type"].as_str() {
            Some("number") => json!(0.0),
            Some("integer") => json!(0),
            Some("boolean") => json!(false),
            Some("array") => match setting["minItems"].as_u64() {
                None => json!([]),
                Some(n) if setting["items"]["type"] == "number" => {
                    (0..n).map(|_| json!(0.0)).collect()
                }
                Some(_) => continue,
            },
            _ => continue,
        };
        setting["default"] = zero;
    }
}

/// The schema (draft 2020-12). Its limits are those of the number types; what else is allowed is
/// said by [`ScenarioConfig::validate`].
///
/// The settings are in alphabetical order: that of the structs needs `preserve_order` of
/// `serde_json`, which holds for the whole build and so also for the logs whose hash is compared.
/// A form gives its groups an order of its own.
#[must_use]
pub fn scenario_schema() -> Value {
    let settings = SchemaSettings::draft2020_12()
        .with_transform(RecursiveTransform(name_units))
        .with_transform(RecursiveTransform(state_omitted_defaults));
    let schema = settings
        .into_generator()
        .into_root_schema_for::<ScenarioConfig>();
    schema.to_value()
}
