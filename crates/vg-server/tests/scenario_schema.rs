//! The JSON Schema of the scenario configuration, as the page gets it, against the presets.

use axum::body::Body;
use axum::http::{Request, StatusCode};
use http_body_util::BodyExt;
use serde_json::{Map, Value};
use tower::ServiceExt;
use vg_eval::{SCENARIOS, ScenarioConfig};
use vg_server::{AppState, build_router};

async fn schema() -> Value {
    let app = build_router(AppState::new(), None);
    let request = Request::get("/api/scenario-schema");
    let answer = app.oneshot(request.body(Body::empty()).unwrap()).await;
    let answer = answer.unwrap();
    assert_eq!(answer.status(), StatusCode::OK);
    let bytes = answer.into_body().collect().await.unwrap().to_bytes();
    serde_json::from_slice(&bytes).unwrap()
}

/// The definition that `schema` refers to, if it does.
fn referred<'a>(root: &'a Value, schema: &Value) -> Option<&'a Value> {
    let pointer = schema["$ref"].as_str()?.strip_prefix('#').unwrap();
    Some(root.pointer(pointer).unwrap())
}

/// Properties and required keys of an object schema, with those of the definition it refers to.
fn object<'a>(root: &'a Value, schema: &'a Value) -> (Map<String, Value>, Vec<&'a str>) {
    let (mut properties, mut required) =
        referred(root, schema).map_or_else(Default::default, |s| object(root, s));
    if let Some(own) = schema["properties"].as_object() {
        properties.extend(own.clone());
    }
    let own = schema["required"].as_array().into_iter().flatten();
    required.extend(own.filter_map(Value::as_str));
    (properties, required)
}

/// What of `value` does not fit `schema`. A key that the schema does not name does not fit.
fn misfits(root: &Value, schema: &Value, value: &Value, at: &str) -> Vec<String> {
    for choice in ["oneOf", "anyOf"] {
        if let Some(variants) = schema[choice].as_array() {
            let tried = variants.iter().map(|v| misfits(root, v, value, at));
            let best = tried.min_by_key(Vec::len);
            return best.unwrap_or_else(|| vec![format!("{at}: no variant")]);
        }
    }
    if let Some(constant) = schema.get("const") {
        let same = constant == value;
        return if same {
            vec![]
        } else {
            vec![format!("{at}: not {constant}")]
        };
    }
    if let Some(options) = schema["enum"].as_array() {
        let known = options.contains(value);
        return if known {
            vec![]
        } else {
            vec![format!("{at}: {value} is no option")]
        };
    }
    let (properties, required) = object(root, schema);
    if properties.is_empty()
        && let Some(definition) = referred(root, schema)
    {
        return misfits(root, definition, value, at);
    }
    let types: Vec<&str> = match &schema["type"] {
        Value::Array(types) => types.iter().filter_map(Value::as_str).collect(),
        Value::String(name) => vec![name],
        _ if !properties.is_empty() => vec!["object"],
        _ => return vec![format!("{at}: the schema has no type")],
    };
    let fits = |name: &&str| match *name {
        "null" => value.is_null(),
        "boolean" => value.is_boolean(),
        "string" => value.is_string(),
        "integer" => value.is_u64() || value.is_i64(),
        "number" => value.is_number(),
        "array" => value.is_array(),
        "object" => value.is_object(),
        other => panic!("{at}: unknown type {other}"),
    };
    if !types.iter().any(fits) {
        return vec![format!("{at}: {value} is not {types:?}")];
    }
    match value {
        Value::Object(fields) => {
            let missing = required.iter().filter(|k| !fields.contains_key(**k));
            let mut wrong: Vec<_> = missing.map(|k| format!("{at}.{k}: missing")).collect();
            for (key, field) in fields {
                let at = format!("{at}.{key}");
                match properties.get(key) {
                    Some(schema) => wrong.extend(misfits(root, schema, field, &at)),
                    None => wrong.push(format!("{at}: not in the schema")),
                }
            }
            wrong
        }
        Value::Array(items) => {
            let one = |i: usize| schema["prefixItems"].get(i).unwrap_or(&schema["items"]);
            let items = items.iter().enumerate();
            items
                .flat_map(|(i, item)| misfits(root, one(i), item, &format!("{at}.{i}")))
                .collect()
        }
        _ => vec![],
    }
}

#[tokio::test]
async fn every_preset_fits_the_schema_and_has_no_key_outside_it() {
    let root = schema().await;
    for spec in SCENARIOS {
        let preset = serde_json::to_value(ScenarioConfig::preset(spec.id)).unwrap();
        let wrong = misfits(&root, &root, &preset, "");
        assert!(wrong.is_empty(), "{}: {wrong:#?}", spec.slug);
        for (key, wrong_value) in [("dt_s", Value::from("0.01")), ("no_such_key", 1.into())] {
            let mut changed = preset.clone();
            changed[key] = wrong_value;
            assert_eq!(misfits(&root, &root, &changed, "").len(), 1, "{key}");
        }
    }
}

/// Whether `word` is a name for insiders, such as `ADR` or a letter with a number.
fn is_internal(word: &str) -> bool {
    let word = word.trim_matches(|c: char| !c.is_alphanumeric());
    let (letters, digits) =
        word.split_at(word.len() - word.trim_start_matches(char::is_alphabetic).len());
    let number = !digits.is_empty() && digits.chars().all(|c| c.is_ascii_digit());
    word == "ADR" || (number && letters.len() == 1 && letters.chars().all(char::is_uppercase))
}

/// Calls `visit` with every option and every setting of a schema: its path and its schema.
fn each_setting(schema: &Value, at: &str, visit: &mut impl FnMut(&str, &Value)) {
    for (key, setting) in schema["properties"].as_object().into_iter().flatten() {
        let at = format!("{at}.{key}");
        if setting.get("const").is_none() {
            visit(&at, setting);
        }
        each_setting(setting, &at, visit);
    }
    for (i, option) in schema["oneOf"].as_array().into_iter().flatten().enumerate() {
        let at = format!("{at}[{i}]");
        visit(&at, option);
        each_setting(option, &at, visit);
    }
    for (name, definition) in schema["$defs"].as_object().into_iter().flatten() {
        // The identifier of the scenario is not a setting: its options carry titles of their own.
        if name != "ScenarioId" {
            each_setting(definition, name, visit);
        }
    }
}

#[tokio::test]
async fn every_setting_says_what_it_does_in_words_of_the_user() {
    let root = schema().await;
    let (mut wrong, mut settings) = (Vec::new(), 0);
    each_setting(&root, "", &mut |at, setting| {
        settings += 1;
        let text = setting["description"].as_str().unwrap_or_default();
        // The form shows the first paragraph.
        let shown = text.split("\n\n").next().unwrap_or_default();
        if shown.trim().is_empty() {
            wrong.push(format!("{at}: no comment"));
        }
        let internal = |w: &&str| is_internal(w) || w.contains("::") || w.starts_with("[`");
        wrong.extend(
            shown
                .split_whitespace()
                .filter(internal)
                .map(|w| format!("{at}: {w}")),
        );
    });
    assert!(settings > 400, "{settings}");
    assert!(wrong.is_empty(), "{wrong:#?}");
}

#[tokio::test]
async fn a_number_with_a_unit_in_its_name_states_it() {
    let root = schema().await;
    let setting = |pointer: &str| {
        let setting = root.pointer(pointer).unwrap();
        ["title", "x-unit"].map(|key| setting[key].as_str())
    };
    for (pointer, expected) in [
        (
            "/properties/contour_offset_mm",
            [Some("Contour offset"), Some("mm")],
        ),
        // It can be absent.
        (
            "/$defs/ContourControlConfig/properties/desired_standoff_m",
            [Some("Desired standoff"), Some("m")],
        ),
        (
            "/$defs/ContourControlConfig/properties/nominal_speed_m_s",
            [Some("Nominal speed"), Some("m/s")],
        ),
        (
            "/$defs/TimingPerturbations/properties/camera_fps",
            [None; 2],
        ),
        ("/$defs/DlsConfig/properties/lambda_min", [None; 2]),
        // Not one number: its entries have different units.
        ("/properties/initial_offset_mm_deg", [None; 2]),
    ] {
        assert_eq!(setting(pointer), expected, "{pointer}");
    }
}
