//! Fields of a configuration that this version does not know: a misspelled setting, or one of
//! another version. `serde` ignores them, so without a check the run would be made without them
//! and nobody would notice. A file or a request of a user is refused (`refuse_unknown_fields`); a
//! saved log is still shown, with a note that names them.

use std::collections::HashMap;

use serde::Deserialize;
use serde_json::{Value, json};

use super::ScenarioConfig;

/// Most fields that are named.
const MAX_NAMED_FIELDS: usize = 20;

/// The fields of a configuration that have no meaning in this version.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct UnknownFields {
    /// At most 20.
    pub fields: Vec<UnknownField>,
    /// Whether there are others.
    pub more: bool,
}

/// One field without a meaning.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct UnknownField {
    /// For people: `render.glare_spots[1].radius`.
    pub name: String,
    /// JSON pointer: `/render/glare_spots/1/radius`.
    pub pointer: String,
}

/// The fields of a readable `config` that have no meaning in this version. Empty if the
/// configuration cannot be read at all, which is an error of its own.
///
/// Such a field can be told from the others without a list of names: the configuration can be
/// read whatever its value is. No known field takes both an empty object and `true`.
#[must_use]
pub fn unknown_fields(config: &Value) -> UnknownFields {
    let Ok(read) = ScenarioConfig::deserialize(config) else {
        return UnknownFields::default();
    };
    let read = serde_json::to_value(&read).unwrap_or_default();
    let mut search = Search {
        config: config.clone(),
        tried: HashMap::new(),
        found: Vec::new(),
    };
    search.look_into(&Place::default(), Some(&read));
    let more = search.found.len() > MAX_NAMED_FIELDS;
    search.found.truncate(MAX_NAMED_FIELDS);
    UnknownFields {
        fields: search.found,
        more,
    }
}

/// Longest list whose items can be of different types. It is longer than any tuple in a
/// configuration.
const MAX_TUPLE: usize = 8;

/// Longest text that can be the tag of a variant (`"type": "static"`).
const MAX_TAG: usize = 64;

/// Where a block, a list or a field is.
#[derive(Default)]
struct Place {
    pointer: String,
    name: String,
    /// All that its type depends on: the fields and tags on the way to it. The items of a long
    /// list have it in common, so that each of their fields is tried once and not for each item.
    kind: String,
}

struct Search {
    config: Value,
    /// Whether a field takes any value, by [`Place::kind`].
    tried: HashMap<String, bool>,
    found: Vec<UnknownField>,
}

impl Search {
    /// Look at the fields of the block or the items of the list at `place`. `read` is what this
    /// version writes for it: a field in it is known and needs no trial. The others are unknown,
    /// have a former name, or are left out because they are zero or empty.
    fn look_into(&mut self, place: &Place, read: Option<&Value>) {
        let Place {
            pointer,
            name,
            kind,
        } = place;
        let inner: Vec<(Place, Option<&Value>, bool)> = match self.config.pointer(pointer) {
            Some(Value::Object(fields)) => {
                let texts = fields.iter().filter_map(|(k, v)| Some((k, v.as_str()?)));
                let tags = texts.filter(|(_, text)| text.len() <= MAX_TAG);
                let tags: String = tags.map(|tag| format!("{tag:?}")).collect();
                let dot = if name.is_empty() { "" } else { "." };
                let place = |key: &String| {
                    let escaped = key.replace('~', "~0").replace('/', "~1");
                    Place {
                        pointer: format!("{pointer}/{escaped}"),
                        name: format!("{name}{dot}{key}"),
                        kind: format!("{kind}{tags}/{escaped}"),
                    }
                };
                let keys = fields.keys();
                keys.map(|key| (place(key), read.and_then(|r| r.get(key)), true))
                    .collect()
            }
            Some(Value::Array(items)) => {
                let is_tuple = items.len() <= MAX_TUPLE;
                let place = |i: usize| Place {
                    pointer: format!("{pointer}/{i}"),
                    name: format!("{name}[{i}]"),
                    kind: if is_tuple {
                        format!("{kind}/{i}")
                    } else {
                        format!("{kind}/-")
                    },
                };
                (0..items.len())
                    .filter(|&i| items[i].is_object() || items[i].is_array())
                    .map(|i| (place(i), read.and_then(|r| r.get(i)), false))
                    .collect()
            }
            _ => return,
        };
        for (place, read, is_field) in inner {
            if self.found.len() > MAX_NAMED_FIELDS {
                return;
            }
            if is_field && read.is_none() && self.takes_any_value(&place) {
                let Place { pointer, name, .. } = place;
                self.found.push(UnknownField { name, pointer });
            } else {
                self.look_into(&place, read);
            }
        }
    }

    /// Whether the configuration can be read with an empty object and with `true` at `place`.
    fn takes_any_value(&mut self, place: &Place) -> bool {
        if let Some(&any) = self.tried.get(&place.kind) {
            return any;
        }
        let Some(field) = self.config.pointer_mut(&place.pointer) else {
            return false;
        };
        let value = std::mem::take(field);
        let any = [json!({}), json!(true)].into_iter().all(|other| {
            if let Some(field) = self.config.pointer_mut(&place.pointer) {
                *field = other;
            }
            ScenarioConfig::deserialize(&self.config).is_ok()
        });
        if let Some(field) = self.config.pointer_mut(&place.pointer) {
            *field = value;
        }
        self.tried.insert(place.kind.clone(), any);
        any
    }
}

#[cfg(feature = "schema")]
mod refuse {
    use std::collections::BTreeSet;

    use serde_json::Value;

    use super::{MAX_NAMED_FIELDS, UnknownField, unknown_fields};
    use crate::scenarios::{ConfigError, scenario_schema};

    /// Refuse a configuration that a user wrote or sent if it has fields that this version does
    /// not know. Each error names one of them and, if there is one with a similar name in the same
    /// block, the known field that may be meant.
    ///
    /// # Errors
    /// Returns one error for each field, and one more if there are others than those named.
    pub fn refuse_unknown_fields(config: &Value) -> Result<(), Vec<ConfigError>> {
        let unknown = unknown_fields(config);
        if unknown.fields.is_empty() {
            return Ok(());
        }
        let schema = scenario_schema();
        let refusal = |field: &UnknownField| {
            let meant = similar_setting(&schema, config, &field.pointer);
            let meant = meant.map_or_else(String::new, |m| format!(" (did you mean {m}?)"));
            let path = field.pointer[1..].replace('/', ".");
            let path = path.replace("~1", "/").replace("~0", "~");
            let UnknownField { name, .. } = field;
            let text = format!("{name} is not a setting that this version knows{meant}");
            ConfigError::new(path, text)
        };
        let mut errors: Vec<_> = unknown.fields.iter().map(refusal).collect();
        if unknown.more {
            errors.push(ConfigError::of_no_setting(format!(
                "there are more such fields: only the first {MAX_NAMED_FIELDS} are named"
            )));
        }
        Err(errors)
    }

    /// The setting with the most similar name that the block of the unknown field at `pointer`
    /// can have. It may have it already: an exported file states nearly every setting.
    fn similar_setting(schema: &Value, config: &Value, pointer: &str) -> Option<String> {
        let mut keys: Vec<String> = pointer
            .split('/')
            .skip(1)
            .map(|key| key.replace("~1", "/").replace("~0", "~"))
            .collect();
        let name = keys.pop()?;
        let mut block = config;
        let mut shapes = shapes_of(schema, schema, block);
        for key in &keys {
            let i = if block.is_array() {
                key.parse().ok()
            } else {
                None
            };
            let inner: Vec<&Value> = shapes
                .iter()
                .map(|shape| match i {
                    Some(i) => shape["prefixItems"]
                        .get::<usize>(i)
                        .unwrap_or(&shape["items"]),
                    None => &shape["properties"][key],
                })
                .collect();
            block = match i {
                Some(i) => block.get::<usize>(i)?,
                None => block.get(key)?,
            };
            let inner = inner.into_iter();
            shapes = inner.flat_map(|s| shapes_of(schema, s, block)).collect();
        }
        let known: BTreeSet<&String> = shapes
            .iter()
            .filter_map(|shape| shape["properties"].as_object())
            .flat_map(serde_json::Map::keys)
            .collect();
        let known = known.into_iter();
        let near = known.filter_map(|key| Some((distance(&name, key)?, key)));
        near.min().map(|(_, key)| key.clone())
    }

    /// How many letters differ, if the names are similar: at most a third of them, or `written` is
    /// the beginning of `known`, as when the unit is missing.
    fn distance(written: &str, known: &str) -> Option<usize> {
        let longest = written.len().max(known.len());
        let begins = written.len() >= 3 && known.starts_with(written);
        // Also keeps a name of a megabyte from being compared.
        if !begins && 3 * written.len().abs_diff(known.len()) > longest {
            return None;
        }
        let distance = strsim::osa_distance(written, known);
        (begins || 3 * distance <= longest).then_some(distance)
    }

    /// `schema` and the definitions and variants behind it that `value` can be, without those of
    /// another tag (`"type": "static"`).
    fn shapes_of<'a>(root: &'a Value, schema: &'a Value, value: &Value) -> Vec<&'a Value> {
        let fields = schema["properties"].as_object();
        let other_tag = fields.into_iter().flatten().any(|(key, field)| {
            let tag = field.get("const");
            tag.is_some_and(|tag| value.get(key) != Some(tag))
        });
        if other_tag {
            return Vec::new();
        }
        let definition = schema["$ref"].as_str();
        let definition = definition.and_then(|at| root.pointer(at.strip_prefix('#')?));
        let variants = ["anyOf", "oneOf", "allOf"].map(|choice| schema[choice].as_array());
        let variants = variants.into_iter().flatten().flatten();
        let behind = definition.into_iter().chain(variants);
        let mut shapes = vec![schema];
        shapes.extend(behind.flat_map(|s| shapes_of(root, s, value)));
        shapes
    }
}

#[cfg(feature = "schema")]
pub use refuse::refuse_unknown_fields;
