//! Fields of a configuration that this version does not know: a misspelled setting, or one of
//! another version. `serde` ignores them, so without a check the run would be made without them
//! and nobody would notice. A file or a request of a user is refused (`refuse_unknown_fields`); a
//! saved log is still shown, with a note that names them.

use std::collections::HashMap;

use serde::Deserialize;
use serde_json::{Map, Value, json};

use super::read::Written;

/// Most fields that are named.
const MAX_NAMED_FIELDS: usize = 20;

/// Most names that are tried. A configuration with every setting and every former name in it needs
/// fewer: a name is tried once for each kind of block.
const MAX_TRIALS: usize = 500;

/// The fields that hold the variant of a block (`"type": "static"`).
const TAGS: [&str; 4] = ["kind", "mode", "source", "type"];

/// Longest list that is kept while names are tried. A longer one can have any length, so it is not
/// a tuple, and all its items have one type.
const MAX_TUPLE: usize = 8;

/// Settings that a run of today has in its block `task`, and an older form beside the block of its
/// task. In that block no version knew them, and the ones beside it are taken.
const BESIDE: [(&str, &[&str]); 2] = [
    (
        "pose_reach",
        &[
            "fidelity",
            "pbvs",
            "ibvs",
            "part_elevation_mm",
            "part_tilt_deg",
        ],
    ),
    ("object_follow", &["initial_object_pose"]),
];

/// Whether an older form has the setting `key` beside its block `block`, and not in it.
fn is_beside(block: &str, key: &str) -> bool {
    BESIDE
        .iter()
        .any(|(of, keys)| *of == block && keys.contains(&key))
}

/// The fields of a configuration that have no meaning in this version.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct UnknownFields {
    /// At most 20.
    pub fields: Vec<UnknownField>,
    /// Whether there are others.
    pub more: bool,
    /// Why a part of the configuration could not be checked, so that there may be others.
    pub unchecked: Option<String>,
}

/// One field without a meaning.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct UnknownField {
    /// For people: `render.glare_spots[1].radius`.
    pub name: String,
    /// JSON pointer: `/render/glare_spots/1/radius`.
    pub pointer: String,
}

/// The fields of `config` that have no meaning in this version.
///
/// What this version writes for the configuration has all known fields, except those that it leaves
/// out where they are zero or empty, and former names. The other names are tried without a list of
/// them: a field is unknown if a configuration can be read with it whatever its value is. No known
/// field takes both an empty object and `true`.
#[must_use]
pub fn unknown_fields(config: &Value) -> UnknownFields {
    let search = Search::run(config, MAX_TRIALS);
    let more = search.found.len() > MAX_NAMED_FIELDS;
    let mut fields = search.found;
    fields.truncate(MAX_NAMED_FIELDS);
    UnknownFields {
        fields,
        more,
        unchecked: search.unchecked,
    }
}

/// Where a block, a list or a field is.
#[derive(Default)]
struct Place {
    /// JSON pointer in the configuration.
    pointer: String,
    name: String,
    /// JSON pointer in [`Search::known`].
    at: String,
    /// All that its type depends on: the fields and tags on the way to it. The items of a long
    /// list have it in common.
    kind: String,
}

impl Place {
    /// The field `key` of this block, which the current version calls `now`.
    fn field(&self, key: &str, now: &str, tags: &str) -> Self {
        let escaped = |key: &str| key.replace('~', "~0").replace('/', "~1");
        let dot = if self.name.is_empty() { "" } else { "." };
        Self {
            pointer: format!("{}/{}", self.pointer, escaped(key)),
            name: format!("{}{dot}{key}", self.name),
            at: format!("{}/{}", self.at, escaped(now)),
            kind: format!("{}{tags}/{}", self.kind, escaped(now)),
        }
    }

    /// Item `i` of this list.
    fn item(&self, i: usize, is_long: bool) -> Self {
        let (at, kind) = if is_long {
            (0, "-".to_owned())
        } else {
            (i, i.to_string())
        };
        Self {
            pointer: format!("{}/{i}", self.pointer),
            name: format!("{}[{i}]", self.name),
            at: format!("{}/{at}", self.at),
            kind: format!("{}/{kind}", self.kind),
        }
    }
}

/// What a trial says about a name.
#[derive(Clone, PartialEq, Eq)]
enum Verdict {
    Unknown,
    Known,
    /// The former name of this field, a block or a list of blocks.
    FormerNameOf(String),
}

struct Search {
    /// A small configuration of known fields only, in which names are tried: what this version
    /// writes, with an empty list in place of each long one, or with the one item that is looked at.
    known: Value,
    /// By [`Place::kind`].
    verdicts: HashMap<String, Verdict>,
    trials: usize,
    max_trials: usize,
    found: Vec<UnknownField>,
    unchecked: Option<String>,
}

impl Search {
    fn run(config: &Value, max_trials: usize) -> Self {
        let mut search = Self {
            known: Value::Null,
            verdicts: HashMap::new(),
            trials: 0,
            max_trials,
            found: Vec::new(),
            unchecked: None,
        };
        // As it is written: an older file is searched before the blocks that its run never read are
        // left out, so that a wrong name in them is found, too.
        let read = Written::deserialize(config);
        match read.and_then(serde_json::to_value) {
            Ok(read) => {
                search.known = shortened(&read);
                search.look_into(config, &read, &Place::default());
            }
            Err(e) => search.stop(format!("the configuration cannot be read: {e}")),
        }
        search
    }

    /// End the search: `why` says what cannot be checked.
    fn stop(&mut self, why: impl Into<String>) {
        self.unchecked = Some(why.into());
    }

    fn is_over(&self) -> bool {
        self.found.len() > MAX_NAMED_FIELDS || self.unchecked.is_some()
    }

    /// Look at the names in the block or the list `given`. `read` is what this version writes for it.
    fn look_into(&mut self, given: &Value, read: &Value, place: &Place) {
        match (given, read) {
            (Value::Object(given), Value::Object(read)) => self.look_into_block(given, read, place),
            (Value::Array(given), Value::Array(read)) if given.len() == read.len() => {
                let is_long = given.len() > MAX_TUPLE;
                for (i, (given, read)) in given.iter().zip(read).enumerate() {
                    if self.is_over() {
                        return;
                    }
                    if !has_names(given) {
                        continue;
                    }
                    if is_long {
                        self.put(&place.at, json!([shortened(read)]));
                    }
                    self.look_into(given, read, &place.item(i, is_long));
                }
                if is_long {
                    self.put(&place.at, json!([]));
                }
            }
            // Some types can also be read from a list of their values, or from a block in place
            // of a word.
            _ if has_names(given) => {
                let name = match place.name.as_str() {
                    "" => "the configuration",
                    name => name,
                };
                let why = format!(
                    "{name} is written in another way than this version writes it, so the names in it \
                     cannot be checked: write it as in the file of `vg-cli export-config`"
                );
                self.stop(why);
            }
            _ => {}
        }
    }

    fn look_into_block(
        &mut self,
        given: &Map<String, Value>,
        read: &Map<String, Value>,
        place: &Place,
    ) {
        let tags = TAGS.iter().filter_map(|tag| read.get(*tag)?.as_str());
        let tags: String = tags.map(|tag| format!(":{tag}")).collect();
        for (key, value) in given {
            if self.is_over() {
                return;
            }
            if is_beside(&place.name, key) {
                let Place { pointer, name, .. } = place.field(key, key, &tags);
                self.found.push(UnknownField { name, pointer });
                continue;
            }
            if let Some(read) = read.get(key) {
                if has_names(value) {
                    self.look_into(value, read, &place.field(key, key, &tags));
                }
                continue;
            }
            match self.verdict(key, given, read, &place.field(key, key, &tags), &place.at) {
                None => return,
                Some(Verdict::Unknown) => {
                    let Place { pointer, name, .. } = place.field(key, key, &tags);
                    self.found.push(UnknownField { name, pointer });
                }
                Some(Verdict::FormerNameOf(now)) if has_names(value) => {
                    self.look_into(value, &read[&now], &place.field(key, &now, &tags));
                }
                Some(Verdict::Known) if has_names(value) => {
                    let Place { name, .. } = place.field(key, key, &tags);
                    self.stop(format!("{name} cannot be checked for unknown settings"));
                }
                Some(Verdict::Known | Verdict::FormerNameOf(_)) => {}
            }
        }
    }

    /// What `key` is, a field of the block at `block` that is not in `read`. `None` if that cannot
    /// be found out.
    fn verdict(
        &mut self,
        key: &str,
        given: &Map<String, Value>,
        read: &Map<String, Value>,
        place: &Place,
        block: &str,
    ) -> Option<Verdict> {
        if let Some(verdict) = self.verdicts.get(&place.kind) {
            return Some(verdict.clone());
        }
        if self.trials == self.max_trials {
            self.stop("the configuration has too many different fields to check them all");
            return None;
        }
        self.trials += 1;
        // Otherwise every name would seem to be known.
        if Written::deserialize(&self.known).is_err() {
            self.stop(
                "the settings cannot be checked, because a number is too large for its setting",
            );
            return None;
        }
        let takes_any = [json!({}), json!(true)];
        let takes_any = takes_any
            .into_iter()
            .all(|v| self.reads_with(block, key, v, None));
        let verdict = if takes_any {
            Verdict::Unknown
        } else if !given.get(key).is_some_and(has_names) {
            Verdict::Known
        } else {
            // Both names of a field in one block are an error.
            let now = read.iter().find(|(now, value)| {
                !given.contains_key(*now)
                    && self.reads_with(block, key, shortened(value), Some(now))
            });
            now.map_or(Verdict::Known, |(now, _)| {
                Verdict::FormerNameOf(now.clone())
            })
        };
        self.verdicts.insert(place.kind.clone(), verdict.clone());
        Some(verdict)
    }

    /// Whether [`Self::known`] can be read with this field in the block at `block`, and without
    /// the field `instead_of`.
    fn reads_with(
        &mut self,
        block: &str,
        key: &str,
        value: Value,
        instead_of: Option<&str>,
    ) -> bool {
        let edit = |known: &mut Value, put: Option<(&str, Value)>, take: Option<&str>| {
            let fields = known.pointer_mut(block)?.as_object_mut()?;
            if let Some((key, value)) = put {
                fields.insert(key.to_owned(), value);
            }
            take.and_then(|key| fields.remove(key))
        };
        let taken = edit(&mut self.known, Some((key, value)), instead_of);
        let reads = Written::deserialize(&self.known).is_ok();
        edit(&mut self.known, instead_of.zip(taken), Some(key));
        reads
    }

    fn put(&mut self, at: &str, value: Value) {
        if let Some(place) = self.known.pointer_mut(at) {
            *place = value;
        }
    }
}

/// Whether there is a field anywhere in `value`.
fn has_names(value: &Value) -> bool {
    match value {
        Value::Object(fields) => !fields.is_empty(),
        Value::Array(items) => items.iter().any(has_names),
        _ => false,
    }
}

/// `value` with an empty list in place of each long one.
fn shortened(value: &Value) -> Value {
    match value {
        Value::Array(items) if items.len() > MAX_TUPLE => json!([]),
        Value::Array(items) => items.iter().map(shortened).collect(),
        Value::Object(fields) => {
            let fields = fields.iter().map(|(key, v)| (key.clone(), shortened(v)));
            Value::Object(fields.collect())
        }
        other => other.clone(),
    }
}

#[cfg(feature = "schema")]
mod refuse {
    use std::collections::BTreeSet;

    use serde_json::Value;

    use super::{MAX_NAMED_FIELDS, UnknownField, UnknownFields, is_beside, unknown_fields};
    use crate::scenarios::{ConfigError, scenario_schema};

    /// Refuse a configuration that a user wrote or sent if it has fields that this version does
    /// not know. Each error names one of them and, if there is one with a similar name in the same
    /// block, the known field that may be meant.
    ///
    /// # Errors
    /// Returns one error for each field, at most 20, and one more if there are others or if a part
    /// of the configuration cannot be checked.
    pub fn refuse_unknown_fields(config: &Value) -> Result<(), Vec<ConfigError>> {
        let UnknownFields {
            fields,
            more,
            unchecked,
        } = unknown_fields(config);
        if fields.is_empty() {
            return unchecked.map_or(Ok(()), |why| Err(vec![ConfigError::of_no_setting(why)]));
        }
        let schema = scenario_schema();
        let refusal = |field: &UnknownField| {
            let place = field.name.split_once('.');
            if let Some((block, key)) = place.filter(|(block, key)| is_beside(block, key)) {
                let text = format!(
                    "{} is in the wrong place: a configuration of this older form has {key} beside \
                     {block}, not in it",
                    field.name
                );
                return ConfigError::new(dot_path(&field.pointer), text);
            }
            let meant = similar_setting(&schema, config, &field.pointer);
            let meant = meant.map_or_else(String::new, |m| format!(" (did you mean {m}?)"));
            let UnknownField { name, .. } = field;
            let text = format!("{name} is not a setting that this version knows{meant}");
            ConfigError::new(dot_path(&field.pointer), text)
        };
        let mut errors: Vec<_> = fields.iter().map(refusal).collect();
        if more {
            errors.push(ConfigError::of_no_setting(format!(
                "there are more such fields: only the first {MAX_NAMED_FIELDS} are named"
            )));
        }
        errors.extend(unchecked.map(ConfigError::of_no_setting));
        Err(errors)
    }

    /// `/render/glare_spots/1` as [`ConfigError::path`] has it: `render.glare_spots.1`.
    fn dot_path(pointer: &str) -> String {
        let path = pointer.strip_prefix('/').unwrap_or_default();
        path.replace('/', ".").replace("~1", "/").replace("~0", "~")
    }

    /// The setting with the most similar name that the block of the unknown field at `pointer`
    /// can have, or that the task has, if the field stands beside it. The block may have it already:
    /// an exported file states nearly every setting.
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
        let nearest = |shapes: &[&Value]| {
            let known: BTreeSet<&String> = shapes
                .iter()
                .filter_map(|shape| shape["properties"].as_object())
                .flat_map(serde_json::Map::keys)
                .collect();
            let known = known.into_iter();
            let near = known.filter_map(|key| Some((distance(&name, key)?, key)));
            near.min().map(|(_, key)| key.clone())
        };
        nearest(&shapes).or_else(|| {
            let task = config.get("task").filter(|_| keys.is_empty())?;
            let shapes = shapes_of(schema, &schema["properties"]["task"], task);
            nearest(&shapes).map(|key| format!("task.{key}"))
        })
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
    pub(super) fn shapes_of<'a>(
        root: &'a Value,
        schema: &'a Value,
        value: &Value,
    ) -> Vec<&'a Value> {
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scenarios::{ScenarioConfig, ScenarioId};

    fn preset(id: ScenarioId) -> Value {
        serde_json::to_value(ScenarioConfig::preset(id)).unwrap()
    }

    fn search(config: &Value) -> Search {
        assert!(Written::deserialize(config).is_ok());
        Search::run(config, MAX_TRIALS)
    }

    /// A request may be 2 MB long, and the server checks it before it answers. The number of trials
    /// and their size must not grow with it.
    #[test]
    fn a_long_list_needs_no_more_trials_than_a_short_one() {
        let mut config = preset(ScenarioId::G7ClutterClassical);
        let list = "/task/scene/distractors";
        let one = config.pointer(list).unwrap()[0].clone();
        let mut trials = |n: usize| {
            let items = (0..n).map(|i| {
                let mut item = one.clone();
                item["asset"] = format!("part-{i}").into();
                item["region_half_mm"] = Value::Null;
                item["marking"] = Value::Null;
                item
            });
            *config.pointer_mut(list).unwrap() = items.collect();
            let search = search(&config);
            assert!(search.found.is_empty() && search.unchecked.is_none());
            assert!(search.known.to_string().len() < 20_000);
            search.trials
        };
        assert_eq!(trials(20_000), 2);
        // The items of a short list are tried one by one.
        assert_eq!(trials(2), 4);
    }

    #[test]
    fn many_unknown_fields_end_the_search() {
        let mut config = preset(ScenarioId::E0PbvsConverge);
        let fields = config.as_object_mut().unwrap();
        fields.extend((0..8_000).map(|i| (format!("a{i}"), "".into())));
        let search = search(&config);
        assert_eq!(search.trials, MAX_NAMED_FIELDS + 1);
        assert_eq!(search.found.len(), MAX_NAMED_FIELDS + 1);
        let kinds: usize = search.verdicts.keys().map(String::len).sum();
        assert!(kinds < 1_000, "{kinds} bytes");
    }

    #[test]
    fn a_search_that_needs_too_many_trials_says_so() {
        let mut config = preset(ScenarioId::E0PbvsConverge);
        for block in ["pose_reach", "surface_3d", "custom_scene"] {
            config[block] = Value::Null;
        }
        assert_eq!(search(&config).trials, 3);
        let stopped = Search::run(&config, 2);
        let why = stopped.unchecked.expect("not all were tried");
        assert!(why.contains("too many"), "{why}");
    }

    /// Every setting that a preset leaves out, written with its default. No configuration needs more
    /// trials than such a one.
    #[cfg(feature = "schema")]
    #[test]
    fn a_configuration_with_every_optional_setting_needs_far_fewer_trials_than_allowed() {
        fn complete(root: &Value, schema: &Value, value: &mut Value) {
            let shapes = refuse::shapes_of(root, schema, value);
            match value {
                Value::Object(fields) => {
                    let known = shapes.iter().filter_map(|s| s["properties"].as_object());
                    for (key, setting) in known.flatten() {
                        let default = setting.get("default").cloned().unwrap_or_default();
                        complete(root, setting, fields.entry(key.clone()).or_insert(default));
                    }
                }
                Value::Array(items) => {
                    let is_list = |s: &&&Value| s.get("items").or(s.get("prefixItems")).is_some();
                    let list = shapes.iter().find(is_list).unwrap();
                    for (i, item) in items.iter_mut().enumerate() {
                        complete(
                            root,
                            list["prefixItems"].get(i).unwrap_or(&list["items"]),
                            item,
                        );
                    }
                }
                _ => {}
            }
        }
        let schema = crate::scenarios::scenario_schema();
        let (mut least, mut most) = (MAX_TRIALS, 0);
        for spec in crate::scenarios::SCENARIOS {
            let mut config = preset(spec.id);
            complete(&schema, &schema, &mut config);
            let search = search(&config);
            let found = (&search.found, &search.unchecked);
            assert_eq!(found, (&vec![], &None), "{}", spec.slug);
            least = least.min(search.trials);
            most = most.max(search.trials);
        }
        assert!(least > 10 && most < MAX_TRIALS / 4, "{least} to {most}");
    }

    /// A tag that is missing here would let two variants of a block share their verdicts.
    #[cfg(feature = "schema")]
    #[test]
    fn every_tag_of_the_schema_is_in_the_list() {
        fn tags(schema: &Value, found: &mut std::collections::BTreeSet<String>) {
            match schema {
                Value::Object(keys) => {
                    let fields = schema["properties"].as_object().into_iter().flatten();
                    let tags_here = fields.filter(|(_, field)| field.get("const").is_some());
                    found.extend(tags_here.map(|(key, _)| key.clone()));
                    keys.values().for_each(|inner| tags(inner, found));
                }
                Value::Array(items) => items.iter().for_each(|inner| tags(inner, found)),
                _ => {}
            }
        }
        let mut found = std::collections::BTreeSet::new();
        tags(&crate::scenarios::scenario_schema(), &mut found);
        assert_eq!(found.into_iter().collect::<Vec<_>>(), TAGS);
    }
}
