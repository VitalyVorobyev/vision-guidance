//! Reading experiment logs: only the schema version written today is accepted.

use serde::de::Error;
use serde::{Deserialize, Deserializer};
use serde_json::Value;

use crate::types::ExperimentLog;

impl ExperimentLog {
    /// Reads a log. The schema version is checked before the rest is parsed.
    ///
    /// # Errors
    /// Returns an error for text that is not a log, with the field that cannot be read
    /// (`steps[12].q[1]`), and one that says what to do for a log of any other schema version or
    /// without one.
    pub fn from_json(text: &str) -> serde_json::Result<Self> {
        #[derive(Deserialize)]
        struct Version {
            schema_version: Option<Value>,
        }
        let version: Version = serde_json::from_str(text)?;
        check(version.schema_version.as_ref()).map_err(serde_json::Error::custom)?;
        let mut de = serde_json::Deserializer::from_str(text);
        let log = serde_path_to_error::deserialize(&mut de).map_err(serde_json::Error::custom)?;
        de.end()?;
        Ok(log)
    }
}

/// Refuses another version also where a log is not read through [`ExperimentLog::from_json`].
pub(crate) fn current_version<'de, D: Deserializer<'de>>(d: D) -> Result<u32, D::Error> {
    check(Option::<Value>::deserialize(d)?.as_ref()).map_err(D::Error::custom)
}

fn check(version: Option<&Value>) -> Result<u32, String> {
    let current = ExperimentLog::SCHEMA_VERSION;
    if version.and_then(Value::as_u64) == Some(u64::from(current)) {
        return Ok(current);
    }
    let found = version.map_or_else(
        || "no schema version".to_owned(),
        |v| format!("schema version {v}"),
    );
    Err(format!(
        "the log has {found}, and this program reads only version {current}. Run the scenario \
         again: `vg-cli run <scenario>`, or, for a simulated run with its own settings, save the \
         log's `config` value as a file and use `vg-cli run --config <file>`"
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A log of schema version 1, cut to one step.
    const V1: &str = include_str!("../tests/fixtures/log_v1_e5_curved_surface_seam.json");

    fn with_version(version: Option<Value>) -> Value {
        let mut log: Value = serde_json::from_str(V1).unwrap();
        let map = log.as_object_mut().unwrap();
        map.remove("schema_version");
        if let Some(v) = version {
            map.insert("schema_version".to_owned(), v);
        }
        log
    }

    #[test]
    fn any_other_version_is_refused_with_the_same_message() {
        let refused = |found: &str, text: &str| {
            let err = ExperimentLog::from_json(text).unwrap_err().to_string();
            assert!(err.starts_with(&format!("the log has {found}, ")), "{err}");
            assert!(err.contains("reads only version 2"), "{err}");
            assert!(err.contains("vg-cli run --config"), "{err}");
        };
        refused("schema version 1", V1);
        for v in [0.into(), 3.into(), (-2).into(), 2.5.into(), "2".into()] {
            let found = format!("schema version {v}");
            refused(&found, &with_version(Some(v)).to_string());
        }
        refused("no schema version", &with_version(None).to_string());
        refused(
            "no schema version",
            &with_version(Some(Value::Null)).to_string(),
        );
        // The version decides, not a field that this program cannot read.
        refused("schema version 1", r#"{"steps": "x", "schema_version": 1}"#);
        // Reading without `from_json` does not get around it.
        let err = serde_json::from_str::<ExperimentLog>(V1).unwrap_err();
        assert!(err.to_string().contains("schema version 1"), "{err}");
    }

    #[test]
    fn the_current_version_is_read() {
        let current = with_version(Some(ExperimentLog::SCHEMA_VERSION.into()));
        let log = ExperimentLog::from_json(&current.to_string()).unwrap();
        assert_eq!(log.schema_version, 2);
        let err = ExperimentLog::from_json(r#"{"schema_version": 2}"#).unwrap_err();
        assert!(err.to_string().contains("missing field"), "{err}");
    }

    #[test]
    fn a_value_that_cannot_be_read_is_named_with_its_step() {
        let mut log = with_version(Some(ExperimentLog::SCHEMA_VERSION.into()));
        log["steps"][0]["q"][1] = Value::Null;
        let err = ExperimentLog::from_json(&log.to_string()).unwrap_err();
        let err = err.to_string();
        assert!(
            err.starts_with("steps[0].q[1]: invalid type: null"),
            "{err}"
        );
        let err = ExperimentLog::from_json(&format!("{} x", with_version(Some(2.into()))));
        assert!(err.unwrap_err().to_string().contains("trailing"));
    }
}
