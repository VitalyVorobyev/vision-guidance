//! The name that a user gives a scenario of their own, `custom_title`: which text can be one, and
//! what is made of another one.
//!
//! The name stands in one line beside other facts of a run, also in the output of a command line. A
//! line break in it could look like another fact, and a character that turns the writing direction
//! could change how the line reads.

use super::ScenarioConfig;
use super::validate::ConfigError;

/// The most characters of a `custom_title`.
const MAX_TITLE_CHARS: usize = 80;

const RULE: &str = "at most 80 characters, and no line breaks or other control characters";

fn can_be_in_a_line(c: char) -> bool {
    let turns_direction = matches!(c, '\u{202a}'..='\u{202e}' | '\u{2066}'..='\u{2069}');
    !c.is_control() && !turns_direction && !matches!(c, '\u{2028}' | '\u{2029}')
}

fn fits(text: &str) -> bool {
    text.chars().count() <= MAX_TITLE_CHARS && text.chars().all(can_be_in_a_line)
}

/// `text` as the name of a scenario: in one line, not too long, and without space around it. `None`
/// if nothing is left.
#[must_use]
pub fn title_in_one_line(text: &str) -> Option<String> {
    let line: String = text
        .chars()
        .map(|c| if can_be_in_a_line(c) { c } else { ' ' })
        .collect();
    let words: Vec<_> = line.split_whitespace().collect();
    let words = words.join(" ");
    let title: String = words.chars().take(MAX_TITLE_CHARS).collect();
    let title = title.trim_end();
    (!title.is_empty()).then(|| title.to_owned())
}

/// What `title` is replaced by if it cannot be a name.
pub(super) fn replace_unfit(title: &mut Option<String>) -> Option<String> {
    let written = title.take_if(|text| !fits(text))?;
    *title = title_in_one_line(&written);
    Some(written)
}

/// That the `custom_title` of a file is now `title`.
pub(super) fn replaced_note(title: Option<&str>) -> String {
    let now = title.map_or_else(
        || "is left out".to_owned(),
        |title| format!("is now \"{title}\""),
    );
    format!("custom_title {now}, because a name has {RULE}.")
}

pub(super) fn title_error(cfg: &ScenarioConfig) -> Option<ConfigError> {
    let title = cfg.custom_title.as_deref()?;
    (!fits(title)).then(|| ConfigError::at("custom_title", format!("must have {RULE}")))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scenarios::{ReadConfig, ScenarioId};

    #[test]
    fn a_name_is_one_short_line() {
        let title = |text: &str| title_in_one_line(text);
        assert_eq!(
            title(" Schräge Fase, 2. Versuch ").unwrap(),
            "Schräge Fase, 2. Versuch"
        );
        assert_eq!(
            title("a\r\n\tb\u{2028}c\u{202e}d\u{1b}[31m").unwrap(),
            "a b c d [31m"
        );
        assert_eq!(
            title(&"é".repeat(200)).unwrap(),
            "é".repeat(MAX_TITLE_CHARS)
        );
        assert_eq!(title(" \n\u{0}"), None);
        assert!(RULE.contains(&format!(" {MAX_TITLE_CHARS} ")));
    }

    /// A file can always be opened, whatever its name is, and `validate` refuses only what was typed.
    #[test]
    fn an_unfit_name_is_refused_as_an_edit_and_replaced_in_a_file() {
        let mut cfg = ScenarioConfig::preset(ScenarioId::E5TiltedPlaneLaser);
        let read = |cfg: &ScenarioConfig| {
            serde_json::from_value::<ReadConfig>(serde_json::to_value(cfg).unwrap()).unwrap()
        };
        for fine in [
            None,
            Some("x".repeat(MAX_TITLE_CHARS)),
            Some(" ".to_owned()),
        ] {
            cfg.custom_title.clone_from(&fine);
            assert!(cfg.validate().is_ok());
            assert!(read(&cfg).notes().is_empty());
            assert_eq!(read(&cfg).config.custom_title, fine);
        }
        for (unfit, now, note) in [
            ("x".repeat(81), Some("x".repeat(80)), "is now \"xxx"),
            (
                "a\nscenario=b".to_owned(),
                Some("a scenario=b".to_owned()),
                "is now \"a scenario=b\"",
            ),
            (
                "\n".to_owned(),
                None,
                "is left out, because a name has at most 80 characters",
            ),
        ] {
            cfg.custom_title = Some(unfit.clone());
            let errors = cfg.validate().unwrap_err();
            assert_eq!(errors.len(), 1, "{errors:?}");
            assert_eq!(errors[0].path, "custom_title");
            assert!(errors[0].text.contains("must have at most 80 characters"));

            let read = read(&cfg);
            assert_eq!(read.config.custom_title, now);
            assert!(read.config.validate().is_ok());
            let notes = read.notes();
            assert_eq!(notes.len(), 1, "{notes:?}");
            assert!(notes[0].contains(note), "{notes:?}");
            assert_eq!(read.as_written().custom_title, Some(unfit));
        }
    }
}
