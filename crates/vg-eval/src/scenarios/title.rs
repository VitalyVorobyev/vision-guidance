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

const RULE: &str = "at most 80 characters, at least one that can be seen, and no line breaks or \
                    other control characters";

/// Whether `c` leaves the line that it stands in as it is: no line break, no other control character
/// and no mark for the writing direction.
#[must_use]
pub fn can_be_in_a_line(c: char) -> bool {
    let sets_direction = matches!(
        c,
        '\u{61c}' | '\u{200e}' | '\u{200f}' | '\u{202a}'..='\u{202e}' | '\u{2066}'..='\u{2069}'
    );
    !c.is_control() && !sets_direction && !matches!(c, '\u{2028}' | '\u{2029}')
}

/// Whether `c` shows something of its own. The characters without a shape are those that Unicode
/// calls ignorable, and the blank of the Braille signs. Some of them join letters or emoji, so a name
/// can have them beside others.
fn can_be_seen(c: char) -> bool {
    let has_no_shape = matches!(
        c,
        '\u{ad}'
            | '\u{34f}'
            | '\u{115f}'
            | '\u{1160}'
            | '\u{17b4}'
            | '\u{17b5}'
            | '\u{180b}'..='\u{180f}'
            | '\u{200b}'..='\u{200f}'
            | '\u{2060}'..='\u{206f}'
            | '\u{2800}'
            | '\u{3164}'
            | '\u{fe00}'..='\u{fe0f}'
            | '\u{feff}'
            | '\u{ffa0}'
            | '\u{fff0}'..='\u{fffb}'
            | '\u{1bca0}'..='\u{1bca3}'
            | '\u{1d173}'..='\u{1d17a}'
            | '\u{e0000}'..='\u{e0fff}'
    );
    !has_no_shape && !c.is_whitespace() && can_be_in_a_line(c)
}

/// Space alone is no name, as if there were none.
fn fits(text: &str) -> bool {
    text.chars().count() <= MAX_TITLE_CHARS
        && text.chars().all(can_be_in_a_line)
        && (text.trim().is_empty() || text.chars().any(can_be_seen))
}

/// `text` as the name of a scenario: in one line, not too long, and without space around it. `None`
/// if nothing that can be seen is left.
#[must_use]
pub fn title_in_one_line(text: &str) -> Option<String> {
    let line: String = text
        .chars()
        .filter(|&c| can_be_in_a_line(c) || c.is_whitespace())
        .collect();
    let words: Vec<_> = line.split_whitespace().collect();
    let words = words.join(" ");
    let title: String = words.chars().take(MAX_TITLE_CHARS).collect();
    // The cut may have taken what a joiner joins.
    let title = title.trim_end_matches([' ', '\u{200d}']);
    title.chars().any(can_be_seen).then(|| title.to_owned())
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
            "a b cd[31m"
        );
        assert_eq!(
            title(&"é".repeat(200)).unwrap(),
            "é".repeat(MAX_TITLE_CHARS)
        );
        assert_eq!(title(" \n\u{0}"), None);
        for unseen in [
            "\u{200b}",
            " \u{2060}\u{feff}",
            "\u{3164}",
            "\u{200e}\u{61c}",
        ] {
            assert_eq!(title(unseen), None, "{unseen:?}");
        }
        assert_eq!(title("\u{200f}שלום\u{61c}").unwrap(), "שלום");
        // Joined emoji, a combined letter and a word with a joiner stay what they are.
        for joined in ["👩\u{200d}🔧 fix", "e\u{301}tape", "می\u{200c}خواهم"] {
            assert_eq!(title(joined).unwrap(), joined);
            assert!(fits(joined));
        }
        let cut = format!("{}👩\u{200d}🔧", "x".repeat(78));
        assert_eq!(title(&cut).unwrap(), format!("{}👩", "x".repeat(78)));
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
            ("\u{200b}".to_owned(), None, "at least one that can be seen"),
            (
                "a\u{200e}b".to_owned(),
                Some("ab".to_owned()),
                "is now \"ab\"",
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
