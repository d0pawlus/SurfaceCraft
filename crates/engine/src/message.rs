//! Messages with a stable code.
//!
//! A [`Message`] is an English template with `{}` placeholders and a `snake_case` code that never
//! changes once it is published. A failure built from one carries the code and the values
//! ([`Detail`]), so a front end translates by the code and puts the values into its own template
//! instead of matching the English words. The text of the failure is the template with the values
//! in it, exactly what `format!` would have written.
//!
//! The messages are declared in [`crate::messages`], one file per command area; each file lists
//! its messages in an `ALL` slice and [`catalogue`] joins them, which is what the completeness
//! test of the locale files reads.
use schemars::JsonSchema;
use serde::{Deserialize, Serialize};
use std::fmt;
use std::ops::Deref;

/// The marker of a value in a template.
pub const PLACEHOLDER: &str = "{}";

/// A message of the engine: its code and its English template.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Message {
    /// The stable identifier: lowercase letters, digits and `_`.
    pub code: &'static str,
    /// The English text, `{}` where a value goes.
    pub template: &'static str,
}

impl Message {
    /// A message.
    #[must_use]
    pub const fn new(code: &'static str, template: &'static str) -> Self {
        Self { code, template }
    }

    /// How many values the template takes.
    #[must_use]
    pub fn placeholders(&self) -> usize {
        self.template.matches(PLACEHOLDER).count()
    }

    /// The text with `args` in the places of the placeholders. A missing value is left out and
    /// a surplus one is ignored: a wrong count never panics.
    #[must_use]
    pub fn render(&self, args: &[String]) -> String {
        fill(self.template, args)
    }
}

/// `template` with `args` put in place of its `{}`, in order (see [`Message::render`]).
#[must_use]
pub fn fill(template: &str, args: &[String]) -> String {
    let mut out = String::with_capacity(template.len());
    for (i, piece) in template.split(PLACEHOLDER).enumerate() {
        if i > 0 {
            out.push_str(args.get(i - 1).map_or("", String::as_str));
        }
        out.push_str(piece);
    }
    out
}

/// The words of a failure: its text and, when it was built from a [`Message`], the code and the
/// values the text was made from. It reads as a `str` (the text), so code that only looks at the
/// words keeps working.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Detail {
    text: String,
    code: Option<&'static str>,
    args: Vec<String>,
}

impl Detail {
    /// The failure `message` with `args`.
    #[must_use]
    pub fn coded(message: &Message, args: impl IntoIterator<Item = String>) -> Self {
        let args: Vec<String> = args.into_iter().collect();
        Self { text: message.render(&args), code: Some(message.code), args }
    }

    /// The words.
    #[must_use]
    pub fn text(&self) -> &str {
        &self.text
    }

    /// The code of the message this was made from; `None` for free text (an error of the kernel,
    /// a message that has no code yet).
    #[must_use]
    pub fn code(&self) -> Option<&'static str> {
        self.code
    }

    /// The values the text was made from (empty without a code).
    #[must_use]
    pub fn args(&self) -> &[String] {
        &self.args
    }
}

impl Deref for Detail {
    type Target = str;
    fn deref(&self) -> &str {
        &self.text
    }
}

impl fmt::Display for Detail {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.text)
    }
}

impl From<String> for Detail {
    fn from(text: String) -> Self {
        Self { text, code: None, args: Vec::new() }
    }
}

impl From<&str> for Detail {
    fn from(text: &str) -> Self {
        Self::from(text.to_string())
    }
}

/// The code and the values of a message that a result carries next to its English text (a note, a
/// warning, the message of an issue, the reason of a verdict). A result field `x` that holds such a
/// text has a sibling `x_coded`, a list of these: one entry for a text, one per part for a text
/// that was joined from several (the front end translates each part and joins them as the engine
/// does), and the list is empty for text that has no code. See `docs/error-codes.md`.
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
pub struct Coded {
    /// The stable code of the message, as in `messages.pl.json`.
    pub code: String,
    /// The values of the template, as strings, in the order of its `{}`.
    #[serde(default)]
    pub args: Vec<String>,
}

/// A text of a result with its code: the English words as `format!` would have written them and
/// the [`Coded`] that lets a front end say them in its own language. This is the one way a result
/// text with a code is made, and the one the completeness test of the sites reads.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Said {
    /// The English text, the template with the values in it.
    pub text: String,
    /// The code and the values.
    pub coded: Coded,
}

impl Said {
    /// The text of `message` with `args`.
    #[must_use]
    pub fn new(message: Message, args: impl IntoIterator<Item = String>) -> Self {
        let args: Vec<String> = args.into_iter().collect();
        Self { text: message.render(&args), coded: Coded { code: message.code.to_string(), args } }
    }

    /// `parts` joined with `; ` (the way notes are written in one string) and their codes in order.
    #[must_use]
    pub fn joined(parts: Vec<Said>) -> (String, Vec<Coded>) {
        let text = parts.iter().map(|p| p.text.as_str()).collect::<Vec<_>>().join("; ");
        (text, parts.into_iter().map(|p| p.coded).collect())
    }
}

/// Every message of the engine, in the order of the area files.
#[must_use]
pub fn catalogue() -> Vec<Message> {
    crate::messages::AREAS.iter().flat_map(|(_, list)| list.iter().copied()).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    const TWO: Message = Message::new("two", "a {} and a {}");

    #[test]
    fn a_message_renders_like_format() {
        let out = TWO.render(&["cat".to_string(), "dog".to_string()]);
        assert_eq!(out, "a cat and a dog");
        assert_eq!(TWO.placeholders(), 2);
    }

    #[test]
    fn a_wrong_count_of_values_never_panics() {
        assert_eq!(TWO.render(&["cat".to_string()]), "a cat and a ");
        assert_eq!(TWO.render(&[]), "a  and a ");
        let many: Vec<String> = (0..5).map(|i| i.to_string()).collect();
        assert_eq!(TWO.render(&many), "a 0 and a 1");
    }

    #[test]
    fn a_said_text_keeps_its_words_code_and_values() {
        let said = Said::new(TWO, ["x".to_string(), "y".to_string()]);
        assert_eq!(said.text, "a x and a y");
        assert_eq!(said.coded, Coded { code: "two".into(), args: vec!["x".into(), "y".into()] });
        let (text, coded) = Said::joined(vec![said.clone(), Said::new(TWO, [])]);
        assert_eq!(text, "a x and a y; a  and a ");
        assert_eq!(coded.len(), 2);
    }

    #[test]
    fn a_detail_reads_as_its_text_and_keeps_code_and_values() {
        let d = Detail::coded(&TWO, ["x".to_string(), "y".to_string()]);
        assert_eq!(&*d, "a x and a y");
        assert_eq!(d.code(), Some("two"));
        assert_eq!(d.args(), ["x".to_string(), "y".to_string()]);
        let free = Detail::from("plain");
        assert_eq!((free.code(), free.args().len(), free.to_string()), (None, 0, "plain".to_string()));
    }
}
