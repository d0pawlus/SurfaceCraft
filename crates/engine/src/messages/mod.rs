//! The messages of the engine, by command area, each with its stable code.
//!
//! A failure of a command is built from one of these ([`crate::CmdError::params`] and its
//! siblings), so it carries the code and the values next to the English text. The front ends
//! translate by the code; the codes are part of the public schema (`docs/error-codes.md`).

pub mod align;
pub mod app;
pub mod body;
pub mod common;
pub mod curves;
pub mod deviation;
pub mod doc;
pub mod exchange;
pub mod feature;
pub mod hybrid;
pub mod merge;
pub mod mesh;
pub mod param;
pub mod pipeline;
pub mod primitive;
pub mod quad;
pub mod refit;
pub mod region;
pub mod scan;
pub mod section;
pub mod session;
pub mod sketch;
pub mod stream;
pub mod surface;
pub mod working;
pub mod wrap;

use crate::message::Message;

/// Every area with its messages, for the catalogue and its completeness test.
pub const AREAS: &[(&str, &[Message])] = &[
    ("align", align::ALL),
    ("app", app::ALL),
    ("body", body::ALL),
    ("common", common::ALL),
    ("curves", curves::ALL),
    ("deviation", deviation::ALL),
    ("doc", doc::ALL),
    ("exchange", exchange::ALL),
    ("feature", feature::ALL),
    ("hybrid", hybrid::ALL),
    ("merge", merge::ALL),
    ("mesh", mesh::ALL),
    ("param", param::ALL),
    ("pipeline", pipeline::ALL),
    ("primitive", primitive::ALL),
    ("quad", quad::ALL),
    ("refit", refit::ALL),
    ("region", region::ALL),
    ("scan", scan::ALL),
    ("section", section::ALL),
    ("session", session::ALL),
    ("sketch", sketch::ALL),
    ("stream", stream::ALL),
    ("surface", surface::ALL),
    ("working", working::ALL),
    ("wrap", wrap::ALL),
];
