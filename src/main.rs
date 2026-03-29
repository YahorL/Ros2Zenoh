// Pull all FlatBuffers generated modules into crate root.
// They must be at crate root because the generated code uses `use crate::X_generated::*`.
include!(concat!(env!("OUT_DIR"), "/fbs_modules.rs"));

mod convert;

fn main() {}
