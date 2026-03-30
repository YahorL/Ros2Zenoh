// Pull all FlatBuffers generated modules into crate root.
include!(concat!(env!("OUT_DIR"), "/fbs_modules.rs"));

pub mod bridges;
pub mod runner;

pub use bridges::{ImuBridge, OdometryBridge, TwistBridge};
pub use runner::BridgeRunner;
