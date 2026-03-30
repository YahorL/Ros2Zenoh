// Pull all FlatBuffers generated modules into crate root.
// They must be at crate root because the generated code uses `use crate::X_generated::*`.
include!(concat!(env!("OUT_DIR"), "/fbs_modules.rs"));

mod bridges;
mod runner;

use bridges::{ImuBridge, OdometryBridge, TwistBridge};
use runner::BridgeRunner;

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error + Send + Sync>> {
    let zenoh_endpoint = std::env::var("ZENOH_ENDPOINT").ok();

    BridgeRunner::new()
        // ── ROS2 → Zenoh (telemetry out) ──────────────────────────────────
        .ros_to_zenoh::<OdometryBridge>(
            &std::env::var("ROS2_ODOM_TOPIC").unwrap_or_else(|_| "/odometry".into()),
            "rt/cerebri/out/odometry",
        )
        .ros_to_zenoh::<ImuBridge>(
            &std::env::var("ROS2_IMU_TOPIC").unwrap_or_else(|_| "/imu/data".into()),
            "rt/cerebri/out/imu",
        )
        // ── Zenoh → ROS2 (commands in) ────────────────────────────────────
        .zenoh_to_ros::<TwistBridge>(
            "rt/cerebri/in/cmd_vel",
            &std::env::var("ROS2_CMD_VEL_TOPIC").unwrap_or_else(|_| "/cmd_vel".into()),
        )
        .run(build_zenoh_config(zenoh_endpoint.as_deref())?)
        .await?;

    Ok(())
}

fn build_zenoh_config(
    endpoint: Option<&str>,
) -> Result<zenoh::Config, Box<dyn std::error::Error + Send + Sync>> {
    let mut config = zenoh::Config::default();
    if let Some(ep) = endpoint {
        config
            .insert_json5("connect/endpoints", &format!(r#"["{ep}"]"#))
            .map_err(|e| format!("Invalid ZENOH_ENDPOINT '{ep}': {e}"))?;
        eprintln!("Zenoh connecting to: {ep}");
    }
    Ok(config)
}
