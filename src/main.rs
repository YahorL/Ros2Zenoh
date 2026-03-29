// Pull all FlatBuffers generated modules into crate root.
// They must be at crate root because the generated code uses `use crate::X_generated::*`.
include!(concat!(env!("OUT_DIR"), "/fbs_modules.rs"));

mod convert;

use futures::stream::StreamExt;
use r2r::QosProfile;

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error + Send + Sync>> {
    let ros_topic = std::env::var("ROS2_TOPIC").unwrap_or_else(|_| "/odometry".to_string());
    let zenoh_endpoint = std::env::var("ZENOH_ENDPOINT").ok();
    const ZENOH_KEY: &str = "rt/cerebri/out/odometry";

    // --- r2r setup ---
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "odometry_bridge", "")?;
    let mut sub = node.subscribe::<r2r::nav_msgs::msg::Odometry>(
        &ros_topic,
        QosProfile::default(),
    )?;
    eprintln!("Subscribed to ROS2 topic: {ros_topic}");

    // Spin r2r in a background thread so it can process DDS callbacks.
    let _spin = std::thread::spawn(move || loop {
        node.spin_once(std::time::Duration::from_millis(100));
    });

    // --- Zenoh setup ---
    let config = build_zenoh_config(zenoh_endpoint.as_deref())?;
    let session = zenoh::open(config).await?;
    let publisher = session.declare_publisher(ZENOH_KEY).await?;
    eprintln!("Publishing to Zenoh key: {ZENOH_KEY}");

    // --- Bridge loop ---
    while let Some(msg) = sub.next().await {
        let bytes = convert::odometry_to_fbs(&msg);
        if let Err(e) = publisher.put(bytes).await {
            eprintln!("warn: zenoh put failed: {e}");
        }
    }

    eprintln!("ROS2 subscription stream ended — shutting down");
    Ok(())
}

fn build_zenoh_config(endpoint: Option<&str>) -> Result<zenoh::Config, Box<dyn std::error::Error + Send + Sync>> {
    let mut config = zenoh::Config::default();
    if let Some(ep) = endpoint {
        config
            .insert_json5("connect/endpoints", &format!(r#"["{ep}"]"#))
            .map_err(|e| format!("Invalid ZENOH_ENDPOINT '{ep}': {e}"))?;
        eprintln!("Zenoh connecting to endpoint: {ep}");
    }
    Ok(config)
}
