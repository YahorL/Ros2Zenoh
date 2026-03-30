use std::future::Future;
use std::pin::Pin;
use std::time::Duration;

use futures::stream::StreamExt;
use futures::Stream;
use r2r::QosProfile;

// ─── Type aliases ────────────────────────────────────────────────────────────

/// A 'static stream of raw FlatBuffers bytes (one item per ROS2 message).
type ByteStream = Pin<Box<dyn Stream<Item = Vec<u8>> + Send + 'static>>;

type BoxError = Box<dyn std::error::Error + Send + Sync>;

/// Creates a ByteStream by subscribing to a ROS2 topic.
type RosSubFactory = Box<dyn FnOnce(&mut r2r::Node) -> Result<ByteStream, BoxError> + Send>;

/// Creates a type-erased ROS2 publish closure from a Node.
/// The closure accepts raw FlatBuffers bytes, decodes them, and publishes.
/// Note: r2r::Publisher is not Send/Sync (raw C ptr), so the sink is non-Send.
/// This is fine because the futures are driven by join_all in the same async scope.
type RosPubFactory =
    Box<dyn FnOnce(&mut r2r::Node) -> Result<Box<dyn Fn(&[u8])>, BoxError> + Send>;

// ─── Internal entries ────────────────────────────────────────────────────────

struct RosToZenohEntry {
    zenoh_key: String,
    sub_factory: RosSubFactory,
}

struct ZenohToRosEntry {
    zenoh_key: String,
    pub_factory: RosPubFactory,
}

// ─── Public API ──────────────────────────────────────────────────────────────

pub struct BridgeRunner {
    node_name: String,
    ros_to_zenoh: Vec<RosToZenohEntry>,
    zenoh_to_ros: Vec<ZenohToRosEntry>,
}

impl Default for BridgeRunner {
    fn default() -> Self {
        Self::new()
    }
}

impl BridgeRunner {
    pub fn new() -> Self {
        BridgeRunner {
            node_name: "ros2zenoh_bridge".to_string(),
            ros_to_zenoh: Vec::new(),
            zenoh_to_ros: Vec::new(),
        }
    }

    pub fn with_node_name(mut self, name: &str) -> Self {
        self.node_name = name.to_string();
        self
    }

    /// Bridge a ROS2 topic to a Zenoh key expression.
    ///
    /// Each incoming ROS2 message is serialized via `B::ros_to_fbs` and
    /// published as raw bytes on `zenoh_key`.
    pub fn ros_to_zenoh<B: crate::bridges::RosFbs>(
        mut self,
        ros_topic: &str,
        zenoh_key: &str,
    ) -> Self {
        let ros_topic = ros_topic.to_owned();
        let zenoh_key_owned = zenoh_key.to_owned();
        self.ros_to_zenoh.push(RosToZenohEntry {
            zenoh_key: zenoh_key_owned,
            sub_factory: Box::new(move |node| {
                let sub = node
                    .subscribe::<B::RosMsg>(&ros_topic, QosProfile::default())
                    .map_err(|e| Box::new(e) as BoxError)?;
                let stream = sub.map(|msg| B::ros_to_fbs(&msg));
                Ok(Box::pin(stream))
            }),
        });
        self
    }

    /// Bridge a Zenoh key expression to a ROS2 topic.
    ///
    /// Each incoming Zenoh sample is decoded via `B::fbs_to_ros` and published
    /// on `ros_topic`.
    pub fn zenoh_to_ros<B: crate::bridges::RosFbs>(
        mut self,
        zenoh_key: &str,
        ros_topic: &str,
    ) -> Self {
        let ros_topic = ros_topic.to_owned();
        let zenoh_key_owned = zenoh_key.to_owned();
        self.zenoh_to_ros.push(ZenohToRosEntry {
            zenoh_key: zenoh_key_owned,
            pub_factory: Box::new(move |node| {
                let ros_pub = node
                    .create_publisher::<B::RosMsg>(&ros_topic, QosProfile::default())
                    .map_err(|e| Box::new(e) as BoxError)?;
                let sink = move |bytes: &[u8]| {
                    if let Some(msg) = B::fbs_to_ros(bytes) {
                        if let Err(e) = ros_pub.publish(&msg) {
                            eprintln!("warn: r2r publish: {e}");
                        }
                    }
                };
                Ok(Box::new(sink) as Box<dyn Fn(&[u8])>)
            }),
        });
        self
    }

    /// Start the bridge. Runs indefinitely until all subscriptions end.
    pub async fn run(self, zenoh_config: zenoh::Config) -> Result<(), BoxError> {
        // ── Phase 1: r2r setup (requires &mut node) ──────────────────────────
        let ctx = r2r::Context::create()?;
        let mut node = r2r::Node::create(ctx, &self.node_name, "")?;

        let mut r2z: Vec<(String, ByteStream)> = Vec::new();
        for entry in self.ros_to_zenoh {
            let stream = (entry.sub_factory)(&mut node)?;
            r2z.push((entry.zenoh_key, stream));
        }

        let mut z2r: Vec<(String, Box<dyn Fn(&[u8])>)> = Vec::new();
        for entry in self.zenoh_to_ros {
            let sink = (entry.pub_factory)(&mut node)?;
            z2r.push((entry.zenoh_key, sink));
        }

        // ── Phase 2: spin node in background ─────────────────────────────────
        let _spin = std::thread::spawn(move || loop {
            node.spin_once(Duration::from_millis(100));
        });

        // ── Phase 3: open Zenoh session ───────────────────────────────────────
        let session = zenoh::open(zenoh_config).await?;

        // ── Phase 4: declare zenoh publishers/subscribers and build futures ───
        let mut futs: Vec<Pin<Box<dyn Future<Output = ()> + '_>>> = Vec::new();

        for (key, mut stream) in r2z {
            let key_display = key.clone();
            let pub_ = session.declare_publisher(key).await?;
            futs.push(Box::pin(async move {
                while let Some(bytes) = stream.next().await {
                    if let Err(e) = pub_.put(bytes).await {
                        eprintln!("warn: zenoh put [{key_display}]: {e}");
                    }
                }
                eprintln!("info: ros→zenoh stream ended for key [{key_display}]");
            }));
        }

        for (key, sink) in z2r {
            let key_display = key.clone();
            let sub = session.declare_subscriber(key).await?;
            futs.push(Box::pin(async move {
                loop {
                    match sub.recv_async().await {
                        Ok(sample) => {
                            let payload = sample.payload().to_bytes();
                            sink(&payload);
                        }
                        Err(e) => {
                            eprintln!("warn: zenoh recv [{key_display}]: {e}");
                            break;
                        }
                    }
                }
            }));
        }

        futures::future::join_all(futs).await;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bridges::OdometryBridge;

    #[test]
    fn test_builder_accumulates_entries() {
        let runner = BridgeRunner::new()
            .ros_to_zenoh::<OdometryBridge>("/odometry", "rt/out/odometry");
        assert_eq!(runner.ros_to_zenoh.len(), 1);
        assert_eq!(runner.ros_to_zenoh[0].zenoh_key, "rt/out/odometry");
    }

    #[test]
    fn test_builder_multiple_entries() {
        use crate::bridges::TwistBridge;
        let runner = BridgeRunner::new()
            .ros_to_zenoh::<OdometryBridge>("/odometry", "rt/out/odometry")
            .zenoh_to_ros::<TwistBridge>("rt/in/cmd_vel", "/cmd_vel");
        assert_eq!(runner.ros_to_zenoh.len(), 1);
        assert_eq!(runner.zenoh_to_ros.len(), 1);
        assert_eq!(runner.zenoh_to_ros[0].zenoh_key, "rt/in/cmd_vel");
    }

    #[test]
    fn test_node_name_default() {
        let runner = BridgeRunner::new();
        assert_eq!(runner.node_name, "ros2zenoh_bridge");
    }

    #[test]
    fn test_node_name_override() {
        let runner = BridgeRunner::new().with_node_name("my_bridge");
        assert_eq!(runner.node_name, "my_bridge");
    }
}
