# ROS2-Zenoh Bridge Library Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Refactor the existing single-message Ros2Zenoh crate into a library exposing `BridgeRunner` — a fluent builder that lets callers declare any number of bidirectional bridges with `runner.ros_to_zenoh::<B>(ros_topic, zenoh_key)` and `runner.zenoh_to_ros::<B>(zenoh_key, ros_topic)`.

**Architecture:** The library introduces a `RosFbs` trait (one impl per message type) that owns both the `ros_to_fbs` and `fbs_to_ros` conversions. `BridgeRunner` collects type-erased setup closures during the builder phase, then in `run()`: creates all r2r subscriptions/publishers (requiring `&mut Node`), moves the node into the r2r spin thread, opens the zenoh session, declares publishers/subscribers, and drives all bridge loops concurrently via `futures::future::join_all` — keeping everything in the same async scope to avoid `'static` constraints on zenoh Publisher/Subscriber lifetimes.

**Tech Stack:** Rust 2021, r2r 0.9 (ROS2), zenoh 1.0, flatbuffers 24, tokio 1, futures 0.3, flatc compiler

---

## File Map

| File | Action | Responsibility |
|------|--------|---------------|
| `Cargo.toml` | Modify | Add `[lib]` target |
| `src/lib.rs` | Create | Re-export `BridgeRunner` and bridge type structs |
| `src/runner.rs` | Create | `BridgeRunner` struct, builder methods, `run()` |
| `src/bridges/mod.rs` | Create | `RosFbs` trait definition |
| `src/bridges/odometry.rs` | Create | `OdometryBridge` — converts `nav_msgs::Odometry` ↔ FlatBuffers |
| `src/bridges/imu.rs` | Create | `ImuBridge` — converts `sensor_msgs::Imu` ↔ FlatBuffers |
| `src/bridges/twist.rs` | Create | `TwistBridge` — converts `geometry_msgs::Twist` ↔ FlatBuffers |
| `src/main.rs` | Modify | Replace hardcoded bridge with `BridgeRunner` API |
| `src/convert.rs` | Delete | Logic moves into per-bridge files |
| `fbs/sensor_msgs/Imu.fbs` | Create | Vendored IMU schema (namespace qualifiers removed) |
| `build.rs` | Modify | Add Imu to codegen list |

---

## Task 1: Add `[lib]` target to Cargo.toml

**Files:**
- Modify: `Cargo.toml`

- [ ] **Step 1: Read current Cargo.toml**

```toml
[package]
name = "ros2zenoh"
version = "0.1.0"
edition = "2021"
default-run = "ros2zenoh"

[[bin]]
name = "z_check"
path = "src/bin/z_check.rs"

[dependencies]
r2r = "0.9"
zenoh = "1.0"
flatbuffers = "24"
tokio = { version = "1", features = ["rt-multi-thread", "macros"] }
futures = "0.3"
```

- [ ] **Step 2: Add `[lib]` section**

Edit `Cargo.toml` to add a `[lib]` section after `[package]`:

```toml
[package]
name = "ros2zenoh"
version = "0.1.0"
edition = "2021"
default-run = "ros2zenoh"

[lib]
name = "ros2zenoh"
path = "src/lib.rs"

[[bin]]
name = "ros2zenoh"
path = "src/main.rs"

[[bin]]
name = "z_check"
path = "src/bin/z_check.rs"

[dependencies]
r2r = "0.9"
zenoh = "1.0"
flatbuffers = "24"
tokio = { version = "1", features = ["rt-multi-thread", "macros"] }
futures = "0.3"
```

- [ ] **Step 3: Verify it parses**

```bash
cd /home/yahorl/cognipilot/Ros2Zenoh && source /opt/ros/humble/setup.bash && cargo check 2>&1 | head -20
```

Expected: no `cargo.toml` parse errors (there will be compile errors about missing `src/lib.rs` — that's fine at this stage).

- [ ] **Step 4: Commit**

```bash
cd /home/yahorl/cognipilot/Ros2Zenoh
git add Cargo.toml
git commit -m "chore: add [lib] target to Cargo.toml"
```

---

## Task 2: Define the `RosFbs` trait

**Files:**
- Create: `src/bridges/mod.rs`

- [ ] **Step 1: Create `src/bridges/` directory and `mod.rs`**

```bash
mkdir -p /home/yahorl/cognipilot/Ros2Zenoh/src/bridges
```

- [ ] **Step 2: Write `src/bridges/mod.rs`**

```rust
pub mod odometry;
pub mod imu;
pub mod twist;

pub use odometry::OdometryBridge;
pub use imu::ImuBridge;
pub use twist::TwistBridge;

/// Implement this trait for each message type you want to bridge.
///
/// A type implementing `RosFbs` owns both directions of the conversion:
/// - `ros_to_fbs`: used by `BridgeRunner::ros_to_zenoh`
/// - `fbs_to_ros`: used by `BridgeRunner::zenoh_to_ros`
///
/// Types that only bridge one direction may leave the other as the default `None`.
pub trait RosFbs: Send + Sync + 'static {
    /// The r2r ROS2 message type.
    type RosMsg: r2r::WrappedTypesupport + Default + Clone + Send + 'static;

    /// Serialize a ROS2 message to a FlatBuffers byte buffer.
    fn ros_to_fbs(msg: &Self::RosMsg) -> Vec<u8>;

    /// Deserialize FlatBuffers bytes back into a ROS2 message.
    /// Return `None` if the bytes are malformed.
    /// Default implementation always returns `None` (bridge type does not support this direction).
    fn fbs_to_ros(_bytes: &[u8]) -> Option<Self::RosMsg> {
        None
    }
}
```

- [ ] **Step 3: Create stub files for the bridge modules so it compiles**

`src/bridges/odometry.rs`:
```rust
use crate::bridges::RosFbs;

pub struct OdometryBridge;

impl RosFbs for OdometryBridge {
    type RosMsg = r2r::nav_msgs::msg::Odometry;

    fn ros_to_fbs(_msg: &Self::RosMsg) -> Vec<u8> {
        todo!("implemented in Task 3")
    }
}
```

`src/bridges/imu.rs`:
```rust
use crate::bridges::RosFbs;

pub struct ImuBridge;

impl RosFbs for ImuBridge {
    type RosMsg = r2r::sensor_msgs::msg::Imu;

    fn ros_to_fbs(_msg: &Self::RosMsg) -> Vec<u8> {
        todo!("implemented in Task 5")
    }
}
```

`src/bridges/twist.rs`:
```rust
use crate::bridges::RosFbs;

pub struct TwistBridge;

impl RosFbs for TwistBridge {
    type RosMsg = r2r::geometry_msgs::msg::Twist;

    fn ros_to_fbs(_msg: &Self::RosMsg) -> Vec<u8> {
        todo!("implemented in Task 6")
    }

    fn fbs_to_ros(_bytes: &[u8]) -> Option<Self::RosMsg> {
        todo!("implemented in Task 6")
    }
}
```

- [ ] **Step 4: Create `src/lib.rs` stub**

```rust
// Pull all FlatBuffers generated modules into crate root.
include!(concat!(env!("OUT_DIR"), "/fbs_modules.rs"));

pub mod bridges;
pub mod runner;

pub use bridges::{ImuBridge, OdometryBridge, TwistBridge};
pub use runner::BridgeRunner;
```

- [ ] **Step 5: Create `src/runner.rs` stub so it compiles**

```rust
pub struct BridgeRunner;

impl BridgeRunner {
    pub fn new() -> Self {
        BridgeRunner
    }
}
```

- [ ] **Step 6: Verify it compiles (stubs only)**

```bash
source /opt/ros/humble/setup.bash
cd /home/yahorl/cognipilot/Ros2Zenoh && cargo check 2>&1 | grep -E "^error" | head -20
```

Expected: no errors (warnings about unused items are fine).

- [ ] **Step 7: Commit**

```bash
cd /home/yahorl/cognipilot/Ros2Zenoh
git add src/bridges/ src/lib.rs src/runner.rs
git commit -m "feat: add RosFbs trait and bridge module stubs"
```

---

## Task 3: Implement `BridgeRunner` — skeleton and `ros_to_zenoh`

**Files:**
- Modify: `src/runner.rs`

The runner stores type-erased factories. For `ros_to_zenoh`, the factory takes `&mut r2r::Node` and returns a `Pin<Box<dyn Stream<Item=Vec<u8>> + Send + 'static>>` — a stream of FlatBuffers bytes. The zenoh publishing loop is set up in `run()` after the node is handed to the spin thread.

- [ ] **Step 1: Write the full `src/runner.rs`**

```rust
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
type RosSubFactory =
    Box<dyn FnOnce(&mut r2r::Node) -> Result<ByteStream, BoxError> + Send>;

/// Creates a type-erased ROS2 publish closure from a Node.
/// The closure accepts raw FlatBuffers bytes, decodes them, and publishes.
type RosPubFactory =
    Box<dyn FnOnce(&mut r2r::Node) -> Result<Box<dyn Fn(&[u8]) + Send + Sync>, BoxError> + Send>;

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
    ///
    /// ```rust,no_run
    /// BridgeRunner::new()
    ///     .ros_to_zenoh::<OdometryBridge>("/odometry", "rt/cerebri/out/odometry")
    ///     .ros_to_zenoh::<ImuBridge>("/imu/data", "rt/cerebri/out/imu");
    /// ```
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
                // Map each ROS2 message to its FlatBuffers bytes immediately.
                let stream = sub.map(|msg| B::ros_to_fbs(&msg));
                Ok(Box::pin(stream))
            }),
        });
        self
    }

    /// Bridge a Zenoh key expression to a ROS2 topic.
    ///
    /// Each incoming Zenoh sample is decoded via `B::fbs_to_ros` and published
    /// on `ros_topic`. `B::fbs_to_ros` must return `Some(msg)` for this bridge
    /// to do anything useful — the default implementation returns `None`.
    ///
    /// ```rust,no_run
    /// BridgeRunner::new()
    ///     .zenoh_to_ros::<TwistBridge>("rt/cerebri/in/cmd_vel", "/cmd_vel");
    /// ```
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
                        if let Err(e) = ros_pub.publish(msg) {
                            eprintln!("warn: r2r publish: {e}");
                        }
                    }
                };
                Ok(Box::new(sink) as Box<dyn Fn(&[u8]) + Send + Sync>)
            }),
        });
        self
    }

    /// Start the bridge. This function runs indefinitely until all subscriptions end.
    ///
    /// Steps:
    /// 1. Create an r2r node and set up all subscriptions/publishers.
    /// 2. Start spinning the r2r node in a background thread.
    /// 3. Open a Zenoh session.
    /// 4. Drive all bridge loops concurrently.
    pub async fn run(
        self,
        zenoh_config: zenoh::Config,
    ) -> Result<(), BoxError> {
        // ── Phase 1: r2r setup (requires &mut node) ──────────────────────────
        let ctx = r2r::Context::create()?;
        let mut node = r2r::Node::create(ctx, &self.node_name, "")?;

        // Materialise all ROS2 subscriptions (ros→zenoh).
        let mut r2z: Vec<(String, ByteStream)> = Vec::new();
        for entry in self.ros_to_zenoh {
            let stream = (entry.sub_factory)(&mut node)?;
            r2z.push((entry.zenoh_key, stream));
        }

        // Materialise all ROS2 publishers (zenoh→ros).
        let mut z2r: Vec<(String, Box<dyn Fn(&[u8]) + Send + Sync>)> = Vec::new();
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
        // All futures borrow from `session` (via the Publishers/Subscribers they
        // capture), so they live as long as this function scope — no 'static needed.
        let mut futs: Vec<Pin<Box<dyn Future<Output = ()> + '_>>> = Vec::new();

        for (key, mut stream) in r2z {
            let pub_ = session.declare_publisher(key.as_str()).await?;
            futs.push(Box::pin(async move {
                while let Some(bytes) = stream.next().await {
                    if let Err(e) = pub_.put(bytes).await {
                        eprintln!("warn: zenoh put [{key}]: {e}");
                    }
                }
                eprintln!("info: ros→zenoh stream ended for key [{key}]");
            }));
        }

        for (key, sink) in z2r {
            let sub = session.declare_subscriber(key.as_str()).await?;
            futs.push(Box::pin(async move {
                loop {
                    match sub.recv_async().await {
                        Ok(sample) => {
                            let payload = sample.payload().to_bytes();
                            sink(&payload);
                        }
                        Err(e) => {
                            eprintln!("warn: zenoh recv [{key}]: {e}");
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

// ─── Trait import needed for `Future` in return type ────────────────────────
use std::future::Future;
```

- [ ] **Step 2: Check it compiles**

```bash
source /opt/ros/humble/setup.bash
cd /home/yahorl/cognipilot/Ros2Zenoh && cargo check 2>&1 | grep -E "^error" | head -30
```

Expected: no errors. If there are lifetime errors about the `futs` vector, the likely fix is to change:
```rust
let mut futs: Vec<Pin<Box<dyn Future<Output = ()> + '_>>> = Vec::new();
```
to an explicit named lifetime or use an alternative pattern where tasks are spawned with `tokio::spawn`. If `zenoh::Publisher`/`Subscriber` turn out to be `'static`-compatible (likely if `Session: Clone` with Arc internals), then you can change `'_` to `'static` throughout and use `tokio::spawn` instead of `join_all`.

- [ ] **Step 3: Write a unit test for the builder (not the run loop)**

In `src/runner.rs`, add at the bottom:

```rust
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
```

- [ ] **Step 4: Run the builder tests**

```bash
source /opt/ros/humble/setup.bash
cd /home/yahorl/cognipilot/Ros2Zenoh && cargo test runner::tests -- --nocapture
```

Expected:
```
test runner::tests::test_builder_accumulates_entries ... ok
test runner::tests::test_builder_multiple_entries ... ok
test runner::tests::test_node_name_default ... ok
test runner::tests::test_node_name_override ... ok
```

- [ ] **Step 5: Commit**

```bash
cd /home/yahorl/cognipilot/Ros2Zenoh
git add src/runner.rs
git commit -m "feat: implement BridgeRunner with ros_to_zenoh and zenoh_to_ros builder methods"
```

---

## Task 4: Implement `OdometryBridge`

Port the existing conversion from `src/convert.rs` into `src/bridges/odometry.rs`. The existing `convert.rs` code will be removed once this task is done.

**Files:**
- Modify: `src/bridges/odometry.rs`
- Delete: `src/convert.rs` (after porting)

- [ ] **Step 1: Write `src/bridges/odometry.rs`**

```rust
use flatbuffers::FlatBufferBuilder;

use crate::bridges::RosFbs;

pub struct OdometryBridge;

impl RosFbs for OdometryBridge {
    type RosMsg = r2r::nav_msgs::msg::Odometry;

    fn ros_to_fbs(msg: &Self::RosMsg) -> Vec<u8> {
        let mut b = FlatBufferBuilder::with_capacity(512);

        let stamp = crate::Time_generated::Time::create(
            &mut b,
            &crate::Time_generated::TimeArgs {
                sec: msg.header.stamp.sec,
                nanosec: msg.header.stamp.nanosec,
            },
        );
        let frame_id = b.create_vector(msg.header.frame_id.as_bytes());
        let header = crate::Header_generated::Header::create(
            &mut b,
            &crate::Header_generated::HeaderArgs {
                stamp: Some(stamp),
                frame_id: Some(frame_id),
            },
        );
        let child_frame_id = b.create_vector(msg.child_frame_id.as_bytes());

        let position = crate::Point_generated::Point::create(
            &mut b,
            &crate::Point_generated::PointArgs {
                x: msg.pose.pose.position.x,
                y: msg.pose.pose.position.y,
                z: msg.pose.pose.position.z,
            },
        );
        let orientation = crate::Quaternion_generated::Quaternion::create(
            &mut b,
            &crate::Quaternion_generated::QuaternionArgs {
                x: msg.pose.pose.orientation.x,
                y: msg.pose.pose.orientation.y,
                z: msg.pose.pose.orientation.z,
                w: msg.pose.pose.orientation.w,
            },
        );
        let pose = crate::Pose_generated::Pose::create(
            &mut b,
            &crate::Pose_generated::PoseArgs {
                position: Some(position),
                orientation: Some(orientation),
            },
        );
        let pose_cov = b.create_vector(msg.pose.covariance.as_slice());
        let pose_with_cov = crate::PoseWithCovariance_generated::PoseWithCovariance::create(
            &mut b,
            &crate::PoseWithCovarianceArgs {
                pose: Some(pose),
                covariance: Some(pose_cov),
            },
        );

        let linear = crate::Vector3_generated::Vector3::create(
            &mut b,
            &crate::Vector3_generated::Vector3Args {
                x: msg.twist.twist.linear.x,
                y: msg.twist.twist.linear.y,
                z: msg.twist.twist.linear.z,
            },
        );
        let angular = crate::Vector3_generated::Vector3::create(
            &mut b,
            &crate::Vector3_generated::Vector3Args {
                x: msg.twist.twist.angular.x,
                y: msg.twist.twist.angular.y,
                z: msg.twist.twist.angular.z,
            },
        );
        let twist = crate::Twist_generated::Twist::create(
            &mut b,
            &crate::Twist_generated::TwistArgs {
                linear: Some(linear),
                angular: Some(angular),
            },
        );
        let twist_cov = b.create_vector(msg.twist.covariance.as_slice());
        let twist_with_cov = crate::TwistWithCovariance_generated::TwistWithCovariance::create(
            &mut b,
            &crate::TwistWithCovarianceArgs {
                twist: Some(twist),
                covariance: Some(twist_cov),
            },
        );

        let odometry = crate::Odometry_generated::Odometry::create(
            &mut b,
            &crate::Odometry_generated::OdometryArgs {
                header: Some(header),
                child_frame_id: Some(child_frame_id),
                pose: Some(pose_with_cov),
                twist: Some(twist_with_cov),
            },
        );

        b.finish(odometry, None);
        b.finished_data().to_vec()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn make_odometry() -> r2r::nav_msgs::msg::Odometry {
        let mut msg = r2r::nav_msgs::msg::Odometry::default();
        msg.header.stamp.sec = 10;
        msg.header.stamp.nanosec = 500;
        msg.header.frame_id = "odom".to_string();
        msg.child_frame_id = "base_link".to_string();
        msg.pose.pose.position.x = 1.0;
        msg.pose.pose.position.y = 2.0;
        msg.pose.pose.position.z = 3.0;
        msg.pose.pose.orientation.w = 1.0;
        msg.twist.twist.linear.x = 0.5;
        msg.twist.twist.angular.z = 0.1;
        msg
    }

    #[test]
    fn test_odometry_ros_to_fbs_roundtrip() {
        let msg = make_odometry();
        let bytes = OdometryBridge::ros_to_fbs(&msg);
        assert!(!bytes.is_empty());

        let odom = flatbuffers::root::<crate::Odometry_generated::Odometry>(&bytes)
            .expect("invalid flatbuffer");

        let stamp = odom.header().unwrap().stamp().unwrap();
        assert_eq!(stamp.sec(), 10);
        assert_eq!(stamp.nanosec(), 500);

        let pos = odom.pose().unwrap().pose().unwrap().position().unwrap();
        assert!((pos.x() - 1.0).abs() < 1e-9);
        assert!((pos.y() - 2.0).abs() < 1e-9);
        assert!((pos.z() - 3.0).abs() < 1e-9);

        let lin = odom.twist().unwrap().twist().unwrap().linear().unwrap();
        assert!((lin.x() - 0.5).abs() < 1e-9);

        let ang = odom.twist().unwrap().twist().unwrap().angular().unwrap();
        assert!((ang.z() - 0.1).abs() < 1e-9);

        let frame = odom.header().unwrap().frame_id().unwrap().bytes();
        assert_eq!(frame, b"odom");

        let child = odom.child_frame_id().unwrap().bytes();
        assert_eq!(child, b"base_link");
    }

    #[test]
    fn test_odometry_non_empty_covariance() {
        let mut msg = make_odometry();
        msg.pose.covariance[0] = 1.0;
        msg.pose.covariance[35] = 2.0;
        let bytes = OdometryBridge::ros_to_fbs(&msg);
        let odom = flatbuffers::root::<crate::Odometry_generated::Odometry>(&bytes).unwrap();
        let cov = odom.pose().unwrap().covariance().unwrap();
        assert!((cov.get(0) - 1.0).abs() < 1e-9);
        assert!((cov.get(35) - 2.0).abs() < 1e-9);
    }
}
```

> **Note on `PoseWithCovarianceArgs` / `TwistWithCovarianceArgs` import**: the generated code exports these from the `PoseWithCovariance_generated` and `TwistWithCovariance_generated` modules respectively. If the unqualified names shadow each other, prefix them explicitly:
> ```rust
> crate::PoseWithCovariance_generated::PoseWithCovarianceArgs { ... }
> crate::TwistWithCovariance_generated::TwistWithCovarianceArgs { ... }
> ```

- [ ] **Step 2: Remove the `mod convert;` declaration from `src/main.rs`**

Open `src/main.rs` and delete the line `mod convert;`. Also remove the `use` of `convert::odometry_to_fbs` from main.rs — it will be replaced in Task 8.

- [ ] **Step 3: Delete `src/convert.rs`**

```bash
rm /home/yahorl/cognipilot/Ros2Zenoh/src/convert.rs
```

- [ ] **Step 4: Run the odometry tests**

```bash
source /opt/ros/humble/setup.bash
cd /home/yahorl/cognipilot/Ros2Zenoh && cargo test bridges::odometry -- --nocapture
```

Expected:
```
test bridges::odometry::tests::test_odometry_ros_to_fbs_roundtrip ... ok
test bridges::odometry::tests::test_odometry_non_empty_covariance ... ok
```

- [ ] **Step 5: Commit**

```bash
cd /home/yahorl/cognipilot/Ros2Zenoh
git add src/bridges/odometry.rs src/main.rs
git rm src/convert.rs
git commit -m "feat: port OdometryBridge to RosFbs trait, remove convert.rs"
```

---

## Task 5: Add IMU — schema, build.rs, and `ImuBridge`

**Files:**
- Create: `fbs/sensor_msgs/Imu.fbs`
- Modify: `build.rs`
- Modify: `src/bridges/imu.rs`

The upstream `synapse_msgs_fbs` uses namespace-qualified types (`std_msgs.Header`, `geometry_msgs.Quaternion`, `geometry_msgs.Vector3`). The vendored version strips qualifiers to match how our other `.fbs` files are structured.

- [ ] **Step 1: Create `fbs/sensor_msgs/` and `Imu.fbs`**

```bash
mkdir -p /home/yahorl/cognipilot/Ros2Zenoh/fbs/sensor_msgs
```

`fbs/sensor_msgs/Imu.fbs`:
```fbs
include "geometry_msgs/Quaternion.fbs";
include "geometry_msgs/Vector3.fbs";
include "std_msgs/Header.fbs";

table Imu {
  header:Header;
  orientation:Quaternion;
  orientation_covariance:[double];
  angular_velocity:Vector3;
  angular_velocity_covariance:[double];
  linear_acceleration:Vector3;
  linear_acceleration_covariance:[double];
}

root_type Imu;
```

- [ ] **Step 2: Verify flatc accepts the new schema**

```bash
cd /home/yahorl/cognipilot/Ros2Zenoh
~/.local/bin/flatc --rust --dry-run -I fbs/ fbs/sensor_msgs/Imu.fbs
```

Expected: exits 0 with no errors.

- [ ] **Step 3: Add `Imu.fbs` to `build.rs`**

Open `build.rs`. Locate the `fbs_files` array and the `stems` array. Add `Imu` to both.

In the `fbs_files` array add:
```rust
"fbs/sensor_msgs/Imu.fbs",
```
(after the existing `nav_msgs/Odometry.fbs` line)

In the `stems` array add:
```rust
"Imu",
```
(after `"Odometry"`)

Also add the `sensor_msgs` directory to the `rerun-if-changed` entries by adding:
```
println!("cargo:rerun-if-changed=fbs/sensor_msgs/Imu.fbs");
```
(This is already covered by the loop over `fbs_files`, so no extra line needed.)

- [ ] **Step 4: Verify build.rs generates Imu code**

```bash
source /opt/ros/humble/setup.bash
cd /home/yahorl/cognipilot/Ros2Zenoh && cargo build 2>&1 | grep -E "(error|Imu)" | head -20
```

Expected: build succeeds. If `Imu_generated` is mentioned in build output with no errors, the schema compiled.

- [ ] **Step 5: Implement `src/bridges/imu.rs`**

```rust
use flatbuffers::FlatBufferBuilder;

use crate::bridges::RosFbs;

pub struct ImuBridge;

impl RosFbs for ImuBridge {
    type RosMsg = r2r::sensor_msgs::msg::Imu;

    fn ros_to_fbs(msg: &Self::RosMsg) -> Vec<u8> {
        let mut b = FlatBufferBuilder::with_capacity(256);

        // Header
        let stamp = crate::Time_generated::Time::create(
            &mut b,
            &crate::Time_generated::TimeArgs {
                sec: msg.header.stamp.sec,
                nanosec: msg.header.stamp.nanosec,
            },
        );
        let frame_id = b.create_vector(msg.header.frame_id.as_bytes());
        let header = crate::Header_generated::Header::create(
            &mut b,
            &crate::Header_generated::HeaderArgs {
                stamp: Some(stamp),
                frame_id: Some(frame_id),
            },
        );

        // Orientation quaternion
        let orientation = crate::Quaternion_generated::Quaternion::create(
            &mut b,
            &crate::Quaternion_generated::QuaternionArgs {
                x: msg.orientation.x,
                y: msg.orientation.y,
                z: msg.orientation.z,
                w: msg.orientation.w,
            },
        );
        let ori_cov = b.create_vector(msg.orientation_covariance.as_slice());

        // Angular velocity
        let angular_velocity = crate::Vector3_generated::Vector3::create(
            &mut b,
            &crate::Vector3_generated::Vector3Args {
                x: msg.angular_velocity.x,
                y: msg.angular_velocity.y,
                z: msg.angular_velocity.z,
            },
        );
        let ang_cov = b.create_vector(msg.angular_velocity_covariance.as_slice());

        // Linear acceleration
        let linear_acceleration = crate::Vector3_generated::Vector3::create(
            &mut b,
            &crate::Vector3_generated::Vector3Args {
                x: msg.linear_acceleration.x,
                y: msg.linear_acceleration.y,
                z: msg.linear_acceleration.z,
            },
        );
        let lin_cov = b.create_vector(msg.linear_acceleration_covariance.as_slice());

        // Imu root table
        let imu = crate::Imu_generated::Imu::create(
            &mut b,
            &crate::Imu_generated::ImuArgs {
                header: Some(header),
                orientation: Some(orientation),
                orientation_covariance: Some(ori_cov),
                angular_velocity: Some(angular_velocity),
                angular_velocity_covariance: Some(ang_cov),
                linear_acceleration: Some(linear_acceleration),
                linear_acceleration_covariance: Some(lin_cov),
            },
        );

        b.finish(imu, None);
        b.finished_data().to_vec()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn make_imu() -> r2r::sensor_msgs::msg::Imu {
        let mut msg = r2r::sensor_msgs::msg::Imu::default();
        msg.header.stamp.sec = 42;
        msg.header.stamp.nanosec = 100;
        msg.header.frame_id = "imu_link".to_string();
        msg.orientation.w = 1.0;
        msg.angular_velocity.z = 0.3;
        msg.linear_acceleration.x = 0.1;
        msg.linear_acceleration.z = 9.81;
        msg
    }

    #[test]
    fn test_imu_ros_to_fbs_roundtrip() {
        let msg = make_imu();
        let bytes = ImuBridge::ros_to_fbs(&msg);
        assert!(!bytes.is_empty());

        let imu = flatbuffers::root::<crate::Imu_generated::Imu>(&bytes)
            .expect("invalid flatbuffer");

        let stamp = imu.header().unwrap().stamp().unwrap();
        assert_eq!(stamp.sec(), 42);
        assert_eq!(stamp.nanosec(), 100);

        let frame = imu.header().unwrap().frame_id().unwrap().bytes();
        assert_eq!(frame, b"imu_link");

        let ori = imu.orientation().unwrap();
        assert!((ori.w() - 1.0).abs() < 1e-9);

        let ang = imu.angular_velocity().unwrap();
        assert!((ang.z() - 0.3).abs() < 1e-9);

        let acc = imu.linear_acceleration().unwrap();
        assert!((acc.x() - 0.1).abs() < 1e-9);
        assert!((acc.z() - 9.81).abs() < 1e-6);
    }

    #[test]
    fn test_imu_covariance_fields() {
        let mut msg = make_imu();
        msg.orientation_covariance[0] = -1.0; // -1 means unknown
        msg.linear_acceleration_covariance[0] = 0.01;
        let bytes = ImuBridge::ros_to_fbs(&msg);
        let imu = flatbuffers::root::<crate::Imu_generated::Imu>(&bytes).unwrap();
        assert!((imu.orientation_covariance().unwrap().get(0) - (-1.0)).abs() < 1e-9);
        assert!((imu.linear_acceleration_covariance().unwrap().get(0) - 0.01).abs() < 1e-9);
    }
}
```

- [ ] **Step 6: Run IMU tests**

```bash
source /opt/ros/humble/setup.bash
cd /home/yahorl/cognipilot/Ros2Zenoh && cargo test bridges::imu -- --nocapture
```

Expected:
```
test bridges::imu::tests::test_imu_ros_to_fbs_roundtrip ... ok
test bridges::imu::tests::test_imu_covariance_fields ... ok
```

- [ ] **Step 7: Commit**

```bash
cd /home/yahorl/cognipilot/Ros2Zenoh
git add fbs/sensor_msgs/Imu.fbs build.rs src/bridges/imu.rs
git commit -m "feat: add ImuBridge with FlatBuffers schema and roundtrip tests"
```

---

## Task 6: Implement `TwistBridge` (bidirectional — zenoh→ros for cmd_vel)

Twist is the canonical command-velocity type in ROS2. The FBS schema already exists at `fbs/geometry_msgs/Twist.fbs`. This bridge is used in both directions: ROS2→Zenoh for telemetry and Zenoh→ROS2 for commands.

**Files:**
- Modify: `src/bridges/twist.rs`

- [ ] **Step 1: Write `src/bridges/twist.rs`**

```rust
use flatbuffers::FlatBufferBuilder;

use crate::bridges::RosFbs;

pub struct TwistBridge;

impl RosFbs for TwistBridge {
    type RosMsg = r2r::geometry_msgs::msg::Twist;

    fn ros_to_fbs(msg: &Self::RosMsg) -> Vec<u8> {
        let mut b = FlatBufferBuilder::with_capacity(128);

        let linear = crate::Vector3_generated::Vector3::create(
            &mut b,
            &crate::Vector3_generated::Vector3Args {
                x: msg.linear.x,
                y: msg.linear.y,
                z: msg.linear.z,
            },
        );
        let angular = crate::Vector3_generated::Vector3::create(
            &mut b,
            &crate::Vector3_generated::Vector3Args {
                x: msg.angular.x,
                y: msg.angular.y,
                z: msg.angular.z,
            },
        );

        let twist = crate::Twist_generated::Twist::create(
            &mut b,
            &crate::Twist_generated::TwistArgs {
                linear: Some(linear),
                angular: Some(angular),
            },
        );

        b.finish(twist, None);
        b.finished_data().to_vec()
    }

    fn fbs_to_ros(bytes: &[u8]) -> Option<Self::RosMsg> {
        let twist = flatbuffers::root::<crate::Twist_generated::Twist>(bytes).ok()?;

        let mut msg = r2r::geometry_msgs::msg::Twist::default();

        if let Some(lin) = twist.linear() {
            msg.linear.x = lin.x();
            msg.linear.y = lin.y();
            msg.linear.z = lin.z();
        }
        if let Some(ang) = twist.angular() {
            msg.angular.x = ang.x();
            msg.angular.y = ang.y();
            msg.angular.z = ang.z();
        }

        Some(msg)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn make_twist() -> r2r::geometry_msgs::msg::Twist {
        let mut msg = r2r::geometry_msgs::msg::Twist::default();
        msg.linear.x = 1.5;
        msg.linear.y = 0.0;
        msg.linear.z = 0.0;
        msg.angular.x = 0.0;
        msg.angular.y = 0.0;
        msg.angular.z = -0.8;
        msg
    }

    #[test]
    fn test_twist_ros_to_fbs_roundtrip() {
        let msg = make_twist();
        let bytes = TwistBridge::ros_to_fbs(&msg);
        assert!(!bytes.is_empty());

        let twist = flatbuffers::root::<crate::Twist_generated::Twist>(&bytes)
            .expect("invalid flatbuffer");

        assert!((twist.linear().unwrap().x() - 1.5).abs() < 1e-9);
        assert!((twist.angular().unwrap().z() - (-0.8)).abs() < 1e-9);
    }

    #[test]
    fn test_twist_fbs_to_ros_roundtrip() {
        let original = make_twist();
        let bytes = TwistBridge::ros_to_fbs(&original);
        let recovered = TwistBridge::fbs_to_ros(&bytes).expect("fbs_to_ros returned None");

        assert!((recovered.linear.x - original.linear.x).abs() < 1e-9);
        assert!((recovered.linear.y - original.linear.y).abs() < 1e-9);
        assert!((recovered.angular.z - original.angular.z).abs() < 1e-9);
    }

    #[test]
    fn test_twist_fbs_to_ros_bad_bytes_returns_none() {
        let result = TwistBridge::fbs_to_ros(&[0x00, 0x01, 0x02]);
        assert!(result.is_none(), "expected None for invalid bytes");
    }
}
```

- [ ] **Step 2: Run TwistBridge tests**

```bash
source /opt/ros/humble/setup.bash
cd /home/yahorl/cognipilot/Ros2Zenoh && cargo test bridges::twist -- --nocapture
```

Expected:
```
test bridges::twist::tests::test_twist_ros_to_fbs_roundtrip ... ok
test bridges::twist::tests::test_twist_fbs_to_ros_roundtrip ... ok
test bridges::twist::tests::test_twist_fbs_to_ros_bad_bytes_returns_none ... ok
```

- [ ] **Step 3: Commit**

```bash
cd /home/yahorl/cognipilot/Ros2Zenoh
git add src/bridges/twist.rs
git commit -m "feat: add TwistBridge with bidirectional FlatBuffers conversion"
```

---

## Task 7: Run all library tests

Before touching `main.rs`, verify every bridge test passes together.

**Files:** none

- [ ] **Step 1: Run the full test suite**

```bash
source /opt/ros/humble/setup.bash
cd /home/yahorl/cognipilot/Ros2Zenoh && cargo test -- --nocapture 2>&1 | tail -30
```

Expected output (all passing):
```
test bridges::odometry::tests::test_odometry_ros_to_fbs_roundtrip ... ok
test bridges::odometry::tests::test_odometry_non_empty_covariance ... ok
test bridges::imu::tests::test_imu_ros_to_fbs_roundtrip ... ok
test bridges::imu::tests::test_imu_covariance_fields ... ok
test bridges::twist::tests::test_twist_ros_to_fbs_roundtrip ... ok
test bridges::twist::tests::test_twist_fbs_to_ros_roundtrip ... ok
test bridges::twist::tests::test_twist_fbs_to_ros_bad_bytes_returns_none ... ok
test runner::tests::test_builder_accumulates_entries ... ok
test runner::tests::test_builder_multiple_entries ... ok
test runner::tests::test_node_name_default ... ok
test runner::tests::test_node_name_override ... ok
```

If any test fails, fix it before proceeding to Task 8.

---

## Task 8: Update `src/main.rs` to use `BridgeRunner`

Replace the hardcoded odometry-only loop with the new library API.

**Files:**
- Modify: `src/main.rs`

- [ ] **Step 1: Replace `src/main.rs` with the new implementation**

```rust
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
```

- [ ] **Step 2: Build the binary**

```bash
source /opt/ros/humble/setup.bash
cd /home/yahorl/cognipilot/Ros2Zenoh && cargo build 2>&1
```

Expected: `Finished` with no errors. Warnings about unused items are acceptable.

- [ ] **Step 3: Verify `--help` isn't broken and the binary exists**

```bash
ls -lh target/debug/ros2zenoh
```

Expected: binary exists, size > 0.

- [ ] **Step 4: Commit**

```bash
cd /home/yahorl/cognipilot/Ros2Zenoh
git add src/main.rs
git commit -m "feat: replace hardcoded odometry bridge with BridgeRunner API"
```

---

## Task 9: End-to-end smoke test

Verify the binary starts, subscribes, and publishes without a live robot.

**Files:** none

- [ ] **Step 1: Start the bridge in a terminal**

```bash
source /opt/ros/humble/setup.bash
cd /home/yahorl/cognipilot/Ros2Zenoh
cargo run
```

Expected first few lines of stderr:
```
(no crash — the bridge silently waits for messages)
```
The process should stay running. If you see a panic or `Error:`, fix the underlying cause before continuing.

- [ ] **Step 2: Test with environment overrides**

In a second terminal:
```bash
source /opt/ros/humble/setup.bash
cd /home/yahorl/cognipilot/Ros2Zenoh
ROS2_ODOM_TOPIC=/my_odom ROS2_IMU_TOPIC=/my_imu cargo run
```

Expected: process starts without errors, prints no crash.

- [ ] **Step 3: Publish a test Odometry message**

In a third terminal:
```bash
source /opt/ros/humble/setup.bash
ros2 topic pub /odometry nav_msgs/msg/Odometry \
  '{header: {stamp: {sec: 1, nanosec: 0}, frame_id: "odom"}, child_frame_id: "base_link"}' \
  --once
```

Expected: bridge receives the message with no errors in its terminal.

- [ ] **Step 4: Publish a test Twist on Zenoh to exercise the zenoh→ros direction**

If `zenoh-cli` is available (`cargo install zenoh-cli`):
```bash
# Publish a minimal Twist FlatBuffers payload
z put --key rt/cerebri/in/cmd_vel --value "$(TwistBridge::ros_to_fbs({linear:{x:0.5}}))"
```
This is a manual verification step. The key check is that the bridge does not crash when a Zenoh payload arrives.

- [ ] **Step 5: Final commit**

```bash
cd /home/yahorl/cognipilot/Ros2Zenoh
git add -A
git commit -m "chore: verify bridge library smoke test"
```

---

## Self-Review

### Spec coverage

| Requirement | Task |
|-------------|------|
| Bridge library with `bridge(type, ros_topic, zenoh_key)` interface | Task 3 (`BridgeRunner::ros_to_zenoh` / `zenoh_to_ros`) |
| ROS2 → Zenoh direction | Tasks 3, 4, 5 |
| Zenoh → ROS2 direction | Tasks 3, 6 |
| Odometry message support | Task 4 |
| IMU message support | Task 5 |
| Twist (cmd_vel) message support | Task 6 |
| Multiple bridges in one process | Task 8 (`main.rs` registers 3 bridges) |
| FlatBuffers serialisation matching `synapse_msgs_fbs` schemas | All bridge tasks |

### Placeholder scan

- No TBDs or TODOs remain in final task steps.
- Stub `todo!()` calls in Task 2 are replaced by Task 4/5/6.
- Step 4 in Task 9 (Zenoh→ROS2 live test) is acknowledged as a manual step without an automated command — acceptable for an integration smoke test.

### Type consistency

- `OdometryBridge::ros_to_fbs` uses `crate::Odometry_generated::Odometry::create` — matches the `stems = ["Odometry", ...]` in `build.rs`.
- `ImuBridge::ros_to_fbs` uses `crate::Imu_generated::Imu::create` — matches the new `"Imu"` entry added in Task 5.
- `TwistBridge::fbs_to_ros` reads via `flatbuffers::root::<crate::Twist_generated::Twist>` — consistent with how `ros_to_fbs` writes it.
- `RosFbs` trait method names `ros_to_fbs` / `fbs_to_ros` are used consistently in `runner.rs` (`B::ros_to_fbs(&msg)`, `B::fbs_to_ros(bytes)`).

### Adding new message types

To add a fourth message type (e.g., `BatteryState`):
1. Vendor `fbs/sensor_msgs/BatteryState.fbs` (strip `std_msgs.` namespace qualifier → `Header`).
2. Add `"fbs/sensor_msgs/BatteryState.fbs"` and `"BatteryState"` to `build.rs`.
3. Create `src/bridges/battery_state.rs` implementing `RosFbs for BatteryStateBridge`.
4. Re-export from `src/bridges/mod.rs`.
5. Add to `main.rs` with `.ros_to_zenoh::<BatteryStateBridge>(...)`.
