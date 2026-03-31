# ros2zenoh

A Rust library that bridges ROS2 topics to/from Zenoh using FlatBuffers as the wire format.

## Requirements

- ROS2 Jazzy (`/opt/ros/jazzy/`)
- Rust (stable)
- `flatc` compiler — install via:
  ```bash
  sudo apt install flatbuffers-compiler
  # or download from https://github.com/google/flatbuffers/releases
  ```

## Running the default bridge

The default binary bridges odometry and IMU from ROS2 to Zenoh, and cmd_vel from Zenoh to ROS2:

```bash
cargo run
```

All topics can be overridden with environment variables:

```bash
ROS2_ODOM_TOPIC=/my_robot/odom \
ROS2_IMU_TOPIC=/my_robot/imu \
ROS2_CMD_VEL_TOPIC=/my_robot/cmd_vel \
ZENOH_ENDPOINT=tcp/192.168.1.10:7447 \
cargo run
```

| Environment variable  | Default        | Description                        |
|-----------------------|----------------|------------------------------------|
| `ROS2_ODOM_TOPIC`     | `/odometry`    | ROS2 topic for odometry input      |
| `ROS2_IMU_TOPIC`      | `/imu/data`    | ROS2 topic for IMU input           |
| `ROS2_CMD_VEL_TOPIC`  | `/cmd_vel`     | ROS2 topic for cmd_vel output      |
| `ZENOH_ENDPOINT`      | _(local only)_ | Zenoh router to connect to         |

## Built-in bridges

| Bridge           | ROS2 message type                    | Direction          |
|------------------|--------------------------------------|--------------------|
| `OdometryBridge` | `nav_msgs/msg/Odometry`              | ROS2 → Zenoh only  |
| `ImuBridge`      | `sensor_msgs/msg/Imu`                | ROS2 → Zenoh only  |
| `TwistBridge`    | `geometry_msgs/msg/Twist`            | Both directions    |

## Using as a library in another project

Add to your `Cargo.toml`:

```toml
[dependencies]
ros2zenoh = { path = "../Ros2Zenoh" }
tokio = { version = "1", features = ["rt-multi-thread", "macros"] }
zenoh = "1.0"
```

Then in your `main.rs`:

```rust
use ros2zenoh::{BridgeRunner, OdometryBridge, ImuBridge, TwistBridge};

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error + Send + Sync>> {
    BridgeRunner::new()
        .ros_to_zenoh::<OdometryBridge>("/odometry", "rt/robot1/out/odometry")
        .ros_to_zenoh::<ImuBridge>("/imu/data", "rt/robot1/out/imu")
        .zenoh_to_ros::<TwistBridge>("rt/robot1/in/cmd_vel", "/cmd_vel")
        .run(zenoh::Config::default())
        .await
}
```

You can also set a custom ROS2 node name:

```rust
BridgeRunner::new()
    .with_node_name("my_robot_bridge")
    .ros_to_zenoh::<OdometryBridge>(...)
```

## Adding a new message type

To bridge a message type that isn't built in, you need to do this inside the `ros2zenoh` crate itself (not in your consuming project).

### Step 1: Add the FlatBuffers schema

Create `fbs/<package>/<MessageType>.fbs`. For example, `fbs/std_msgs/Float64.fbs`:

```fbs
table Float64 {
  data: double;
}

root_type Float64;
```

If your message references other types (like `Header`), add includes at the top:

```fbs
include "std_msgs/Header.fbs";
```

The existing schemas in `fbs/` are good examples to follow.

### Step 2: Register it in `build.rs`

In `build.rs`, add your schema to both arrays:

```rust
let fbs_files = [
    // ... existing entries ...
    "fbs/std_msgs/Float64.fbs",  // add here
];

let stems = [
    // ... existing entries ...
    "Float64",  // add here (filename without .fbs)
];
```

### Step 3: Create the bridge file

Create `src/bridges/float64.rs`:

```rust
use flatbuffers::FlatBufferBuilder;
use crate::bridges::RosFbs;

pub struct Float64Bridge;

impl RosFbs for Float64Bridge {
    type RosMsg = r2r::std_msgs::msg::Float64;

    // Serialize ROS2 message → FlatBuffer bytes (for ros_to_zenoh)
    fn ros_to_fbs(msg: &Self::RosMsg) -> Vec<u8> {
        let mut b = FlatBufferBuilder::with_capacity(64);
        let root = crate::Float64_generated::Float64::create(
            &mut b,
            &crate::Float64_generated::Float64Args { data: msg.data },
        );
        b.finish(root, None);
        b.finished_data().to_vec()
    }

    // Deserialize FlatBuffer bytes → ROS2 message (for zenoh_to_ros)
    // Only needed if you use .zenoh_to_ros with this bridge
    fn fbs_to_ros(bytes: &[u8]) -> Option<Self::RosMsg> {
        let root = flatbuffers::root::<crate::Float64_generated::Float64>(bytes).ok()?;
        Some(r2r::std_msgs::msg::Float64 { data: root.data() })
    }
}
```

**Notes on `ros_to_fbs`:**
- FlatBuffers must be built bottom-up: create leaf tables first, root table last
- Use `crate::<Stem>_generated::<Type>::create(&mut b, &<Type>Args { ... })` for each table
- Vectors (strings, arrays, covariances) must be created before the table that contains them

**Notes on `fbs_to_ros`:**
- If your bridge is one-way (ROS2 → Zenoh only), omit this function — the default returns `None`
- The `?` after `.ok()` means "return `None` if bytes are malformed" — malformed messages are silently dropped

### Step 4: Export the bridge

In `src/bridges/mod.rs`, add:

```rust
pub mod float64;
pub use float64::Float64Bridge;
```

And in `src/lib.rs`:

```rust
pub use bridges::Float64Bridge;
```

### Step 5: Use it

```rust
BridgeRunner::new()
    .ros_to_zenoh::<Float64Bridge>("/battery_voltage", "rt/robot1/out/battery")
    .run(zenoh::Config::default())
    .await
```

## Verifying Zenoh messages

A small utility binary is included to check that messages are arriving on a Zenoh key:

```bash
cargo run --bin z_check
```

It subscribes to `rt/cerebri/out/odometry` and prints the size of each received message.

## Running tests

```bash
~/.rustup/toolchains/stable-x86_64-unknown-linux-gnu/bin/cargo test
```

Note: use the direct rustup path if your shell has a conflicting `cargo` proxy (e.g. from an IDE).
