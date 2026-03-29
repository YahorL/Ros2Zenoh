# ROS2 → Zenoh Odometry Bridge — Design Spec

**Date:** 2026-03-29
**Status:** Approved

## Overview

A one-way Rust bridge that subscribes to a ROS2 `nav_msgs/msg/Odometry` topic, serializes the message using FlatBuffers (schemas from `synapse_msgs_fbs`), and publishes the raw bytes to a Zenoh key expression following the CogniPilot synapse naming convention.

This is a standalone Rust binary acting as a ROS2 node, replacing the need for the existing C++ `synapse_ros` protobuf/UDP bridge for the odometry path.

## Project Structure

```
Ros2Zenoh/
├── Cargo.toml
├── build.rs                        # invokes flatc, generates Rust from .fbs
├── fbs/                            # vendored schemas from synapse_msgs_fbs
│   ├── builtin_interfaces/
│   │   ├── Time.fbs
│   │   └── Duration.fbs
│   ├── std_msgs/
│   │   └── Header.fbs
│   ├── geometry_msgs/
│   │   ├── Vector3.fbs
│   │   ├── Quaternion.fbs
│   │   ├── Pose.fbs
│   │   ├── PoseWithCovariance.fbs
│   │   ├── Twist.fbs
│   │   └── TwistWithCovariance.fbs
│   └── nav_msgs/
│       └── Odometry.fbs
└── src/
    ├── main.rs                     # node entry point, wires r2r + zenoh
    ├── convert.rs                  # ROS2 msg → FlatBuffers conversion
    └── generated/                  # flatc output, gitignored
        └── nav_msgs/
            └── odometry_generated.rs
```

## Dependencies

| Crate | Purpose |
|-------|---------|
| `r2r` | ROS2 subscription (wraps rcl via FFI) |
| `zenoh` | Zenoh publish |
| `flatbuffers` | FlatBuffers runtime serialization |
| `tokio` | Async runtime (required by r2r) |

## Data Flow

```
ROS2 /odometry (nav_msgs/msg/Odometry)
  ↓  r2r subscription
  ↓  convert.rs: ros2_to_fbs(msg) → Vec<u8>
  ↓  zenoh publisher.put(bytes)
     key: "rt/cerebri/out/odometry"
```

### Field Mapping

| ROS2 field | FlatBuffers field |
|------------|-------------------|
| `header.stamp.sec` / `nanosec` | `builtin_interfaces::Time` |
| `header.frame_id` | `[ubyte:64]` fixed array |
| `child_frame_id` | `[ubyte:64]` fixed array |
| `pose.pose.position` | `geometry_msgs::Point` |
| `pose.pose.orientation` | `geometry_msgs::Quaternion` |
| `pose.covariance[36]` | `[double]` |
| `twist.twist.linear` | `geometry_msgs::Vector3` |
| `twist.twist.angular` | `geometry_msgs::Vector3` |
| `twist.covariance[36]` | `[double]` |

## Build Process

`build.rs` invokes:
```
flatc --rust --gen-mutable -o src/generated/ -I fbs/ fbs/nav_msgs/Odometry.fbs
```

- Fails the build with a clear error if `flatc` is not installed
- The include chain (`-I fbs/`) resolves all transitive `.fbs` dependencies

`src/generated/` is gitignored — regenerated on every build.

## Configuration

Runtime configuration via environment variables:

| Env var | Default | Purpose |
|---------|---------|---------|
| `ZENOH_ENDPOINT` | *(empty — zenoh multicast discovery)* | e.g. `tcp/192.0.2.1:7447` |
| `ROS2_TOPIC` | `/odometry` | ROS2 topic to subscribe |

## Error Handling

- **Zenoh or r2r init failure:** fatal — process exits with error log
- **Per-message conversion error** (e.g. covariance array wrong length): log warning, skip message, keep running
- **Zenoh put failure:** log warning, keep running
- **Reconnection:** delegated to zenoh and r2r internals — no explicit retry logic needed

## Out of Scope

- Bidirectional bridging (Zenoh → ROS2) — deferred to a future iteration
- Bridging other message types — this design covers `nav_msgs/Odometry` only
- TLS / Zenoh authentication configuration
