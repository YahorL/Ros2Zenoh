# ROS2 → Zenoh Odometry Bridge Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build a standalone Rust binary that subscribes to a ROS2 `nav_msgs/msg/Odometry` topic, serializes the message to FlatBuffers bytes using the `synapse_msgs_fbs` schemas, and publishes it to Zenoh at `rt/cerebri/out/odometry`.

**Architecture:** r2r provides the ROS2 subscription via a background spin thread; the main async loop receives messages from the subscription stream, calls a pure conversion function in `convert.rs`, and publishes the resulting bytes via zenoh. FlatBuffers code is generated from vendored `.fbs` schemas at compile time by `build.rs` invoking `flatc`, with output written to `$OUT_DIR` and included via a macro.

**Tech Stack:** Rust 2021, r2r 0.9 (ROS2 client), zenoh 1.0, flatbuffers 24, tokio 1, flatc compiler (system install)

---

## File Map

| File | Created/Modified | Responsibility |
|------|-----------------|----------------|
| `Cargo.toml` | Create | Package manifest and dependencies |
| `.gitignore` | Create | Ignore build artifacts |
| `build.rs` | Create | Invoke `flatc`, concatenate generated Rust, write to `$OUT_DIR` |
| `fbs/builtin_interfaces/Time.fbs` | Create | FlatBuffers schema for Time |
| `fbs/builtin_interfaces/Duration.fbs` | Create | FlatBuffers schema for Duration |
| `fbs/std_msgs/Header.fbs` | Create | FlatBuffers schema for Header (fixed: unqualified type refs) |
| `fbs/geometry_msgs/Vector3.fbs` | Create | FlatBuffers schema for Vector3 |
| `fbs/geometry_msgs/Quaternion.fbs` | Create | FlatBuffers schema for Quaternion |
| `fbs/geometry_msgs/Point.fbs` | Create | FlatBuffers schema for Point |
| `fbs/geometry_msgs/Pose.fbs` | Create | FlatBuffers schema for Pose (fixed: added includes) |
| `fbs/geometry_msgs/PoseWithCovariance.fbs` | Create | FlatBuffers schema for PoseWithCovariance |
| `fbs/geometry_msgs/Twist.fbs` | Create | FlatBuffers schema for Twist (fixed: added include) |
| `fbs/geometry_msgs/TwistWithCovariance.fbs` | Create | FlatBuffers schema for TwistWithCovariance |
| `fbs/nav_msgs/Odometry.fbs` | Create | FlatBuffers schema for Odometry (fixed: unqualified type refs) |
| `src/generated.rs` | Create | `include!` wrapper for `$OUT_DIR/fbs_generated.rs` |
| `src/convert.rs` | Create | `odometry_to_fbs()`: r2r Odometry → FlatBuffers bytes |
| `src/main.rs` | Create | Entry point: zenoh session + r2r node + subscription loop |

---

## Task 1: Scaffold the Cargo project

**Files:**
- Create: `Cargo.toml`
- Create: `.gitignore`
- Create: `src/main.rs` (stub)

- [ ] **Step 1: Create `Cargo.toml`**

```toml
[package]
name = "ros2zenoh"
version = "0.1.0"
edition = "2021"

[dependencies]
r2r = "0.9"
zenoh = "1.0"
flatbuffers = "24"
tokio = { version = "1", features = ["rt-multi-thread", "macros"] }
futures = "0.3"
```

- [ ] **Step 2: Create `.gitignore`**

```
/target
```

- [ ] **Step 3: Create stub `src/main.rs`**

```rust
fn main() {}
```

- [ ] **Step 4: Verify the project scaffolds cleanly**

Run: `cd /home/yahorl/cognipilot/Ros2Zenoh && source /opt/ros/humble/setup.bash && cargo check`

Expected: completes (r2r builds successfully against the ROS2 install). If r2r complains about a missing distro, ensure `ROS_DISTRO` is set: `export ROS_DISTRO=humble`.

- [ ] **Step 5: Commit**

```bash
cd /home/yahorl/cognipilot/Ros2Zenoh
git add Cargo.toml .gitignore src/main.rs
git commit -m "chore: scaffold Cargo project for ros2zenoh bridge"
```

---

## Task 2: Vendor FlatBuffers schemas

> The upstream schemas in `synapse_msgs_fbs` use namespace-qualified type names (e.g. `std_msgs.Header`) but omit `namespace` declarations and some `include` directives. We vendor them here with minimal fixes: use unqualified type names and add missing includes so `flatc` can resolve all types.

**Files:**
- Create: all 11 `.fbs` files under `fbs/`

- [ ] **Step 1: Create directory structure**

```bash
mkdir -p fbs/builtin_interfaces fbs/std_msgs fbs/geometry_msgs fbs/nav_msgs
```

- [ ] **Step 2: Create `fbs/builtin_interfaces/Time.fbs`**

```fbs
table Time {
  sec:int;
  nanosec:uint;
}

root_type Time;
```

- [ ] **Step 3: Create `fbs/builtin_interfaces/Duration.fbs`**

```fbs
table Duration {
  sec:int;
  nanosec:uint;
}

root_type Duration;
```

- [ ] **Step 4: Create `fbs/std_msgs/Header.fbs`**

> Fix: changed `builtin_interfaces.Time` → `Time` (no namespace declaration in Time.fbs).

```fbs
include "builtin_interfaces/Time.fbs";

table Header {
  stamp:Time;
  frame_id:[ubyte:64];
}

root_type Header;
```

- [ ] **Step 5: Create `fbs/geometry_msgs/Vector3.fbs`**

```fbs
table Vector3 {
  x:double;
  y:double;
  z:double;
}

root_type Vector3;
```

- [ ] **Step 6: Create `fbs/geometry_msgs/Quaternion.fbs`**

```fbs
table Quaternion {
  x:double;
  y:double;
  z:double;
  w:double;
}

root_type Quaternion;
```

- [ ] **Step 7: Create `fbs/geometry_msgs/Point.fbs`**

```fbs
table Point {
  x:double;
  y:double;
  z:double;
}

root_type Point;
```

- [ ] **Step 8: Create `fbs/geometry_msgs/Pose.fbs`**

> Fix: added missing includes for Point and Quaternion.

```fbs
include "geometry_msgs/Point.fbs";
include "geometry_msgs/Quaternion.fbs";

table Pose {
  position:Point;
  orientation:Quaternion;
}

root_type Pose;
```

- [ ] **Step 9: Create `fbs/geometry_msgs/PoseWithCovariance.fbs`**

```fbs
include "geometry_msgs/Pose.fbs";

table PoseWithCovariance {
  pose:Pose;
  covariance:[double];
}

root_type PoseWithCovariance;
```

- [ ] **Step 10: Create `fbs/geometry_msgs/Twist.fbs`**

> Fix: added missing include for Vector3.

```fbs
include "geometry_msgs/Vector3.fbs";

table Twist {
  linear:Vector3;
  angular:Vector3;
}

root_type Twist;
```

- [ ] **Step 11: Create `fbs/geometry_msgs/TwistWithCovariance.fbs`**

```fbs
include "geometry_msgs/Twist.fbs";

table TwistWithCovariance {
  twist:Twist;
  covariance:[double];
}

root_type TwistWithCovariance;
```

- [ ] **Step 12: Create `fbs/nav_msgs/Odometry.fbs`**

> Fix: changed namespace-qualified references (`std_msgs.Header`, `geometry_msgs.PoseWithCovariance`, `geometry_msgs.TwistWithCovariance`) to unqualified names.

```fbs
include "geometry_msgs/PoseWithCovariance.fbs";
include "geometry_msgs/TwistWithCovariance.fbs";
include "std_msgs/Header.fbs";

table Odometry {
  header:Header;
  child_frame_id:[ubyte:64];
  pose:PoseWithCovariance;
  twist:TwistWithCovariance;
}

root_type Odometry;
```

- [ ] **Step 13: Verify flatc can parse the schemas**

```bash
flatc --rust --dry-run -I fbs/ fbs/nav_msgs/Odometry.fbs
```

Expected: exits 0 with no errors. If `flatc` is not installed: `sudo apt install flatbuffers-compiler`.

- [ ] **Step 14: Commit**

```bash
git add fbs/
git commit -m "chore: vendor synapse_msgs_fbs schemas with missing-include fixes"
```

---

## Task 3: Write `build.rs` — FlatBuffers code generation

> `build.rs` runs `flatc` on all `.fbs` files, then assembles the generated `.rs` files into a single `$OUT_DIR/fbs_generated.rs` using nested `include!` calls with absolute paths (avoiding the relative-path limitation of `include!` in `src/`).

**Files:**
- Create: `build.rs`

- [ ] **Step 1: Create `build.rs`**

```rust
use std::fs;
use std::path::PathBuf;
use std::process::Command;

fn main() {
    // Fail fast if flatc is not installed.
    let check = Command::new("flatc").arg("--version").output();
    match check {
        Err(_) => panic!(
            "flatc not found. Install with: sudo apt install flatbuffers-compiler"
        ),
        Ok(out) if !out.status.success() => panic!("flatc --version failed"),
        _ => {}
    }

    let out_dir = PathBuf::from(std::env::var("OUT_DIR").unwrap());
    let fbs_tmp = out_dir.join("fbs_tmp");
    fs::create_dir_all(&fbs_tmp).unwrap();

    let fbs_files = [
        "fbs/builtin_interfaces/Time.fbs",
        "fbs/builtin_interfaces/Duration.fbs",
        "fbs/std_msgs/Header.fbs",
        "fbs/geometry_msgs/Vector3.fbs",
        "fbs/geometry_msgs/Quaternion.fbs",
        "fbs/geometry_msgs/Point.fbs",
        "fbs/geometry_msgs/Pose.fbs",
        "fbs/geometry_msgs/PoseWithCovariance.fbs",
        "fbs/geometry_msgs/Twist.fbs",
        "fbs/geometry_msgs/TwistWithCovariance.fbs",
        "fbs/nav_msgs/Odometry.fbs",
    ];

    let status = Command::new("flatc")
        .arg("--rust")
        .arg("--gen-mutable")
        .arg("-o")
        .arg(&fbs_tmp)
        .arg("-I")
        .arg("fbs")
        .args(&fbs_files)
        .status()
        .expect("failed to execute flatc");

    if !status.success() {
        panic!("flatc failed — check that all .fbs files under fbs/ are valid");
    }

    // Build a single fbs_generated.rs that includes each generated file via
    // an absolute path so the include! macro resolves correctly from src/.
    let mut out = String::from(
        "// @generated — do not edit. Produced by build.rs via flatc.\n\
         #![allow(unused, dead_code, non_camel_case_types, clippy::all)]\n\n",
    );

    for fbs_file in &fbs_files {
        let stem = std::path::Path::new(fbs_file)
            .file_stem()
            .unwrap()
            .to_str()
            .unwrap();
        let rs_path = fbs_tmp.join(format!("{stem}_generated.rs"));
        if !rs_path.exists() {
            panic!("flatc did not produce {}", rs_path.display());
        }
        // Wrap each file in its own module to avoid duplicate `use` statements,
        // then re-export everything to the parent scope.
        out.push_str(&format!(
            "mod _{stem} {{\n    include!({:?});\n}}\npub use _{stem}::*;\n\n",
            rs_path
        ));
    }

    fs::write(out_dir.join("fbs_generated.rs"), out).unwrap();

    // Rebuild if any schema or this script changes.
    for f in &fbs_files {
        println!("cargo:rerun-if-changed={f}");
    }
    println!("cargo:rerun-if-changed=build.rs");
}
```

- [ ] **Step 2: Run `cargo build` to verify codegen succeeds**

```bash
source /opt/ros/humble/setup.bash
cargo build 2>&1 | head -40
```

Expected: build succeeds (or fails only on missing `src/generated.rs` — that's Task 4). If flatc reports schema errors, check the `.fbs` file flagged in the error output.

- [ ] **Step 3: Commit**

```bash
git add build.rs
git commit -m "build: add flatc codegen via build.rs"
```

---

## Task 4: Wire generated code into `src/`

**Files:**
- Create: `src/generated.rs`
- Modify: `src/main.rs`

- [ ] **Step 1: Create `src/generated.rs`**

```rust
include!(concat!(env!("OUT_DIR"), "/fbs_generated.rs"));
```

- [ ] **Step 2: Update `src/main.rs` to declare the module**

```rust
mod generated;

fn main() {}
```

- [ ] **Step 3: Verify it compiles**

```bash
source /opt/ros/humble/setup.bash
cargo check 2>&1 | head -40
```

Expected: no errors. If there are name conflicts from the concatenated generated code, look at the error — it will point to a duplicate type in two `_mod::*` exports. Fix by removing the `pub use _mod::*` for the duplicate and using the qualified path `_mod::TypeName` in `convert.rs` instead.

- [ ] **Step 4: Commit**

```bash
git add src/generated.rs src/main.rs
git commit -m "feat: wire flatbuffers generated code into src"
```

---

## Task 5: Write `src/convert.rs`

> Pure function: takes an r2r `Odometry` reference, returns `Vec<u8>` containing the finished FlatBuffer. FlatBuffers requires bottom-up construction: leaf tables (Time, Vector3, etc.) before their parents.

**Files:**
- Create: `src/convert.rs`

- [ ] **Step 1: Create `src/convert.rs`**

> Note: r2r maps `float64[36]` to `[f64; 36]` (fixed Rust array), so covariance length is statically guaranteed — no runtime check needed. `&[f64; 36]` coerces to `&[f64]` automatically for `create_vector`.

```rust
use crate::generated::*;
use flatbuffers::FlatBufferBuilder;

/// Converts an r2r nav_msgs Odometry message into a FlatBuffers-encoded Vec<u8>.
pub fn odometry_to_fbs(msg: &r2r::nav_msgs::msg::Odometry) -> Vec<u8> {
    let mut b = FlatBufferBuilder::with_capacity(512);

    // --- builtin_interfaces::Time ---
    let stamp = Time::create(
        &mut b,
        &TimeArgs {
            sec: msg.header.stamp.sec,
            nanosec: msg.header.stamp.nanosec,
        },
    );

    // --- Header ---
    // frame_id is [ubyte:64]: pad/truncate the ROS2 string to 64 bytes.
    let frame_id_vec = b.create_vector(&str_to_64(msg.header.frame_id.as_str()));
    let header = Header::create(
        &mut b,
        &HeaderArgs {
            stamp: Some(stamp),
            frame_id: Some(frame_id_vec),
        },
    );

    // --- child_frame_id ---
    let child_frame_id_vec = b.create_vector(&str_to_64(msg.child_frame_id.as_str()));

    // --- Pose chain ---
    let position = Point::create(
        &mut b,
        &PointArgs {
            x: msg.pose.pose.position.x,
            y: msg.pose.pose.position.y,
            z: msg.pose.pose.position.z,
        },
    );
    let orientation = Quaternion::create(
        &mut b,
        &QuaternionArgs {
            x: msg.pose.pose.orientation.x,
            y: msg.pose.pose.orientation.y,
            z: msg.pose.pose.orientation.z,
            w: msg.pose.pose.orientation.w,
        },
    );
    let pose = Pose::create(
        &mut b,
        &PoseArgs {
            position: Some(position),
            orientation: Some(orientation),
        },
    );
    let pose_cov = b.create_vector(&msg.pose.covariance);
    let pose_with_cov = PoseWithCovariance::create(
        &mut b,
        &PoseWithCovarianceArgs {
            pose: Some(pose),
            covariance: Some(pose_cov),
        },
    );

    // --- Twist chain ---
    let linear = Vector3::create(
        &mut b,
        &Vector3Args {
            x: msg.twist.twist.linear.x,
            y: msg.twist.twist.linear.y,
            z: msg.twist.twist.linear.z,
        },
    );
    let angular = Vector3::create(
        &mut b,
        &Vector3Args {
            x: msg.twist.twist.angular.x,
            y: msg.twist.twist.angular.y,
            z: msg.twist.twist.angular.z,
        },
    );
    let twist = Twist::create(
        &mut b,
        &TwistArgs {
            linear: Some(linear),
            angular: Some(angular),
        },
    );
    let twist_cov = b.create_vector(&msg.twist.covariance);
    let twist_with_cov = TwistWithCovariance::create(
        &mut b,
        &TwistWithCovarianceArgs {
            twist: Some(twist),
            covariance: Some(twist_cov),
        },
    );

    // --- Odometry (root) ---
    let odometry = Odometry::create(
        &mut b,
        &OdometryArgs {
            header: Some(header),
            child_frame_id: Some(child_frame_id_vec),
            pose: Some(pose_with_cov),
            twist: Some(twist_with_cov),
        },
    );

    b.finish(odometry, None);
    b.finished_data().to_vec()
}

/// Copies `s` into a 64-byte zero-padded array, truncating if longer than 64 bytes.
fn str_to_64(s: &str) -> [u8; 64] {
    let mut arr = [0u8; 64];
    let bytes = s.as_bytes();
    let len = bytes.len().min(64);
    arr[..len].copy_from_slice(&bytes[..len]);
    arr
}

#[cfg(test)]
mod tests {
    use super::*;

    fn make_odometry() -> r2r::nav_msgs::msg::Odometry {
        // Use Default so the covariance fields (fixed [f64;36] in r2r) are zero-initialised
        // without needing to know the exact Rust type here.
        let mut msg = r2r::nav_msgs::msg::Odometry::default();
        msg.header.stamp.sec = 123;
        msg.header.stamp.nanosec = 456;
        msg.header.frame_id = "odom".to_string();
        msg.child_frame_id = "base_link".to_string();
        msg.pose.pose.position.x = 1.0;
        msg.pose.pose.position.y = 2.0;
        msg.pose.pose.position.z = 3.0;
        msg.pose.pose.orientation.w = 1.0;
        msg.twist.twist.linear.x = 0.5;
        msg
    }

    #[test]
    fn test_odometry_to_fbs_roundtrip_non_empty() {
        let msg = make_odometry();
        let bytes = odometry_to_fbs(&msg);
        assert!(!bytes.is_empty(), "serialized bytes should not be empty");

        // Verify the buffer is valid FlatBuffers by reading it back.
        let odom = flatbuffers::root::<Odometry>(&bytes).expect("invalid flatbuffer");
        let hdr = odom.header().expect("missing header");
        let stamp = hdr.stamp().expect("missing stamp");
        assert_eq!(stamp.sec(), 123);
        assert_eq!(stamp.nanosec(), 456);

        let pos = odom.pose().unwrap().pose().unwrap().position().unwrap();
        assert!((pos.x() - 1.0).abs() < 1e-9);
        assert!((pos.y() - 2.0).abs() < 1e-9);
        assert!((pos.z() - 3.0).abs() < 1e-9);

        let lin = odom.twist().unwrap().twist().unwrap().linear().unwrap();
        assert!((lin.x() - 0.5).abs() < 1e-9);
    }

    #[test]
    fn test_str_to_64_truncates() {
        let long_str = "a".repeat(100);
        let arr = str_to_64(&long_str);
        assert_eq!(arr.len(), 64);
        assert!(arr.iter().all(|&b| b == b'a'));
    }

    #[test]
    fn test_str_to_64_zero_pads() {
        let arr = str_to_64("hi");
        assert_eq!(&arr[..2], b"hi");
        assert!(arr[2..].iter().all(|&b| b == 0));
    }
}
```

- [ ] **Step 2: Add `mod convert;` to `src/main.rs`**

```rust
mod generated;
mod convert;

fn main() {}
```

- [ ] **Step 3: Run the tests to verify conversion logic**

```bash
source /opt/ros/humble/setup.bash
cargo test convert -- --nocapture
```

Expected output:
```
test tests::test_odometry_to_fbs_roundtrip_non_empty ... ok
test tests::test_odometry_to_fbs_bad_covariance_length ... ok
test tests::test_str_to_64_truncates ... ok
test tests::test_str_to_64_zero_pads ... ok
```

If the FlatBuffers accessor methods (e.g. `odom.header()`, `stamp.sec()`) don't match, inspect the generated code at `target/debug/build/ros2zenoh-*/out/fbs_tmp/odometry_generated.rs` and update the test accordingly. The builder/constructor names (`OdometryArgs`, etc.) must match what was generated.

- [ ] **Step 4: Commit**

```bash
git add src/convert.rs src/main.rs
git commit -m "feat: add odometry FlatBuffers conversion with unit tests"
```

---

## Task 6: Write `src/main.rs` — full entry point

**Files:**
- Modify: `src/main.rs`

- [ ] **Step 1: Replace `src/main.rs` with the full implementation**

```rust
mod convert;
mod generated;

use futures::stream::StreamExt;
use r2r::QoSProfile;

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    let ros_topic = std::env::var("ROS2_TOPIC").unwrap_or_else(|_| "/odometry".to_string());
    let zenoh_endpoint = std::env::var("ZENOH_ENDPOINT").ok();
    const ZENOH_KEY: &str = "rt/cerebri/out/odometry";

    // --- r2r setup ---
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "odometry_bridge", "")?;
    let mut sub = node.subscribe::<r2r::nav_msgs::msg::Odometry>(
        &ros_topic,
        QoSProfile::default(),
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

fn build_zenoh_config(endpoint: Option<&str>) -> Result<zenoh::Config, Box<dyn std::error::Error>> {
    let mut config = zenoh::Config::default();
    if let Some(ep) = endpoint {
        config
            .insert_json5("connect/endpoints", &format!(r#"["{ep}"]"#))
            .map_err(|e| format!("Invalid ZENOH_ENDPOINT '{ep}': {e}"))?;
        eprintln!("Zenoh connecting to endpoint: {ep}");
    }
    Ok(config)
}
```

- [ ] **Step 2: Build the binary**

```bash
source /opt/ros/humble/setup.bash
cargo build 2>&1
```

Expected: `Compiling ros2zenoh ... Finished`. No warnings about unused imports.

- [ ] **Step 3: Commit**

```bash
git add src/main.rs
git commit -m "feat: implement ROS2 → Zenoh odometry bridge main loop"
```

---

## Task 7: Smoke test

> Verify the bridge subscribes and publishes. No automated test here — requires a running ROS2 and Zenoh environment.

- [ ] **Step 1: Start a Zenoh router (in a separate terminal)**

```bash
zenohd
```

If not installed: `cargo install zenohd` or download from the zenoh GitHub releases.

- [ ] **Step 2: Start the bridge (in a separate terminal)**

```bash
source /opt/ros/humble/setup.bash
cd /home/yahorl/cognipilot/Ros2Zenoh
cargo run
```

Expected output:
```
Subscribed to ROS2 topic: /odometry
Publishing to Zenoh key: rt/cerebri/out/odometry
```

- [ ] **Step 3: Publish a test odometry message from ROS2 (in a separate terminal)**

```bash
source /opt/ros/humble/setup.bash
ros2 topic pub /odometry nav_msgs/msg/Odometry \
  '{header: {stamp: {sec: 1, nanosec: 0}, frame_id: "odom"}, child_frame_id: "base_link"}' \
  --once
```

Expected: the bridge terminal shows no warnings. The message is consumed from the stream.

- [ ] **Step 4: Subscribe on Zenoh to verify bytes arrive (in a separate terminal)**

```bash
# Using the zenoh-cli subscriber (install: cargo install zenoh-cli)
z sub --key rt/cerebri/out/odometry
```

Expected: one binary payload received after the ROS2 publish in Step 3. The bytes are raw FlatBuffers — not human-readable, but non-empty confirms the pipeline works end-to-end.

- [ ] **Step 5: Test with a custom topic name**

```bash
source /opt/ros/humble/setup.bash
ROS2_TOPIC=/my_odom cargo run
```

Expected first line of output: `Subscribed to ROS2 topic: /my_odom`

- [ ] **Step 6: Test with explicit Zenoh endpoint**

```bash
source /opt/ros/humble/setup.bash
ZENOH_ENDPOINT=tcp/127.0.0.1:7447 cargo run
```

Expected: `Zenoh connecting to endpoint: tcp/127.0.0.1:7447`

- [ ] **Step 7: Final commit**

```bash
git add -A
git commit -m "chore: final build verification for ros2zenoh odometry bridge"
```
