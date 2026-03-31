//! Integration tests: real message flow through the bridge.
//!
//! Requirements:
//!   - ROS2 Jazzy must be installed and sourced
//!   - Run tests sequentially to avoid ROS2 context conflicts:
//!
//!     source /opt/ros/jazzy/setup.bash
//!     cargo test --test integration -- --test-threads=1
//!
//! Optionally isolate from other ROS2 nodes on the network:
//!
//!     ROS_DOMAIN_ID=99 cargo test --test integration -- --test-threads=1

use std::time::Duration;

use flatbuffers::FlatBufferBuilder;
use futures::StreamExt;
use r2r::QosProfile;
use ros2zenoh::{BridgeRunner, ImuBridge, OdometryBridge, TwistBridge};
use tokio::time::{sleep, timeout};

fn local_zenoh() -> zenoh::Config {
    zenoh::Config::default()
}

/// Sleep long enough for ROS2 DDS peer discovery and Zenoh setup to complete.
async fn wait_for_discovery() {
    sleep(Duration::from_millis(800)).await;
}

// ── Test 1: ROS2 → Zenoh ─────────────────────────────────────────────────────
//
// Publishes an Odometry message on a ROS2 topic, expects to receive it as a
// FlatBuffer on the corresponding Zenoh key.

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn test_ros2_odometry_reaches_zenoh() {
    const ROS_TOPIC: &str = "/ros2zenoh_itest/odom_out";
    const ZENOH_KEY: &str = "ros2zenoh_itest/odom_out";

    // Start bridge in a separate OS thread with its own tokio runtime.
    // BridgeRunner::run() is not Send (r2r has raw C pointers), so tokio::spawn
    // cannot be used — a dedicated thread sidesteps that requirement entirely.
    std::thread::spawn(|| {
        tokio::runtime::Runtime::new()
            .unwrap()
            .block_on(async {
                BridgeRunner::new()
                    .with_node_name("itest_bridge_odom_r2z")
                    .ros_to_zenoh::<OdometryBridge>(ROS_TOPIC, ZENOH_KEY)
                    .run(local_zenoh())
                    .await
                    .ok();
            });
    });

    // Open the Zenoh subscriber first so it is ready before we publish.
    let session = zenoh::open(local_zenoh()).await.expect("zenoh open");
    let zenoh_sub = session
        .declare_subscriber(ZENOH_KEY)
        .await
        .expect("zenoh subscribe");

    // Create a ROS2 publisher on a separate node.
    let ctx = r2r::Context::create().expect("r2r context");
    let mut node = r2r::Node::create(ctx, "itest_odom_publisher", "").expect("r2r node");
    let ros_pub = node
        .create_publisher::<r2r::nav_msgs::msg::Odometry>(ROS_TOPIC, QosProfile::default())
        .expect("ros publisher");
    // r2r nodes need to be spun to process DDS traffic.
    std::thread::spawn(move || loop {
        node.spin_once(Duration::from_millis(100));
    });

    wait_for_discovery().await;

    // Publish a ROS2 message with known values.
    let mut msg = r2r::nav_msgs::msg::Odometry::default();
    msg.header.stamp.sec = 42;
    msg.header.stamp.nanosec = 500;
    msg.header.frame_id = "odom".to_string();
    msg.child_frame_id = "base_link".to_string();
    msg.pose.pose.position.x = 3.14;
    msg.pose.pose.position.y = 2.71;
    msg.pose.pose.orientation.w = 1.0;
    msg.twist.twist.linear.x = 0.5;
    msg.twist.twist.angular.z = 0.1;
    ros_pub.publish(&msg).expect("ros publish");

    // Wait for the Zenoh side to receive it.
    let sample = timeout(Duration::from_secs(5), zenoh_sub.recv_async())
        .await
        .expect("timed out: no Zenoh message received within 5 s")
        .expect("zenoh recv error");

    // Decode the FlatBuffer and verify the values match.
    let bytes = sample.payload().to_bytes();
    let odom = flatbuffers::root::<ros2zenoh::Odometry_generated::Odometry>(&bytes)
        .expect("invalid Odometry FlatBuffer");

    let stamp = odom.header().unwrap().stamp().unwrap();
    assert_eq!(stamp.sec(), 42, "stamp.sec");
    assert_eq!(stamp.nanosec(), 500, "stamp.nanosec");
    assert_eq!(
        odom.header().unwrap().frame_id().unwrap().bytes(),
        b"odom",
        "frame_id"
    );
    assert_eq!(
        odom.child_frame_id().unwrap().bytes(),
        b"base_link",
        "child_frame_id"
    );

    let pos = odom.pose().unwrap().pose().unwrap().position().unwrap();
    assert!((pos.x() - 3.14).abs() < 1e-6, "position.x");
    assert!((pos.y() - 2.71).abs() < 1e-6, "position.y");

    let lin = odom.twist().unwrap().twist().unwrap().linear().unwrap();
    assert!((lin.x() - 0.5).abs() < 1e-6, "linear.x");

    let ang = odom.twist().unwrap().twist().unwrap().angular().unwrap();
    assert!((ang.z() - 0.1).abs() < 1e-6, "angular.z");
}

// ── Test 2: ROS2 → Zenoh (IMU) ───────────────────────────────────────────────
//
// Same direction, different message type.

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn test_ros2_imu_reaches_zenoh() {
    const ROS_TOPIC: &str = "/ros2zenoh_itest/imu_out";
    const ZENOH_KEY: &str = "ros2zenoh_itest/imu_out";

    std::thread::spawn(|| {
        tokio::runtime::Runtime::new()
            .unwrap()
            .block_on(async {
                BridgeRunner::new()
                    .with_node_name("itest_bridge_imu_r2z")
                    .ros_to_zenoh::<ImuBridge>(ROS_TOPIC, ZENOH_KEY)
                    .run(local_zenoh())
                    .await
                    .ok();
            });
    });

    let session = zenoh::open(local_zenoh()).await.expect("zenoh open");
    let zenoh_sub = session
        .declare_subscriber(ZENOH_KEY)
        .await
        .expect("zenoh subscribe");

    let ctx = r2r::Context::create().expect("r2r context");
    let mut node = r2r::Node::create(ctx, "itest_imu_publisher", "").expect("r2r node");
    let ros_pub = node
        .create_publisher::<r2r::sensor_msgs::msg::Imu>(ROS_TOPIC, QosProfile::default())
        .expect("ros publisher");
    std::thread::spawn(move || loop {
        node.spin_once(Duration::from_millis(100));
    });

    wait_for_discovery().await;

    let mut msg = r2r::sensor_msgs::msg::Imu::default();
    msg.header.stamp.sec = 10;
    msg.header.frame_id = "imu_link".to_string();
    msg.orientation.w = 1.0;
    msg.angular_velocity.z = 0.3;
    msg.linear_acceleration.x = 0.1;
    msg.linear_acceleration.z = 9.81;
    ros_pub.publish(&msg).expect("ros publish");

    let sample = timeout(Duration::from_secs(5), zenoh_sub.recv_async())
        .await
        .expect("timed out: no Zenoh IMU message within 5 s")
        .expect("zenoh recv error");

    let bytes = sample.payload().to_bytes();
    let imu = flatbuffers::root::<ros2zenoh::Imu_generated::Imu>(&bytes)
        .expect("invalid Imu FlatBuffer");

    assert_eq!(imu.header().unwrap().stamp().unwrap().sec(), 10, "stamp.sec");
    assert_eq!(
        imu.header().unwrap().frame_id().unwrap().bytes(),
        b"imu_link",
        "frame_id"
    );
    assert!((imu.orientation().unwrap().w() - 1.0).abs() < 1e-9, "orientation.w");
    assert!((imu.angular_velocity().unwrap().z() - 0.3).abs() < 1e-9, "angular_velocity.z");
    assert!((imu.linear_acceleration().unwrap().z() - 9.81).abs() < 1e-6, "linear_acceleration.z");
}

// ── Test 3: Zenoh → ROS2 ─────────────────────────────────────────────────────
//
// Publishes a Twist FlatBuffer on Zenoh, expects to receive it as a ROS2
// message on the corresponding topic.

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn test_zenoh_twist_reaches_ros2() {
    const ROS_TOPIC: &str = "/ros2zenoh_itest/cmd_vel_in";
    const ZENOH_KEY: &str = "ros2zenoh_itest/cmd_vel_in";

    // Create the ROS2 subscriber before starting the bridge so it is already
    // announced on DDS when the bridge's publisher comes online.
    let ctx = r2r::Context::create().expect("r2r context");
    let mut node = r2r::Node::create(ctx, "itest_twist_subscriber", "").expect("r2r node");
    let mut ros_sub = node
        .subscribe::<r2r::geometry_msgs::msg::Twist>(ROS_TOPIC, QosProfile::default())
        .expect("ros subscriber");
    std::thread::spawn(move || loop {
        node.spin_once(Duration::from_millis(100));
    });

    // Start bridge.
    std::thread::spawn(|| {
        tokio::runtime::Runtime::new()
            .unwrap()
            .block_on(async {
                BridgeRunner::new()
                    .with_node_name("itest_bridge_twist_z2r")
                    .zenoh_to_ros::<TwistBridge>(ZENOH_KEY, ROS_TOPIC)
                    .run(local_zenoh())
                    .await
                    .ok();
            });
    });

    wait_for_discovery().await;

    // Build and publish a Twist FlatBuffer on the Zenoh side.
    let session = zenoh::open(local_zenoh()).await.expect("zenoh open");
    let zenoh_pub = session
        .declare_publisher(ZENOH_KEY)
        .await
        .expect("zenoh publisher");

    let bytes = {
        let mut b = FlatBufferBuilder::with_capacity(128);
        let linear = ros2zenoh::Vector3_generated::Vector3::create(
            &mut b,
            &ros2zenoh::Vector3_generated::Vector3Args {
                x: 2.0,
                y: 0.0,
                z: 0.0,
            },
        );
        let angular = ros2zenoh::Vector3_generated::Vector3::create(
            &mut b,
            &ros2zenoh::Vector3_generated::Vector3Args {
                x: 0.0,
                y: 0.0,
                z: 1.5,
            },
        );
        let twist = ros2zenoh::Twist_generated::Twist::create(
            &mut b,
            &ros2zenoh::Twist_generated::TwistArgs {
                linear: Some(linear),
                angular: Some(angular),
            },
        );
        b.finish(twist, None);
        b.finished_data().to_vec()
    };

    zenoh_pub.put(bytes).await.expect("zenoh put");

    // Wait for the ROS2 side to receive it.
    let ros_msg = timeout(Duration::from_secs(5), ros_sub.next())
        .await
        .expect("timed out: no ROS2 Twist message within 5 s")
        .expect("ros subscriber stream ended");

    assert!((ros_msg.linear.x - 2.0).abs() < 1e-9, "linear.x");
    assert!((ros_msg.linear.y - 0.0).abs() < 1e-9, "linear.y");
    assert!((ros_msg.angular.z - 1.5).abs() < 1e-9, "angular.z");
}
