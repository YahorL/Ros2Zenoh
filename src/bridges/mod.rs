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
