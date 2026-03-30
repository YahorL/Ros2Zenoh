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
