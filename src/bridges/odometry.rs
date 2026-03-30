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
            &crate::PoseWithCovariance_generated::PoseWithCovarianceArgs {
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
            &crate::TwistWithCovariance_generated::TwistWithCovarianceArgs {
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
