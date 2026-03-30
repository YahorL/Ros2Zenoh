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
