#pragma once
#include <Eigen/Geometry>

namespace fast_lio {
// T_AB maps coordinates in B into A. Mounting describes the LiDAR origin;
// FAST-LIO's independent T_IL still describes LiDAR -> internal IMU.
inline Eigen::Isometry3d rigidTransform(const Eigen::Vector3d& xyz,
                                       const Eigen::Vector3d& rpy) {
  Eigen::Isometry3d out = Eigen::Isometry3d::Identity();
  out.linear() = (Eigen::AngleAxisd(rpy.z(), Eigen::Vector3d::UnitZ()) *
                  Eigen::AngleAxisd(rpy.y(), Eigen::Vector3d::UnitY()) *
                  Eigen::AngleAxisd(rpy.x(), Eigen::Vector3d::UnitX())).toRotationMatrix();
  out.translation() = xyz;
  return out;
}

inline Eigen::Isometry3d bodyFromImu(const Eigen::Isometry3d& body_from_lidar,
                                    const Eigen::Matrix3d& imu_from_lidar_rotation,
                                    const Eigen::Vector3d& imu_from_lidar_translation) {
  Eigen::Isometry3d imu_from_lidar = Eigen::Isometry3d::Identity();
  imu_from_lidar.linear() = imu_from_lidar_rotation;
  imu_from_lidar.translation() = imu_from_lidar_translation;
  return body_from_lidar * imu_from_lidar.inverse();
}

inline Eigen::Isometry3d worldFromBody(const Eigen::Matrix3d& world_from_imu_rotation,
                                      const Eigen::Vector3d& world_imu_position,
                                      const Eigen::Isometry3d& body_from_imu) {
  Eigen::Isometry3d world_from_imu = Eigen::Isometry3d::Identity();
  world_from_imu.linear() = world_from_imu_rotation;
  world_from_imu.translation() = world_imu_position;
  return world_from_imu * body_from_imu.inverse();
}

inline Eigen::Vector3d bodyLinearVelocity(const Eigen::Matrix3d& world_from_body_rotation,
                                         const Eigen::Vector3d& world_imu_velocity,
                                         const Eigen::Vector3d& body_angular_velocity,
                                         const Eigen::Vector3d& body_imu_position) {
  // v_I = v_B + omega x (p_I-p_B); remove the moving IMU's lever arm.
  return world_from_body_rotation.transpose() * world_imu_velocity -
         body_angular_velocity.cross(body_imu_position);
}

inline Eigen::Matrix<double, 6, 6> bodyPoseJacobian(
    const Eigen::Matrix3d& world_from_imu_rotation,
    const Eigen::Isometry3d& body_from_imu) {
  const Eigen::Vector3d lever_imu =
      body_from_imu.linear().transpose() * body_from_imu.translation();
  Eigen::Matrix3d skew;
  skew << 0, -lever_imu.z(), lever_imu.y(),
          lever_imu.z(), 0, -lever_imu.x(),
          -lever_imu.y(), lever_imu.x(), 0;
  // IKFoM error order is [world position, IMU-local rotation]. ROS pose
  // covariance uses [world position, rotation about the world fixed axes].
  Eigen::Matrix<double, 6, 6> jacobian = Eigen::Matrix<double, 6, 6>::Identity();
  jacobian.topRightCorner<3, 3>() = world_from_imu_rotation * skew;
  jacobian.bottomRightCorner<3, 3>() = world_from_imu_rotation;
  return jacobian;
}
}  // namespace fast_lio
