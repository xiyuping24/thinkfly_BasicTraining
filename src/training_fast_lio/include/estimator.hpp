#pragma once

#include <memory>
#include <vector>
#include <Eigen/Geometry>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace fast_lio {

using Cloud = pcl::PointCloud<pcl::PointXYZI>;

struct Settings {
  double scan_voxel = 0.1;
  double map_voxel = 0.1;
  double cube_length = 200.0;
  double detection_range = 30.0;
  int iterations = 3;
  bool gravity_align = true;
  bool estimate_extrinsic = false;
  double gyro_noise = 0.1, accel_noise = 0.1;
  double gyro_bias_noise = 0.0001, accel_bias_noise = 0.0001;
  Eigen::Isometry3d imu_from_lidar = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d body_from_lidar = Eigen::Isometry3d::Identity();
};

struct ImuSample {
  double time;
  Eigen::Vector3d acceleration;
  Eigen::Vector3d angular_velocity;
};

struct Estimate {
  Eigen::Isometry3d world_from_body;
  Eigen::Isometry3d body_from_lidar;
  Eigen::Vector3d body_velocity;
  Eigen::Vector3d body_angular_velocity;
  Eigen::Matrix<double, 6, 6, Eigen::RowMajor> pose_covariance;
  Cloud::ConstPtr downsampled;
};

class Estimator {
 public:
  explicit Estimator(const Settings &settings);
  ~Estimator();
  // The last IMU sample is interpolated to the instantaneous Gazebo scan time.
  bool update(const Cloud::ConstPtr &scan, const std::vector<ImuSample> &imu, Estimate &out);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace fast_lio
