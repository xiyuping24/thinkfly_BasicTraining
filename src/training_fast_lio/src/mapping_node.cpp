#include <algorithm>
#include <cmath>
#include <deque>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <pcl/common/transforms.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include "body_frame_transform.h"
#include "estimator.hpp"

namespace fast_lio {
using CloudMsg = sensor_msgs::msg::PointCloud2;
using ImuMsg = sensor_msgs::msg::Imu;

class MappingNode : public rclcpp::Node {
 public:
  MappingNode() : Node("laserMapping"), tf_(*this) {
    const auto lidar_topic = declare_parameter("common.lid_topic", "/scan_pc2");
    const auto imu_topic = declare_parameter("common.imu_topic", "/livox/imu_stable");
    if (declare_parameter("preprocess.lidar_type", 4) != 4)
      throw std::invalid_argument("Gazebo instantaneous XYZI scans require preprocess.lidar_type=4");
    blind_ = declare_parameter("preprocess.blind", 0.15);
    settings_.scan_voxel = declare_parameter("filter_size_surf", 0.1);
    settings_.map_voxel = declare_parameter("filter_size_map", 0.1);
    settings_.iterations = declare_parameter("max_iteration", 3);
    settings_.detection_range = declare_parameter("mapping.det_range", 30.0);
    settings_.cube_length = declare_parameter("cube_side_length", 200.0);
    settings_.gravity_align = declare_parameter("mapping.gravity_align", true);
    settings_.estimate_extrinsic = declare_parameter("mapping.extrinsic_est_en", false);
    settings_.gyro_noise = declare_parameter("mapping.gyr_cov", 0.1);
    settings_.accel_noise = declare_parameter("mapping.acc_cov", 0.1);
    settings_.gyro_bias_noise = declare_parameter("mapping.b_gyr_cov", 0.0001);
    settings_.accel_bias_noise = declare_parameter("mapping.b_acc_cov", 0.0001);
    if (blind_ < 0 || settings_.map_voxel <= 0 || settings_.scan_voxel <= 0 ||
        settings_.iterations < 1 || settings_.detection_range <= 0 ||
        settings_.cube_length <= 3 * settings_.detection_range)
      throw std::invalid_argument("invalid blind range, voxel sizes, iterations or local map bounds");
    const auto rot = array_parameter("mapping.extrinsic_R", {1,0,0, 0,1,0, 0,0,1});
    const auto trans = array_parameter("mapping.extrinsic_T", {0,0,0});
    settings_.imu_from_lidar.linear() =
        Eigen::Map<const Eigen::Matrix<double,3,3,Eigen::RowMajor>>(rot.data());
    settings_.imu_from_lidar.translation() = Eigen::Map<const Eigen::Vector3d>(trans.data());
    const auto xyz = array_parameter("publish.lidar_in_body_xyz", {0,0,0.1});
    const auto rpy = array_parameter("publish.lidar_in_body_rpy", {0,0,0});
    settings_.body_from_lidar = rigidTransform(Eigen::Map<const Eigen::Vector3d>(xyz.data()),
                                               Eigen::Map<const Eigen::Vector3d>(rpy.data()));
    publish_world_ = declare_parameter("publish.scan_publish_en", true);
    publish_body_ = declare_parameter("publish.scan_bodyframe_pub_en", true);
    dense_ = declare_parameter("publish.dense_publish_en", true);
    if (declare_parameter("publish.path_en", false))
      path_pub_ = create_publisher<nav_msgs::msg::Path>("/path", 1);
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/Odometry", 10);
    world_pub_ = create_publisher<CloudMsg>("/cloud_registered", 3);
    body_pub_ = create_publisher<CloudMsg>("/cloud_registered_body", 3);
    estimator_ = std::make_unique<Estimator>(settings_);
    lidar_sub_ = create_subscription<CloudMsg>(lidar_topic, rclcpp::SensorDataQoS().keep_last(8),
        [this](CloudMsg::ConstSharedPtr msg) { on_cloud(std::move(msg)); });
    imu_sub_ = create_subscription<ImuMsg>(imu_topic, rclcpp::SensorDataQoS().keep_last(400),
        [this](ImuMsg::ConstSharedPtr msg) { on_imu(*msg); });
    RCLCPP_INFO(get_logger(), "FAST-LIO2 waiting for %s and %s", lidar_topic.c_str(), imu_topic.c_str());
  }

 private:
  std::vector<double> array_parameter(const std::string &name, std::vector<double> values) {
    auto result = declare_parameter(name, values);
    if (result.size() != values.size() ||
        !std::all_of(result.begin(), result.end(), [](double x) { return std::isfinite(x); }))
      throw std::invalid_argument(name + " has invalid length or non-finite entries");
    return result;
  }

  void reset() {
    RCLCPP_WARN(get_logger(), "Sensor time moved backwards, restarting local estimation");
    scans_.clear();
    imus_.clear();
    path_.poses.clear();
    last_cloud_ = last_imu_ = -1.0;
    estimator_ = std::make_unique<Estimator>(settings_);
  }

  void on_cloud(CloudMsg::ConstSharedPtr msg) {
    const double stamp = rclcpp::Time(msg->header.stamp).seconds();
    if (stamp < last_cloud_) reset();
    if (stamp == last_cloud_) return;
    last_cloud_ = stamp;
    scans_.push_back(std::move(msg));
    if (scans_.size() > 12) scans_.pop_front();
    drain();
  }

  void on_imu(const ImuMsg &msg) {
    const double stamp = rclcpp::Time(msg.header.stamp).seconds();
    const auto &a = msg.linear_acceleration;
    const auto &w = msg.angular_velocity;
    ImuSample sample{stamp, {a.x, a.y, a.z}, {w.x, w.y, w.z}};
    if (!sample.acceleration.allFinite() || !sample.angular_velocity.allFinite()) return;
    if (stamp < last_imu_) reset();
    if (stamp == last_imu_) return;
    last_imu_ = stamp;
    imus_.push_back(sample);
    if (imus_.size() > 2000) imus_.pop_front();
    drain();
  }

  void drain() {
    while (!scans_.empty() && !imus_.empty()) {
      const auto msg = scans_.front();
      const double end = rclcpp::Time(msg->header.stamp).seconds();
      if (imus_.back().time < end) return;
      scans_.pop_front();
      if (imus_.front().time > end) continue;
      std::vector<ImuSample> samples;
      while (!imus_.empty() && imus_.front().time <= end) {
        samples.push_back(imus_.front());
        imus_.pop_front();
      }
      if (samples.back().time < end) {
        const auto &left = samples.back();
        const auto &right = imus_.front();
        const double ratio = (end - left.time) / (right.time - left.time);
        samples.push_back({end, left.acceleration + ratio * (right.acceleration - left.acceleration),
                                left.angular_velocity + ratio * (right.angular_velocity - left.angular_velocity)});
      }
      Cloud::Ptr scan(new Cloud);
      pcl::fromROSMsg(*msg, *scan);
      const auto invalid = [this](const auto &p) {
        return !p.getVector3fMap().allFinite() || p.getVector3fMap().squaredNorm() < blind_ * blind_;
      };
      scan->erase(std::remove_if(scan->begin(), scan->end(), invalid), scan->end());
      scan->is_dense = true;
      Estimate output;
      if (estimator_->update(scan, samples, output)) publish(msg->header.stamp, scan, output);
    }
  }

  void send_cloud(const rclcpp::Publisher<CloudMsg>::SharedPtr &pub, const Cloud &scan,
                  const Eigen::Isometry3d &transform, const std_msgs::msg::Header &header) {
    Cloud transformed;
    pcl::transformPointCloud(scan, transformed, transform.matrix().cast<float>().eval());
    CloudMsg msg;
    pcl::toROSMsg(transformed, msg);
    msg.header = header;
    pub->publish(msg);
  }

  void publish(const builtin_interfaces::msg::Time &stamp, const Cloud::ConstPtr &scan,
               const Estimate &state) {
    nav_msgs::msg::Odometry odom;
    odom.header.frame_id = "camera_init";
    odom.child_frame_id = "body";
    odom.header.stamp = stamp;
    const auto &p = state.world_from_body.translation();
    const Eigen::Quaterniond q(state.world_from_body.linear());
    auto &pose = odom.pose.pose;
    pose.position.x = p.x(); pose.position.y = p.y(); pose.position.z = p.z();
    pose.orientation.x = q.x(); pose.orientation.y = q.y();
    pose.orientation.z = q.z(); pose.orientation.w = q.w();
    std::copy_n(state.pose_covariance.data(), 36, odom.pose.covariance.begin());
    const auto &v = state.body_velocity;
    const auto &w = state.body_angular_velocity;
    auto &twist = odom.twist.twist;
    twist.linear.x = v.x(); twist.linear.y = v.y(); twist.linear.z = v.z();
    twist.angular.x = w.x(); twist.angular.y = w.y(); twist.angular.z = w.z();
    odom_pub_->publish(odom);
    geometry_msgs::msg::TransformStamped transform;
    transform.header = odom.header;
    transform.child_frame_id = odom.child_frame_id;
    auto &t = transform.transform.translation;
    t.x = p.x(); t.y = p.y(); t.z = p.z();
    transform.transform.rotation = pose.orientation;
    tf_.sendTransform(transform);
    if (path_pub_ && (++path_count_ % 10 == 0)) {
      geometry_msgs::msg::PoseStamped point;
      point.header = path_.header = odom.header;
      point.pose = pose;
      path_.poses.push_back(point);
      path_pub_->publish(path_);
    }
    if (!publish_world_) return;
    if (world_pub_->get_subscription_count()) {
      send_cloud(world_pub_, dense_ ? *scan : *state.downsampled,
                 state.world_from_body * state.body_from_lidar, odom.header);
    }
    if (publish_body_ && body_pub_->get_subscription_count()) {
      auto header = odom.header;
      header.frame_id = "body";
      send_cloud(body_pub_, *scan, state.body_from_lidar, header);
    }
  }

  Settings settings_;
  std::unique_ptr<Estimator> estimator_;
  std::deque<CloudMsg::ConstSharedPtr> scans_;
  std::deque<ImuSample> imus_;
  double blind_, last_cloud_ = -1.0, last_imu_ = -1.0;
  bool publish_body_, publish_world_, dense_;
  unsigned path_count_ = 0;
  nav_msgs::msg::Path path_;
  tf2_ros::TransformBroadcaster tf_;
  rclcpp::Subscription<CloudMsg>::SharedPtr lidar_sub_;
  rclcpp::Subscription<ImuMsg>::SharedPtr imu_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<CloudMsg>::SharedPtr world_pub_, body_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
};

}  // namespace fast_lio

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<fast_lio::MappingNode>());
  rclcpp::shutdown();
  return 0;
}
