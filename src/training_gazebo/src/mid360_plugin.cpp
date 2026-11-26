#include "mid360_scan.hpp"

#include <algorithm>
#include <functional>
#include <memory>

#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/Model.hh>
#include <gazebo/physics/PhysicsEngine.hh>
#include <gazebo/physics/World.hh>
#include <gazebo_ros/node.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

namespace training_gazebo
{
class Mid360Plugin : public gazebo::ModelPlugin
{
public:
  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    node_ = gazebo_ros::Node::Get(sdf);
    carrier_ = model;
    sensor_ = carrier_->GetLink("mid360_link");
    if (!sensor_ || carrier_->GetWorld()->Physics()->GetType() != "ode") {
      RCLCPP_ERROR(node_->get_logger(), "Mid360 requires mid360_link and the ODE physics engine");
      return;
    }
    scan_ = std::make_unique<Mid360Scan>(sdf->Get<std::string>("pattern"));
    publisher_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("/scan_pc2", 5);
    update_ = gazebo::event::Events::ConnectWorldUpdateBegin(
      std::bind(&Mid360Plugin::on_update, this, std::placeholders::_1));
  }

private:
  void on_update(const gazebo::common::UpdateInfo & info)
  {
    if (info.simTime >= last_scan_ &&
        info.simTime - last_scan_ < gazebo::common::Time(0, 100000000)) {
      return;
    }
    last_scan_ = info.simTime;
    const auto hits = scan_->measure(carrier_, sensor_);
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.stamp.sec = info.simTime.sec;
    cloud.header.stamp.nanosec = info.simTime.nsec;
    cloud.header.frame_id = "mid360_link";
    cloud.height = 1;
    cloud.is_dense = true;
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    using Field = sensor_msgs::msg::PointField;
    modifier.setPointCloud2Fields(4, "x", 1, Field::FLOAT32, "y", 1, Field::FLOAT32,
                                 "z", 1, Field::FLOAT32, "intensity", 1, Field::FLOAT32);
    modifier.resize(hits.size());
    if (!hits.empty()) {
      sensor_msgs::PointCloud2Iterator<float> point(cloud, "x");
      for (const auto & hit : hits) {
        std::copy(hit.begin(), hit.end(), &point[0]);
        ++point;
      }
    }
    publisher_->publish(cloud);
  }

  gazebo_ros::Node::SharedPtr node_;
  gazebo::physics::ModelPtr carrier_;
  gazebo::physics::LinkPtr sensor_;
  std::unique_ptr<Mid360Scan> scan_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
  gazebo::common::Time last_scan_;
  gazebo::event::ConnectionPtr update_;
};
GZ_REGISTER_MODEL_PLUGIN(Mid360Plugin)
}  // namespace training_gazebo
