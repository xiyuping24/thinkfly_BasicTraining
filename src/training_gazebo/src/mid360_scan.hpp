#pragma once

#include <array>
#include <cstddef>
#include <string>
#include <vector>

#include <gazebo/physics/PhysicsTypes.hh>
#include <ignition/math/Vector3.hh>

namespace training_gazebo
{
// Sensor-frame x, y, z and surface laser retroreflectivity (float32).
using Hit = std::array<float, 4>;

class Mid360Scan
{
public:
  explicit Mid360Scan(const std::string & pattern);
  std::vector<Hit> measure(const gazebo::physics::ModelPtr & carrier,
                           const gazebo::physics::LinkPtr & sensor);

private:
  std::vector<ignition::math::Vector3d> directions_;
  std::size_t next_ = 0;
};
}  // namespace training_gazebo
