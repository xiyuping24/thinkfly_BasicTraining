#include "mid360_scan.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <memory>
#include <sstream>
#include <stdexcept>

#include <gazebo/physics/Link.hh>
#include <gazebo/physics/Model.hh>
#include <gazebo/physics/World.hh>
#include <gazebo/physics/ode/ODECollision.hh>
#include <gazebo/ode/ode.h>

namespace training_gazebo
{
namespace
{
constexpr std::size_t kSamplesPerScan = 3000;
constexpr double kRangeMin = 0.10;
constexpr double kRangeMax = 30.0;

struct Surface
{
  dGeomID geometry;
  float reflectivity;
};

// The classroom has only seven collision geometries. Use Gazebo's actual ODE
// shapes so moving a wall or adding a model also moves its lidar returns.
void collect_surfaces(const gazebo::physics::ModelPtr & model, std::vector<Surface> & surfaces)
{
  for (const auto & link : model->GetLinks()) {
    for (const auto & collision : link->GetCollisions()) {
      auto ode = boost::dynamic_pointer_cast<gazebo::physics::ODECollision>(collision);
      if (ode && ode->GetCollisionId()) {
        surfaces.push_back({ode->GetCollisionId(), static_cast<float>(ode->GetLaserRetro())});
      }
    }
  }
  for (const auto & nested : model->NestedModels()) {
    collect_surfaces(nested, surfaces);
  }
}
}  // namespace

Mid360Scan::Mid360Scan(const std::string & pattern)
{
  std::ifstream input(pattern);
  if (!input) {
    throw std::runtime_error("Cannot open Mid360 scan pattern " + pattern);
  }
  std::string row;
  std::getline(input, row);  // CSV header
  const double radians = std::acos(-1.0) / 180.0;
  while (std::getline(input, row)) {
    std::replace(row.begin(), row.end(), ',', ' ');
    std::istringstream values(row);
    double time, azimuth, zenith;
    if (!(values >> time >> azimuth >> zenith)) {
      throw std::runtime_error("Invalid row in Mid360 scan pattern " + pattern);
    }
    const double yaw = azimuth * radians;
    const double polar = zenith * radians;
    directions_.emplace_back(std::sin(polar) * std::cos(yaw), std::sin(polar) * std::sin(yaw),
                             std::cos(polar));
  }
  if (directions_.empty()) {
    throw std::runtime_error("Empty Mid360 scan pattern " + pattern);
  }
}

std::vector<Hit> Mid360Scan::measure(const gazebo::physics::ModelPtr & carrier,
                                    const gazebo::physics::LinkPtr & sensor)
{
  std::vector<Surface> surfaces;
  for (const auto & model : carrier->GetWorld()->Models()) {
    if (model != carrier) {
      collect_surfaces(model, surfaces);
    }
  }
  // Called on the physics update thread. This standalone ray never participates
  // in vehicle dynamics and all aircraft links are omitted from the hit set.
  std::unique_ptr<dxGeom, decltype(&dGeomDestroy)> ray(dCreateRay(nullptr, kRangeMax), dGeomDestroy);
  dGeomRaySetClosestHit(ray.get(), 1);
  const auto pose = sensor->WorldPose();
  const auto & origin = pose.Pos();
  std::vector<Hit> hits;
  hits.reserve(kSamplesPerScan);
  for (std::size_t i = 0; i < kSamplesPerScan; ++i) {
    const auto & local = directions_[next_];
    next_ = (next_ + 1) % directions_.size();
    const auto world_dir = pose.Rot().RotateVector(local);
    dGeomRaySet(ray.get(), origin.X(), origin.Y(), origin.Z(),
                world_dir.X(), world_dir.Y(), world_dir.Z());
    double range = kRangeMax;
    float intensity = 0;
    for (const auto & surface : surfaces) {
      dContactGeom hit;
      if (dCollide(ray.get(), surface.geometry, 1, &hit, sizeof(hit)) && hit.depth < range) {
        range = hit.depth;
        intensity = surface.reflectivity;
      }
    }
    if (range > kRangeMin && range < kRangeMax) {
      hits.push_back({static_cast<float>(local.X() * range), static_cast<float>(local.Y() * range),
                      static_cast<float>(local.Z() * range), intensity});
    }
  }
  return hits;
}
}  // namespace training_gazebo
