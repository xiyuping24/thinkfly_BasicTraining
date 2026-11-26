#pragma once
#include <Eigen/Geometry>
#include <stdexcept>

namespace fast_lio {
// At rest the accelerometer measures UP in IMU coordinates. The initial map
// has Z up and keeps the IMU origin at zero; this is a rotation, not an AGL offset.
inline Eigen::Quaterniond gravityAlignedRotation(const Eigen::Vector3d& mean_acc) {
  if (!mean_acc.allFinite() || mean_acc.norm() < 1e-6)
    throw std::invalid_argument("invalid acceleration for gravity alignment");
  return Eigen::Quaterniond::FromTwoVectors(mean_acc.normalized(),
                                           Eigen::Vector3d::UnitZ()).normalized();
}
}  // namespace fast_lio
