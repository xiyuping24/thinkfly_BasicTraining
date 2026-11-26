// This is an advanced implementation of the algorithm described in the
// following paper:
//   J. Zhang and S. Singh. LOAM: Lidar Odometry and Mapping in Real-time.
//     Robotics: Science and Systems Conference (RSS). Berkeley, CA, July 2014.

// Modifier: Livox               dev@livoxtech.com

// Copyright 2013, Ji Zhang, Carnegie Mellon University
// Further contributions copyright (c) 2016, Southwest Research Institute
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
// 1. Redistributions of source code must retain the above copyright notice,
//    this list of conditions and the following disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright notice,
//    this list of conditions and the following disclaimer in the documentation
//    and/or other materials provided with the distribution.
// 3. Neither the name of the copyright holder nor the names of its
//    contributors may be used to endorse or promote products derived from this
//    software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.
#include <algorithm>
#include <cmath>
#include <omp.h>
#include <pcl/filters/voxel_grid.h>
#include "body_frame_transform.h"
#include "estimator.hpp"
#include "gravity_alignment.h"
#include "ikd-Tree/ikd_Tree.h"
#include "use-ikfom.hpp"

namespace fast_lio {
using Filter = esekfom::esekf<state_ikfom, 12, input_ikfom>;
using Point = pcl::PointXYZI;
using Tree = KD_TREE<Point>;
using Observation = esekfom::dyn_share_datastruct<double>;

struct Estimator::Impl {
  explicit Impl(const Settings &config) : settings(config) {
    voxel.setLeafSize(config.scan_voxel, config.scan_voxel, config.scan_voxel);
    tree.set_downsample_param(config.map_voxel);
    double limit[23];
    std::fill_n(limit, 23, 0.001);
    filter.init_dyn_share(get_f, df_dx, df_dw,
        [this](state_ikfom &s, Observation &data) { observe(s, data); },
        config.iterations, limit);
    noise.diagonal() << Eigen::Vector3d::Constant(config.gyro_noise),
        Eigen::Vector3d::Constant(config.accel_noise),
        Eigen::Vector3d::Constant(config.gyro_bias_noise),
        Eigen::Vector3d::Constant(config.accel_bias_noise);
  }

  Settings settings;
  Tree tree;
  Filter filter;
  Eigen::Matrix<double, 12, 12> noise = Eigen::Matrix<double, 12, 12>::Zero();
  pcl::VoxelGrid<Point> voxel;
  Cloud::Ptr scan{new Cloud};
  std::vector<Tree::PointVector> neighbors;
  std::vector<Eigen::Vector4f> planes;
  std::vector<unsigned char> selected;
  Eigen::Vector3d acc_sum = Eigen::Vector3d::Zero(), gyro_sum = Eigen::Vector3d::Zero();
  size_t init_count = 0;
  double accel_scale = 1.0;
  bool initialized = false, map_initialized = false;
  BoxPointType bounds{};
  ImuSample last;

  void initialize(const std::vector<ImuSample> &samples) {
    for (const auto &imu : samples) {
      gyro_sum += imu.angular_velocity;
      acc_sum += imu.acceleration;
      ++init_count;
    }
    if (init_count < 10 || acc_sum.norm() < 1e-6) return;
    const Eigen::Vector3d mean_acc = acc_sum / init_count;
    accel_scale = 9.81 / mean_acc.norm();
    auto state = filter.get_x();
    state.bg = gyro_sum / init_count;
    state.grav = S2(-9.81 * mean_acc.normalized());
    if (settings.gravity_align) {
      state.rot = SO3(gravityAlignedRotation(mean_acc));
      state.grav = S2(Eigen::Vector3d(0, 0, -9.81));
    }
    state.offset_R_L_I = settings.imu_from_lidar.linear();
    state.offset_T_L_I = settings.imu_from_lidar.translation();
    filter.change_x(state);
    Filter::cov covariance = Filter::cov::Identity();
    covariance.diagonal().segment<6>(6).setConstant(1e-5);
    covariance.diagonal().segment<3>(15).setConstant(1e-4);
    covariance.diagonal().segment<3>(18).setConstant(1e-3);
    covariance.diagonal().segment<2>(21).setConstant(1e-5);
    filter.change_P(covariance);
    last = samples.back();
    initialized = true;
  }

  void predict(const std::vector<ImuSample> &samples) {
    for (const auto &imu : samples) {
      double dt = imu.time - last.time;
      if (dt <= 0.0) continue;
      input_ikfom input;
      input.gyro = (last.angular_velocity + imu.angular_velocity) * 0.5;
      input.acc = (last.acceleration + imu.acceleration) * (0.5 * accel_scale);
      filter.predict(dt, noise, input);
      last = imu;
    }
  }

  static Point to_world(const Point &point, const state_ikfom &s) {
    const Eigen::Vector3d local(point.x, point.y, point.z);
    const Eigen::Vector3d world = s.rot * (s.offset_R_L_I * local + s.offset_T_L_I) + s.pos;
    Point out = point;
    out.getVector3fMap() = world.cast<float>();
    return out;
  }

  // Slide the local map cube when the LiDAR comes within 1.5 ranges of an edge.
  void segment(const Eigen::Vector3d &origin) {
    const double length = settings.cube_length, range = settings.detection_range;
    if (!map_initialized) {
      for (int i = 0; i < 3; ++i) {
        bounds.vertex_min[i] = origin[i] - length * 0.5;
        bounds.vertex_max[i] = origin[i] + length * 0.5;
      }
      map_initialized = true;
      return;
    }
    const double shift = std::max(0.45 * (length - 3 * range), 0.5 * range);
    auto next = bounds;
    std::vector<BoxPointType> removed;
    for (int i = 0; i < 3; ++i) {
      auto slab = bounds;
      if (origin[i] - bounds.vertex_min[i] <= 1.5 * range) {
        next.vertex_min[i] -= shift;
        next.vertex_max[i] -= shift;
        slab.vertex_min[i] = next.vertex_max[i];
        removed.push_back(slab);
      } else if (bounds.vertex_max[i] - origin[i] <= 1.5 * range) {
        next.vertex_min[i] += shift;
        next.vertex_max[i] += shift;
        slab.vertex_max[i] = next.vertex_min[i];
        removed.push_back(slab);
      }
    }
    if (!removed.empty()) {
      bounds = next;
      Tree::PointVector old;
      tree.acquire_removed_points(old);
      tree.Delete_Point_Boxes(removed);
    }
  }

  // Five nearest map points define the FAST-LIO point-to-plane observation.
  void observe(state_ikfom &s, Observation &data) {
    #pragma omp parallel for num_threads(2)
    for (int i = 0; i < static_cast<int>(scan->size()); ++i) {
      const auto &point = (*scan)[i];
      const Point world = to_world(point, s);
      auto &near = neighbors[i];
      if (data.converge) {
        std::vector<float> distance(5);
        tree.Nearest_Search(world, 5, near, distance);
        selected[i] = near.size() == 5 && distance.back() <= 5.0f;
      }
      if (!selected[i]) continue;
      Eigen::Matrix<float, 5, 3> a;
      for (int j = 0; j < 5; ++j) a.row(j) = near[j].getVector3fMap().transpose();
      const Eigen::Vector3f coeff = a.colPivHouseholderQr().solve(
          -Eigen::Matrix<float, 5, 1>::Ones());
      const float norm = coeff.norm();
      selected[i] = false;
      if (!std::isfinite(norm) || norm < 1e-6f) continue;
      const Eigen::Vector3f normal = coeff / norm;
      const float offset = 1.0f / norm;
      if (((a * normal).array() + offset).abs().maxCoeff() > 0.1f) continue;
      const float residual = normal.dot(world.getVector3fMap()) + offset;
      const float weight = 1.0f - 0.9f * std::abs(residual) /
                                     std::sqrt(point.getVector3fMap().norm());
      if (weight > 0.9f) {
        selected[i] = true;
        planes[i] << normal, residual;
      }
    }
    const auto count = std::count(selected.begin(), selected.end(), 1);
    if (!count) { data.valid = false; return; }
    data.h_x = Eigen::MatrixXd::Zero(count, 12);
    data.h.resize(count);
    int row = 0;
    for (size_t i = 0; i < scan->size(); ++i) {
      if (!selected[i]) continue;
      const Eigen::Vector3d p = (*scan)[i].getVector3fMap().cast<double>();
      const Eigen::Vector3d n = planes[i].head<3>().cast<double>();
      const Eigen::Vector3d n_imu = s.rot.conjugate() * n;
      const Eigen::Vector3d p_imu = s.offset_R_L_I * p + s.offset_T_L_I;
      data.h_x.block<1,3>(row, 0) = n.transpose();
      data.h_x.block<1,3>(row, 3) = p_imu.cross(n_imu).transpose();
      if (settings.estimate_extrinsic) {
        data.h_x.block<1,3>(row, 6) = p.cross(s.offset_R_L_I.conjugate() * n_imu).transpose();
        data.h_x.block<1,3>(row, 9) = n_imu.transpose();
      }
      data.h(row++) = -planes[i][3];
    }
  }

  void insert(const state_ikfom &state) {
    Tree::PointVector voxel_points, other_points;
    const float leaf = settings.map_voxel;
    for (size_t i = 0; i < scan->size(); ++i) {
      Point point = to_world((*scan)[i], state);
      auto &near = neighbors[i];
      const Eigen::Vector3f xyz = point.getVector3fMap();
      Eigen::Vector3f center = ((xyz.array() / leaf).floor() + 0.5f) * leaf;
      if (!near.empty() && ((near.front().getVector3fMap() - center).array().abs() >
                            0.5f * leaf).all()) {
        other_points.push_back(point);
        continue;
      }
      const float dist = (xyz - center).squaredNorm();
      if (near.size() < 5 || std::none_of(near.begin(), near.end(), [&](const Point &p) {
            return (p.getVector3fMap() - center).squaredNorm() < dist;
          })) voxel_points.push_back(point);
    }
    tree.Add_Points(voxel_points, true);
    tree.Add_Points(other_points, false);
  }
};

Estimator::Estimator(const Settings &settings) : impl_(std::make_unique<Impl>(settings)) {}
Estimator::~Estimator() = default;

bool Estimator::update(const Cloud::ConstPtr &cloud, const std::vector<ImuSample> &imu,
                       Estimate &out) {
  auto &e = *impl_;
  if (imu.empty()) return false;
  if (!e.initialized) { e.initialize(imu); return false; }
  e.predict(imu);
  e.voxel.setInputCloud(cloud);
  e.voxel.filter(*e.scan);
  if (e.scan->size() < 5) return false;
  auto state = e.filter.get_x();
  e.segment(state.pos + state.rot * state.offset_T_L_I);
  if (!e.tree.Root_Node) {
    Tree::PointVector points;
    for (const auto &p : *e.scan) points.push_back(e.to_world(p, state));
    e.tree.Build(points);
    return false;
  }
  e.neighbors.resize(e.scan->size());
  e.planes.resize(e.scan->size());
  e.selected.assign(e.scan->size(), 0);
  double solve_time = 0.0;
  e.filter.update_iterated_dyn_share_modified(0.001, solve_time);
  state = e.filter.get_x();
  e.insert(state);
  const auto body_from_imu = bodyFromImu(e.settings.body_from_lidar,
      state.offset_R_L_I.matrix(), state.offset_T_L_I);
  out.world_from_body = worldFromBody(state.rot.matrix(), state.pos, body_from_imu);
  out.body_from_lidar = e.settings.body_from_lidar;
  out.body_angular_velocity = body_from_imu.linear() * (imu.back().angular_velocity - state.bg);
  out.body_velocity = bodyLinearVelocity(out.world_from_body.linear(), state.vel,
      out.body_angular_velocity, body_from_imu.translation());
  const auto jacobian = bodyPoseJacobian(state.rot.matrix(), body_from_imu);
  out.pose_covariance = jacobian * e.filter.get_P().topLeftCorner<6, 6>() * jacobian.transpose();
  out.downsampled = e.scan;
  return true;
}
}  // namespace fast_lio
