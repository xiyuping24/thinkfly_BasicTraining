//
// Created by lfc on 2021/2/28.
//

#include "livox_laser_simulation/livox_points_plugin.h"
#include <ros/ros.h>
#include <sensor_msgs/PointCloud.h>
#include <sensor_msgs/point_cloud_conversion.h>
#include <gazebo/physics/Model.hh>
#include <gazebo/physics/MultiRayShape.hh>
#include <gazebo/physics/PhysicsEngine.hh>
#include <gazebo/physics/World.hh>
#include <gazebo/sensors/RaySensor.hh>
#include <gazebo/transport/Node.hh>
#include "livox_laser_simulation/csv_reader.hpp"
#include "livox_laser_simulation/livox_ode_multiray_shape.h"
#include <sdf/sdf_config.h>

namespace gazebo {

GZ_REGISTER_SENSOR_PLUGIN(LivoxPointsPlugin)

LivoxPointsPlugin::LivoxPointsPlugin() {}

LivoxPointsPlugin::~LivoxPointsPlugin() {}

void convertDataToRotateInfo(const std::vector<std::vector<double>> &datas, std::vector<AviaRotateInfo> &avia_infos) {
    avia_infos.reserve(datas.size());
    double deg_2_rad = M_PI / 180.0;
    for (auto &data : datas) {
        if (data.size() == 3) {
            avia_infos.emplace_back();
            avia_infos.back().time = data[0];
            avia_infos.back().azimuth = data[1] * deg_2_rad;
            avia_infos.back().zenith = data[2] * deg_2_rad - M_PI_2;  //转化成标准的右手系角度
        } else {
            ROS_INFO_STREAM("data size is not 3!");
        }
    }
}

void LivoxPointsPlugin::Load(gazebo::sensors::SensorPtr _parent, sdf::ElementPtr sdf) {
    std::vector<std::vector<double>> datas;
    // std::string file_name = sdf->Get<std::string>("csv_file_name");
    // ROS_INFO_STREAM("load csv file name:" << file_name);
    // if (!CsvReader::ReadCsvFile(file_name, datas)) {
    //     ROS_INFO_STREAM("cannot get csv file!" << file_name << "will return !");
    //     return;
    // }
    // 修改的版本
    std::string csv_file_name = sdf->Get<std::string>("csv_file_name");
    {
        ROS_INFO_STREAM("load csv file name:" << csv_file_name);
    }
    std::string resolved_csv_file_name = sdf::findFile(csv_file_name, true, true);
    if (resolved_csv_file_name.empty())
    {
        ROS_INFO_STREAM("cannot resolve csv file!" << csv_file_name << "will return !");
        return;
    }   
    if (!CsvReader::ReadCsvFile(resolved_csv_file_name, datas)) {
        ROS_INFO_STREAM("cannot get csv file!" << resolved_csv_file_name << "will return !");
        return;
    }


    
    sdfPtr = sdf;
    auto rayElem = sdfPtr->GetElement("ray");
    auto rangeElem = rayElem->GetElement("range");

    int argc = 0;
    char **argv = nullptr;
    auto curr_scan_topic = sdf->Get<std::string>("ros_topic");
    ROS_INFO_STREAM("ros topic name:" << curr_scan_topic);
    ros::init(argc, argv, curr_scan_topic);
    rosNode.reset(new ros::NodeHandle);
    rosPointPub = rosNode->advertise<sensor_msgs::PointCloud2>(curr_scan_topic, 2);

    raySensor = _parent;

    aviaInfos.clear();
    convertDataToRotateInfo(datas, aviaInfos);
    ROS_INFO_STREAM("scan info size:" << aviaInfos.size());
    maxPointSize = aviaInfos.size();

    if (maxPointSize == 0) {
        ROS_ERROR("Mid360 scan pattern contains no valid ray directions");
        return;
    }
    RayPlugin::Load(_parent, sdfPtr);
    auto physics = world->Physics();
    laserCollision = physics->CreateCollision("multiray", _parent->ParentName());
    laserCollision->SetName("ray_sensor_collision");
    laserCollision->SetRelativePose(_parent->Pose());
    laserCollision->SetInitialRelativePose(_parent->Pose());
    rayShape.reset(new gazebo::physics::LivoxOdeMultiRayShape(laserCollision));
    laserCollision->SetShape(rayShape);
    samplesStep = sdfPtr->Get<int>("samples");
    downSample = sdfPtr->Get<int>("downsample");
    if (downSample < 1) {
        downSample = 1;
    }
    ROS_INFO_STREAM("sample:" << samplesStep);
    ROS_INFO_STREAM("downsample:" << downSample);
    rayShape->RayShapes().reserve(samplesStep / downSample);
    rayShape->Load(sdfPtr);
    rayShape->Init();
    minDist = rangeElem->Get<double>("min");
    maxDist = rangeElem->Get<double>("max");
    auto offset = laserCollision->RelativePose();
    ignition::math::Vector3d start_point, end_point;
    for (int j = 0; j < samplesStep; j += downSample) {
        int index = j % maxPointSize;
        auto &rotate_info = aviaInfos[index];
        ignition::math::Quaterniond ray;
        ray.Euler(ignition::math::Vector3d(0.0, rotate_info.zenith, rotate_info.azimuth));
        auto axis = offset.Rot() * ray * ignition::math::Vector3d(1.0, 0.0, 0.0);
        // ODE reports distance from the ray start. Cast from the sensor
        // origin so range * axis reconstructs the actual hit, then apply
        // RangeMin() when publishing (a blind-zone hit still occludes).
        start_point = offset.Pos();
        end_point = maxDist * axis + offset.Pos();
        rayShape->AddRay(start_point, end_point);
    }
}

void LivoxPointsPlugin::OnNewLaserScans() {
    if (rayShape) {
        std::vector<std::pair<int, AviaRotateInfo>> points_pair;
        InitializeRays(points_pair, rayShape);
        rayShape->Update();

        sensor_msgs::PointCloud hits;
        const auto stamp = raySensor->LastMeasurementTime();
        hits.header.stamp = ros::Time(stamp.sec, stamp.nsec);
        hits.header.frame_id = "mid360_link";
        hits.points.reserve(points_pair.size());
        hits.channels.resize(1);
        hits.channels[0].name = "intensity";
        hits.channels[0].values.reserve(points_pair.size());
        for (const auto &sample : points_pair) {
            const auto range = rayShape->GetRange(sample.first);
            if (!std::isfinite(range) || range <= minDist || range >= maxDist) continue;
            ignition::math::Quaterniond ray;
            ray.Euler(ignition::math::Vector3d(0, sample.second.zenith, sample.second.azimuth));
            const auto point = ray * ignition::math::Vector3d(range, 0, 0);
            geometry_msgs::Point32 hit;
            hit.x = point.X();
            hit.y = point.Y();
            hit.z = point.Z();
            hits.points.push_back(hit);
            hits.channels[0].values.push_back(rayShape->GetRetro(sample.first));
        }
        sensor_msgs::PointCloud2 cloud;
        sensor_msgs::convertPointCloudToPointCloud2(hits, cloud);
        rosPointPub.publish(cloud);
        ros::spinOnce();
    }
}

void LivoxPointsPlugin::InitializeRays(std::vector<std::pair<int, AviaRotateInfo>> &points_pair,
                                       boost::shared_ptr<physics::LivoxOdeMultiRayShape> &ray_shape) {
    auto &rays = ray_shape->RayShapes();
    ignition::math::Vector3d start_point, end_point;
    ignition::math::Quaterniond ray;
    auto offset = laserCollision->RelativePose();
    int64_t end_index = currStartIndex + samplesStep;
    int ray_index = 0;
    auto ray_size = rays.size();
    points_pair.reserve(rays.size());
    for (int k = currStartIndex; k < end_index; k += downSample) {
        auto index = k % maxPointSize;
        auto &rotate_info = aviaInfos[index];
        ray.Euler(ignition::math::Vector3d(0.0, rotate_info.zenith, rotate_info.azimuth));
        auto axis = offset.Rot() * ray * ignition::math::Vector3d(1.0, 0.0, 0.0);
        start_point = offset.Pos();
        end_point = maxDist * axis + offset.Pos();
        if (ray_index < ray_size) {
            rays[ray_index]->SetPoints(start_point, end_point);
            points_pair.emplace_back(ray_index, rotate_info);
        }
        ray_index++;
    }
    currStartIndex = end_index % maxPointSize;
}

}  // namespace gazebo
