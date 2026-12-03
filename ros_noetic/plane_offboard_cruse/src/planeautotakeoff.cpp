#include "plane_autotakeoff/planetakeoff.h"

PlaneAutoTakeoff::PlaneAutoTakeoff()
{
    ros::NodeHandle nh;

    cmd_pub_ = nh.advertise<std_msgs::String>(
        "/xtdrone/plane_0/cmd", 3);

    // ★ 订阅状态
    state_sub_ = nh.subscribe<mavros_msgs::State>(
        "/plane_0/mavros/state", 10,
        &PlaneAutoTakeoff::stateCallback, this);

    ros::Duration(2.0).sleep();
    ROS_INFO("cmd_pub subscribers: %d", (int)cmd_pub_.getNumSubscribers());
}

PlaneAutoTakeoff::~PlaneAutoTakeoff()
{
}