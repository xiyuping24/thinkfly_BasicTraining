#include "plane_autotakeoff/planetakeoff.h"

void PlaneAutoTakeoff::sendCmd(const std::string& cmd)
{
    ROS_INFO("CMD -> %s", cmd.c_str());
    std_msgs::String msg;
    msg.data = cmd;
    cmd_pub_.publish(msg);
    ros::Duration(0.5).sleep();
}
