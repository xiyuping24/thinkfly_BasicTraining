#include "plane_autotakeoff/planetakeoff.h"

bool PlaneAutoTakeoff::waitForMode(const std::string& target_mode, double timeout)
{
    ROS_INFO("Waiting for mode: %s (timeout %.1fs)", target_mode.c_str(), timeout);
    ros::Time end = ros::Time::now() + ros::Duration(timeout);
    ros::Rate check_rate(10);

    while (ros::ok() && ros::Time::now() < end)
    {
        ros::spinOnce();
        if (state_received_ && current_state_.mode == target_mode)
        {
            ROS_INFO("Mode reached: %s", target_mode.c_str());
            return true;
        }
        check_rate.sleep();
    }
    ROS_WARN("Timeout waiting for mode: %s", target_mode.c_str());
    return false;
}

