#include "plane_autotakeoff/planetakeoff.h"
void PlaneAutoTakeoff::armAndTakeoff()
{
    ROS_INFO("=== ARM ===");
    sendCmd("ARM");
    ros::Duration(1.0).sleep();

    ROS_INFO("=== AUTO.TAKEOFF ===");
    sendCmd("AUTO.TAKEOFF");
}

void PlaneAutoTakeoff::waitTakeoffComplete()
{
    if (waitForMode("AUTO.LOITER", 10.0) ||
        waitForMode("AUTO.MISSION", 10.0))
    {
        ROS_INFO("Takeoff confirmed by mode");
        return;
    }

    ROS_ERROR("Takeoff not confirmed within timeout!");
}