#include "plane_autotakeoff/planetakeoff.h"
void PlaneAutoTakeoff::armAndTakeoff()
{
    ROS_INFO("=== ARM ===");
    sendCmd("ARM");
    ros::Duration(1.0).sleep();

    ROS_INFO("=== AUTO.TAKEOFF ===");
    sendCmd("AUTO.TAKEOFF");
}
