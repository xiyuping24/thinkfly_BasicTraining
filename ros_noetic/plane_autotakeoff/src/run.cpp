#include "plane_autotakeoff/planetakeoff.h"
void PlaneAutoTakeoff::run()
{
    ros::Duration(2.0).sleep();

    armAndTakeoff();
    waitTakeoffComplete();
    ROS_INFO("Takeoff complete.");
}