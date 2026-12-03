#include "plane_autotakeoff/planetakeoff.h"
void PlaneAutoTakeoff::run()
{
    armAndTakeoff();
    waitTakeoffComplete();
    ROS_INFO("Takeoff complete.");
}