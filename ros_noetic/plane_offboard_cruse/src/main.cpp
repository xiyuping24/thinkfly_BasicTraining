#include "plane_autotakeoff/planetakeoff.h"

int main(int argc, char **argv)
{
    ros::init(argc, argv, "plane_autotakeoff");
    PlaneAutoTakeoff node;
    node.run();
    return 0;
}
