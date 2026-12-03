#include "plane_autotakeoff/planetakeoff.h"

void PlaneAutoTakeoff::stateCallback(const mavros_msgs::State::ConstPtr& msg)
{
    current_state_ = *msg;
    state_received_ = true;
}
