#ifndef PLANE_TAKEOFF
#define PLANE_TAKEOFF

#include <ros/ros.h>
#include <std_msgs/String.h>
#include <mavros_msgs/State.h>


class PlaneAutoTakeoff
{
public:
    PlaneAutoTakeoff();
    ~PlaneAutoTakeoff();

    void run();

private:
    // 通信
    void sendCmd(const std::string& cmd);

    // 回调
    void stateCallback(const mavros_msgs::State::ConstPtr& msg);

    // 等待
    bool waitForMode(const std::string& target_mode, double timeout);

    // 阶段
    void armAndTakeoff();
    void waitTakeoffComplete();

    // 成员
    ros::Publisher cmd_pub_;
    ros::Subscriber state_sub_;

    mavros_msgs::State current_state_;
    bool state_received_ = false;
};

#endif