# 练习 · 把地图系速度送入本地 PX4 SITL

从仓库根目录运行桥接状态机测试，观察启动预发送、模式变化、指令过期和落地确认。运行整机演示前可独立执行。

```bash
python3 -B -m unittest discover -s src/training_flight_bridge/test -v
```

启动本地 Gazebo、PX4 SITL、MAVROS、FAST-LIO 和路径跟踪器后，以下命令可单独启动桥接器。整机飞行演示已包含此节点。桥接器会主动申请 OFFBOARD 和解锁。

```bash
roslaunch training_flight_bridge sitl_bridge.launch
rostopic echo /training/flight_status
rostopic echo /mavros/state
```

桥接器要求 `/use_sim_time=true`、本机 UDP 目标地址和 MAVROS `LOCAL_NED` 速度插件。启动时需要飞控连接、地面且上锁状态、有效路径跟踪指令和两路新鲜位姿。桥接器用时间差小于等于 0.35 s 的 FAST-LIO 与 MAVROS 位姿建立固定的偏航与平移变换。两系均取 Z 轴向上。平移用于校验位置，旋转用于把地图速度变换到 MAVROS 本地 ENU。MAVROS 速度插件负责后续 NED 转换。

| 阶段 | 可观测行为 |
|---|---|
| WAITING、PRESTREAM、ARMING | 20 Hz 发送零速，连续就绪 2 s 后请求 OFFBOARD，观测到模式切换才请求解锁。 |
| ACTIVE | 转发时间戳有效的 `/training/cmd_vel`。桥接器是演示中 `/mavros/setpoint_velocity/cmd_vel` 的唯一发布者。 |
| LANDING | 跟踪器报告 COMPLETE 后立即停止运动指令，请求 AUTO.LAND。 |
| SUCCEEDED | 已确认 AUTO.LAND，且飞控报告地面和上锁。 |
| ABORT_LANDING、FAILED | 运动期间指令或定位超过 0.6 s、跟踪器失效或对齐误差超限时，立即置零并在 OFFBOARD 中请求降落。意外退出 OFFBOARD 则结束转发，控制权交回飞控当前模式。 |

对齐校验要求两路位置偏差小于 1 m，偏航偏差小于 0.65 rad。状态和落地报告允许 3 s 的心跳间隔，使用同一套仿真时钟。教学基线的外环反馈来自 FAST-LIO，PX4 速度与姿态内环使用自身状态估计和模拟 GPS。向 PX4 注入外部定位属于另一项估计器实验，需要单独配置融合源，检查测量时间、坐标对齐和协方差。
