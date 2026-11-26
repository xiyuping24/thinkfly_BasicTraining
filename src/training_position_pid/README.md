# 练习 · 从位置误差算期望速度

从仓库根目录运行阶跃测试。测试模拟一个有速度滞后的机体，检查垂直起飞、两个水平航点、速度限幅和终点停稳，也检查里程计过期后的输出。

```bash
python3 -B -m unittest discover -s src/training_position_pid/test -v
```

在已有 FAST-LIO 和静态路径的 ROS 环境中，可单独启动位置环。修改 `config/pid.yaml` 可调整 X、Y、Z 三个方向的增益。飞行演示已启动此节点。

```bash
roslaunch training_position_pid tracker.launch height:=1.2
rostopic echo -n 1 /training/pid_sample
rqt_plot /training/pid_sample/target/z /training/pid_sample/position/z
rqt_plot /training/pid_sample/p_term/z /training/pid_sample/i_term/z /training/pid_sample/d_term/z /training/pid_sample/command/z
```

| 输入或观测量 | 约定 |
|---|---|
| `/training/path` | 锁存的 `nav_msgs/Path`，使用 `map` 系的水平坐标。空路径令速度归零。 |
| `/Odometry` | `nav_msgs/Odometry`，固定系 `camera_init`，子系 `body`。先用四元数把机体系线速度转到固定系。教学场景的静态变换令 `map` 与 `camera_init` 重合。 |
| `/training/cmd_vel` | 20 Hz 的 `geometry_msgs/TwistStamped`，仿真时间戳，地图系期望速度，单位 m/s。 |
| `/training/waypoint_index` | -1 表示在起点爬升，0 到 N−1 是路径点索引，N 表示完成。 |
| `/training/pid_sample` | `training_position_pid/PidSample`。每个样本记录 target、position（m）、measured_velocity、p_term、i_term、d_term、command（m/s），以及 waypoint_index 和 status。 |

控制律沿用原工程 `fly/src/PID_Controller.cpp` 的按轴位置比例、限幅积分和测量速度阻尼。对每个轴有 `u = kp × (target − position) + ki × integral − kd × measured_velocity`。积分限幅为 ±1 m·s。水平速度按向量长度限幅，垂直速度单独限幅。每个新航点清零积分。先记录首次有效反馈时的起点高度，在起点升高到设定高度后按索引跟踪路径。默认三维到达半径为 0.14 m，末点还要求速度小于 0.18 m/s 并连续保持 0.4 s。

`/training/tracker_status` 会发布 `WAITING_PATH`、`WAITING_ODOM`、`TRACKING` 或 `COMPLETE`。里程计时间戳超过 0.6 s、落在未来或坐标系错误时，节点在下一次更新把速度和积分清零。终点完成后持续输出零速。比较目标高度、实际高度和各项速度贡献，可观察调大 kp 后的爬升速度与过冲，以及 kd 的制动作用。
