# 教室 Gazebo Classic 仿真

本包运行 Gazebo Classic 11、PX4 v1.13.2 SITL 和一架带 Mid360 的 Iris。PX4 的电机插件驱动 ODE 刚体，传感器按 Gazebo 仿真时间采样。激光、IMU 和仿真时钟在 Gazebo 进程内通过原生 ROS 2 接口发布。

## 在 Ubuntu 22.04 上运行

需要已配置的软件源、ROS 2 Humble、Gazebo 11 开发库，以及在同一系统或兼容容器中编译的 PX4 和 Gazebo 插件。PX4 仓库独立于 colcon 工作区。其 v1.13.2 构建目标名为 `gazebo`。

```bash
sudo apt install gazebo libgazebo-dev ros-humble-gazebo-ros-pkgs python3-colcon-common-extensions
export PX4_ROOT="$HOME/PX4_Firmware"
# 已有 v1.13.2 递归检出且装好 PX4 编译依赖时，在该目录执行
(cd "$PX4_ROOT" && DONT_RUN=1 make px4_sitl_default gazebo)
# 以下命令在课程仓库根目录执行
source /opt/ros/humble/setup.bash
colcon build --packages-select training_gazebo
source install/setup.bash
ros2 launch training_gazebo classroom.launch.py px4_root:="$PX4_ROOT" gui:=false
```

配置新 checkout 时须包括 `Tools/sitl_gazebo` 子模块。[PX4 v1.13 仿真文档](https://docs.px4.io/v1.13/en/simulation/gazebo) · [PX4 v1.13.2 源码](https://github.com/PX4/PX4-Autopilot/tree/v1.13.2)

启动器读取 PX4 的 `Tools/sitl_gazebo/models/iris/iris.sdf`、`build/px4_sitl_default/build_gazebo/` 和 `build/px4_sitl_default/bin/px4`。它把教室、Iris、传感器和固定关节写入每次运行独立的临时世界文件，从 (0, 0, 0.20 m) 放置机体，默认以无界面模式启动。设置 `gui:=true` 可打开 gzclient。按 Ctrl-C 关闭该组进程，启动器退出时清理临时世界文件和此次运行的 PX4 参数目录。

## 传感器与里程计接口

| 话题 | ROS 2 消息 | 来源及坐标 |
| --- | --- | --- |
| `/clock` | `rosgraph_msgs/msg/Clock` | Gazebo 仿真时间，配置发布率 125 Hz |
| `/scan_pc2` | `sensor_msgs/msg/PointCloud2` | 10 Hz，`mid360_link` 下同一时刻的 x、y、z、intensity 四个 float32 字段 |
| `/livox/imu` | `sensor_msgs/msg/Imu` | Gazebo IMU，传感器配置 200 Hz；在本教室 4 ms 物理步长下实测约 125 Hz。轴向与激光一致，静置水平时 z 轴加速度约 +9.81 m/s² |
| `/livox/imu_stable` | `sensor_msgs/msg/Imu` | 连续静止 2 秒后原样转发，供 FAST-LIO 初始化和跟踪 |
| `/training/truth` | `nav_msgs/msg/Odometry` | Gazebo p3d 在有订阅者时发布。pose 是 `world` 中的 `base_link` 真值，标称 30 Hz，供独立验收 |

`mid360_link` 位于 `base_link` 正上方 0.10 m，两者轴向相同。模拟雷达每帧从课程的 Mid360 角度表顺序取 3000 束，循环扫描。每束从当前传感器位姿与仿真世界的 ODE 碰撞体求最近交点，排除该 Iris 的自身几何。有效量程为 0.10 至 30 m。每帧共享一个时间戳，FAST-LIO 应使用瞬时 PointCloud2 输入，IMU 与雷达的外参设为单位变换。点云的 intensity 来自碰撞体的 laser retro 属性，教室几何使用默认值零。扫描角度表的授权见 [Livox MIT 许可证](models/LICENSE)。

在另一终端加载工作区后可直接检查传感器。

```bash
ros2 topic hz /scan_pc2
ros2 topic echo /livox/imu_stable --once --field linear_acceleration
ros2 topic echo /training/truth --once --field pose.pose
```

## PX4 与 MAVROS

PX4 实例 0 与 Gazebo 通过 Iris 定义的 TCP 4560 在本机锁步同步。Gazebo Classic 的进程发现默认使用 TCP 11345，可通过 `GAZEBO_MASTER_URI` 改变。单独启动本包时可从另一个进程连接 ROS 2 MAVROS。原版 v1.13.2 的 offboard UDP 链路使用 MAVROS 本地端口 14540、PX4 本地端口 14580，即 `udp://:14540@127.0.0.1:14580`。若课程机定制过 PX4，请读取实际构建产物。

```bash
ros2 run training_flight_bridge sitl_fcu_url "$PX4_ROOT"
```

同机同时运行多个实例需要独立的 PX4 实例号、SITL TCP 端口和 MAVLink UDP 端口。此启动入口运行一个实例。课程整机启动入口负责启动 FAST-LIO、MAVROS 和任务节点。
