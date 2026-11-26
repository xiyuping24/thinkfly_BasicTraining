# thinkfly_BasicTraining
用于思飞工作室控制组新同学（算法组新同学）培训，旨在帮助建立从仿真工作空间到真机工作空间的过渡

## 学生入口

| 上机环境 | 从这里开始 |
|---|---|
| 实验室 Noetic 电脑，或准备复现原版 PX4 + Gazebo | [ROS 1 学生手册](docs/ros1-student-lab.md)，从获取本地分支、编译到用两个终端观察话题、录包、绘制 PID 曲线 |
| Linux 电脑有 Docker，希望从 ROS 2 开始 | [ROS 2 Humble 学生手册](docs/ros2-student-lab.md)，在容器内分包构建和验收，用简化机体理解数据流 |
| 已有本仓库 ROS 1 仿真后端，准备验证 ROS 2 与 PX4 联调 | 同一份 ROS 2 手册的 `sitl` 实验，Humble 节点执行建图、规划、位置 PID 和飞行状态机 |

[首版仿真验收记录](docs/simulation-validation.md) 给出了从干净克隆复现的环境、分包测试和飞行实测结果。

## 第一课 · 定高绕过一个箱子

仿真机从地图坐标 (0, 0) 起飞，以相对起点 1.2 m 的高度，绕过中心在 (1.5, 0) 的箱子，在 (3, 0) 附近停稳并降落。场景由 Gazebo Classic、Iris、模拟 Mid360 和 PX4 SITL 组成。五个教学包在 `src/training_*`，第三方算法、点云插件和所需消息定义在 `src/vendor`。

| 包 | 读入 | 发布或执行 | 可以观察什么 |
|---|---|---|---|
| `training_sim` | Gazebo 场景与机体运动 | `/scan_pc2`、`/livox/imu`；FAST-LIO 输出 `/Odometry`、`/cloud_registered_body` | 静置时位姿是否稳定，运动时估计与真值是否同向 |
| `training_mapping` | 配准机体系点云和同一时刻的里程计 | `/training/map_live` 占据栅格，可保存为 PGM/YAML | 一面墙如何从三维点落到二维栅格 |
| `training_planner_2d` | 固定地图 `/training/map_static`、起终点 | 膨胀障碍上的 A* 路径 `/training/path` | 有路、封路、对角夹角三种情况 |
| `training_position_pid` | 路径、FAST-LIO 的位置和机体系速度 | 带时间戳的 `/training/cmd_vel` | 目标点、误差、P/I/D 和限速后的输出 |
| `training_flight_bridge` | 外环期望速度、PX4 本地位姿、模式与连接状态 | MAVROS 速度设定值、模式请求、`/training/flight_status` | 从准备、起飞、跟踪到降落的状态变化 |

这里有两条反馈链。ROS 位置外环使用 FAST-LIO 估计，把机体系速度转到地图系，以目标位置误差计算期望速度。飞控桥按起飞前的两路位姿对齐地图系和 PX4 本地系，再通过 MAVROS 发送速度设定值。PX4 的速度和姿态内环用自己的 SITL 状态估计，基线保留模拟 GPS。Gazebo 真值仅供验收。固定出生位置和朝向使静态地图的水平坐标与本次 FAST-LIO 起始系重合；换出生位姿或换图时需要重新标定该变换。

## 环境与构建

验证环境使用 Ubuntu 20.04、系统 Python 3、ROS Noetic、Gazebo Classic 11、MAVROS、地图服务、PCL、Eigen 和已编译的 PX4 v1.13.2 Gazebo Classic SITL。PX4 独立安装，可通过 `PX4_ROOT` 指向其他目录，默认读取 `$HOME/PX4_Firmware`。需要有 `build/px4_sitl_default/bin/px4`、`build_gazebo` 插件和 `Tools/sitl_gazebo/models/iris/iris.sdf`。MAVROS 需要本地 GeographicLib 数据集。构建和复现命令均在仓库根目录运行。

```bash
source /opt/ros/noetic/setup.bash
# 新安装的 Noetic 环境可先用 rosdep install --from-paths src --ignore-src -r -y 安装 ROS 依赖
bash scripts/build.sh
source devel/setup.bash
```

分包测试在各自的 ROS master 或离线运动模型中运行。以下命令覆盖占据图生成与保存、静态规划、PID 和飞控状态切换。

```bash
bash scripts/build.sh run_tests
catkin_test_results --all build/test_results
```

## 分块练习

1. **规划**。运行 `roslaunch training_planner_2d plan.launch`，另开终端查看 `rostopic echo -n 1 /training/path`。改变 `goal_x`、`goal_y` 或 `inflation_m`，观察路径点和无路结果。此练习只需静态地图。
2. **建图**。运行下方默认演示，保持模拟器未解锁。另开终端执行 `source devel/setup.bash` 和 `export ROS_MASTER_URI=http://127.0.0.1:11461`，比较 `rostopic hz /Odometry` 和 `rostopic hz /training/map_live`。可用 `roslaunch training_mapping save_map.launch prefix:=/tmp/class_map` 保存当前实测图。重载实测图时只在已观测自由区选起终点。课程自带的完整静态图适合所有小组重复做同一道规划题。
3. **PID**。先跑包内的阶跃响应测试，再在飞行时分别观察期望速度和实际速度。接近终点时，测量速度如何影响 D 项？位置环是否已经请求制动？
4. **飞控接口**。用包内状态机测试检查指令过期和模式改变时的输出，再运行整机验收。控制端只有飞控桥写入 MAVROS 速度设定值。

## 启动和验收

```bash
# 交互观察，默认只运行传感器、定位、建图和规划
bash scripts/run_demo.sh
# 结束上一个演示后，单独启动软件在环飞行，可另加 gui:=true
bash scripts/run_demo.sh flight:=true
```

自动验收会自行启动和结束仿真。先退出交互演示，并确保 PX4 实例 0 的端口可用。每次使用新 PX4 参数目录，在终端打印日志和观测记录位置。

```bash
source devel/setup.bash
python3 scripts/verify_sitl.py
python3 scripts/verify_sitl.py --flight
```

飞行验收同时观察飞控状态与 Gazebo 真值，要求出现解锁和升空、空中距目标不超过 0.35 m、采样到的机体中心至箱体水平边缘距离大于 0.34 m，以及航点完成并自动降落后的上锁。建图检查还要求在已知箱体前表面附近测得占据格。每次记录在终端打印的目录内，`launch.log` 为节点和 PX4 输出，`observations.jsonl` 为阶段和真值统计。
