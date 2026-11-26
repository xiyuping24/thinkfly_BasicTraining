# ROS 2 Humble 上机手册

实验目标与 Noetic 班一致。在仿真教室中从 (0,0) 升高 1.2 m，绕过中心位于 (1.5,0) 的箱子，到 (3,0) 附近停稳并自动降落。所有飞控通信都在同一台电脑的 PX4 软件在环实例上完成。

## 领取对应分支

在实验室电脑执行以下命令。异地复现可由助教先执行 `git bundle create /tmp/thinkfly-humble.bundle ros2-humble`，学生把下面的源仓库路径替换为收到的 bundle。

```bash
git clone --single-branch --branch ros2-humble /home/xyp/robocup_ws/thinkfly_BasicTraining ~/thinkfly_humble_lab
cd ~/thinkfly_humble_lab
git branch --show-current
```

## 准备原生环境

基线为 Ubuntu 22.04 amd64、ROS 2 Humble、系统 Python 3.10、colcon、Gazebo Classic 11 和 ROS 2 MAVROS。新装电脑先按官方说明配置软件源并安装 Humble Desktop。每次打开终端先加载本分支的环境。[Humble 安装说明](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)

```bash
source /opt/ros/humble/setup.bash
cd ~/thinkfly_humble_lab
sudo apt update
sudo apt install python3-colcon-common-extensions python3-rosdep gazebo libgazebo-dev \
  ros-humble-gazebo-ros-pkgs ros-humble-mavros ros-humble-mavros-extras geographiclib-tools \
  libeigen3-dev libpcl-dev ros-humble-pcl-conversions libopencv-dev libtinyxml-dev \
  libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev protobuf-compiler
test -f /etc/ros/rosdep/sources.list.d/20-default.list || sudo rosdep init
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro humble -y
test -r /usr/share/GeographicLib/geoids/egm96-5.pgm || sudo geographiclib-get-geoids egm96-5
```

整机实验还需要 PX4 v1.13.2、同版本的 Iris 模型和匹配本机 Gazebo ABI 的插件。最省时的是使用助教提供的同架构仿真开发树。将其路径导出为 `PX4_ROOT`。如果拿到的是 Focal 的实验室副本，在一个新目录复制 `Tools/sitl_gazebo` 和 `build/px4_sitl_default/{bin,etc,mavlink}`（复制时跟随符号链接），在 Jammy 上重新构建插件。下面是复制实验室开发树的命令，先将 `course_px4` 改为助教发放的实际路径。在 Jammy 上使用新的目标目录，以免沿用 Focal 的 CMake 缓存。

```bash
course_px4=/path/to/course/PX4_Firmware
export PX4_ROOT="$HOME/thinkfly_px4_jammy"
mkdir -p "$PX4_ROOT/Tools" "$PX4_ROOT/build/px4_sitl_default"
cp -RL "$course_px4/Tools/sitl_gazebo" "$PX4_ROOT/Tools/"
cp -RL "$course_px4"/build/px4_sitl_default/{bin,etc,mavlink} "$PX4_ROOT/build/px4_sitl_default/"
```

```bash
export PX4_ROOT="${PX4_ROOT:-$HOME/thinkfly_px4_jammy}"
test -x "$PX4_ROOT/build/px4_sitl_default/bin/px4"
test -f "$PX4_ROOT/Tools/sitl_gazebo/models/iris/iris.sdf"
bash scripts/build_iris_plugins.sh
```

如果自己构建外部固件，从 PX4 v1.13.2 连同子模块递归检出，使用该版本的 SITL 工具链和 `DONT_RUN=1 make px4_sitl gazebo` 生成固件与 Iris 模型，再核对以上文件。课程验证使用实验室固件与对应子模块，具体版本见[验收记录](ros2-validation.md)。[PX4 v1.13 Gazebo 文档](https://docs.px4.io/v1.13/en/simulation/gazebo)

## 编译和分包测试

```bash
source /opt/ros/humble/setup.bash
cd ~/thinkfly_humble_lab
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
colcon test --return-code-on-test-failure --parallel-workers 2
colcon test-result --verbose
```

只学规划时，可从新工作空间执行 `colcon build --packages-select training_planner_2d`，加载 `install/setup.bash` 后直接做实验 3。单包测试用 `colcon test --packages-select 包名 --return-code-on-test-failure`。每开一个终端都执行以下命令；若自定义了 PX4 路径，也一并设置。

```bash
cd ~/thinkfly_humble_lab
source /opt/ros/humble/setup.bash
source install/setup.bash
export PX4_ROOT="${PX4_ROOT:-$HOME/thinkfly_px4_jammy}"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=63
```

## 实验 1 · 从模拟 Mid360、IMU 到 FAST-LIO

终端 A 执行 `ros2 launch training_sim lab.launch.py`，保持地面静置。后续查询放在终端 B。单独复现定位时，也可以只启动 `ros2 launch training_gazebo classroom.launch.py` 和 `ros2 launch training_fast_lio fast_lio.launch.py use_sim_time:=true`。同一时刻运行一套仿真。

```bash
ros2 topic hz /scan_pc2
# 每次观察数秒后 Ctrl+C，再执行下一条
ros2 topic hz /livox/imu_stable
ros2 topic hz /Odometry
ros2 topic echo /Odometry --once --field header
ros2 topic echo /cloud_registered_body --once --field header --qos-reliability best_effort
```

比较点云、IMU、里程计的时间戳和频率。雷达发布一次扫描的 XYZI 点云；IMU 静置通过初始化后送入 FAST-LIO。输出位姿为 `camera_init → body`，机体系点云为 `body`。记录静置时的高度波动。运动后与 `/training/truth` 比较方向。

## 实验 2 · 建图、保存、重载

保持终端 A 运行。下面的命令接收实时栅格并保存。查看 PGM，标出箱体靠近原点的一面，区分自由、占据和未知区域。换起点复现实测图时应选已观测的自由格。

```bash
mkdir -p ~/thinkfly_results
ros2 run training_mapping save_map --ros-args -p prefix:="$HOME/thinkfly_results/class_map"
ls ~/thinkfly_results/class_map.{pgm,yaml}
```

## 实验 3 · 静态地图上规划

先关闭整机启动。终端 A 执行 `ros2 launch training_planner_2d plan.launch.py`。终端 B 使用以下命令，检查固定起点、终点和绕行航点。将终点改到箱内（`goal_x:=1.5 goal_y:=0.0`）重新启动，观察空路径。用 `map_file:="$HOME/thinkfly_results/class_map.yaml"` 可加载上一步保存的地图。

```bash
ros2 topic echo /training/path --once --qos-durability transient_local
```

## 实验 4 · 位置 PID

先跑 `colcon test --packages-select training_position_pid --return-code-on-test-failure`。阅读 `src/training_position_pid/config/pid.yaml`，找到高度增益、水平速度限幅和垂直速度限幅。在实验 5 中记录 `/training/pid_sample`。可对照[一轮实际飞行的参考图](examples/altitude.png)和[纵向数据](examples/altitude.csv)。用 rqt_plot 添加 `/training/pid_sample/target/z`、`/training/pid_sample/position/z`，另图添加 `/training/pid_sample/command/z`，比较升高、刹停和到点的过程。外环用 FAST-LIO 位姿计算位置误差，用转到地图系后的实测速度形成 D 项。

## 实验 5 · 与 PX4 软件在环闭环

退出前一个 launch。在已经加载课程工作空间的终端，可像 Noetic 班一样执行一键验收。每次启动单独的仿真实例，终端打印记录目录（JSONL 与实测地图，飞行时还有 PID CSV）。

```bash
python3 scripts/verify_sitl.py
python3 scripts/verify_sitl.py --flight
```

手动观察时，先运行地面验收，再从头启动一次仿真做飞行验收。三个终端均使用前面的环境设置。观察器独立订阅 Gazebo 真值和 MAVROS 飞控状态。为避免遗漏起飞，可先在 B 启动观察器，随即在 A 启动对应的 launch。C 可执行录包，Ctrl+C 收尾。

```bash
# 地面轮：终端 B，然后终端 A
python3 scripts/verify_native_flight.py
# A
ros2 launch training_sim lab.launch.py

# 结束地面轮的 A 后，飞行轮：先 B，再 A
python3 scripts/verify_native_flight.py --flight --trace-file "$HOME/thinkfly_results/pid.csv"
# A
ros2 launch training_sim lab.launch.py flight:=true

# C，运行时记录指定话题（使用一个新目录）
ros2 bag record /Odometry /training/map_live /training/path /training/pid_sample \
  /training/cmd_vel /training/flight_status /mavros/state /training/truth
```

记录飞控进入 OFFBOARD 并解锁、跟踪完成、自动降落并上锁。两班都用 Gazebo 真值核对三个指标。空中距目标最近不超过 0.35 m，空中机体中心到箱体边缘的水平距离大于 0.34 m，落地上锁时的水平误差不超过 0.35 m。提交地图、路径、PID 曲线、验收器输出和课程提交号。遇到没有里程计，先查仿真时间和两路原始传感器；若 MAVROS 未连接，运行 `ros2 run training_flight_bridge sitl_fcu_url` 并与 PX4 当前实例端口核对。

## 可选的 Docker 环境

原生 Humble 和容器运行相同的 colcon 构建、启动和验收命令。仓库提供安装仿真依赖的 Dockerfile。从仓库根目录执行下例。将现有课程源码只读挂入，在临时工作空间内构建；将本机已准备好的 Jammy PX4 仿真开发树挂入 `/px4`。GeographicLib 数据目录需提前准备好。容器内的两个终端共享同一 DDS 网络和回环 MAVLink 端口。

```bash
docker build -t thinkfly-humble-sim:local docker
docker run --rm -it --name thinkfly-humble-lab --network none --shm-size 256m \
  -v "$PWD:/lesson:ro" -v "$PX4_ROOT:/px4:ro" \
  -v /usr/share/GeographicLib:/usr/share/GeographicLib:ro \
  -e PX4_ROOT=/px4 -e ROS_LOCALHOST_ONLY=1 -e ROS_DOMAIN_ID=63 \
  thinkfly-humble-sim:local bash
# 容器内
cd /ws
cp -R /lesson/src .
cp -R /lesson/scripts .
source /opt/ros/humble/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch training_sim lab.launch.py
```

需要另一个终端时在宿主执行 `docker exec -it thinkfly-humble-lab bash`，再执行 `cd /ws && source /opt/ros/humble/setup.bash && source install/setup.bash`。把提交用的证据通过 `docker cp` 复制出来，再退出主容器。
