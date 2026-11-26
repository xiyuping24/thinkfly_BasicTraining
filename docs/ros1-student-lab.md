# ROS1 上机手册 · 用点云定位，绕过一个箱子

本课在 Gazebo Classic 里让一架 Iris 从地图上的 (0, 0) 原地升高 1.2 m，绕过中心在 (1.5, 0) 的箱子，飞到 (3, 0) 附近停稳并自动降落。先让飞机静置，把点云、位姿、地图和路径逐项对上，再打开飞行开关。完成后应能用一张实测地图、一条高度曲线和一份飞行记录说明飞机怎样走完全程。

| 你手边已有的东西 | 从哪里开始 |
|---|---|
| 实验室已配置好的 Ubuntu 20.04 电脑 | 从第 1 节复制个人工作空间，到第 2 节末尾检查现有 PX4，然后从第 3 节编译 |
| 一台全新的电脑 | 第 1 节取得代码，走完第 2 节的安装流程，再编译 |
| 只有 ROS Noetic，暂时没有 PX4 | 先完成第 3 节分包测试和第 4 节静态规划。第 5 节起需要 PX4、Gazebo 和 GeographicLib 数据 |

## 1. 取得自己的训练目录

本手册对应 `sim-training` 分支。课程首版交付时，该分支在实验室电脑的本地 Git 仓库，暂待上传。若新机提示找不到 git，先执行 `sudo apt update` 和 `sudo apt install git`。请学生各用一个独立目录，以下统一用 `$HOME/thinkfly_lab`。若同名目录已有成果，可以继续使用它，或选一个新目录并在后续命令中替换路径。

**在存有课程分支的电脑上**，从本地仓库克隆。这条命令复制已提交的训练源码，构建目录会在第 3 节生成。

```bash
git clone --no-hardlinks --branch sim-training --single-branch \
  /home/xyp/robocup_ws/thinkfly_BasicTraining "$HOME/thinkfly_lab"
```

**在另一台电脑上**，助教可以先在源电脑生成离线包，将文件交给学生。

```bash
git -C /home/xyp/robocup_ws/thinkfly_BasicTraining bundle create \
  /tmp/thinkfly-sim-training.bundle sim-training
```

学生把离线包放入自己的主目录，然后克隆。上面两种克隆方式任选其一。

```bash
git clone --branch sim-training "$HOME/thinkfly-sim-training.bundle" "$HOME/thinkfly_lab"
```

两种方式都用下面的命令核对。应看到 `sim-training`、一串提交号，以及 `scripts/run_demo.sh`。`src/training_*` 是教学代码，`src/vendor` 提供随课编译的 FAST-LIO、模拟雷达插件和消息定义。

```bash
cd "$HOME/thinkfly_lab"
git branch --show-current
git rev-parse --short HEAD
ls scripts/run_demo.sh src/training_sim/launch/sensors.launch
```

## 2. 准备软件环境

实验室基线为 Ubuntu 20.04.6、系统 Python 3.8、ROS Noetic、Gazebo Classic 11、MAVROS 1.20.1 和 PX4 v1.13.2。已验证的是在实验室已有外部依赖的机器上从干净的课程克隆重新构建和飞行。下面列出新系统的安装路径；实验室使用的 PX4 工作树带有本地修改，因此新装机器也要做第 8 节的独立验收。[首版环境及两次飞行记录](simulation-validation.md)

### 新装 Ubuntu 20.04

1. 确认 `lsb_release -sc` 输出 `focal`。启用 Ubuntu Universe 软件源，按 ROS 官方说明配置 Focal 的 ROS 1 APT 软件源及密钥。使用 `ros-apt-source` 时，可从官方 Releases 下载文件名含 `focal` 的 ROS 1 安装包，切换到下载目录后执行 `sudo apt install ./ros-apt-source_*focal*_all.deb`。已有可用 Focal/Noetic 镜像的实验室，沿用镜像即可。[ROS 软件源与签名包](https://github.com/ros-infrastructure/ros-apt-source) · [官方安装包](https://github.com/ros-infrastructure/ros-apt-source/releases)
2. 安装 ROS、仿真依赖与看图工具。最后一行下载 MAVROS 所需的地理数据，其中包括 EGM96 大地水准面数据。[MAVROS 数据集安装说明](https://github.com/mavlink/mavros/blob/1.20.1/mavros/README.md#installation)

   ```bash
   sudo apt update
   sudo apt install git build-essential python3-rosdep ros-noetic-desktop-full \
     ros-noetic-mavros ros-noetic-mavros-extras ros-noetic-map-server \
     ros-noetic-gazebo-ros-pkgs ros-noetic-rqt-plot python3-matplotlib geographiclib-tools \
     libgazebo11-dev libprotobuf-dev protobuf-compiler
   source /opt/ros/noetic/setup.bash
   sudo bash /opt/ros/noetic/lib/mavros/install_geographiclib_datasets.sh
   ```

3. 安装工作空间的包依赖，包括 PCL、Eigen、SciPy 和分包测试工具。`rosdep init` 在一台新机上执行一次。Noetic 已结束常规维护，更新索引时显式包含它。

   ```bash
   cd "$HOME/thinkfly_lab"
   test -f /etc/ros/rosdep/sources.list.d/20-default.list || sudo rosdep init
   rosdep update --include-eol-distros --rosdistro noetic
   rosdep install --from-paths src --ignore-src --rosdistro noetic -y
   ```

4. PX4 单独编译，不放进课程的 `src`。以下命令适用于尚无 PX4 的新机。递归克隆带上对应版本的 Gazebo 插件。本步骤使用 v1.13.2 自带的依赖脚本；它面向当年的 Ubuntu 软件源，遇到镜像失效或依赖版本冲突时可使用实验室已配置的同版本镜像。构建目标为 `gazebo`，`DONT_RUN=1` 让构建结束后直接返回终端。[PX4 v1.13 开发环境](https://docs.px4.io/v1.13/en/dev_setup/dev_env_linux_ubuntu) · [v1.13.2 依赖脚本](https://github.com/PX4/PX4-Autopilot/blob/v1.13.2/Tools/setup/ubuntu.sh) · [Gazebo 构建目标](https://docs.px4.io/v1.13/en/simulation/gazebo)

   ```bash
   export PX4_ROOT="$HOME/PX4_Firmware"
   git clone --branch v1.13.2 --recursive https://github.com/PX4/PX4-Autopilot.git "$PX4_ROOT"
   cd "$PX4_ROOT"
   bash Tools/setup/ubuntu.sh --no-nuttx
   DONT_RUN=1 make px4_sitl gazebo
   ```

### 已配置电脑或新机安装完成后

在 Bash 检查版本和产物。如果实际安装在其他路径，请把第一行右侧改为真实的 PX4 根目录，并在之后每个运行仿真的终端重复该设置。

```bash
export PX4_ROOT="$HOME/PX4_Firmware"
source /opt/ros/noetic/setup.bash
rosversion -d
gazebo --version
rosversion mavros
git -C "$PX4_ROOT" rev-parse HEAD
git -C "$PX4_ROOT" submodule status Tools/sitl_gazebo
ls "$PX4_ROOT/build/px4_sitl_default/bin/px4" \
   "$PX4_ROOT/build/px4_sitl_default/build_gazebo/libgazebo_mavlink_interface.so" \
   "$PX4_ROOT/Tools/sitl_gazebo/models/iris/iris.sdf" \
   /usr/share/GeographicLib/geoids/egm96-5.pgm
```

前两条版本信息应含 `noetic` 和 `11`。实验室固件提交以 `46a12a09` 开头，Gazebo 子模块以 `48440d7b` 开头。确认最后四个文件都存在。只有 `iris.sdf.jinja` 表示模型生成尚未完成，请检查上一步 Gazebo 构建的第一处错误。

## 3. 编译并分别检查四个算法模块

在仓库根目录构建。第一次编译 FAST-LIO 需等待一段时间。电脑内存紧张时，用 `JOBS=1 bash scripts/build.sh` 降低并发。

```bash
cd "$HOME/thinkfly_lab"
source /opt/ros/noetic/setup.bash
bash scripts/build.sh
source devel/setup.bash
rospack find training_position_pid
rosmsg show training_position_pid/PidSample
```

第一条检查应打印本次克隆下的包路径，第二条应列出 `target`、`position`、`p_term`、`i_term`、`d_term`、`command` 等字段。`source` 只影响当前终端。

下列测试可在仿真关闭时分别运行。`rostest` 自行启动临时 ROS master，Python 单元测试直接调用算法。每项做完再做下一项。

| 模块 | 从课程根目录执行 | 应看到什么 |
|---|---|---|
| 建图 | `rostest training_mapping mapping.test` | 1 个集成用例通过。合成机体绕 Z 轴转 90° 后，正前方 1 m 的点落在地图 (0.25, 1.25) m，沿途格子标为自由。测试还会保存并读回 PGM/YAML |
| 规划 | `python3 -B src/training_planner_2d/test/test_planner.py`，再运行 `rostest training_planner_2d planner.test` | 5 个算法用例和 1 个集成用例通过。分别检查封路、斜穿墙角、窄道膨胀、端点和实际地图净空等行为 |
| 位置 PID | `python3 -B -m unittest discover -s src/training_position_pid/test -v` | 4 个用例为 `ok`。简化机体先爬升再平移，终点达到速度和停留时间条件；反馈超时则速度归零 |
| 飞控桥 | `python3 -B -m unittest discover -s src/training_flight_bridge/test -v` | 5 个用例为 `ok`，覆盖坐标变换、指令过期、模式切换、落地与上锁确认 |

统一生成结果时运行以下两条。首版报告共 18 条记录，其中 2 条来自 rostest 启动器。`errors`、`failures`、`skipped` 均应为 0。仿真传感器和 FAST-LIO 的整机检查在第 5、8 节。

```bash
bash scripts/build.sh run_tests
catkin_test_results --all build/test_results
```

## 4. 先算出一条路径

从这里开始，终端 **A** 负责启动，终端 **B** 负责观察。**每开一个新终端**都先执行下面这段，使各终端找到相同的包和 ROS master；如果 PX4 安装在其他目录，改最后一行。交互命令若持续刷新，按一次 Ctrl+C 仅停止当前前台命令。准备阶段无需另开 `roscore`。

```bash
cd "$HOME/thinkfly_lab"
source devel/setup.bash
export ROS_MASTER_URI=http://127.0.0.1:11461
export ROS_IP=127.0.0.1
unset ROS_HOSTNAME
export PX4_ROOT="$HOME/PX4_Firmware"
```

**A** 启动独立的静态地图服务器和规划器。

```bash
roslaunch training_planner_2d plan.launch
```

**B** 读取路径和地图信息。默认静态图为 70 × 60 格，每格 0.10 m，左下角 (-2, -3) m。路径采用 `map` 坐标系，观察第一点、绕障拐点和末点。首版输出 6 个航点；中间两个拐点约为 (0.75, -0.95) 和 (2.25, -0.95) m。规划器只算水平运动，因此每个点的 z 是 0。

```bash
rostopic echo -n 1 /training/map_static/info
rostopic echo -n 1 /training/path
```

有桌面时，在 B 执行 `rviz`，将左侧 **Global Options → Fixed Frame** 改为 `map`。点击 **Add → By topic**，选择 `/training/map_static` 下的 **Map** 和 `/training/path` 下的 **Path**；用滚轮缩放，即可看见折线绕过黑色箱体。规划器先按 0.4 m 膨胀，再搜索八邻域并压缩路径，因此折线与箱边之间留有空隙。

关闭 RViz，在 A 按 Ctrl+C 停止规划。再次启动时加上 `goal_x:=3.0 goal_y:=1.5`，观察路径是否从箱体另一侧绕行。再试一次 `goal_x:=1.5 goal_y:=0.0`，此点位于箱内，应看到 `Planning failed`，规划器退出。完成后在 A 结束独立规划器，为整机演示腾出端口。

## 5. 静置观察雷达、IMU 和定位

**A** 运行无图形界面的地面演示。脚本自建 ROS master、Gazebo、PX4 和 MAVROS，并打印 `ROS_MASTER_URI`、`ROS_HOME` 和 `FCU`。如需看三维机体，先结束当前演示，再加 `gui:=true` 启动同一个入口。

```bash
bash scripts/run_demo.sh
```

**B** 逐项检查。初始时 Iris 从 0.20 m 高度落到地面，IMU 静稳约 2 s 后才放行给 FAST-LIO，里程计还需要若干帧完成初始化。每个 `echo -n 1` 取一条数据后返回；采样频率用 `hz` 查看，观察数秒后按 Ctrl+C。

```bash
rosparam get /use_sim_time
rostopic echo -n 1 /clock
rostopic echo -n 1 /scan_pc2/header
rostopic echo -n 1 /scan_pc2/width
rostopic echo -n 1 /livox/imu/linear_acceleration
rostopic echo -n 1 /livox/imu_stable/angular_velocity
rostopic echo -n 1 /Odometry/header
rostopic echo -n 1 /Odometry/child_frame_id
rostopic echo -n 1 /Odometry/pose/pose/position
rostopic echo -n 1 /cloud_registered_body/header
rostopic echo -n 1 /mavros/state
rostopic hz /Odometry
```

| 数据 | 静置时的判断方法 |
|---|---|
| 仿真时间和点云 | `/use_sim_time` 为 `true`；重复读 `/clock` 数值应递增。雷达扫描系为 `mid360_link`，宽度大于 0。模型按仿真时间每秒尝试 10 帧，每帧 3,000 条射线，命中量程内物体才产生点 |
| IMU | 配置速率 200 Hz。静置时比力模长接近 9.81 m/s²，角速度接近 0 rad/s。机器负载会影响按墙上时间观察到的频率 |
| 里程计 | `/Odometry` 的父系是 `camera_init`、子系是 `body`。位置单位 m，静置时应大致稳定。记录基准高度；起飞后的相对升高量等于当时读数减去该基准 |
| 配准点云和飞控 | `/cloud_registered_body` 的 frame 为 `body`；`/mavros/state` 中应看到 `connected: True`、`armed: False`。默认演示只观察，机体停在地面 |

若要看三维点云，可在 RViz 将 Fixed Frame 设为 `camera_init`，添加 `/cloud_registered_body` 的 **PointCloud2** 显示。机体运动时，外环反馈使用 FAST-LIO；PX4 速度、姿态内环使用自身的仿真估计。Gazebo 的 `/gazebo/model_states` 提供独立真值，用来检查结果。

## 6. 保存实测地图，再判断它是否能规划

保持第 5 节 A 运行，在 **B** 保存当前栅格。首次执行下列命令会新建个人实验记录目录；保留这个终端，后面还会使用 `$LAB_RUN`。换了终端，就把 `LAB_RUN` 设为这里打印的实际路径。

```bash
mkdir -p "$HOME/thinkfly-results"
export LAB_RUN=$(mktemp -d "$HOME/thinkfly-results/lab-XXXXXXXX")
echo "$LAB_RUN"
rostopic echo -n 1 /training/map_live/info
roslaunch training_mapping save_map.launch prefix:="$LAB_RUN/survey"
ls -lh "$LAB_RUN/survey.pgm" "$LAB_RUN/survey.yaml"
cat "$LAB_RUN/survey.yaml"
```

在 RViz 的 `map` 系添加 **Map** 并选 `/training/map_live`。动态地图来自同一时刻的机体系点云与位姿。程序用姿态将点旋转到地图系，用平移确定命中位置，然后沿测距射线标记已观测自由格。格值 -1 表示未知、0 为自由、100 为占据，保存的 PGM 中依次呈灰、白、黑。找到箱体朝起飞点的一面，约在 x = 1.2 m。遮挡后的未知格会阻止规划通行。课程的 `/training/map_static` 来自课前量好的完整场地，每组在同一路线上飞；本次 `/training/map_live` 则保留各组实际看到的部分。

**选做，复用自己的实测图。** 在 RViz 选择两处已观测的自由区域，确保周围及整段连通路线有 0.4 m 余量。用工具栏 **Publish Point** 在地图上点选，在另一个已初始化的终端先执行 `rostopic echo -n 2 /clicked_point` 即可读取两次点击的米制坐标。停止 A 的演示，然后在保留 `$LAB_RUN` 的 B 按提示输入实测坐标并独立运行规划。终端 A 可用 `rostopic echo -n 1 /training/path` 看结果。

```bash
read -rp "起点 x y（米，以空格分隔）: " SX SY
read -rp "终点 x y（米，以空格分隔）: " GX GY
roslaunch training_planner_2d plan.launch map_file:="$LAB_RUN/survey.yaml" \
  start_x:="$SX" start_y:="$SY" goal_x:="$GX" goal_y:="$GY" inflation_m:=0.4
```

若只有少量自由格，记录规划器的失败原因，可继续使用课程静态图做飞行练习。把 `survey.yaml` 和 `survey.pgm` 保存在同一目录。进入下一节前结束全部交互启动项。

## 7. 飞一圈，录下高度和控制量

这一步会让**本机仿真**自动进入 OFFBOARD 并解锁。只启动一套 PX4 实例 0，保留脚本打印的本机 UDP 地址。正常飞行时由桥接节点独占 MAVROS 速度话题。前面地面演示里应已看到 FCU 连接、非空路径、稳定里程计和实测地图。

**B 先准备录包。** 使用第 6 节打印的 `$LAB_RUN`，先用 `echo "$LAB_RUN"` 核对。下面的循环等待 A 的新 master 就绪，再开始录制；B 将一直显示录包状态。若重飞，换新目录或新文件名以保留旧包。

```bash
until rosparam get /use_sim_time >/dev/null 2>&1; do sleep 0.5; done
rosbag record -O "$LAB_RUN/flight.bag" /training/path /training/pid_sample \
  /training/cmd_vel /training/flight_status /training/tracker_status \
  /mavros/state /mavros/local_position/odom /Odometry /gazebo/model_states
```

**A 启动飞行。** 默认使用固定静态图，无需加载第 6 节的实测图。

```bash
bash scripts/run_demo.sh flight:=true
```

如果有桌面，可在另一个初始化好的终端 **C** 观察。下列每行都是独立命令，`rqt_plot` 会占用前台，关闭窗口后再输入下一条。整段飞行时间较短，未赶上实时曲线时可直接从录包作图。

```bash
rostopic info /mavros/setpoint_velocity/cmd_vel
rostopic echo -n 1 /training/pid_sample
rqt_plot /training/pid_sample/target/z /training/pid_sample/position/z
```

第一条命令的发布者应为 `/training_flight_bridge`，订阅者包括 `/mavros`。飞行从 `WAITING` 开始。桥接器收到新鲜的两路位姿和跟踪指令后，先发送约 2 s 零速设定值，再申请 OFFBOARD 和解锁。进入 `ACTIVE` 后，跟踪器在原地爬升，随后按索引跟踪平面航点。末点距离小于等于 0.14 m、实际速度小于 0.18 m/s 且持续 0.4 s 时，跟踪器报告 `COMPLETE`；飞控桥进入 `LANDING`，确认 `AUTO.LAND`、在地面且已上锁后报告 `SUCCEEDED`。跟踪中遇到反馈超时或帧对齐异常时可能出现 `ABORT_LANDING` 或 `FAILED`；保留当次日志，排查后另开新一轮。

**结束和出图。** 在 A 的日志看到 `SUCCEEDED` 后，先在 B 按 Ctrl+C 并等它写完 `.bag`，再在 A 按 Ctrl+C 等待 roslaunch 结束。回到保留 `$LAB_RUN` 的 B，确认话题记录数量，然后直接从 bag 生成 PNG。离线作图无需 master 或图形桌面。

```bash
rosbag info "$LAB_RUN/flight.bag"
python3 - "$LAB_RUN" <<'PY'
from pathlib import Path
import sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import rosbag

out = Path(sys.argv[1])
with rosbag.Bag(str(out / "flight.bag")) as bag:
    data = [m for _, m, _ in bag.read_messages(topics=["/training/pid_sample"])
            if m.status in ("TRACKING", "COMPLETE")]
if not data:
    raise SystemExit("没有有效 PID 数据，请核对飞行开关及录制时段")
t0 = data[0].header.stamp.to_sec()
time_s = [m.header.stamp.to_sec() - t0 for m in data]
fig, axes = plt.subplots(2, 1, sharex=True, figsize=(8, 5))
for name in ("target", "position"):
    axes[0].plot(time_s, [getattr(m, name).z for m in data], label=name)
for name in ("p_term", "i_term", "d_term", "command", "measured_velocity"):
    axes[1].plot(time_s, [getattr(m, name).z for m in data], label=name)
axes[0].set_ylabel("Map Z (m)")
axes[1].set_ylabel("Vertical velocity (m/s)")
axes[1].set_xlabel("Simulation time (s)")
for axis in axes:
    axis.legend()
    axis.grid(True)
fig.tight_layout()
fig.savefig(out / "pid-z.png", dpi=150)
PY
```

上图两线之差是高度误差，单位 m。下图 P/I/D 是各项对期望速度的贡献，单位 m/s。飞机向上运动时，`d_term.z = −kd × measured_velocity.z`，通常为负；三项之和经限幅后得到 `command.z`。基线的垂直限幅为 ±0.55 m/s，水平向量长度上限为 0.8 m/s。检查爬升时何时达到限幅，以及接近目标时 D 项是否促使减速。降落由 PX4 的 AUTO.LAND 执行，此时目标线仍可停在巡航高度。参数和诊断消息见 [PID 配置](../src/training_position_pid/config/pid.yaml) 与 [PidSample 消息](../src/training_position_pid/msg/PidSample.msg)。

## 8. 独立验收与提交记录

退出交互演示、录包、RViz 后，在已经初始化的 **B** 直接运行检查器。两条命令**顺序执行**，每一条都会另起一次仿真，创建新 PX4 参数目录，采样并在结束时关闭。第一个检查地面传感器链，第二个另飞一圈。程序打印类似 `运行记录 /tmp/thinkfly-audit-XXXXXXXX` 的路径，两个目录各不相同。

```bash
python3 scripts/verify_sitl.py
python3 scripts/verify_sitl.py --flight
```

看每次输出的**最后一条 JSON**。`passed: true` 表示该次通过。传感器检查要求有至少 5 条里程计和 5 条 IMU、非空原始与配准点云、箱体前方占据格、至少两个地图系路径点以及已连接的 FCU。飞行检查另外要求观测到解锁、进入 `ACTIVE`、跟踪 `COMPLETE`、桥接 `SUCCEEDED` 和落地上锁。下表中的位置判据来自采样到的 Gazebo 机体中心真值。

| JSON 字段 | 判读 |
|---|---|
| `max_world_z` | 最高世界 z，单位 m。世界 z 超过 0.65 m 即记为已升空；1.2 m 的命令高度从起点计 |
| `min_goal_distance` | 已升空样本到 (3, 0) 的最小水平距离，应 ≤ 0.35 m |
| `min_box_gap` | 已升空样本中机体中心到箱体水平矩形的最小距离，应 > 0.34 m。箱体 x 范围 [1.2, 1.8] m、y 范围 [−0.5, 0.5] m |
| `final_xy_error`、`last.truth` | 最终到目标的水平距离应 ≤ 0.35 m，最后一个真值位置的 z 应 < 0.25 m |
| `last.fcu`、`phases` | FCU 数组依次为连接、解锁、模式；成功跑次最终为已上锁。阶段列表应包含 ACTIVE 并以 SUCCEEDED 结束 |

把两次检查器打印的目录复制到第 6 节的实验记录目录，以免系统清理 `/tmp`。以下命令会提示输入实际路径。

```bash
read -rp "地面验收打印的目录: " GROUND_AUDIT
read -rp "飞行验收打印的目录: " FLIGHT_AUDIT
mkdir -p "$LAB_RUN/ground-audit" "$LAB_RUN/flight-audit"
cp "$GROUND_AUDIT"/{launch.log,observations.jsonl} "$LAB_RUN/ground-audit/"
cp "$FLIGHT_AUDIT"/{launch.log,observations.jsonl} "$LAB_RUN/flight-audit/"
git rev-parse HEAD > "$LAB_RUN/course-commit.txt"
git -C "$PX4_ROOT" rev-parse HEAD > "$LAB_RUN/px4-commit.txt"
catkin_test_results --all build/test_results > "$LAB_RUN/package-tests.txt"
tail -n 1 "$LAB_RUN/flight-audit/observations.jsonl"
ls -lh "$LAB_RUN"
```

交实验记录时，保留 `survey.yaml` 与 `survey.pgm`、`pid-z.png` 与其源 `flight.bag`、两个验收目录、软件提交号和分包测试结果。写下三项观察：① 静置基准高度与巡航高度的差；② 从图中挑一个时间点，说明 P、D 与限幅如何影响当时的垂直速度；③ 用飞行验收 JSON 填写最小绕障距离和落地误差。标明曲线来自交互飞行，验收数字来自检查器单独启动的跑次。重做实验时从第 5 节启动，在第 6 节生成新记录目录。

## 9. 按症状排查

| 症状 | 首先检查 | 恢复步骤 |
|---|---|---|
| `Resource not found`，或不认识 `PidSample` | `pwd`、`rospack find training_sim`，看是否指向自己的克隆 | 新开 Bash，在课程根目录运行构建脚本，再加载本目录的 `devel/setup.bash`。Python 使用系统 Python 3 |
| 构建输出 `Killed`/内存不足，或少了头文件 | 往上找第一次错误，区分 `cc1plus` 被终止与 `Could NOT find` | 内存不足用 `JOBS=1 bash scripts/build.sh`；缺依赖回到第 2 节运行 `rosdep install`，解决其报告的包再重建 |
| B 看不到任何话题或显示 `Unable to communicate with master` | 比较 A 打印的地址与 B 的 `echo "$ROS_MASTER_URI"` | B 重新执行第 4 节的终端初始化。默认是 `11461`；若启动时使用了自定义端口，观察端用同一个 |
| 启动时端口占用、`Address already in use` | `ss -ltnp` 查看 11461、11462、4560；`ss -lunp` 核对启动行的 MAVLink 端口 | 回到占用这些端口的旧演示终端，Ctrl+C 并等启动器完全退出。整机验收要求实例 0 可用，修改 ROS master 端口不会更改 PX4 仿真实例 |
| 没有 Gazebo 窗口，或 `/clock` 不动 | 默认关闭 GUI。连续两次读取 `/clock`，查看 A 的 `gzserver`、模型生成与插件日志 | 时钟推进就可继续无界面观察。时钟不动则检查仿真是否暂停；插件或模型加载失败时回查第 2 节的 PX4 产物和本仓库 `devel/lib/liblivox_laser_simulation.so` |
| `/mavros/state` 一直未连接，或节点报 GeographicLib 错误 | 核查 `rosparam get /mavros/fcu_url`、启动行 `FCU=`、本机 PX4 进程及 geoid 文件 | 修复缺失数据集，或改正 `PX4_ROOT` 后重启整个演示。脚本从编译产物读取 UDP 端口，实验室修改过的端口只适用于该固件 |
| 有激光数据，迟迟没有里程计/地图 | 先看 `/livox/imu_stable`，再看 `/Odometry` 与 `/cloud_registered_body/header`；点云应为 `body`，里程计子系也应为 `body` | 保持机体静置等待初始化，确认 `/clock` 推进。建图默认只配对相差 ≤ 35 ms 的点云和位姿；使用同一轮仿真数据 |
| 路径缺失或提示起终点不可用 | 确认规划器读的是哪份 YAML，单位是否为 m，选点周围是否还有 0.4 m 余量 | 先复跑第 4 节默认图；实测图上选同一片已观测自由空间。单点静置建图可能看不到箱后方 |
| 一直 `WAITING` 或中途 `ABORT_LANDING` | 查看 `/training/tracker_status`、`/mavros/state`、`/mavros/extended_state` 和两路里程计。查日志中的 `ages_sec`、`alignment_error_m_rad` | 核对仿真时钟、位姿新鲜度及帧名，关闭额外设定值发布者。保留首个异常时刻，再从地面演示重新验证定位 |
| 验收超时或找不到观测记录 | 看检查器打印的本次目录，读 `launch.log` 和 `observations.jsonl` 最后一行。对照 `counts` 找最先缺失的话题 | 修复缺失模块后重跑。正常推进但机器运算慢时，用 `python3 scripts/verify_sitl.py --flight --timeout 300` 延长检查器墙上时间等待 |

进一步阅读可从每个包的入口开始。[模拟传感器与定位](../src/training_sim/README.md) · [建图](../src/training_mapping/README.md) · [A* 规划](../src/training_planner_2d/README.md) · [外环 PID](../src/training_position_pid/README.md) · [仿真飞控桥](../src/training_flight_bridge/README.md)
