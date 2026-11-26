# ROS2 Humble 上机手册 · 从规划航点到仿真降落

本课让机体从 (0, 0) 原地升高 1.2 m，绕过中心在 (1.5, 0) 的箱子，到 (3, 0) 停稳并降落。第一次上机建议先用 `classroom` 自动跑一遍，再用 `shell` 拆开观察和录包。接入实验室 PX4 的步骤在第 6 节。

| 入口 | 数据从哪里来 | 适合检查什么 |
|---|---|---|
| `./ros2/lab.sh classroom` | 容器里的 Python 机体模型。速度有一阶响应延迟，位置反馈取模型自身状态，水平射线与墙面、箱体求交形成合成点云 | Humble 的建图、A*、位置 PID、课堂状态机与整段路线。此模式使用系统时钟，FCU 字段为空 |
| `./ros2/lab.sh shell` | 进入同一个 Humble 工作空间，由学生选择启动哪些包 | 改终点、检查坐标系、保存地图、录 bag、分析 PID |
| `./ros2/lab.sh sitl` | 主机 Noetic 运行 Gazebo Classic、模拟 Mid360 和 IMU、FAST-LIO、MAVROS、PX4 SITL；容器通过本地网关收发指定的数据与控制请求 | 用仿真传感器定位误差和 PX4 动力学检验同一套 ROS2 建图、规划、外环和飞控桥 |

两种闭环都用静态地图做规划，同时独立积累实测栅格。课堂模型的 `/Odometry` 与位置真值来自同一个运动模型。混合 SITL 的 `/Odometry` 来自 FAST-LIO，`/training/truth` 来自 Gazebo，可用后者独立核对飞行误差。[本次容器验收结果](ros2-validation.md)

## 1. 在主机准备课程代码和镜像

使用 Linux、Bash 和可访问本机 Docker Engine 的账号。课堂模式只需主机有 Docker；Humble、编译环境和课程节点在容器内。新装 Docker 时按主机所属发行版选择官方安装方式。[Docker Engine 安装说明](https://docs.docker.com/engine/install/ubuntu/)

从助教取得 `sim-training` 分支及本课 `ros2/` 目录。如果使用自己的课程克隆，以下假定它在 `$HOME/thinkfly_lab`；实验室原目录是 `/home/xyp/robocup_ws/thinkfly_BasicTraining`。未发布远程分支时，用本地克隆或由助教分发的离线包获取课程。若克隆只含首版 ROS1 源码，需更新到含 `ros2/lab.sh` 的课程版本。[本地克隆及离线包说明](ros1-student-lab.md#1-取得自己的训练目录)

```bash
cd "$HOME/thinkfly_lab"
git branch --show-current
git rev-parse --short HEAD
ls ros2/lab.sh ros2/src/training_interfaces/msg/PidSample.msg
docker version
COURSE_IMAGE='osrf/ros@sha256:3d87cf339919a85cff7743ec9ba5e7ec81ccc26c9f722f1c7a6af5008dfdc128'
docker image inspect "$COURSE_IMAGE" --format '{{.Id}}'
```

应看到分支名 `sim-training`、两个课程文件，以及 Docker 的 Client 和 Server 信息。脚本默认使用 OSRF 公开镜像 `osrf/ros:humble-desktop` 的指定摘要，以便每台机器获得同一份构建。若最后一条报 `No such image`，在同一**宿主机终端**按下列命令下载后核对。跨机器比较结果时保存实际镜像 ID 和 RepoDigests。[OSRF 的 Humble Desktop 镜像定义](https://github.com/osrf/docker_images/tree/master/ros/humble/ubuntu/jammy/desktop)

```bash
docker pull "$COURSE_IMAGE"
docker image inspect "$COURSE_IMAGE" --format '{{.Id}} {{json .RepoDigests}}'
```

使用预装镜像的实验室可直接继续。若助教交付镜像 tar 文件，按实际文件名用 `docker load -i 文件名.tar` 导入，核对 ID 与助教给出的记录。脚本启动时只使用本地镜像。若导入后只有标签，或实验室提供了单独的镜像标签，在**每个启动脚本的主机终端**显式设置 `TRAINING_ROS2_IMAGE`。例如本地镜像标签为 `osrf/ros:humble-desktop` 时，执行 `export TRAINING_ROS2_IMAGE=osrf/ros:humble-desktop`。

## 2. 自动跑课堂模型

在仓库根目录运行。终端第一行会给出本次**主机记录目录**，形如 `/tmp/thinkfly-humble.XXXXXXXX`，请记下来。

```bash
./ros2/lab.sh classroom
```

脚本先复制源码、编译、运行包测试，然后启动节点并观察飞行。构建过程主要记到文件。飞行期间按间隔打印 JSON，开始时字段尚未收齐，读最后一条的 `passed`。用本次输出目录查看记录，可从第二个主机终端实时执行 `tail -f 目录/build.log`。

```bash
read -rp "粘贴本次主机实验记录目录: " RUN_DIR
cat "$RUN_DIR/test-result.txt"
tail -n 1 "$RUN_DIR/flight.jsonl"
```

`build.log` 记录编译，`tests.log` 和 `test-result.txt` 记录测试，`launch.log` 记录节点输出。运行到哪一步，就会产生对应文件。验收器要求观察到 `ACTIVE`，最后跟踪器为 `COMPLETE`，飞控桥为 `SUCCEEDED`。有效路径至少 3 个点、收到至少 4 张实测图、箱体前方存在占据格、至少 11 条有效跟踪 PID 样本。以下几项来自采样的机体真值。

| 字段 | 单位和验收条件 |
|---|---|
| `max_z` | 最高 z，单位 m，大于 0.65 且小于 1.8 |
| `min_box_gap` | 已升空样本中，机体中心到箱体水平矩形的最小距离，单位 m，大于 0.34 |
| `final_xy_error` 和 `pose[2]` | 最终机体到目标的水平距离小于 0.35 m，最终 z 小于 0.25 m |
| `fcu` | 在课堂模式通常为 `{}`；混合 SITL 另要求观测到 OFFBOARD 时解锁，结束时为 AUTO.LAND、已着地且已上锁 |

## 3. 进入交互环境，分别检查教学包

**主机终端 A** 在课程仓库根目录执行下列命令，等待出现交互提示符。容器内 `/lesson` 是只读课程源码，`/tmp/ws` 是这一轮的编译工作空间，`/evidence` 对应启动时打印的主机目录。退出容器会释放 `/tmp/ws`；需要保留的改动写回主机课程目录后，在下一轮重新构建。

```bash
./ros2/lab.sh shell
```

**另开主机终端 B** 加入 A 正在运行的容器。需要第三个观察终端时，同样加入这一容器。每个 `docker exec` 打开的新终端，都要执行后面两条 `source`。

```bash
docker exec -it thinkfly-humble-lab bash
source /opt/ros/humble/setup.bash
source /tmp/ws/install/setup.bash
cd /tmp/ws
```

**A 容器内**检查工作空间。A 的初始化由入口脚本完成，无需另起 ROS master。

```bash
cd /tmp/ws
colcon list
ros2 pkg executables training_sim
ros2 interface show training_interfaces/msg/PidSample
```

应找到五个 `training_*` 教学包和一个自定义消息包 `training_interfaces`。以下命令均在容器 A 的 `/tmp/ws` 执行。每个命令都可单独运行。

| 模块 | 命令 | 观察或检查的问题 |
|---|---|---|
| 建图 | `colcon test --packages-select training_mapping --return-code-on-test-failure` | 旋转机体后的点投在哪个格子？射线沿途哪些格子变为自由？ |
| 规划 | `colcon test --packages-select training_planner_2d --return-code-on-test-failure` | 路径是否穿箱、切过封闭对角或进入未知区？坐标原点旋转后端点是否仍准确？ |
| 位置 PID | `colcon test --packages-select training_position_pid --return-code-on-test-failure` | 阶跃目标、速度阻尼、航点停稳以及过期里程计如何影响速度输出？ |
| 飞控桥 | `colcon test --packages-select training_flight_bridge --return-code-on-test-failure` | 模型落地、PX4 模式变化、反馈失效、落地后上锁分别触发什么状态？ |
| 仿真数据 | A 运行 `ros2 run training_sim classroom`；B 运行 `ros2 topic echo /Odometry --once --field pose.pose.position` | 独立模型持续更新。未接入速度控制时位置约 (0, 0, 0) m。B 可用 `ros2 topic hz /cloud_registered_body` 观察约 10 Hz 的合成扫描 |
| 自定义接口 | `ros2 interface show training_interfaces/msg/PidSample` | 找到 `target`、`position`、`measured_velocity`、P/I/D、`command`、航点索引和状态 |

运行 `colcon test-result --verbose` 汇总已产生的结果；理想结果是错误和失败均为 0。若刚才启动了独立仿真模型或 `topic hz`，先在各自终端按 Ctrl+C，保留容器 shell。

### 只有静态图时先规划

A 启动规划器，B 等待一次保留的路径。地图宽 70 格、高 60 格，每格 0.10 m，坐标原点 (-2, -3) m。默认静态图用 0.4 m 障碍膨胀量。节点在启动后只发布一次路线，并在存活期间为晚加入的订阅者保留最近一条。

```bash
# 容器 A
ros2 launch training_planner_2d plan.launch.py
```

```bash
# 容器 B
ros2 topic info -v /training/path
ros2 topic echo /training/path nav_msgs/msg/Path --once \
  --qos-durability transient_local --qos-reliability reliable
ros2 topic echo /training/map_static --once --field info \
  --qos-durability transient_local --qos-reliability reliable
```

默认 ROS2 参考路线有 6 个航点，两个拐点约在 (0.75, 0.95) 和 (2.25, 0.95) m。检查第一个点是 (0, 0)，最后一个点是 (3, 0)，`header.frame_id` 是 `map`。在 A 按 Ctrl+C，换成 `ros2 launch training_planner_2d plan.launch.py goal_x:=1.5 goal_y:=0.0`，终点落在箱内，预期会看到 `outside known free space after inflation`。结束此次启动再继续。

## 4. 手动启动闭环、保存本次地图

先在**容器 B**启动录制，输出路径在同一次容器内只使用一次。等待提示已开始监听；出现话题后录制器会订阅。这样可以捕获从起飞到降落的曲线。

```bash
ros2 bag record -s sqlite3 -o /evidence/classroom-bag \
  /training/path /training/map_live /training/pid_sample /training/cmd_vel \
  /training/tracker_status /training/flight_status /Odometry /training/truth
```

**容器 A** 启动整套课堂节点，保持前台运行。

```bash
ros2 launch training_sim lab.launch.py sitl:=false
```

**容器 C** 按第 3 节 B 的步骤进入同一容器，然后检查传感器、状态、地图。读取一个字段可避免把整帧点云打印到屏幕。

```bash
ros2 topic list -t
ros2 topic echo /cloud_registered_body --once --field header
ros2 topic echo /Odometry --once --field child_frame_id
ros2 topic echo /training/flight_status --once --qos-durability transient_local --qos-reliability reliable
ros2 topic echo /training/pid_sample --once
ros2 launch training_mapping save_map.launch.py prefix:=/evidence/survey
ls -lh /evidence/survey.yaml /evidence/survey.pgm
```

`/cloud_registered_body` 中 XYZ 为 `body` 系下的米，里程计描述 `camera_init → body`。建图节点按时间戳配对两路输入，默认允许相差 0.035 s。保存命令的参数是文件名前缀 `prefix`，父目录需已存在。PGM 的黑色表示占据，近白色表示自由，灰色表示未知。箱体面向出生点的一面在 x ≈ 1.2 m。用系统图片查看器在宿主机打开本次目录里的 PGM，注意图像行号从上往下，地图 y 从下往上。

在 A 的日志看到 `Flight LANDING -> SUCCEEDED` 后，先在 B 按 Ctrl+C 等待 bag 写完，再在 A 按 Ctrl+C 停止节点，**保留 A 的 shell**。在 B 运行 `ros2 bag info /evidence/classroom-bag` 确认 PID、状态和真值等话题有记录。单独重载自己的地图时，在图上挑出两个已观测、四周留有 0.4 m 余量的连通自由点，然后在 A 执行下列命令。B 可沿用第 3 节的路径订阅命令。

```bash
read -rp "起点 x y（米，以空格分隔）: " SX SY
read -rp "终点 x y（米，以空格分隔）: " GX GY
ros2 launch training_planner_2d plan.launch.py map_file:=/evidence/survey.yaml \
  start_x:="$SX" start_y:="$SY" goal_x:="$GX" goal_y:="$GY" inflation_m:=0.4
```

只启动单个模块时，建图入口是 `ros2 launch training_mapping mapping.launch.py`，PID 入口是 `ros2 launch training_position_pid tracker.launch.py height:=1.2`，课堂机体接口是 `ros2 run training_flight_bridge classroom_bridge`。先关掉第 4 节的整套 launch，避免多个同名节点同时处理或发布指令。只有建图节点时，它会等待位姿和点云；只有 PID 时，它会等待路径与新鲜里程计。

## 5. 用同一次录包画 PID 曲线

想先看一组参考数据，可以打开[本课实际录包的纵向 PID 曲线](examples/ros2-classroom-pid-z.png)和[对应的 790 行数据](examples/ros2-classroom-pid-z.csv)。自动模式也会直接在每轮记录目录里生成三轴 `pid.csv` 和从实时点云导出的 `live-map.yaml`、`live-map.pgm`。下面的交互练习演示从 bag 自己提取数据的过程。

在仍连着该容器的 **B** 中，把录包的有效样本导出为带表头 CSV。每一行用消息头时间计算相对秒数，保证五种速度和两个高度对应同一时刻。输出含课堂巡航与自动降落阶段，可用 `status` 区分。以下读取程序不需要启动节点。

```bash
python3 - <<'PY'
import csv
from pathlib import Path
import rosbag2_py
from rclpy.serialization import deserialize_message
from training_interfaces.msg import PidSample

root = Path("/evidence")
reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=str(root / "classroom-bag"), storage_id="sqlite3"),
            rosbag2_py.ConverterOptions("", ""))
columns = ("target", "position", "measured_velocity", "p_term", "i_term", "d_term", "command")
first = None
rows = 0
with (root / "pid-z.csv").open("w", newline="") as out:
    writer = csv.writer(out)
    writer.writerow(["time_s", "status", "target_m", "position_m", "velocity_m_s",
                     "P_m_s", "I_m_s", "D_m_s", "command_m_s"])
    while reader.has_next():
        topic, raw, _ = reader.read_next()
        if topic != "/training/pid_sample":
            continue
        sample = deserialize_message(raw, PidSample)
        if sample.status not in ("TRACKING", "COMPLETE"):
            continue
        stamp = sample.header.stamp.sec + sample.header.stamp.nanosec * 1e-9
        if first is None:
            first = stamp
        writer.writerow([stamp - first, sample.status] + [getattr(sample, col).z for col in columns])
        rows += 1
print(f"导出 {rows} 个样本")
PY
```

在 B 直接生成两幅共用时间轴的曲线。程序使用无窗口绘图后端，主机可直接打开本次记录目录中的 `pid-z.png`。

```bash
cd /evidence
MPLBACKEND=Agg python3 - <<'PY'
import csv
import matplotlib.pyplot as plt

with open("pid-z.csv") as stream:
    rows = list(csv.DictReader(stream))
if not rows:
    raise SystemExit("没有有效 PID 样本，请核对录包的时间段")
time_s = [float(row["time_s"]) for row in rows]
fig, (height, speed) = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
for axis, fields in [(height, ("target_m", "position_m")),
                     (speed, ("P_m_s", "I_m_s", "D_m_s", "command_m_s", "velocity_m_s"))]:
    for field in fields:
        axis.plot(time_s, [float(row[field]) for row in rows], label=field)
    axis.grid(True)
    axis.legend()
height.set_ylabel("Height (m)")
speed.set_ylabel("Vertical velocity (m/s)")
speed.set_xlabel("Time (s)")
fig.tight_layout()
fig.savefig("pid-z.png", dpi=150)
PY
```

也可以在**主机**打开 `pid-z.csv`。用电子表格按逗号导入数据，选择 **XY 散点图（带线）**。第一张图以 `time_s` 为 X，`target_m`、`position_m` 为 Y，表示目标高度与实际高度。第二张图仍以 `time_s` 为 X，把 P/I/D、`command_m_s`、`velocity_m_s` 作为五条 Y 曲线。将两张图导出到同一记录目录。

从曲线上挑一个上升时刻，比较 `P_m_s + I_m_s + D_m_s` 与 `command_m_s`。外环按 20 Hz 更新，基线对垂直指令限幅 ±0.55 m/s，对水平速度向量限幅 0.8 m/s。上升时 D 项由测量速度产生，方向向下；接近目标时常能看到它减小上升指令。航点编号 −1 表示原地爬升，随后是各平面航点。课堂降落由模型单独执行，PID 完成后仍可看到高度下降。

## 6. 换用 Gazebo、FAST-LIO 和 PX4 的混合 SITL

在已配置实验室 Noetic 后端的主机执行。需要本仓库的 ROS1 `devel/setup.bash`、Gazebo Classic 11、MAVROS 数据集与 PX4 v1.13.2 的 Gazebo 编译产物。首次配置见 [ROS1 环境与分包构建](ros1-student-lab.md#2-准备软件环境)。先停止其他 PX4 实例 0 和旧演示，再在宿主机仓库根目录启动。

```bash
cd "$HOME/thinkfly_lab"
export PX4_ROOT="$HOME/PX4_Firmware"
ls devel/setup.bash "$PX4_ROOT/build/px4_sitl_default/bin/px4"
./ros2/lab.sh sitl
```

脚本在主机单独启动传感器链和 MAVROS，负责把 `/clock`、FAST-LIO 位姿、机体系点云、PX4 本地里程计、飞控状态与 Gazebo 真值转给容器。Humble 按仿真时钟运行，PID 使用 FAST-LIO 反馈，ROS2 飞控桥通过本地网关将速度、OFFBOARD/解锁和 AUTO.LAND 请求交给 MAVROS。原始 `/scan_pc2` 与 `/livox/imu` 在 Noetic 后端观察；容器收到的是处理后的点云与里程计。

若在运行期间需要查看后端，另开**主机终端**，加载 Noetic 并连接专用 ROS master。完整 ROS1 演示通常使用 11461，此混合模式使用 11463。

```bash
source /opt/ros/noetic/setup.bash
export ROS_MASTER_URI=http://127.0.0.1:11463
rostopic echo -n 1 /scan_pc2/width
rostopic echo -n 1 /mavros/state
```

完成后，按本轮打印的目录打开 `flight.jsonl`，比较两种模式的 `max_z`、`min_box_gap` 和 `final_xy_error`。混合记录末尾的 `fcu` 给出了 `mode`、`armed`、`grounded` 等状态。额外的 `noetic-launch.log` 与 `noetic-link.log` 分别覆盖宿主机仿真和网关。交作业时按模式标注数据来源，保留每一轮的 `flight.jsonl`、测试摘要，以及交互练习的地图、bag、CSV 和曲线。

## 7. 停止、重跑和排障

交互模式下，先在各终端按 Ctrl+C 停止录制和启动项，再退出 B/C，最后在 A 输入 `exit`。运行脚本创建的容器会移除。主机 `/tmp` 可能在系统清理时删除，需留存的记录应复制到自己的主目录。每轮脚本都会打印新目录；下例用实际路径备份一轮。

```bash
read -rp "粘贴要保留的主机实验记录目录: " RUN_DIR
mkdir -p "$HOME/thinkfly-results"
cp -a "$RUN_DIR" "$HOME/thinkfly-results/"
```

| 症状 | 检查和恢复 |
|---|---|
| 镜像不存在、无法访问 Docker daemon | 在主机运行 `docker version`、`docker image ls`。先处理 daemon/账号访问问题，再导入或下载匹配的镜像。容器启动后没有外部网络 |
| 建不出包或 `colcon`/依赖缺失 | 查看本次 `build.log` 最早的错误。核对镜像标签和课程分支。如果实验室使用带依赖镜像，导入后设置 `TRAINING_ROS2_IMAGE`，重新启动产生干净工作空间 |
| B 报 `No such container` 或 `Package not found` | 保持 A 在 `shell` 模式，运行主机 `docker ps` 核对容器名。自动验收的容器不使用交互名称。B 进入后重新加载 Humble 和 `/tmp/ws/install/setup.bash` |
| 能列出路径话题，`echo` 一直无输出 | 查看 `ros2 topic info -v /training/path`，确认规划器仍存活。静态路线和地图用第 3 节的可靠、`transient_local` 订阅以取得已发布样本 |
| 查不到任何节点 | 在 A、B 的容器 shell 中运行 `echo "$ROS_DOMAIN_ID $ROS_LOCALHOST_ONLY"`，默认应为 `63 1`。两端进入同一容器，恢复各自环境设置。只有课堂合成模型时不需要 `/clock` |
| 地图空白或 `WAITING_ODOM` | 查看点云 frame `body`、位姿父系 `camera_init` 和两者的时间戳。混合模式再核对 `/clock`、宿主机 FAST-LIO 是否初始化，以及 `noetic-link.log` |
| SITL 报端口占用或后端未就绪 | 在主机查看本轮 `noetic-launch.log`、`noetic-link.log`，用 `ss -ltnp` 检查 11463、11464、4560。结束占用这些端口的旧实验，核对 `PX4_ROOT` 和第 6 节所需文件 |
| 验收结束为 false，或只看到 FAILED | 先读 `flight.jsonl` 最后一条中缺少的路径、地图、PID、真值或 FCU 字段，结合 `launch.log` 中首次异常和时间戳定位。课堂 `fcu: {}` 本身正常；SITL 需要实际飞控状态 |
| 保存地图没有退出，或录包重跑报路径已存在 | 保存器在收到 `/training/map_live` 后退出，先核对该话题与建图节点。重复录制请换一个新输出目录名，确保原 bag 完整保留 |
