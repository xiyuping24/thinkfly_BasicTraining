# ROS 2 Humble 教学版验收 · 2026-11-26

在 Linux amd64 主机上使用 Docker、Ubuntu 22.04.5、ROS 2 Humble。镜像为 `osrf/ros@sha256:3d87cf339919a85cff7743ec9ba5e7ec81ccc26c9f722f1c7a6af5008dfdc128`。每次启动新建容器，将只读源码复制到临时工作空间，重新运行 colcon。课堂模式仅使用容器中的 ROS 2。混合模式通过仅属于这一轮实验的 Unix socket 与本机仿真后端通讯。两种容器都以普通用户运行并关闭外部网络。

## 自动实验

| 入口 | ROS 2 构建和包测试 | 整机或模型的实测结果 |
|---|---|---|
| `./ros2/lab.sh classroom` | 6 包构建通过，21 项测试通过，0 跳过 | ROS 2 模拟机体沿 6 个航点绕障并着地，最后一轮 XY 误差 0.077 m，机体中心距箱体水平边缘最小 0.392 m，最高 Z 1.200 m |
| `./ros2/lab.sh sitl` | 新容器重新构建，21 项测试通过，0 跳过 | ROS 2 飞控状态机进入 OFFBOARD、解锁、跟踪、请求自动降落。最终 PX4 报告 AUTO.LAND、已着地并上锁，Gazebo 真值的落地 XY 误差 0.155 m，中心至箱体最小水平距离 0.531 m，最高 Z 1.327 m |

更早的一轮混合联调也完成了全程，落地 XY 误差 0.199 m。验收使用轨迹和状态阈值，单次路径耗时和落点可随仿真调度略有变化。最终两种入口均以退出码 0 收尾，各输出一张 70 × 60 的实测栅格和一份逐帧 PID CSV。课堂版记录了 230 帧有效跟踪 PID，混合模式记录了 559 帧。

## 学生实验的实操检查

按手册在交互容器的一个终端启动 rosbag2，在另一个终端启动课堂闭环。晚加入的订阅者读取到了保留的 `map` 系路径。SQLite3 bag 记录了 8 个话题、6,719 条消息。用手册里的命令反序列化了 790 个 PID 样本，并导出 1350 × 900 的[参考图](examples/ros2-classroom-pid-z.png)和[原始纵向 CSV](examples/ros2-classroom-pid-z.csv)。

## 验证范围

两种入口中的占据栅格、静态地图规划、位置 PID、诊断消息和控制状态机均为 ROS 2 节点。课堂机体提供理想里程计和合成射线点云。混合整机实验使用[已验证的 Noetic 后端](simulation-validation.md)承载 Gazebo Classic、模拟 Mid360、FAST-LIO 和 MAVROS，运行本机 PX4 v1.13.2 SITL。全栈纯 Humble 的 FAST-LIO、Gazebo 和原生 MAVROS 接法没有做整机验收；硬件测试属于后续阶段。
