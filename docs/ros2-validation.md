# 原生 Humble 仿真验收 · 2026-11-26

在 amd64 Ubuntu 22.04.5、ROS 2 Humble、Gazebo Classic 11.10.2、MAVROS 2.17.0 中完成。宿主为 Noetic 工作站，此次用 Docker 隔离 Jammy。Gazebo、Mid360、IMU、FAST-LIO、建图、规划、PID、MAVROS 和 PX4 运行在同一个断网容器里。学生在原生 Jammy 上使用同一组 colcon 和 ROS 2 命令。本次平台为 Linux amd64。其他架构、ROS 2 发行版及真机需要分别验证。

| 项目 | 实测结果 |
|---|---|
| 工作空间 | colcon 编译全部 8 包，18 条测试记录通过，0 错误、失败或跳过 |
| FAST-LIO 独立测试 | 用 51 次合成扫描、510 组 IMU 测量重建平移；真值 0.800 m，估计 0.796 m；机体系速度真值 0.200 m/s，估计 0.206 m/s |
| 地面轮 | 模拟扫描每帧 3000 点，里程计为 camera_init → body；实时栅格在箱体前表面检出 21 格，静态路径 6 个航点，PX4 已连接且上锁。[观测结果](examples/ground.json) |
| 飞行轮 | OFFBOARD 解锁、绕箱、AUTO.LAND、落地上锁；真值落点水平误差 0.187 m、空中最近目标距离 0.079 m、箱体最小净空 0.532 m、最高 1.328 m。收到 378 帧 FAST-LIO 位姿和 590 个有效跟踪样本。[观测结果](examples/flight.json) |
| 学生提交物 | 两轮均保存了实测 PGM/YAML；逐帧 PID 样本可用于核对目标高度、估计高度及速度控制量。[纵向数据](examples/altitude.csv) · [参考曲线](examples/altitude.png) |

基础镜像固定为 `osrf/ros@sha256:3d87cf339919a85cff7743ec9ba5e7ec81ccc26c9f722f1c7a6af5008dfdc128`。镜像构建时可设置 `UBUNTU_MIRROR` 和 `ROS_MIRROR` 指向已签名的软件包镜像，见 [Dockerfile](../docker/Dockerfile)。PX4 与课程仓库分开发放。此次复用实验室 x86_64 PX4 v1.13.2 固件（基于 `46a12a09bf11c8cbafc5ad905996645b4fe1a9df` 的本地工作树）和对应 sitl_gazebo 子模块（`48440d7b5c78a21182415266334981f1163f4b2c`），用 Jammy 重编 Iris 所需的 8 个插件。实际 UDP 端口为 24540/34580，启动程序从固件配置读取。原生裸机全新安装及上游未经修改的固件构建仍需独立复验。

## 干净克隆复现

从分支的源码提交 `3f9210d` 重新克隆，使用另一个空工作空间，按学生手册编译全部 8 包并运行分包测试，18 条测试记录全部通过。顺序执行 `python3 scripts/verify_sitl.py` 和 `python3 scripts/verify_sitl.py --flight`，均以退出码 0 结束并保存地图。第二次飞行的落点水平误差为 0.188 m，空中最近目标距离 0.079 m，箱体最小净空 0.528 m，最大真值高度 1.327 m。[干净克隆的观测结果](examples/student-flight.json)
