# 思飞新生仿真课 · ROS 2 Humble

在 Ubuntu 22.04 上直接使用 ROS 2 Humble。已有 Humble 的同学从[学生手册的编译步骤](docs/ros2-student-lab.md#编译和分包测试)开始核对依赖。Docker 是同一课程的可选环境。使用 Ubuntu 20.04 + ROS Noetic 的同学选本仓库的 `ros1-noetic` 分支。

| 实验 | 学生要复现什么 | 交什么 |
|---|---|---|
| 1. 传感器与定位 | Gazebo Iris 上的模拟 Mid360 和 IMU → FAST-LIO → 里程计与机体系点云 | 输入输出频率、坐标系和一段静置记录 |
| 2. 二维建图 | 用同时刻的点云和位姿更新占据栅格 | 能看到箱体前表面的 PGM/YAML |
| 3. 静态规划 | 在给定地图上膨胀障碍，用二维 A* 从 (0,0) 到 (3,0) | 绕箱路径，以及封路时的结果 |
| 4. 位置 PID | 根据航点、估计位置和速度计算地图系速度指令 | 高度目标、实测高度和速度指令随时间的曲线 |
| 5. 飞控闭环 | MAVROS 将速度设定值送给 PX4 SITL，观察 OFFBOARD、跟踪、降落和上锁 | 独立真值验收记录 |

同一间教室、同一只箱子和同一套 PID 增益用于两条分支。实时地图可以保存再规划；标准验收统一读取随课静态地图。FAST-LIO 的位姿和速度反馈给 ROS 位置外环。PX4 的速度和姿态内环使用机内估计，模拟 GPS 保持开启。Gazebo 真值仅供验收。带 `training_` 前缀的包可在 `src/` 找到，`training_sim` 负责整合启动。

[学生逐步复现手册](docs/ros2-student-lab.md) · [本分支验收记录](docs/ros2-validation.md)
