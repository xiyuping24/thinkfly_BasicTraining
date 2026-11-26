# 第三方源码

训练工作空间保留了 Noetic 下运行激光里程计所需的源码、消息和原始许可证。

| 包 | 来源与本仓库的修改 |
| --- | --- |
| fast_lio | 来自本地 FAST-LIO2 分支，保留机体外参、重力对齐、IKFoM、ikd-Tree 和地图前端。上游基准提交记录在 `fast_lio/UPSTREAM_COMMIT`。构建目标为 `fastlio_mapping`。[FAST-LIO](https://github.com/hku-mars/FAST_LIO) |
| livox_laser_simulation | 保留 Mid360 的非重复扫描方向与 ODE 射线求交，通过 ROS 直接发布带 Gazebo 测量时间戳的 XYZI 点云。[Mid360_imu_sim](https://github.com/qiurongcan/Mid360_imu_sim) |
| livox_ros_driver2 | 保留 FAST-LIO 预处理接口使用的 `CustomPoint` 和 `CustomMsg` 两个 ROS 1 消息定义。[Livox ROS Driver 2](https://github.com/Livox-SDK/livox_ros_driver2) |

训练模型从原始 Mid360 CSV 的第一条记录开始，每八条取一条，总计 100,000 组方向。每个 0.1 秒的仿真帧依次读取 3,000 组，读到末尾后循环。雷达和 IMU 同轴同原点，位于机体中心上方 0.10 米。每次启动从指定 PX4 仓库读取 Iris 机体模型。
