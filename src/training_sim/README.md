# training_sim · 用点云和 IMU 估计机体运动

这项练习回答一个问题：飞机升高 1 米时，怎样用环境中的反射面测出这段位移？Gazebo 在每一帧按 Mid360 扫描方向求交，得到机体系下的三维点。IMU 测得角速度与比力。FAST-LIO 用 IMU 预测运动，再把扫描点与局部地图中的平面匹配，更新位姿。训练室的墙和箱体提供水平方向的约束，3.80 m 高的顶棚给向上发射的激光提供高度约束。

## 先在地面观察

在仓库根目录运行 `bash scripts/build.sh` 和 `bash scripts/run_demo.sh`。打开另一个终端，执行以下命令。默认演示让飞机静置，可以等滤波器完成初始化后逐个检查数据。

```bash
source devel/setup.bash
export ROS_MASTER_URI=http://127.0.0.1:11461
rostopic echo -n 1 /scan_pc2/header
rostopic echo -n 1 /scan_pc2/width
rostopic echo -n 1 /livox/imu/linear_acceleration
rostopic echo -n 1 /Odometry/pose/pose
rostopic hz /cloud_registered_body
```

模型出生后会先落到地面。静置时加速度模长接近 9.81 m/s²，角速度模长接近零。两者连续稳定 2 秒后，`imu_stability_gate.py` 将 IMU 样本转发给 FAST-LIO。第一帧位姿的高度包含雷达至机体原点的安装偏移。练习中比较起飞前后的高度差。

| 话题 | 消息与参考系 | 用途 |
| --- | --- | --- |
| `/scan_pc2` | `sensor_msgs/PointCloud2`，`mid360_link` | 每 0.1 秒尝试 3,000 条射线，只保留量程内的返回点，字段为 x、y、z、intensity |
| `/livox/imu` → `/livox/imu_stable` | `sensor_msgs/Imu`，`mid360_link` | 观察生成瞬间的冲击和稳定后的比力 |
| `/Odometry` | `nav_msgs/Odometry`，父系 `camera_init`、子系 `body` | 初始化坐标系中的机体位姿，以及机体系速度 |
| `/cloud_registered_body` | `sensor_msgs/PointCloud2`，`body` | 已换算到机体原点的点云，与同一时刻的里程计交给建图模块 |
| `/mavros/local_position/odom` | `nav_msgs/Odometry`，PX4 本地 ENU | PX4 内部估计使用仿真 GPS，可独立与 FAST-LIO 比较 |

`camera_init` 是 FAST-LIO 沿用的初始化坐标系名称。机头为 +X，机体左侧为 +Y，上方为 +Z。雷达和内部 IMU 在同一点，位于机体原点上方 0.10 m。修改安装位姿时，应同时更新模型生成代码与 `publish/lidar_in_body_xyz`、`publish/lidar_in_body_rpy`，让两路输出继续使用相同的机体坐标。

## 追踪一次飞行

退出地面演示后，运行 `bash scripts/run_demo.sh flight:=true`。在观测终端执行 `rostopic echo /Odometry/pose/pose/position`，留意垂直上升、平移和降落三个阶段。再运行 `python3 scripts/verify_sitl.py --flight` 前先结束交互演示。验收日志中的 `truth` 来自 Gazebo，`odom` 来自 FAST-LIO，`px4_odom` 来自 PX4。三路高度先各自减去静置时的读数，就能比较同一次升降的结果。

## 阅读入口

- [启动文件](launch/sensors.launch) 连接 PX4、Gazebo、MAVROS、IMU 稳定检查和 FAST-LIO。运行总入口会按所选 PX4 固件的配置识别 MAVLink UDP 端口。
- [房间模型](worlds/training.world) 定义地面、箱体和测距用的墙面与顶棚。[机体生成脚本](scripts/iris_model.py) 读取外部 PX4 的 Iris，装入 [Mid360 传感器模型](models/training_mid360/mid360.sdf)。
- [滤波参数](config/fast_lio.yaml) 设置模拟点云输入、近距离盲区、体素大小和安装外参。[依赖来源](../vendor/README.md) 记录 FAST-LIO、Mid360 插件和 Livox 消息的出处。
