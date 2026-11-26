# 练习：从 FAST-LIO 点云建立占据栅格

在已经加载此工作空间的终端运行。下面的测试会自行启动 ROS master，生成位姿和点云，并检查旋转后的障碍物位置、自由栅格及导出的图像。

```bash
rostest training_mapping mapping.test
```

接入仿真或已录制的数据时，先启动建图节点。在另一个已加载工作空间的终端执行保存命令。

```bash
roslaunch training_mapping mapping.launch
roslaunch training_mapping save_map.launch prefix:=/tmp/my_survey
```

| 接口 | 约定 |
| --- | --- |
| `/Odometry` | `nav_msgs/Odometry`，父系 `camera_init`，子系 `body` |
| `/cloud_registered_body` | `sensor_msgs/PointCloud2`，XYZ 以机体系 `body` 的米表示 |
| `/training/map_live` | 锁存的 `nav_msgs/OccupancyGrid`，`map` 系。-1 为未知，0 为自由，100 为占据 |
| `/tmp/my_survey.yaml`、`.pgm` | 可直接给 `training_planner_2d` 的 `map_file` 参数 |

建图节点按消息时间戳配对位姿与点云，默认最大差 35 ms。回放 ROS bag 时先设置 `rosparam set /use_sim_time true`，再启动建图节点并用 `rosbag play --clock <文件.bag>` 回放。节点用位姿的平移和完整四元数把点投到地图，在离地 0.12–2.0 m 的区间提取障碍，用 Bresenham 射线标记已观察的自由格。已识别的静态障碍会保留到本次建图结束。栅格保存前不做膨胀。

默认地图为 70 × 60 格，每格 0.1 m，左下角为 (-2, -3) m。`ground_z` 是地面在里程计系的高度，默认 -0.15 m；`ray_origin` 是激光发射点在机体系的位置。点云已经完成外参变换，修改此参数只影响射线起点和距离筛选。训练场景要求 `map` 与 `camera_init` 原点和轴向重合。更换实物或场地时应测量高度、安装偏移和地图原点。
