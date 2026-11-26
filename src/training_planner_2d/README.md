# 练习：从静态地图规划二维航点

加载工作空间后，以下命令可独立运行。规划器从 YAML/PGM 读取地图，适合单独练习和替换 A*。

```bash
roslaunch training_planner_2d plan.launch
# 另一个终端
rostopic echo -n 1 /training/path
```

内置地图 `maps/classroom.yaml` 对应 7 × 6 m 的训练区域，中间的长方体以 (1.5, 0) m 为中心，横截面为 0.6 × 1.0 m。默认从 (0, 0) m 到 (3, 0) m。以下命令可复用上一练习保存的地图。

```bash
roslaunch training_planner_2d plan.launch map_file:=/tmp/my_survey.yaml \
  start_x:=0.0 start_y:=0.0 goal_x:=3.0 goal_y:=0.0 inflation_m:=0.4
```

`/training/map_static` 是 `map_server` 发布的栅格。`/training/path` 是锁存的 `nav_msgs/Path`，所有点使用 `map` 系，单位为米。二维路径的 z 值为 0，跟踪器单独设置巡航高度。

规划器将非自由格和地图边缘按 `inflation_m` 向外扩展，以向上取整的方形邻域留出机体余量。八邻域 A* 只走已知自由格，斜向前进时检查相邻的两格。压缩航点时检查直线穿过的每一个格子。输出保留用户指定的起点和终点。若起终点在未知区、膨胀区或两个不连通的区域，节点会报告原因并退出。用实际地图规划前，应先观察整条路线及其两侧的净空。

```bash
rostest training_planner_2d planner.test
python3 "$(rospack find training_planner_2d)/test/test_planner.py"
```

ROS 测试从内置地图规划，逐段检查路径到长方体的距离至少为 0.4 m，并核对航点的坐标系和端点。第二条命令无需启动 ROS master，覆盖封闭墙、未知区域、对角线拐角、膨胀后封闭的窄通道和自定义坐标端点。
