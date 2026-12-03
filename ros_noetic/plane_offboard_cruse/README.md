！！！还没完全完成！！！
！！！还没完全完成！！！
！！！还没完全完成！！！

# plane_autotakeoff

使用offboard模式控制固定翼飞机的航线：
在完成自动起飞的情况下尝试本程序，目标是在飞机自动起飞后控制飞机定高巡航，航线绕出某些图形，理解offboard模式的控制逻辑

## 运行环境（同plane_autotakeoff）

- Ubuntu 20.04 + ROS Noetic
- PX4 Firmware(SITL)与 XTDrone(本机路径为 `~/PX4_Firmware`、`~/XTDrone`)复现时视情况而定
- QGroundControl，gazebo(用于观察飞行状态，提供飞行相关物理量)
- catkin 工作空间 `~/catkin_ws`

## 运行步骤

### 0. 编译节点

```bash
cd ~/catkin_ws
catkin build plane_offboard_cruse
source devel/setup.bash
```

### 1. 启动 Gazebo 与 PX4 SITL(终端 1)

```bash
cd ~/PX4_Firmware/launch
roslaunch px4 outdoor2.launch
```

等 Gazebo 窗口出现、确认模型正常加载、终端不再滚动后,再进入下一步。

### 2. 启动 XTDrone 通信脚本(终端 2)

```bash
cd ~/XTDrone/communication
python3 plane_communication.py 0
```

看到 `communication initialized` 即表示就绪。

### 3. 打开 QGC(可选,推荐)

启动 QGroundControl。PX4 SITL 会向 UDP 14550 广播 MAVLink 心跳,QGC 默认监听该端口,通常数秒内自动连接并显示飞行器。

### 4. 运行自动起飞节点(终端 3)

```bash
source ~/catkin_ws/devel/setup.bash
rosrun plane_autotakeoff plane_autotakeoff_node
```

### 5.关注QGC中飞机模式的变化与ros消息的时序关系

起飞过程中，飞机完全被飞控的内置程序控制，QGC显示takeoff模式，当起飞完成后，程序将在通信节点发布offboard指令，此时飞控切换到offboard（板外控制）的模式，QGC顶部会有提示，其输出的电机，舵面控制量改由外部传入的坐标经飞控解算决定。
观察运行communication脚本的终端上显示的消息和QGC显示的控制模式，并且可以观察gazebo中飞机模型的实际行为，可以发现飞机航向趋向于指向当前位置与offboard发送的坐标之间的连线。

程序流程:

1.

终端输出示例(节选):

```text


...
```

## 可能的问题

## 文件说明
