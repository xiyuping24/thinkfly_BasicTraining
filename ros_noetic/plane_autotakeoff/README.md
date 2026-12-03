# plane_autotakeoff
基于 XTDrone + PX4 SITL 的固定翼自动起飞最小演示。

节点把 `ARM`、`AUTO.TAKEOFF` 等字符串指令发布到 XTDrone 通信节点的话题上,由 `plane_communication.py` 翻译成 mavros 的解锁与模式切换服务;同时订阅 `/plane_0/mavros/state` 获取当前飞行模式,判断起飞是否完成。

## 运行环境

- Ubuntu 20.04 + ROS Noetic
- PX4 Firmware(SITL)与 XTDrone(本机路径为 `~/PX4_Firmware`、`~/XTDrone`)复现时视情况而定
- QGroundControl，gazebo(用于观察飞行状态，提供飞行相关物理量)
- catkin 工作空间 `~/catkin_ws`

## 运行步骤

### 0. 编译节点

```bash
cd ~/catkin_ws
catkin build plane_autotakeoff
source devel/setup.bash
```

### 1. 启动 Gazebo 与 PX4 SITL(终端 1)

```bash
cd ~/PX4_Firmware/launch
roslaunch px4 outdoor2.launch
```

该 launch 文件会:

- 加载 `outdoor2.world` 场景;
- 启动机型为 `plane` 的 PX4 SITL 实例;
- 在 `(0, 0, 1)` 处生成固定翼模型 `plane_0`,并启动对应 mavros。
使用者可以尝试更改一些参数，观察模型变化

等 Gazebo 窗口出现、确认模型正常加载、终端不再滚动后,再进入下一步。

### 2. 启动 XTDrone 通信脚本(终端 2)

```bash
cd ~/XTDrone/communication
python3 plane_communication.py 0
```

参数 `0` 是飞机编号。脚本会等待 `/plane_0/mavros/state` 出现,创建 `/xtdrone/plane_0/cmd` 的订阅者,并持续发布 setpoint。看到 `communication initialized` 即表示就绪。


### 3. 打开 QGC(可选,推荐)

启动 QGroundControl。PX4 SITL 会向 UDP 14550 广播 MAVLink 心跳,QGC 默认监听该端口,通常数秒内自动连接并显示飞行器。

### 4. 运行自动起飞节点(终端 3)

```bash
source ~/catkin_ws/devel/setup.bash
rosrun plane_autotakeoff plane_autotakeoff_node
```

程序流程:

1. 构造函数创建发布器/订阅器,等待 2 秒,打印 `cmd_pub subscribers`(应为 1);
2. 发送 `ARM`,等 1 秒;
3. 发送 `AUTO.TAKEOFF`;
4. 轮询 mavros 状态,依次等待 `AUTO.LOITER` 和 `AUTO.MISSION`,每次最多 10 秒;
5. 打印 `Takeoff complete.`。

终端输出示例(节选):

```text
[ INFO] cmd_pub subscribers: 1
[ INFO] === ARM ===
[ INFO] CMD -> ARM
[ INFO] === AUTO.TAKEOFF ===
[ INFO] CMD -> AUTO.TAKEOFF
[ INFO] Waiting for mode: AUTO.LOITER (timeout 10.0s)
...
```
判断起飞是否成功,应以 Gazebo/QGC 中飞机的实际运动为准。该程序没有询问飞控状态，终端不打印状态提示

## 在 Gazebo 中观察

1. 起飞前:飞机停在跑道上静止。
2. 发送 ARM 后:螺旋桨起转,飞机解锁。
3. 发送 AUTO.TAKEOFF 后:飞机沿跑道滑跑加速离地爬升。
4. 到达约 30 m 后:自动转入 AUTO.LOITER,开始盘旋。
5. 可以在gazebo模型栏中找到plane_0，右键跟随

如果飞机没有动作,检查运行communication的终端是否打印了 `CMD -> ARM` / `CMD -> AUTO.TAKEOFF`等解锁与模式切换信息，若打印了，可以查看QGC中有没有failsafe相关报错并处理。


## 可能的问题

- 飞机模型未正常加载:
        解决方案：在launch文件中检查模型相关参数是否设置为plane（详见语雀文档-配置与控制不同无人机 的固定翼部分）
- 飞机处于failsafe模式不允许解锁
        解决方案：在 QGroundControl 中修改参数 NAV_DLL_ACT，将其设为 0（禁用）。


## 文件说明
| `include/plane_autotakeoff/planetakeoff.h` | `PlaneAutoTakeoff` 类声明:发布/订阅成员、状态回调、等待函数与起飞阶段函数 |
| `src/main.cpp` | 程序入口:`ros::init` 初始化节点,创建 `PlaneAutoTakeoff` 并调用 `run()` |
| `src/planeautotakeoff.cpp` | 构造函数:发布 `/xtdrone/plane_0/cmd`,订阅 `/plane_0/mavros/state`;等待 2 秒后打印命令话题的订阅者数量 |
| `src/callbacks.cpp` | mavros 状态回调:保存最新的 `mavros_msgs::State` 并置 `state_received_` |
| `src/sends.cpp` | `sendCmd()`:把 `ARM`、`AUTO.TAKEOFF` 等字符串发布到 XTDrone 命令话题 |
| `src/takeoffs.cpp` | `armAndTakeoff()`:先发 `ARM`,等 1 秒,再发 `AUTO.TAKEOFF` |
| `src/waits.cpp` | `waitForMode()`:按 10 Hz 轮询状态直到模式匹配或超时;`waitTakeoffComplete()`:依次等待 `AUTO.LOITER`(10 秒)和 `AUTO.MISSION`(10 秒) |
| `src/run.cpp` | 顶层流程:`armAndTakeoff()` → `waitTakeoffComplete()` → 打印 `Takeoff complete.` |
| `CMakeLists.txt` | 编译配置:除 `main.cpp` 外的源文件编成 `plane_autotakeoff_lib`,`main.cpp` 链接该库生成节点 |
| `package.xml` | 包信息与依赖声明(`roscpp`、`std_msgs`、`mavros_msgs`) |
