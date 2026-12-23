# 基于 Autoware 的四轮差速园区无人车

个人独立项目 · x86 · ROS 2 Humble · Autoware

[集成源码](integration_ws/src/) · [Autoware 补丁](patches/) · [换机部署](DEPLOY.md) · [版本清单](autoware.repos)

我把 Autoware 的轨迹控制接入四轮差速底盘，让实车沿规划轨迹行驶、自动转弯并在终点停车。项目面向封闭园区，目前处于原型验证阶段。

| 四轮差速实车 | RViz 点云与轨迹 · 约 6 倍速 |
|:---:|:---:|
| ![实车与车载设备](assets/platform.jpg) | [![弯道处的轨迹变化](assets/route.gif)](assets/rviz.mp4) |

[查看完整 RViz 视窗录屏（MP4，2 分 29 秒）](assets/rviz.mp4) · [实车调试记录](troubleshooting.md)

录屏展示点云与轨迹的变化，未包含车外行驶画面。障碍物停车尚未跑通，行人避让和长期稳定运行仍是后续目标。

## 从转向角到差速控制

Autoware 输出目标速度和转向角，底盘接收线速度和角速度。我编写了 ROS 2 桥接节点，将控制指令转换为 `/cmd_vel`。下面是实际回调中的转换与限幅逻辑。

```python
velocity = float(msg.longitudinal.velocity)
steering = float(msg.lateral.steering_tire_angle)

if abs(velocity) < 1.0e-3 and self._publish_zero_when_stopped:
    angular = 0.0
else:
    angular = 0.0 if abs(self._wheelbase) < 1.0e-6 else velocity * math.tan(steering) / self._wheelbase

if abs(angular) > self._max_angular_velocity > 0.0:
    scale = self._max_angular_velocity / abs(angular)
    velocity *= scale
    angular *= scale

cmd = Twist()
cmd.linear.x = max(min(velocity, self._max_linear_velocity), -self._max_linear_velocity)
cmd.angular.z = max(min(angular, self._max_angular_velocity), -self._max_angular_velocity)
```

角速度超限时先同比缩小线速度与角速度，以尽量保持轨迹曲率。等效轴距影响转向响应。调试急弯时，我先清理了重复发布速度指令的桥接进程，再检查单实例下的转向饱和与路径曲率。

## 系统架构

下图按源码中的接口关系绘制。虚线表示尚未跑通的功能链路。定位与感知的实际启动组合需以对应试验记录为准。

```mermaid
flowchart TD
    A["MID-360 激光雷达与 IMU"] --> B["Point-LIO 里程计"]
    B --> C["速度消息适配"]
    A --> D["点云格式转换"]
    D --> E["NDT 点云匹配"]
    M["PCD 点云地图"] --> E
    E --> F["EKF 定位"]
    C --> F
    F --> G["Autoware 路径与轨迹规划"]
    H["Lanelet2 路网与目标点"] --> G
    G --> I["MPC 横向控制与 PID 纵向控制"]
    F --> I
    I --> J["自编控制桥接节点"]
    J --> K["四轮差速底盘"]
    D -.-> L["障碍物感知"]
    L -.-> G
```

## 我独立完成的工作

| 环节 | 具体工作 | 原工作空间中的实现位置 |
|---|---|---|
| 部署与传感器 | 编译部署 Autoware，接入传感器驱动，配置外参和静态 TF | `tools/`、`pb2025_sensor_bringup/launch/sensors.launch.py` |
| 建图与定位 | 使用 Point-LIO 采集点云地图，制作 Lanelet2 路网，接入 NDT、EKF 和位姿初始化接口 | `tools/record-pcd-map.sh`、`pb2025_autoware_bringup/launch/pb2025_autoware.launch.py` |
| 数据适配 | 编写 Python 和 C++ 点云转换节点，转换里程计消息，检查消息延迟 | `pb2025_livox_direct/src/livox_custom_to_pointcloud2.cpp`、`odometry_to_pose_twist.py`、`check_msg_latency.py` |
| 规划与控制 | 配置车辆尺寸，调整 MPC、PID 的转向收敛和停车条件，制作分模块测试预设 | `vehicle_info.param.yaml`、`mpc.param.yaml`、`pid.param.yaml`、`pb2025_lightweight_preset.yaml` |
| 底盘与实车 | 编写转向角到角速度的桥接节点，排查重复指令发布、弯道内切和停车问题 | `pb2025_control_bridge/pb2025_control_bridge/control_to_cmd_vel.py`、[调试记录](troubleshooting.md) |

公开仓库收录四个 ROS 2 集成包与 Autoware 差异补丁。表中的 tools 路径指原机辅助脚本，未随仓库发布。传感器驱动、Point-LIO、NDT、EKF、Autoware 规划与控制算法来自开源项目。我的工作集中在部署、接口开发、参数适配和实车验证。

## 验证范围

轻量化控制预设会关闭自动紧急制动和碰撞检测等模块，测试节点可提供模拟输入。总启动文件默认使用标准预设，具体演示所用参数待确认。含模拟输入的记录应单独标注，不能作为真实感知或安全功能的验证依据。

## 待测指标

| 指标 | 验证方法 | 结果 |
|---|---|---|
| 横向跟踪误差 | 同步记录定位与参考轨迹，分别统计直道和弯道的横向偏差 | 待测 |
| 终点停车误差 | 统计车辆静止后参考点到目标点的距离 | 待测 |
| 点云链路延迟 | 在统一时钟和相同输入下比较采集时间与接收时间 | 待测 |
| 重复运行稳定性 | 固定路线与配置，记录运行次数、完成次数和人工接管原因 | 待测 |
