# 在另一台 x86 主机恢复工程

公开仓库含 [4 个集成包](integration_ws/src/)、[3 份补丁](patches/)、[28 个上游版本](autoware.repos) 和 [恢复脚本](prepare.sh)。原机是 Ubuntu 22.04、ROS 2 Humble。下面的命令使用 Bash，止于编译和参数检查。

## 1. 准备两份文件

- 公开的 `autoware-diff-drive.zip` 或本仓库的 Git 副本。
- 从原机私下传输的 `migration-private.tar.gz`。其中有未打补丁的 Autoware 源码快照、5 个外部包、SDK 备份、地图和雷达网络配置。仅限内部迁移，请勿上传或放进 Git 目录。

在新机空目录内操作，先安装 git、unzip、python3-yaml。使用 Git 副本时跳过 unzip。请确保目标目录尚不存在。

```bash
unzip autoware-diff-drive.zip
tar -xzf migration-private.tar.gz
bash autoware-diff-drive/prepare.sh migration-private "$HOME/aw-car"
```

脚本复制源码，应用补丁，将雷达 JSON 的路径写入目标工作空间。移除旧机专用的仿真资源路径后，实车启动文件通过 ROS 包索引查找配置。不要把恢复后的目录推送到 GitHub。

若只有公开仓库，可在仓库根目录用 `vcs import --workers 1 . < autoware.repos` 拉取上游源码到 `autoware_humble/`，再按脚本的三个子目录分别应用补丁。外部驱动、SDK、地图和设备参数需要另外提供。仅浏览源码无需运行这些命令。

## 2. 安装依赖并按顺序编译

新机需具备 Humble、colcon、已初始化的 rosdep 和 Autoware Universe 开发环境。可先检查上游 `autoware_humble/setup-dev-env.sh`，按新机 GPU 条件选择 CUDA、TensorRT 和驱动。需联网安装系统依赖。另按 Livox SDK2 安装说明准备头文件和共享库，原机位于 `/usr/local/include` 与 `/usr/local/lib`。私有包的 `sdk/` 仅为原机二进制与头文件备份，跨系统优先重新编译 SDK2。

在同一个干净的 Bash 终端执行，每步成功后继续。避免加载旧工作空间。

```bash
source /opt/ros/humble/setup.bash
export ROOT="$HOME/aw-car"
export AUTOWARE_ROOT="$ROOT/autoware_humble"
rosdep update

cd "$ROOT/drivers"
rosdep install --from-paths src --ignore-src --rosdistro humble -y
MAKEFLAGS=-j2 colcon build --parallel-workers 2 --cmake-args -DROS_EDITION=ROS2 -DHUMBLE_ROS=humble -DCMAKE_BUILD_TYPE=Release

cd "$AUTOWARE_ROOT"
rosdep install --from-paths src --ignore-src --rosdistro humble -y
colcon build --symlink-install --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release

source "$ROOT/drivers/install/local_setup.bash"
source "$AUTOWARE_ROOT/install/local_setup.bash"
cd "$ROOT/integration_ws"
colcon build
```

Livox 驱动需要两个 CMake 参数，缺少 `HUMBLE_ROS` 会导致消息接口头文件查找失败。5 个外部包为 livox_ros_driver2、point_lio、loam_interface、sensor_scan_generation 和 um982_nmea_driver。使用相机时另装 realsense2_camera。

## 3. 新终端加载与无运动检查

```bash
export ROOT="$HOME/aw-car"
export AUTOWARE_ROOT="$ROOT/autoware_humble"
source /opt/ros/humble/setup.bash
source "$ROOT/drivers/install/local_setup.bash"
source "$AUTOWARE_ROOT/install/local_setup.bash"
source "$ROOT/integration_ws/install/local_setup.bash"
ros2 pkg prefix pb2025_control_bridge
ros2 launch pb2025_autoware_bringup pb2025_autoware.launch.py --show-args
```

保留 `--show-args`，只检查参数。系统诊断补丁通过 `AUTOWARE_ROOT` 定位传感器配置，换终端也要导出它。

| 必填参数 | 对应位置 |
|---|---|
| `map_path` | `$ROOT/map` |
| `pointcloud_map_path` | `$ROOT/map/pointcloud_map.pcd` |
| `lanelet2_map_path` | `$ROOT/map/lanelet2_map.osm` |
| `map_projector_info_path` | `$ROOT/map/map_projector_info.yaml` |

## 4. 恢复边界

- 需按新机核对雷达网卡配置、GNSS 串口、外参、TF、时间同步及地图投影。使用其他场地必须更换地图。车辆底层驱动、固件、感知模型和原车最终启动参数组合未打包。
- 集成入口默认关闭规划、控制和控制桥接，默认启用 GPS。空目标选项和测试输入不能证明障碍物停车能力。轻量化预设关闭部分安全检查。实车联调前应隔离动力，核对急停、速度反馈、指令唯一来源与控制限幅。
- 已在原机验证源码恢复、补丁应用、5 个外部包和 4 个集成包编译及参数枚举。验证使用原机已有的 Autoware 安装，加载时部分 CUDA 和 TensorRT 包提示缺失。未在全新系统重编译整个 Autoware，未验证节点运行或实车行为。
