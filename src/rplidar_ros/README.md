# rplidar_ros：当前小车雷达驱动

> 本机普通终端默认加载 ROS 1。手动执行 source、ros2 或 colcon 前，先运行 bash /home/epic/ros2_ws/car shell 进入干净的 ROS 2 子终端；car 命令会自动隔离环境。

源码来自 Slamtec 的 rplidar_ros，保留原 SDK、驱动和许可证。此工作空间仅保留当前小车需要的启动入口，不再附带其他型号、TCP 和 RViz 的启动示例。

- `launch/lidar.launch.py`：独立启动雷达，用于检查 `/scan`。
- `config/lidar.yaml`：唯一雷达配置，整车的 `car_control/lidar_watch.py` 与独立 launch 共用。
- `src/`、`include/`、`sdk/`：驱动及 SDK 实现。

当前配置使用稳定串口路径、115200 波特率、`laser` 坐标系和 `/scan` 话题。

日常整车启动：

```bash
cd /home/epic/ros2_ws
bash ./car hardware
```

这时由 lidar_watch 管理雷达进程和断流重连，不需要再执行独立雷达启动。

只检查雷达时，在加载工作空间和实车 ROS 域的终端运行：

```bash
source /opt/ros/foxy/local_setup.bash
source /home/epic/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=19
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 launch rplidar_ros lidar.launch.py
```

临时换串口可以传入 `port:=/dev/ttyUSB0`；其他参数在 config/lidar.yaml 中修改。整车入口和独立入口会占用同一个串口，只运行其中一个。独立入口不启动 RViz；可另开 RViz 查看扫描。

## ROS 1 / ROS 2 环境隔离

这台主机的普通终端会自动加载 Noetic/MAVROS；系统 Foxy 的历史父依赖记录也含 Noetic。不要在已经加载 ROS 1 的终端继续叠加 ROS 2。推荐从工作空间运行：

```bash
cd /home/epic/ros2_ws
bash ./car shell
```

进入这个干净的 ROS 2 子终端后，`echo $ROS_DISTRO` 应为 `foxy`，可直接使用 ros2 或 source install/setup.bash，退出用 exit。car build、car exec、离线测试入口会自行隔离环境；仅加载 Foxy local_setup，再加载工作空间 local_setup，避免继承系统安装中残留的 Noetic 父依赖。不通过 unset ROS_DISTRO 隐藏警告。

## 车体近回波

`config/lidar.yaml` 的 `min_range: 0.20` 将雷达中心20cm以内的有限回波设为NaN（未知），保留外部距离和原有无回波语义；同一份 `/scan` 供Cartographer、Nav2和底盘控制门使用。此圆形过滤区域按当前雷达居中和42cm车宽设置，不能替代车身轮廓、停车余量或遮挡盲区检测；雷达水平安装位置改变后需重新核对。
