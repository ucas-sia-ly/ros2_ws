# car_control

ROS2 Foxy 小车主包：Bingda 底盘、主控串口、全向雷达避障、Cartographer 建图、状态续建和 Nav2 导航。

统一入口 `/home/epic/ros2_ws/car`。雷达使用同工作空间唯一的 rplidar_ros 驱动。

```bash
cd /home/epic/ros2_ws
bash ./car build
bash ./car test --all
```

[代码与操作指南](docs/代码阅读与实践指南.md) 说明硬件、模式切换、两种建图后端、保存续建和离线验证。速度、外廓和雷达外参分别集中在 config/motion.yaml、collision.yaml、sensors.yaml。所有运动输入共用一个 command_router；SLAM 不直接控制底盘。


### 自主探索建图

`car explore` 启动 Cartographer、Nav2 和适配后的上游 explore_lite；默认待命，不自动运动。工作台的“实时建图 → 自主探索建图”提供会话、开始、暂停、停止和保存入口。

先在工作台启动探索建图会话，等待地图与规划器就绪，再由操作人启用运动并点击开始。暂停/停止后，Cartographer继续建图，方便检查与保存；继续前需要重新启用运动。结束探索建图会话才退出整组建图/导航节点。

算法来自 robo-friends/m-explore-ros2，固定e40e857b6af6e64f82514efdcd2cb9844ea77dc4；原BSD许可证与改动说明见相邻m-explore-ros2/LICENSE和UPSTREAM.md。前沿搜索与聚类复用上游实现，控制适配层不选择前沿。

探索期间关闭AMCL和静态地图服务器，由Cartographer提供实时/map与map→odom；默认使用实测里程计辅助。探索目标、全局/局部代价地图共用config/collision.yaml中的车身外廓和余量。界面控制租约丢失、传感器异常或地图定位明显跳变时暂停，并要求显式重新开始。

最新避障调整：侧边碰撞反馈后，额外底盘避障重新开启，车身余量5cm、提前减速25cm；全局/局部膨胀半径50cm、衰减系数6，雷达高度0.25m。
