# ROS 2 小车

统一入口：`bash ./car`。详细操作见 [代码阅读与实践指南](src/car_control/docs/代码阅读与实践指南.md)。

```bash
cd /path/to/ros2_ws
bash ./car build
bash ./car limits
```

| 目录 | 内容 |
|---|---|
| src/car_control | 小车主程序、配置、地图、必要测试和阅读指南 |
| src/rplidar_ros | 当前雷达驱动、唯一启动文件及参数 |
| tools/car_console | 电脑端SSH远程工作台源码（Windows便携版/Linux电脑） |
| tools/headless | 无显示器维护和恢复工具 |
| runtime/car | 当前运行日志与最近一次验证结果 |
| recordings | 保留的原始 ROS 录包与串口记录，非源码 |
| build / install / log | 自动生成的构建产物 |

主包 scripts 集中存放后台会话、离线测试、串口日志解码和Cartographer 依赖安装。运行输出集中存储，源码中不保留历史截图和日志；离线测试结束会清理临时配置。ROS / Nav2 使用官方 Foxy 依赖，Cartographer 运行库放在 runtime/dependencies，依赖声明在 package.xml 中。

手动运行 ROS 2 命令前，请先执行 `bash ./car shell` 进入隔离终端。普通终端可能已加载 ROS 1，不要直接叠加 source。

硬件仅启动一套：car hardware 与 ros2 launch car_control hardware.launch.py 共用单实例检查。前台 Ctrl+C 或后台 session.py stop hardware 会结束对应整组硬件。

本次新增：主控串口输入、各模式共用的全向雷达避障、Cartographer 与纯激光建图、SLAM 状态保存续建。完整操作以 [主包指南](src/car_control/docs/代码阅读与实践指南.md) 为准。
# ros2_ws

## 工作台与验证

实际使用的工作台统一维护在tools/car_console，取代旧的小车端8000端口入口；服务运行在操作电脑，小车通过SSH提供ROS数据。源码仓库、实车和本机副本保持同步，便携包按同一源码更新。

`bash src/car_control/scripts/test_offline.sh --list --all`列出全部测试；`--pure`可在没有ROS的电脑执行纯Python检查；`car test --all`在Foxy环境依次执行全部注册单元和隔离集成测试。测试不访问真实串口，不回放实车运动指令。

当前尺寸/余量以src/car_control/config/collision.yaml为准，外参标定状态以sensors.yaml为准；不会根据文档示例把未测量参数当作实测值。
