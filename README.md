# ROS 2 小车

统一入口：`bash /home/epic/ros2_ws/car`。详细操作见 [代码阅读与实践指南](src/car_control/docs/代码阅读与实践指南.md)。

```bash
cd /home/epic/ros2_ws
bash ./car build
bash ./car limits
```

| 目录 | 内容 |
|---|---|
| src/car_control | 小车主程序、配置、地图、必要测试和阅读指南 |
| src/rplidar_ros | 当前雷达驱动、唯一启动文件及参数 |
| tools/car_console | 网页控制台 |
| tools/headless | 无显示器维护和恢复工具 |
| runtime/car | 当前运行日志与最近一次验证结果 |
| recordings | 保留的原始 ROS 录包与串口记录，非源码 |
| build / install / log | 自动生成的构建产物 |

主包 scripts 集中存放后台会话、离线测试、串口日志解码和Cartographer 依赖安装。运行输出集中存储，源码中不保留历史截图和日志；离线测试结束会清理临时配置。ROS / Nav2 使用官方 Foxy 依赖，Cartographer 运行库放在 runtime/dependencies，依赖声明在 package.xml 中。

手动运行 ROS 2 命令前，请先执行 `bash ./car shell` 进入隔离终端。普通终端可能已加载 ROS 1，不要直接叠加 source。

硬件仅启动一套：car hardware 与 ros2 launch car_control hardware.launch.py 共用单实例检查。前台 Ctrl+C 或后台 session.py stop hardware 会结束对应整组硬件。

本次新增：主控串口输入、各模式共用的全向雷达避障、Cartographer 与纯激光建图、SLAM 状态保存续建。完整操作以 [主包指南](src/car_control/docs/代码阅读与实践指南.md) 为准。
# ros2_ws
