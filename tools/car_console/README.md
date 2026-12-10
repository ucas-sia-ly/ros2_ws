# 小车网页控制台

当前唯一小车实现为 `/home/epic/ros2_ws/src/car_control`，命令为工作空间根目录的 `car`，专用 ROS 话题前缀 `/car/`。

控制台目录为 `/home/epic/ros2_ws/tools/car_console`，Python 模块为 `car_console`；它调用同一个底盘驱动、指令路由和导航客户端，没有自己的底盘或导航替代实现。

## 启动

```bash
cd /home/epic/ros2_ws
bash tools/car_console/start-console
```

默认只监听小车本机 `http://127.0.0.1:8000`。远程使用 SSH 端口转发访问；可在本机执行 `ssh -N -L 18080:127.0.0.1:8000 car-190754118`，再访问 http://127.0.0.1:18080。后台管理使用 `python3 tools/car_console/console-session start|stop|status`。

控制台支持读取扫描、地图、里程计、定位、路径及运行记录；建图/导航会话通过主包 scripts/session.py 管理。浏览器计划按钮只规划，执行按钮使用主包 navigator。手动控制由操作者观察现场，Nav2 负责地图导航避障。浏览器失联会停止发送续租并请求关闭输出。

底层模块、传感器检查和实车操作顺序见 [主包阅读指南](../../src/car_control/docs/代码阅读与实践指南.md)。

## 独立验证

```bash
cd /home/epic/ros2_ws/tools/car_console
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=. /usr/bin/python3 -m unittest discover -s tests -p 'test_*.py'
bash start-console --demo
```

`--demo` 使用测试数据，不连接实车。真实 ROS 适配器的隔离测试：

```bash
cd /home/epic/ros2_ws
bash ./car exec env ROS_DOMAIN_ID=88 ROS_LOCALHOST_ONLY=1 \
  python3 /home/epic/ros2_ws/tools/car_console/tests/ros2_integration.py
```

最后一条使用虚拟底盘/雷达和真实 Foxy Nav2，不访问串口；结果写到 runtime/car/tests/console，只保留本轮结果。

控制台运行日志及状态统一写入工作空间 runtime/car/console；硬件、建图和导航会话日志写入 runtime/car/logs。源码目录不存放运行输出。
