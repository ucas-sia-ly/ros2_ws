"""Foxy-only ROS adapter. No /cmd_vel or /car/base_cmd publisher."""

import collections
import json
import math
import threading
import time
from types import SimpleNamespace

import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.time import Time
from rclpy.parameter import Parameter
from rcl_interfaces.srv import GetParameters, SetParameters
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from sensor_msgs.msg import LaserScan, BatteryState
from std_msgs.msg import String
from std_srvs.srv import Empty, Trigger
from lifecycle_msgs.srv import GetState
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import MarkerArray
from car_control.common import SENSOR, LATCHED, seconds, yaw, wait
from car_control.navigator import Navigator
from .storage import clean, grid_png, costmap_png
from .trajectory import optimized_segments
from .polling import poll_service


class ConsoleNavigator(Navigator):
    def __init__(self, control):
        self.control = control
        super().__init__(SimpleNamespace(execute=False, listen=False))

    def health(self):
        if self.control.abort.is_set():
            raise RuntimeError("任务已停止")
        if self.args.execute:
            self.control.require_owner(self.control.job_owner)
        return super().health()

    def ready(self):
        refresh = self.create_client(Empty, "/request_nomotion_update")
        try:
            if refresh.wait_for_service(timeout_sec=1.0):
                wait(self, refresh.call_async(Empty.Request()), 2.0)
        finally:
            self.destroy_client(refresh)
        deadline = time.monotonic() + 12
        while True:
            if self.control.abort.is_set():
                raise RuntimeError("任务已停止")
            try:
                self.health()
                self.tfbuf.lookup_transform(
                    "map", "laser", Time.from_msg(self.state["scan"][0].header.stamp)
                )
                return
            except Exception:
                if time.monotonic() >= deadline:
                    raise
                time.sleep(0.1)


class Bridge(Node):
    def __init__(self, control):
        super().__init__("car_remote_console")
        self.control = control
        self.lock = threading.RLock()
        self.state = {}
        self.arrivals = {}
        self.buf = Buffer()
        self.listener = TransformListener(self.buf, self)
        self.image = None
        self.map_info = None
        self.map_version = 0
        self.layers = {}
        self.trajectory_segments = []
        self.trajectory_received = 0.0
        self.trajectory_version = 0
        self.lifecycle = {}
        self.pending = {}
        self.motion_enabled = None
        self.exploration_active = False
        self.exploration_last_lease = 0.0
        self.exploration_lease = self.create_publisher(
            String, "/car/exploration_lease", 1
        )
        self.exploration_clients = {
            action: self.create_client(Trigger, "/car/exploration_" + action)
            for action in ("start", "pause", "stop")
        }
        self.manual_active = False
        self.manual_command = (0.0, 0.0, 0.0)
        self.manual_stamp = 0.0
        self.manual_pub = None
        self.lease_pub = self.create_publisher(String, "/car/lease", 1)
        self.initial_pub = self.create_publisher(
            PoseWithCovarianceStamped, "/initialpose", 10
        )
        self.disarm_client = self.create_client(Trigger, "/car/disarm")
        self.manual_arm = self.create_client(Trigger, "/car/arm_manual")
        self.param_client = self.create_client(
            SetParameters, "/car_base/set_parameters"
        )
        self.get_param = self.create_client(GetParameters, "/car_base/get_parameters")
        self.nomotion = self.create_client(Empty, "/request_nomotion_update")
        self.life_clients = {
            k: self.create_client(GetState, "/" + k + "/get_state")
            for k in (
                "map_server",
                "amcl",
                "planner_server",
                "controller_server",
                "bt_navigator",
            )
        }
        for key, topic, typ, qos in [
            ("scan", "/scan", LaserScan, SENSOR),
            ("odom", "/odom", Odometry, SENSOR),
            ("map", "/map", OccupancyGrid, LATCHED),
            ("amcl", "/amcl_pose", PoseWithCovarianceStamped, 10),
            ("gate", "/car/control_status", String, 10),
            ("base", "/car/base_status", String, 10),
            ("path", "/plan", Path, 10),
            ("trajectory", "/trajectory_node_list", MarkerArray, 10),
            ("battery", "/battery", BatteryState, SENSOR),
            ("mapping", "/car/mapping_status", String, 10),
            ("exploration", "/car/exploration_status", String, 10),
            ("local_costmap", "/local_costmap/costmap", OccupancyGrid, SENSOR),
            ("global_costmap", "/global_costmap/costmap", OccupancyGrid, SENSOR),
        ]:
            self.create_subscription(
                typ, topic, lambda m, k=key: self.receive(k, m), qos
            )
        self.create_timer(1.0, self.poll_config)
        self.create_timer(0.05, self.manual_tick)

    def receive(self, key, msg):
        with self.lock:
            self.state[key] = (msg, time.monotonic())
            self.arrivals.setdefault(key, collections.deque(maxlen=300)).append(
                time.monotonic()
            )
            if key == "trajectory":
                self.trajectory_segments = optimized_segments(msg.markers)
                self.trajectory_received = time.monotonic()
                self.trajectory_version += 1
            if (
                key in ("local_costmap", "global_costmap")
                and 0 < msg.info.width <= 4096
                and 0 < msg.info.height <= 4096
            ):
                version = self.layers.get(key, {}).get("version", 0) + 1
                self.layers[key] = dict(
                    version=version,
                    received=time.monotonic(),
                    frame=msg.header.frame_id,
                    width=msg.info.width,
                    height=msg.info.height,
                    resolution=msg.info.resolution,
                    origin=[
                        msg.info.origin.position.x,
                        msg.info.origin.position.y,
                        yaw(msg.info.origin.orientation),
                    ],
                    image=costmap_png(msg.info.width, msg.info.height, msg.data),
                )
            if (
                key == "map"
                and 0 < msg.info.width <= 4096
                and 0 < msg.info.height <= 4096
            ):
                self.image = grid_png(msg.info.width, msg.info.height, msg.data)
                self.map_version += 1
                self.map_info = dict(
                    width=msg.info.width,
                    height=msg.info.height,
                    resolution=msg.info.resolution,
                    origin=[
                        msg.info.origin.position.x,
                        msg.info.origin.position.y,
                        yaw(msg.info.origin.orientation),
                    ],
                    version=str(self.map_version),
                    name="实时地图",
                )

    def poll_config(self):
        with self.lock:
            now = time.monotonic()
            for key, client in self.life_clients.items():
                status, result = poll_service(
                    self.pending, key, client, GetState.Request(), now
                )
                if status == "ready":
                    self.lifecycle[key] = result.current_state.label
                elif status != "waiting":
                    self.lifecycle[key] = status
            req = GetParameters.Request()
            req.names = ["motion_enabled"]
            status, result = poll_service(
                self.pending, "motion", self.get_param, req, now
            )
            if status == "ready":
                self.motion_enabled = (
                    result.values[0].bool_value if result.values else None
                )
            elif status != "waiting":
                self.motion_enabled = None
            if self.nomotion.service_is_ready():
                self.nomotion.call_async(Empty.Request())

    def transform(self, target, source, stamp=None):
        t = self.buf.lookup_transform(target, source, stamp or Time())
        p = t.transform.translation
        return [p.x, p.y, yaw(t.transform.rotation)], seconds(t.header.stamp)

    def snapshot(self):
        now = time.monotonic()
        rosnow = self.get_clock().now().nanoseconds * 1e-9
        with self.lock:
            state = dict(self.state)
            lifecycle = dict(self.lifecycle)
            motion = self.motion_enabled
            rates = {
                key: (
                    (len(v) - 1) / (v[-1] - v[0])
                    if len(v) > 1 and now - v[-1] < 1
                    else 0.0
                )
                for key, v in self.arrivals.items()
            }
            meta = self.map_info
            trajectory_age = (
                now - self.trajectory_received if self.trajectory_received else None
            )
            trajectory_ready = (
                trajectory_age is not None
                and trajectory_age < 3
                and bool(self.trajectory_segments)
            )
            slam_trajectory = dict(
                frame="map",
                source="cartographer",
                status="ready" if trajectory_ready else "waiting",
                age=trajectory_age,
                version=self.trajectory_version,
                segments=self.trajectory_segments if trajectory_ready else [],
            )
        sensors = {}
        blockers = []
        for key, limit, label in [("scan", 0.3, "雷达"), ("odom", 0.25, "里程计")]:
            row = state.get(key)
            age = now - row[1] if row else None
            stamp_age = rosnow - seconds(row[0].header.stamp) if row else None
            healthy = row is not None and age < limit and -0.1 < stamp_age < 0.5
            sensors[key] = dict(
                healthy=healthy, age=age, stamp_age=stamp_age, hz=rates.get(key, 0.0)
            )
            if not healthy:
                blockers.append(label + "数据缺失或过期")
        base = state.get("base", (String(), 0))[0].data
        fault = base.partition(" fault=")[2]
        if fault and fault != "none":
            blockers.append("底盘反馈异常：" + fault)
        map_pose = None
        odom_pose = None
        map_to_odom = None
        pose = None
        pose_age = None
        frame = "base_footprint"
        for candidate in ("map", "odom"):
            try:
                value, stamp = self.transform(candidate, "base_footprint")
                age = rosnow - stamp
                if -0.3 < age < 0.7:
                    if pose is None:
                        pose, pose_age, frame = value, age, candidate
                    if candidate == "map":
                        map_pose = value
                    else:
                        odom_pose = value
            except Exception:
                pass
        if map_pose is not None and odom_pose is not None:
            try:
                map_to_odom, _ = self.transform("map", "odom")
            except Exception:
                pass
        points = []
        nearest = None
        valid = []
        if "scan" in state:
            scan = state["scan"][0]
            valid = [
                (i, v)
                for i, v in enumerate(scan.ranges)
                if math.isfinite(v) and scan.range_min < v < scan.range_max
            ]
            nearest = min((v for _, v in valid), default=None)
            try:
                mount, _ = self.transform(
                    frame, scan.header.frame_id, Time.from_msg(scan.header.stamp)
                )
                c, s = math.cos(mount[2]), math.sin(mount[2])
                for i, d in valid[::2]:
                    a = scan.angle_min + i * scan.angle_increment
                    x, y = d * math.cos(a), d * math.sin(a)
                    points.append([mount[0] + c * x - s * y, mount[1] + s * x + c * y])
            except Exception:
                pass
        if len(valid) < 100:
            blockers.append("激光有效点不足")
        if map_pose is None:
            blockers.append("尚未建立地图定位")
        exploration = {}
        exploration_mode = (
            "exploration" in state and now - state["exploration"][1] < 3.0
        )
        if exploration_mode:
            try:
                exploration = json.loads(state["exploration"][0].data)
            except ValueError:
                exploration_mode = False
        covariance = None
        if "amcl" in state and not exploration_mode:
            cov = state["amcl"][0].pose.covariance
            covariance = [cov[0], cov[7], cov[35]]
            if not all(
                math.isfinite(v) and 0 <= v < limit
                for v, limit in zip(covariance, (0.25, 0.25, 0.3))
            ):
                blockers.append("定位不确定度过大")
        elif not exploration_mode:
            blockers.append("尚无 AMCL 位姿")
        required_lifecycle = [
            k
            for k in self.life_clients
            if not exploration_mode or k not in ("amcl", "map_server")
        ]
        if any(lifecycle.get(key) != "active" for key in required_lifecycle):
            missing = [
                key + ":" + lifecycle.get(key, "waiting")
                for key in required_lifecycle
                if lifecycle.get(key) != "active"
            ]
            blockers.append("导航状态未就绪：" + "、".join(missing))
        pubs = [
            info.node_name
            for info in self.get_publishers_info_by_topic("/car/base_cmd")
        ]
        if pubs != ["car_command_router"]:
            blockers.append("底盘门控未就绪或发布者不唯一")
        velocity = [0.0, 0.0, 0.0]
        if "odom" in state:
            v = state["odom"][0].twist.twist
            velocity = [v.linear.x, v.linear.y, v.angular.z]

        def decoded(key):
            try:
                return json.loads(state[key][0].data) if key in state else {}
            except ValueError:
                return {}

        voltage = current = None
        if "battery" in state:
            battery = state["battery"][0]
            voltage = battery.voltage if battery.voltage > 0 else None
            current = battery.current if voltage is not None else None
        try:
            import yaml

            frames = yaml.safe_load(self.buf.all_frames_as_yaml()) or {}
        except Exception:
            frames = {}
        path = (
            [[p.pose.position.x, p.pose.position.y] for p in state["path"][0].poses]
            if "path" in state
            else []
        )
        return clean(
            dict(
                sensors=sensors,
                nearest=nearest,
                valid_points=len(valid),
                pose=pose,
                map_pose=map_pose,
                odom_pose=odom_pose,
                map_to_odom=map_to_odom,
                slam_trajectory=slam_trajectory,
                frame=frame,
                pose_age=pose_age,
                covariance=covariance,
                laser=points if sensors["scan"]["healthy"] else [],
                path=path,
                velocity=velocity,
                gate=decoded("gate"),
                base=base,
                battery=dict(voltage=voltage, current=current),
                mapping=decoded("mapping"),
                exploration=exploration,
                exploration_ready=exploration_mode
                and exploration.get("ready", False)
                and not blockers,
                motion_enabled=motion,
                lifecycle=lifecycle,
                blockers=blockers,
                ready=not blockers,
                map=meta,
                manual_active=self.manual_active,
                nodes=self.get_node_names(),
                base_cmd_publishers=pubs,
                tf=frames,
                topic_rates=rates,
            )
        )

    def clear_path(self):
        with self.lock:
            self.state.pop("path", None)
            self.trajectory_segments = []
            self.trajectory_received = 0.0
            self.trajectory_version += 1

    def odom_tf_enabled(self):
        if not self.get_param.wait_for_service(timeout_sec=1.0):
            return None
        req = GetParameters.Request()
        req.names = ["odom_tf"]
        values = wait(self, self.get_param.call_async(req), 2.0).values
        return values[0].bool_value if values and values[0].type == 1 else None

    def set_motion(self, enabled):
        if not self.param_client.wait_for_service(timeout_sec=1.0):
            raise RuntimeError("底盘驱动未启动，无法设置运动输出")
        req = SetParameters.Request()
        req.parameters = [Parameter("motion_enabled", value=enabled).to_parameter_msg()]
        result = wait(self, self.param_client.call_async(req), 3.0)
        if not result.results or not result.results[0].successful:
            raise RuntimeError("底盘拒绝修改运动输出")
        with self.lock:
            self.motion_enabled = enabled

    def disarm(self):
        self.manual_end()
        if self.disarm_client.wait_for_service(timeout_sec=0.5):
            result = wait(self, self.disarm_client.call_async(Trigger.Request()), 2.0)
            if not result.success:
                raise RuntimeError(result.message)
            # CommandRouter status is periodic (4 Hz); the service response already
            # confirms disarm. Avoid showing its pre-stop cached mode meanwhile.
            with self.lock:
                self.state["gate"] = (
                    String(
                        data=json.dumps(dict(mode="disarmed", reason=result.message))
                    ),
                    time.monotonic(),
                )

    def exploration(self, action):
        client = self.exploration_clients[action]
        if not client.wait_for_service(timeout_sec=1.0):
            raise RuntimeError("探索节点尚未启动")
        if action == "start":
            with self.lock:
                self.exploration_active = True
            self.exploration_lease.publish(String(data="explore"))
        else:
            with self.lock:
                self.exploration_active = False
        try:
            result = wait(self, client.call_async(Trigger.Request()), 5.0)
            if not result.success:
                raise RuntimeError(result.message)
            return dict(message=result.message)
        except Exception:
            with self.lock:
                self.exploration_active = False
            raise

    def stop(self):
        errors = []
        with self.lock:
            self.exploration_active = False
        self.manual_end()
        # Disable the base before disarming, to close a concurrent late-arm race.
        try:
            self.set_motion(False)
        except Exception as e:
            errors.append(str(e))
        try:
            if self.exploration_clients["pause"].service_is_ready():
                self.exploration("pause")
        except Exception as e:
            errors.append(str(e))
        try:
            self.disarm()
        except Exception as e:
            errors.append(str(e))
        return errors

    def set_pose(self, value):
        if not self.initial_pub.get_subscription_count():
            raise RuntimeError("尚无 AMCL 初始位置订阅者，请先启动定位导航")
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.pose.pose.position.x, msg.pose.pose.position.y = value[:2]
        msg.pose.pose.orientation.z = math.sin(value[2] / 2)
        msg.pose.pose.orientation.w = math.cos(value[2] / 2)
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.04
        msg.pose.covariance[35] = 0.07
        msg.header.stamp = self.get_clock().now().to_msg()
        self.initial_pub.publish(msg)
        if self.nomotion.service_is_ready():
            self.nomotion.call_async(Empty.Request())

    def manual_begin(self):
        with self.lock:
            if self.manual_pub is None:
                self.manual_pub = self.create_publisher(Twist, "/car/manual_cmd", 1)
        try:
            if not self.manual_arm.wait_for_service(timeout_sec=1.0):
                raise RuntimeError("门控未启动")
            result = wait(self, self.manual_arm.call_async(Trigger.Request()), 3.0)
            if not result.success:
                raise RuntimeError("手动控制未启用：" + result.message)
            with self.lock:
                self.manual_active = True
                self.manual_stamp = time.monotonic()
                self.manual_command = (0.0, 0.0, 0.0)
        except Exception:
            self.manual_end()
            raise

    def manual_update(self, value):
        with self.lock:
            if not self.manual_active:
                raise RuntimeError("请重新按住方向键启用手动控制")
            from car_control.motion import load_settings, clamp_command

            self.manual_command = clamp_command(*value, settings=load_settings())
            self.manual_stamp = time.monotonic()

    def manual_end(self):
        with self.lock:
            self.manual_active = False
            self.manual_command = (0.0, 0.0, 0.0)
            if self.manual_pub is not None:
                self.manual_pub.publish(Twist())
                self.destroy_publisher(self.manual_pub)
                self.manual_pub = None

    def manual_tick(self):
        with self.lock:
            now = time.monotonic()
            owner = self.control.owner
            owner_fresh = owner and now - self.control.clients.get(owner, 0) <= 2.0
            if (
                self.exploration_active
                and self.motion_enabled is True
                and owner_fresh
                and now - self.exploration_last_lease >= 0.1
            ):
                self.exploration_lease.publish(String(data="explore"))
                self.exploration_last_lease = now
            if not self.manual_active:
                return
            if time.monotonic() - self.manual_stamp > 0.3:
                self.manual_active = False
                self.manual_pub.publish(Twist())
                return  # No lease: the existing gate also disarms on timeout.
            x, y, w = self.manual_command
            msg = Twist()
            msg.linear.x = x
            msg.linear.y = y
            msg.angular.z = w
            self.manual_pub.publish(msg)
            self.lease_pub.publish(String(data="manual"))


class RosRuntime:
    def __init__(self, control):
        rclpy.init(
            args=["--ros-args", "-r", "car_navigator:__node:=car_console_navigator"]
        )
        self.bridge = Bridge(control)
        self.navigator = ConsoleNavigator(control)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.bridge)
        self.executor.add_node(self.navigator)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def navigate(self, value, execute):
        self.navigator.args.execute = execute
        self.navigator.ready()
        return self.navigator.execute(value)

    def close(self):
        # Control.close stops only a lease owned by this console.
        self.executor.shutdown()
        self.thread.join(timeout=3)
        self.navigator.plan_client.destroy()
        self.navigator.nav_client.destroy()
        self.navigator.destroy_node()
        self.bridge.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
