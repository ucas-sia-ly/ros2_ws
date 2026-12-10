"""Lease/health adapter around the vendored explore_lite; no exploration algorithm.

The third-party node chooses goals. This node owns permission to execute them,
using the existing Nav2 input and sole chassis command router.
"""

import json
import math
import threading
import time

import rclpy
from action_msgs.srv import CancelGoal
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

from .common import SENSOR, acquire_process_lock, angle, seconds, wait, yaw

ACTIVE_MESSAGES = {
    "planning": "正在验证探索路径",
    "navigating": "自主探索运行中",
    "waiting": "暂时没有可达目标，停车等待地图更新后重试",
}
TERMINAL_MESSAGES = {
    "complete": "当前没有更多可选探索前沿，探索结束；建图仍可保存",
    "blocked": "探索目标受阻，已停车；请检查后显式重新开始",
    "paused": "探索器已暂停，当前运动权限解除",
}
BACKEND_STATES = {"idle", "returning", *ACTIVE_MESSAGES, *TERMINAL_MESSAGES}


def mapping_problem(report, age):
    """A recent status packet is not sufficient if accepted mapping scans stopped."""
    if age > 1.8:
        return "Cartographer 建图输入状态失联"
    if report.get("state") != "tracking":
        return "建图输入暂停：" + str(report.get("reason", "unknown"))
    scan_age = report.get("scan_age")
    if (
        not isinstance(scan_age, (int, float))
        or not math.isfinite(scan_age)
        or isinstance(scan_age, bool)
        or not 0 <= scan_age <= 0.5
    ):
        return "建图雷达数据过期"
    if report.get("odometry_fault"):
        return "建图里程计异常：" + str(report["odometry_fault"])
    return None


class ExplorationSupervisor(Node):
    def __init__(self):
        super().__init__("car_exploration_supervisor")
        self.process_lock = acquire_process_lock("exploration_supervisor")
        self.declare_parameter("lease_timeout", 0.7)
        self.lease_timeout = float(self.get_parameter("lease_timeout").value)
        if not 0.3 <= self.lease_timeout <= 2.0:
            raise ValueError("lease_timeout must be between 0.3 and 2.0 seconds")
        self.lock = threading.RLock()
        self.transition = threading.Lock()
        self.generation = 0
        self.closing = False
        self.state = "idle"
        self.message = "探索待命；请先显式启用运动"
        self.last_lease = 0.0
        self.started = 0.0
        self.last_pose = None
        self.received = {}
        self.lifecycle = {}
        self.polling = {}
        self.buf = Buffer()
        self.tf = TransformListener(self.buf, self)
        self.resume_pub = self.create_publisher(Bool, "/explore/resume", 10)
        self.lease_pub = self.create_publisher(String, "/car/lease", 1)
        self.status_pub = self.create_publisher(String, "/car/exploration_status", 10)
        self.arm = self.create_client(Trigger, "/car/arm_nav")
        self.disarm = self.create_client(Trigger, "/car/disarm")
        self.cancel = self.create_client(
            CancelGoal, "/navigate_to_pose/_action/cancel_goal"
        )
        self.router_parameters = self.create_client(
            SetParameters, "/car_command_router/set_parameters"
        )
        self.base_parameters = self.create_client(
            GetParameters, "/car_base/get_parameters"
        )
        self.lifecycle_clients = {
            name: self.create_client(GetState, "/" + name + "/get_state")
            for name in ("planner_server", "controller_server", "bt_navigator")
        }
        self.create_subscription(String, "/car/exploration_lease", self.keepalive, 10)
        for key, topic, kind, qos in (
            ("scan", "/scan", LaserScan, SENSOR),
            ("odom", "/odom", Odometry, SENSOR),
            ("mapping", "/car/mapping_status", String, 10),
            ("gate", "/car/control_status", String, 10),
            ("backend", "/explore/status", String, 10),
        ):
            self.create_subscription(
                kind, topic, lambda m, k=key: self.receive(k, m), qos
            )
        for verb in ("start", "pause", "stop"):
            self.create_service(
                Trigger,
                "/car/exploration_" + verb,
                lambda req, res, v=verb: self.request(v, res),
            )
        self.create_timer(0.1, self.tick)
        self.create_timer(0.25, self.status)
        self.create_timer(0.5, self.poll_lifecycle)
        self.resume_pub.publish(Bool(data=False))

    def keepalive(self, message):
        if message.data == "explore":
            self.last_lease = time.monotonic()

    def receive(self, key, message):
        if key in ("mapping", "gate", "backend"):
            try:
                value = json.loads(message.data)
                if not isinstance(value, dict):
                    return
            except (TypeError, ValueError):
                return
        else:
            value = message
        self.received[key] = (value, time.monotonic())
        if (
            key == "backend"
            and self.state == "running"
            and time.monotonic() - self.started > 0.75
        ):
            state = value.get("state")
            if state in TERMINAL_MESSAGES:
                self.halt(
                    state, TERMINAL_MESSAGES[state], restore_source=state != "paused"
                )
            elif state in ACTIVE_MESSAGES:
                self.message = ACTIVE_MESSAGES[state]

    def valid_generation(self, generation):
        return (
            not self.closing
            and generation == self.generation
            and self.state == "starting"
        )

    def request(self, verb, response):
        if verb != "start":
            self.halt(
                "idle" if verb == "stop" else "paused",
                "探索已停止，建图继续"
                if verb == "stop"
                else "探索已暂停，需显式重新开始",
                restore_source=verb == "stop",
            )
            response.success = True
            response.message = self.message
            return response
        with self.lock:
            if self.closing or self.state in ("starting", "running"):
                response.success = False
                response.message = "探索已运行或正在切换状态"
                return response
            if time.monotonic() - self.last_lease > self.lease_timeout:
                response.success = False
                response.message = "探索控制租约未建立，请从工作台显式开始"
                return response
            self.generation += 1
            generation = self.generation
            self.state, self.message = "starting", "正在检查探索执行条件"
        threading.Thread(
            target=self.start_worker, args=(generation,), daemon=True
        ).start()
        response.success = True
        response.message = "启动请求已接受；实际运行状态请等待探索状态确认"
        return response

    def call(self, client, request, generation=None):
        if not client.wait_for_service(timeout_sec=2.0):
            raise RuntimeError("ROS 服务不可用：" + client.srv_name)
        future = client.call_async(request)
        if generation is not None:
            # A timeout/stop does not retract a request already being executed.
            # Compensate a delayed parameter/arm response instead of accepting it.
            def late_reply(done):
                if generation != self.generation or self.closing:
                    self.halt("paused", "旧控制请求迟到，已再次解除运动；请显式重试")

            future.add_done_callback(late_reply)
        return wait(self, future, 2.0)

    @staticmethod
    def source_request(source):
        request = SetParameters.Request()
        request.parameters = [
            Parameter("localization_source", value=source).to_parameter_msg()
        ]
        return request

    def start_worker(self, generation):
        try:
            with self.transition:
                if not self.valid_generation(generation):
                    return
                self.health(
                    check_gate=False,
                    check_backend=True,
                    check_lifecycle=False,
                    check_jump=False,
                )
                q = GetParameters.Request()
                q.names = ["motion_enabled"]
                values = self.call(self.base_parameters, q).values
                if (
                    not values
                    or values[0].type != ParameterType.PARAMETER_BOOL
                    or not values[0].bool_value
                ):
                    raise RuntimeError("底盘运动尚未启用，请先在工作台启用运动")
                for name, client in self.lifecycle_clients.items():
                    state = self.call(client, GetState.Request()).current_state.id
                    self.lifecycle[name] = (state, time.monotonic())
                    if state != 3:
                        raise RuntimeError(name + " 尚未就绪")
                if not self.valid_generation(generation):
                    return
                result = self.call(
                    self.router_parameters,
                    self.source_request("cartographer"),
                    generation,
                )
                if not all(row.successful for row in result.results):
                    raise RuntimeError("控制门拒绝切换至 Cartographer 定位")
                if not self.valid_generation(generation):
                    return
                self.last_pose = None
                result = self.call(self.arm, Trigger.Request(), generation)
                if not result.success:
                    raise RuntimeError("探索门控未启用：" + result.message)
                with self.lock:
                    if not self.valid_generation(generation):
                        self.disarm.call_async(Trigger.Request())
                        return
                    self.health(
                        check_gate=False,
                        check_backend=True,
                        check_lifecycle=False,
                        check_jump=False,
                    )
                    self.started = time.monotonic()
                    self.state, self.message = "running", "自主探索运行中"
                    self.lease_pub.publish(String(data="nav"))
                    self.resume_pub.publish(Bool(data=True))
        except Exception as error:
            if generation == self.generation:
                self.halt("paused", str(error))

    def halt(self, state, message, restore_source=False):
        with self.lock:
            self.generation += 1
            self.state, self.message = state, message
            self.last_pose = None
            self.resume_pub.publish(Bool(data=False))
            # Stop the sole command gate independently of third-party callbacks.
            if self.disarm.service_is_ready():
                self.disarm.call_async(Trigger.Request())
            if self.cancel.service_is_ready():
                self.cancel.call_async(CancelGoal.Request())
            generation = self.generation
        if restore_source:
            threading.Thread(
                target=self.restore_source, args=(generation,), daemon=True
            ).start()

    def restore_source(self, generation):
        try:
            with self.transition:
                if generation == self.generation and self.state in (
                    "idle",
                    "complete",
                    "blocked",
                ):
                    self.call(self.disarm, Trigger.Request())
                    if generation == self.generation:
                        result = self.call(
                            self.router_parameters, self.source_request("amcl")
                        )
                        if not all(row.successful for row in result.results):
                            raise RuntimeError("控制门拒绝恢复 AMCL 定位模式")
        except Exception as error:
            self.get_logger().warn("恢复默认定位模式失败：" + str(error))

    def health(
        self,
        check_gate=True,
        check_backend=True,
        check_lifecycle=True,
        check_lease=True,
        check_jump=True,
    ):
        now = time.monotonic()
        if check_lease and now - self.last_lease > self.lease_timeout:
            raise RuntimeError("探索控制租约失联，已暂停")
        rosnow = self.get_clock().now().nanoseconds * 1e-9
        for key, maximum in (("scan", 0.3), ("odom", 0.25)):
            message, arrived = self.received.get(key, (None, 0.0))
            if message is None or now - arrived > maximum:
                raise RuntimeError(key + " 数据失联")
            if not -0.1 < rosnow - seconds(message.header.stamp) < 0.5:
                raise RuntimeError(key + " 时间戳异常")
        mapping, arrived = self.received.get("mapping", ({}, 0.0))
        problem = mapping_problem(mapping, now - arrived)
        if problem:
            raise RuntimeError(problem)
        transform = self.buf.lookup_transform("map", "base_footprint", Time())
        if not -0.3 < rosnow - seconds(transform.header.stamp) < 0.7:
            raise RuntimeError("Cartographer 地图定位失联")
        p, q = transform.transform.translation, transform.transform.rotation
        pose = (p.x, p.y, yaw(q))
        if not all(math.isfinite(value) for value in pose):
            raise RuntimeError("Cartographer 地图定位无效")
        if (
            check_jump
            and self.last_pose
            and (
                math.hypot(pose[0] - self.last_pose[0], pose[1] - self.last_pose[1])
                > 0.15
                or abs(angle(pose[2] - self.last_pose[2])) > 0.3
            )
        ):
            raise RuntimeError("地图定位发生回环跳变，已暂停；请核对后显式重启探索")
        if check_jump:
            self.last_pose = pose
        if check_lifecycle:
            for name in self.lifecycle_clients:
                state, arrived = self.lifecycle.get(name, (0, 0.0))
                if state != 3 or now - arrived > 2.5:
                    raise RuntimeError(name + " 生命周期异常或失联")
        if check_gate:
            gate, arrived = self.received.get("gate", ({}, 0.0))
            if now - arrived > 0.7:
                raise RuntimeError("控制门状态失联")
            if now - self.started > 1.0 and gate.get("mode") != "nav":
                raise RuntimeError(
                    "控制门已停车：" + str(gate.get("reason", "unknown"))
                )
        if check_backend:
            backend, arrived = self.received.get("backend", ({}, 0.0))
            if now - arrived > 1.8 or backend.get("state") not in BACKEND_STATES:
                raise RuntimeError("探索器状态失联或未就绪")

    def poll_lifecycle(self):
        for name, client in self.lifecycle_clients.items():
            previous = self.polling.get(name)
            if previous and not previous[0].done():
                if time.monotonic() - previous[1] < 2.0:
                    continue
                client.remove_pending_request(previous[0])
                previous[0].cancel()
            if not client.service_is_ready():
                continue
            future = client.call_async(GetState.Request())
            self.polling[name] = (future, time.monotonic())

            def done(result, key=name):
                try:
                    self.lifecycle[key] = (
                        result.result().current_state.id,
                        time.monotonic(),
                    )
                except Exception:
                    self.lifecycle[key] = (0, time.monotonic())

            future.add_done_callback(done)

    def tick(self):
        if self.state == "starting":
            if time.monotonic() - self.last_lease > self.lease_timeout:
                self.halt("paused", "探索启动期间控制租约失联")
            return
        if self.state != "running":
            return
        try:
            self.health()
            self.lease_pub.publish(String(data="nav"))
        except Exception as error:
            self.halt("paused", str(error))

    def status(self):
        blockers = []
        try:
            self.health(check_gate=False, check_lease=False, check_jump=False)
        except Exception as error:
            blockers.append(str(error))
        backend = self.received.get("backend", ({}, 0.0))[0]
        goal = backend.get("goal")
        if (
            not isinstance(goal, list)
            or len(goal) != 3
            or not all(isinstance(v, (int, float)) and math.isfinite(v) for v in goal)
        ):
            goal = None
        self.status_pub.publish(
            String(
                data=json.dumps(
                    dict(
                        state=self.state,
                        message=self.message,
                        reason=self.message,
                        running=self.state == "running",
                        ready=not blockers,
                        blockers=blockers,
                        goal=goal,
                        frontier_count=backend.get("frontier_count", 0),
                        failed_count=backend.get("failed_count", 0),
                        deferred_count=backend.get("deferred_count", 0),
                        retry_after=backend.get("retry_after", 0.0),
                        visited_count=backend.get("visited_count", 0),
                        backend_state=backend.get("state", "unknown"),
                        lease_age=time.monotonic() - self.last_lease
                        if self.last_lease
                        else None,
                        gate_mode=self.received.get("gate", ({}, 0.0))[0].get(
                            "mode", "unknown"
                        ),
                    ),
                    ensure_ascii=False,
                )
            )
        )

    def close(self):
        self.closing = True
        self.halt("idle", "探索适配器退出")


def main(args=None):
    rclpy.init(args=args)
    node = ExplorationSupervisor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
