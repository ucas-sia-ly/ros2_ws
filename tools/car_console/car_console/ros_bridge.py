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
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Empty, Trigger
from lifecycle_msgs.srv import GetState
from tf2_ros import Buffer, TransformListener
from car_control.common import SENSOR, LATCHED, seconds, yaw, wait
from car_control.navigator import Navigator
from .storage import clean, grid_png


class ConsoleNavigator(Navigator):
    def __init__(self, control):
        self.control = control
        super().__init__(SimpleNamespace(execute=False, listen=False))

    def health(self):
        if self.control.abort.is_set():
            raise RuntimeError('任务已停止')
        if self.args.execute:
            self.control.require_owner(self.control.job_owner)
        return super().health()

    def ready(self):
        refresh = self.create_client(Empty, '/request_nomotion_update')
        try:
            if refresh.wait_for_service(timeout_sec=1.):
                wait(self, refresh.call_async(Empty.Request()), 2.)
        finally:
            self.destroy_client(refresh)
        deadline = time.monotonic() + 12
        while True:
            if self.control.abort.is_set():
                raise RuntimeError('任务已停止')
            try:
                self.health()
                self.tfbuf.lookup_transform('map', 'laser', Time.from_msg(self.state['scan'][0].header.stamp))
                return
            except Exception:
                if time.monotonic() >= deadline:
                    raise
                time.sleep(.1)


class Bridge(Node):
    def __init__(self):
        super().__init__('car_car_console')
        self.lock = threading.RLock(); self.state = {}; self.arrivals = {}
        self.buf = Buffer(); self.listener = TransformListener(self.buf, self)
        self.image = None; self.map_info = None; self.map_version = 0
        self.lifecycle = {}; self.pending = {}; self.motion_enabled = None
        self.manual_active = False; self.manual_command = (0., 0., 0.); self.manual_stamp = 0.
        self.manual_pub = self.create_publisher(Twist, '/car/manual_cmd', 1)
        self.lease_pub = self.create_publisher(String, '/car/lease', 1)
        self.initial_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.disarm_client = self.create_client(Trigger, '/car/disarm')
        self.manual_arm = self.create_client(Trigger, '/car/arm_manual')
        self.param_client = self.create_client(SetParameters, '/car_base/set_parameters')
        self.get_param = self.create_client(GetParameters, '/car_base/get_parameters')
        self.nomotion = self.create_client(Empty, '/request_nomotion_update')
        self.life_clients = {k: self.create_client(GetState, '/' + k + '/get_state')
                             for k in ('map_server', 'amcl', 'planner_server', 'controller_server', 'bt_navigator')}
        for key, topic, typ, qos in [
            ('scan', '/scan', LaserScan, SENSOR), ('odom', '/odom', Odometry, SENSOR),
            ('map', '/map', OccupancyGrid, LATCHED), ('amcl', '/amcl_pose', PoseWithCovarianceStamped, 10),
            ('gate', '/car/control_status', String, 10), ('base', '/car/base_status', String, 10),
            ('path', '/plan', Path, 10)]:
            self.create_subscription(typ, topic, lambda m, k=key: self.receive(k, m), qos)
        self.create_timer(1., self.poll_config)
        self.create_timer(.05, self.manual_tick)

    def receive(self, key, msg):
        with self.lock:
            self.state[key] = (msg, time.monotonic())
            self.arrivals.setdefault(key, collections.deque(maxlen=300)).append(time.monotonic())
            if key == 'map' and 0 < msg.info.width <= 4096 and 0 < msg.info.height <= 4096:
                self.image = grid_png(msg.info.width, msg.info.height, msg.data)
                self.map_version += 1
                self.map_info = dict(width=msg.info.width, height=msg.info.height,
                    resolution=msg.info.resolution, origin=[msg.info.origin.position.x, msg.info.origin.position.y,
                    yaw(msg.info.origin.orientation)], version=str(self.map_version), name='实时地图')

    def poll_config(self):
        with self.lock:
            for key, future in list(self.pending.items()):
                if future.done():
                    try:
                        result = future.result()
                        if key == 'motion':
                            self.motion_enabled = result.values[0].bool_value if result.values else None
                        else:
                            self.lifecycle[key] = result.current_state.label
                    except Exception:
                        self.lifecycle[key] = 'unavailable'
                    del self.pending[key]
            for key, client in self.life_clients.items():
                if not client.service_is_ready():
                    self.lifecycle[key] = 'unavailable'
                elif key not in self.pending:
                    self.pending[key] = client.call_async(GetState.Request())
            if not self.get_param.service_is_ready():
                self.motion_enabled = None
            elif 'motion' not in self.pending:
                req = GetParameters.Request(); req.names = ['motion_enabled']
                self.pending['motion'] = self.get_param.call_async(req)
            # A static AMCL pose need not be republished until requested.
            if self.nomotion.service_is_ready():
                self.nomotion.call_async(Empty.Request())

    def transform(self, target, source, stamp=None):
        t = self.buf.lookup_transform(target, source, stamp or Time())
        p = t.transform.translation
        return [p.x, p.y, yaw(t.transform.rotation)], seconds(t.header.stamp)

    def snapshot(self):
        now = time.monotonic(); rosnow = self.get_clock().now().nanoseconds * 1e-9
        with self.lock:
            state = dict(self.state); lifecycle = dict(self.lifecycle); motion = self.motion_enabled
            rates = {k: ((len(v) - 1) / (v[-1] - v[0]) if len(v) > 1 and now - v[-1] < 1 else 0.)
                     for k, v in self.arrivals.items()}
            meta = self.map_info
            manual = self.manual_active
        ages = {k: now - row[1] for k, row in state.items()}
        sensors = {}
        blockers = []
        for key, limit, label in [('scan', .3, '雷达'), ('odom', .25, '底盘里程计')]:
            stamp_age = rosnow - seconds(state[key][0].header.stamp) if key in state else None
            healthy = key in state and ages[key] < limit and -.1 < stamp_age < .5
            sensors[key] = dict(healthy=healthy, age=ages.get(key), stamp_age=stamp_age, hz=rates.get(key, 0.))
            if not healthy:
                blockers.append(label + '数据缺失或过期')
        base = state.get('base', (String(), 0))[0].data
        fault = base.partition(' fault=')[2]
        if fault and fault != 'none':
            blockers.append('底盘反馈故障已锁定：' + fault)
        points = []; nearest = None; valid_count = 0
        if 'scan' in state:
            scan = state['scan'][0]
            valid = [(i, v) for i, v in enumerate(scan.ranges)
                     if math.isfinite(v) and scan.range_min < v < scan.range_max]
            valid_count = len(valid); nearest = min((v for _, v in valid), default=None)
            if valid_count < 100:
                blockers.append('雷达有效点不足 100')
            try:
                tf, _ = self.transform('map', scan.header.frame_id, Time.from_msg(scan.header.stamp))
                c, s = math.cos(tf[2]), math.sin(tf[2])
                for i, v in valid[::2]:
                    a = scan.angle_min + i * scan.angle_increment
                    x, y = v * math.cos(a), v * math.sin(a)
                    points.append([tf[0] + c * x - s * y, tf[1] + s * x + c * y])
            except Exception:
                pass
        pose = None; pose_age = None
        try:
            pose, stamp = self.transform('map', 'base_footprint'); pose_age = rosnow - stamp
            if not -.3 < pose_age < .7:
                pose = None
        except Exception:
            pass
        if pose is None:
            blockers.append('尚未定位：启动导航后，在地图上设置初始位置与朝向')
        covariance = None
        if 'amcl' in state:
            c = state['amcl'][0].pose.covariance
            covariance = [c[0], c[7], c[35]]
            if not all(math.isfinite(v) and 0 <= v < lim for v, lim in zip(covariance, (.25, .25, .3))):
                blockers.append('AMCL 定位不确定度过大')
        else:
            blockers.append('尚未收到 AMCL 定位')
        inactive = [k for k in self.life_clients if lifecycle.get(k) != 'active']
        if inactive:
            blockers.append('导航节点尚未就绪：' + '、'.join(inactive))
        pubs = [v.node_name for v in self.get_publishers_info_by_topic('/car/base_cmd')]
        if pubs != ['car_command_router']:
            blockers.append('底盘速度源不唯一或门控未启动')
        velocity = [0., 0., 0.]
        if 'odom' in state:
            v = state['odom'][0].twist.twist; velocity = [v.linear.x, v.linear.y, v.angular.z]
        gate = {}
        if 'gate' in state:
            try:
                gate = json.loads(state['gate'][0].data)
            except ValueError:
                pass
        path = [[p.pose.position.x, p.pose.position.y] for p in state['path'][0].poses] if 'path' in state else []
        return clean(dict(sensors=sensors, nearest=nearest, valid_points=valid_count, pose=pose, pose_age=pose_age,
                    covariance=covariance, laser=points if sensors['scan']['healthy'] else [], path=path,
                    velocity=velocity, gate=gate, base=base, motion_enabled=motion, lifecycle=lifecycle,
                    blockers=blockers, ready=not blockers, map=meta, manual_active=manual,
                    nodes=self.get_node_names(), base_cmd_publishers=pubs))

    def set_motion(self, enabled):
        if not self.param_client.wait_for_service(timeout_sec=1.):
            raise RuntimeError('底盘驱动未启动，无法设置运动输出')
        req = SetParameters.Request()
        req.parameters = [Parameter('motion_enabled', value=enabled).to_parameter_msg()]
        result = wait(self, self.param_client.call_async(req), 3.)
        if not result.results or not result.results[0].successful:
            raise RuntimeError('底盘拒绝修改运动输出')
        with self.lock:
            self.motion_enabled = enabled

    def disarm(self):
        self.manual_end()
        if self.disarm_client.wait_for_service(timeout_sec=.5):
            result = wait(self, self.disarm_client.call_async(Trigger.Request()), 2.)
            if not result.success:
                raise RuntimeError(result.message)
            # CommandRouter status is periodic (4 Hz); the service response already
            # confirms disarm. Avoid showing its pre-stop cached mode meanwhile.
            with self.lock:
                self.state['gate'] = (String(data=json.dumps(dict(mode='disarmed', reason=result.message))), time.monotonic())

    def stop(self):
        errors = []
        self.manual_end()
        # Disable the base before disarming, to close a concurrent late-arm race.
        try:
            self.set_motion(False)
        except Exception as e:
            errors.append(str(e))
        try:
            self.disarm()
        except Exception as e:
            errors.append(str(e))
        return errors

    def set_pose(self, value):
        if not self.initial_pub.get_subscription_count():
            raise RuntimeError('尚无 AMCL 初始位置订阅者，请先启动定位导航')
        msg = PoseWithCovarianceStamped(); msg.header.frame_id = 'map'
        msg.pose.pose.position.x, msg.pose.pose.position.y = value[:2]
        msg.pose.pose.orientation.z = math.sin(value[2] / 2); msg.pose.pose.orientation.w = math.cos(value[2] / 2)
        msg.pose.covariance[0] = msg.pose.covariance[7] = .04; msg.pose.covariance[35] = .07
        self.initial_pub.publish(msg)
        if self.nomotion.service_is_ready():
            self.nomotion.call_async(Empty.Request())

    def manual_begin(self):
        if not self.manual_arm.wait_for_service(timeout_sec=1.):
            raise RuntimeError('门控未启动')
        result = wait(self, self.manual_arm.call_async(Trigger.Request()), 3.)
        if not result.success:
            raise RuntimeError('手动控制未启用：' + result.message)
        with self.lock:
            self.manual_active = True; self.manual_stamp = time.monotonic()
            self.manual_command = (0., 0., 0.)

    def manual_update(self, value):
        with self.lock:
            if not self.manual_active:
                raise RuntimeError('请重新按住方向键启用手动控制')
            self.manual_command = (max(-.03, min(.03, value[0])), max(-.02, min(.02, value[1])),
                                   max(-.05, min(.05, value[2])))
            self.manual_stamp = time.monotonic()

    def manual_end(self):
        with self.lock:
            self.manual_active = False; self.manual_command = (0., 0., 0.)
        self.manual_pub.publish(Twist())

    def manual_tick(self):
        with self.lock:
            if not self.manual_active:
                return
            if time.monotonic() - self.manual_stamp > .3:
                self.manual_active = False; self.manual_pub.publish(Twist())
                return  # No lease: the existing gate also disarms on timeout.
            x, y, w = self.manual_command
            msg = Twist(); msg.linear.x = x; msg.linear.y = y; msg.angular.z = w
            self.manual_pub.publish(msg); self.lease_pub.publish(String(data='manual'))


class RosRuntime:
    def __init__(self, control):
        rclpy.init()
        self.bridge = Bridge(); self.navigator = ConsoleNavigator(control)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.bridge); self.executor.add_node(self.navigator)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True); self.thread.start()

    def navigate(self, value, execute):
        self.navigator.args.execute = execute
        self.navigator.ready()
        return self.navigator.execute(value)

    def close(self):
        self.bridge.stop()
        self.executor.shutdown(); self.thread.join(timeout=3)
        self.navigator.plan_client.destroy(); self.navigator.nav_client.destroy()
        self.navigator.destroy_node(); self.bridge.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
