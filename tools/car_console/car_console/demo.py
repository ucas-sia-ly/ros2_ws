"""Browser preview and HTTP tests only: no ROS imports, subprocesses or devices."""
import math
import time
from .storage import png

class Demo:
    def __init__(self):
        self.bridge = self; self.motion_enabled = False; self.manual_active = False
        self.pose = None; self.path = []; self.active = {'hardware': False, 'map': False, 'nav': False}
        self.image = self.make_map(); self.map_info = dict(name='demo_room', width=160, height=120,
            resolution=.05, origin=[-4., -3., 0.], version='demo-1')

    def make_map(self):
        w, h = 160, 120; raw = bytearray([205] * (w * h))
        for y in range(12, 108):
            for x in range(15, 145):
                wall = x in (15, 16, 143, 144) or y in (12, 13, 106, 107)
                wall = wall or (x in (70, 71) and (y < 43 or y > 74))
                obstacle = (95 < x < 115 and 30 < y < 45) or (28 < x < 47 and 77 < y < 93)
                raw[y * w + x] = 43 if wall or obstacle else 250
        return png(w, h, raw)

    def snapshot(self):
        nav = self.active['nav']; hardware = self.active['hardware']
        blockers = []
        if not hardware: blockers.append('演示：先启动硬件')
        if not nav: blockers.append('演示：启动定位导航')
        if self.pose is None: blockers.append('演示：在地图上设置初始位置')
        laser = []
        if self.pose is not None:
            for i in range(160):
                a = i * math.pi / 80; r = 1.6 + .35 * math.sin(3 * a)
                laser.append([self.pose[0] + r * math.cos(a), self.pose[1] + r * math.sin(a)])
        return dict(sensors={k: dict(healthy=hardware, age=.03 if hardware else None,
                    stamp_age=.06 if hardware else None, hz=(14.7 if k == 'scan' else 44.) if hardware else 0.) for k in ('scan', 'odom')},
                    nearest=.82 if hardware else None, valid_points=480 if hardware else 0, pose=self.pose,
                    pose_age=.03 if self.pose else None, covariance=[.01, .01, .02] if self.pose else None,
                    laser=laser, path=self.path, velocity=[0., 0., 0.],
                    gate={'mode': 'manual' if self.manual_active else 'disarmed', 'reason': '演示数据，不控制实车'},
                    base='演示模式：没有串口访问', motion_enabled=self.motion_enabled,
                    lifecycle={k: 'active' if nav else 'unavailable' for k in ('map_server', 'amcl', 'planner_server', 'controller_server', 'bt_navigator')},
                    blockers=blockers, ready=not blockers, map=self.map_info,
                    manual_active=self.manual_active, nodes=['demo_only'], base_cmd_publishers=[])

    def stop(self): self.motion_enabled = False; self.manual_active = False; return []
    def disarm(self): self.manual_active = False
    def set_motion(self, enabled): self.motion_enabled = enabled
    def set_pose(self, value): self.pose = value
    def manual_begin(self): self.manual_active = True
    def manual_update(self, value): pass
    def manual_end(self): self.manual_active = False
    def close(self): self.stop()

    def navigate(self, value, execute):
        if self.pose is None: raise RuntimeError('演示：先设置初始位置')
        if not .04 <= math.hypot(value[0] - self.pose[0], value[1] - self.pose[1]) <= 1.:
            raise RuntimeError('目标距离需在 0.04～1.00 米内')
        self.path = [self.pose[:2], value[:2]]; time.sleep(.2)
        if execute: self.pose = value
        return dict(result='DEMO_SUCCEEDED' if execute else 'PLANNED_OUTPUT_ISOLATED',
                    goal=value, final_error=0. if execute else None, plan=self.path, demo=True)
