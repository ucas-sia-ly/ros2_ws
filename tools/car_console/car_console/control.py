"""Single job ownership and fail-closed browser leases."""
import json
import os
import re
import subprocess
import threading
import time
import uuid
from pathlib import Path
from .storage import MapStore, NAME, clean, finite_pose, sessions, tail

CLIENT = re.compile(r'^[A-Za-z0-9_-]{16,80}$')

class Control:
    def __init__(self, robot_root, data_root, demo=False):
        self.root = Path(robot_root).resolve(); self.data = Path(data_root).resolve()
        self.data.mkdir(parents=True, exist_ok=True)
        self.session_logs = Path(os.environ.get("CAR_LOG_DIR", str(self.root.parents[1] / "runtime/car/logs")))
        self.demo = demo; self.maps = MapStore(self.root / 'maps')
        self.lock = threading.RLock(); self.transition = threading.Lock()
        self.abort = threading.Event(); self.closing = threading.Event()
        self.clients = {}; self.owner = None; self.job_owner = None
        self.job = None; self.worker = None; self.last_stop = None
        self.events = []; self.runtime = None
        self.footprint = [[-.28, -.2], [-.28, .2], [.3, .2], [.3, -.2]]
        if not demo:
            import yaml
            cfg = yaml.safe_load((self.root / 'config/nav2.yaml').read_text())
            value = cfg['global_costmap']['global_costmap']['ros__parameters']['footprint']
            self.footprint = json.loads(value) if isinstance(value, str) else value
        if demo:
            from .demo import Demo
            self.runtime = Demo()
        else:
            from .ros_bridge import RosRuntime
            self.runtime = RosRuntime(self)
        self.bridge = self.runtime.bridge
        self.watch = threading.Thread(target=self.watchdog, daemon=True); self.watch.start()

    def note(self, message):
        row = dict(time=time.time(), message=str(message))
        with self.lock:
            self.events.append(row); self.events = self.events[-100:]
        with open(self.data / 'events.jsonl', 'a') as f:
            f.write(json.dumps(row, ensure_ascii=False) + '\n')

    def heartbeat(self, owner):
        if not isinstance(owner, str) or not CLIENT.fullmatch(owner):
            raise ValueError('浏览器会话无效，请刷新页面')
        with self.lock:
            now = time.monotonic()
            self.clients = {k: v for k, v in self.clients.items() if now - v < 15}
            if len(self.clients) > 100: raise ValueError('浏览器会话过多')
            self.clients[owner] = now

    def require_owner(self, owner):
        with self.lock:
            if not owner or owner != self.owner or time.monotonic() - self.clients.get(owner, 0) > 2.:
                raise RuntimeError('浏览器控制租约已过期，请重新启用运动')

    def enable(self, owner, acknowledged):
        if acknowledged is not True:
            raise ValueError('请先确认现场可立即停车')
        with self.transition:
            with self.lock:
                if self.job and self.job['running']: raise RuntimeError('任务进行中')
                if self.owner and self.owner != owner: raise RuntimeError('另一浏览器正在控制小车')
                if time.monotonic() - self.clients.get(owner, 0) > 2: raise RuntimeError('浏览器心跳未建立')
            s = self.bridge.snapshot()
            if not all(s['sensors'][k]['healthy'] for k in ('scan', 'odom')):
                raise RuntimeError('雷达和底盘反馈连续后才能允许运动')
            fault = s['base'].partition(' fault=')[2]
            if fault and fault != 'none': raise RuntimeError('底盘反馈故障已锁定')
            if s['gate'].get('mode') != 'disarmed': raise RuntimeError('门控并非已解除状态，请先停车')
            self.bridge.set_motion(True)
            with self.lock:
                self.owner = owner; self.abort.clear()
            self.note('用户显式允许运动')

    def stop(self, reason='用户停车'):
        self.abort.set()
        with self.lock:
            self.owner = None
        with self.transition:
            errors = self.bridge.stop()
        self.last_stop = dict(reason=reason, errors=errors, time=time.time())
        self.note(reason + ('；' + '；'.join(errors) if errors else '：底盘禁止运动，门控解除'))
        return self.last_stop

    def watchdog(self):
        while not self.closing.wait(.1):
            with self.lock:
                expired = self.owner and time.monotonic() - self.clients.get(self.owner, 0) > 2.
            if expired:
                try: self.stop('浏览器失联，控制租约过期')
                except Exception as e: self.note('停车请求异常：' + str(e))

    def session_state(self):
        if self.demo:
            return {k: dict(running=v, command=[k, 'demo_room'] if k == 'nav' else [k])
                    for k, v in self.runtime.active.items()}
        return sessions(self.session_logs)

    def active_map(self):
        row = self.session_state()['nav']
        if row['running'] and len(row['command']) > 1:
            return Path(row['command'][1]).stem
        return None

    def map_list(self):
        return [self.runtime.map_info] if self.demo else self.maps.list()

    def map_asset(self, name):
        if name == 'live':
            if not self.bridge.image or not self.bridge.map_info: raise ValueError('尚未收到实时地图')
            return self.bridge.map_info, self.bridge.image
        if self.demo:
            if name != 'demo_room': raise ValueError('演示地图不存在')
            return self.runtime.map_info, self.runtime.image
        return self.maps.assets(name)

    def status(self):
        s = self.bridge.snapshot()
        with self.lock:
            job = dict(self.job) if self.job else None
            owner = self.owner
            events = self.events[-15:]
        s.update(demo=self.demo, robot='190754118', version='0.1.0', sessions=self.session_state(),
                 active_map=self.active_map(), job=job, control_owner=owner, events=events, last_stop=self.last_stop,
                 footprint=self.footprint)
        return clean(s)

    def session(self, action, name, map_name=None):
        if name not in ('hardware', 'map', 'nav') or action not in ('start', 'stop'):
            raise ValueError('未知会话')
        if self.demo:
            if action == 'start' and name == 'nav' and (map_name != 'demo_room' or self.runtime.active['map']):
                raise RuntimeError('请选择演示地图，并先结束建图')
            if action == 'start' and name == 'map' and self.runtime.active['nav']:
                raise RuntimeError('请先结束导航')
            if action == 'stop':
                self.stop('停止演示会话')
                if name == 'hardware': self.runtime.active.update(nav=False, map=False)
            self.runtime.active[name] = action == 'start'
            if name in ('map', 'nav') and action == 'start': self.runtime.active['hardware'] = True
            return dict(message='演示会话已更新', demo=True)
        def run(verb, target, args=()):
            command = ['python3', str(self.root / 'scripts/session.py'), verb, target] + list(args)
            r = subprocess.run(command, cwd=str(self.root), stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                               text=True, timeout=12)
            if r.returncode: raise RuntimeError(r.stdout[-1800:])
            if verb == 'start':
                time.sleep(.8)
                if not sessions(self.session_logs)[target]['running']:
                    raise RuntimeError('启动失败：' + tail(self.session_logs / ('session_' + target + '.log'), 1800))
            return r.stdout.strip()
        state = self.session_state()
        if action == 'stop':
            self.stop('停止' + name + '会话')
            if name == 'hardware':
                for other in ('nav', 'map'):
                    if state[other]['running']: run('stop', other)
            return dict(message=run('stop', name))
        if name == 'nav':
            self.maps.resolve(map_name)
            if state['map']['running']: raise RuntimeError('请先保存并结束建图，再启动定位导航')
            if state['nav']['running']:
                if self.active_map() == map_name: return dict(message='所选地图的导航会话已在运行')
                self.stop('切换导航地图'); run('stop', 'nav')
        if name == 'map':
            if state['nav']['running']: raise RuntimeError('请先结束导航，再开始建图')
            if state['map']['running']: return dict(message='建图已在运行')
        if name == 'hardware' and state['hardware']['running']:
            return dict(message='硬件会话已在运行')
        if not state['hardware']['running']:
            if 'car_base' in self.bridge.get_node_names():
                raise RuntimeError('检测到前台硬件驱动；请先在原终端 Ctrl+C，再由控制台管理')
            run('start', 'hardware', ['motion_enabled:=false'])
            if name == 'hardware': return dict(message='硬件已启动，运动输出关闭')
        self.stop('启动' + name + '前禁止运动')
        return dict(message=run('start', name, [map_name] if name == 'nav' else []))

    def start_job(self, kind, data, owner):
        if kind not in ('plan', 'navigate', 'session', 'save', 'pose'): raise ValueError('未知任务')
        value = finite_pose(data.get('pose')) if kind in ('plan', 'navigate', 'pose') else None
        if kind in ('plan', 'navigate', 'pose'):
            if data.get('map') != self.active_map(): raise RuntimeError('显示地图与当前导航地图不同，请先启动所选地图的定位导航')
        if kind == 'navigate': self.require_owner(owner)
        with self.lock:
            if self.job and self.job['running']: raise RuntimeError('已有任务运行，请等待或停车')
            if self.bridge.manual_active: raise RuntimeError('请先松开手动控制')
            self.abort.clear(); self.job_owner = owner
            self.job = dict(id=uuid.uuid4().hex, kind=kind, running=True, started=time.time(), result=None, error=None)
            identity = self.job['id']
        def work():
            try:
                if kind in ('plan', 'navigate'):
                    result = self.runtime.navigate(value, kind == 'navigate')
                    if result.get('result') == 'STOPPED': raise RuntimeError(result.get('error', '导航停止'))
                    # Keep the full result on disk; short status responses remain bounded.
                    (self.data / (identity + '.json')).write_text(json.dumps(clean(result), ensure_ascii=False, indent=2))
                    result = {k: v for k, v in result.items() if k not in ('samples', 'plan')}
                elif kind == 'session':
                    result = self.session(data.get('action'), data.get('name'), data.get('map'))
                elif kind == 'pose':
                    self.stop('设置初始位置'); self.bridge.set_pose(value)
                    result = dict(message='初始位置已发送；请核对激光与地图重合')
                else:
                    name = data.get('name')
                    if not isinstance(name, str) or not NAME.fullmatch(name): raise ValueError('地图名仅用字母、数字、下划线和短横线')
                    if not self.session_state()['map']['running']: raise RuntimeError('只允许保存当前建图会话，请先开始建图')
                    if self.demo: result = dict(message='演示模式未写入地图', demo=True)
                    else:
                        r = subprocess.run([str(self.root / 'car'), 'save', name], stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT, text=True, timeout=25)
                        if r.returncode: raise RuntimeError(r.stdout[-2000:])
                        result = dict(message='地图已保存：' + name)
                with self.lock: self.job['result'] = clean(result)
                self.note(kind + ' 完成')
            except Exception as e:
                with self.lock: self.job['error'] = str(e)
                self.note(kind + '：' + str(e))
            finally:
                if kind == 'navigate': self.stop('导航任务结束')
                with self.lock:
                    self.job['running'] = False; self.job['ended'] = time.time()
                    summary = dict(self.job)
                (self.data / (identity + '_job.json')).write_text(json.dumps(clean(summary), ensure_ascii=False, indent=2))
        self.worker = threading.Thread(target=work, daemon=True); self.worker.start()
        return {'job_id': identity}

    def manual(self, action, owner, value=None):
        self.require_owner(owner)
        if self.job and self.job['running']: raise RuntimeError('任务进行中，不能同时遥控')
        if action == 'start': self.bridge.manual_begin()
        elif action == 'command': self.bridge.manual_update(finite_pose(value))
        elif action == 'stop': self.bridge.disarm()
        else: raise ValueError('未知手动操作')

    def logs(self, name):
        if name == 'console': return tail(self.data / 'events.jsonl')
        if name not in ('hardware', 'map', 'nav'): raise ValueError('未知日志')
        if self.demo: return '演示模式：没有启动任何 ROS 或硬件进程。'
        return tail(self.session_logs / ('session_' + name + '.log'))

    def close(self):
        self.closing.set(); self.stop('控制台退出')
        if self.worker: self.worker.join(timeout=15)
        if self.worker and self.worker.is_alive():
            self.note('任务线程尚未退出；进程退出后租约将中断')
        self.runtime.close()
