"""Localhost HTTP server, Python 3.8 standard library; no FastAPI/Node runtime."""
import argparse
import json
import os
import secrets
import signal
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit
from . import DATA_DIR
from .control import Control
from .storage import clean

WEB = Path(__file__).resolve().parent.parent / 'web'

def handler(control, token):
    class Handler(BaseHTTPRequestHandler):
        server_version = 'CarConsole/1.0'
        def log_message(self, *args): pass
        def send(self, code, body, content='application/json; charset=utf-8'):
            if not isinstance(body, bytes): body = json.dumps(clean(body), ensure_ascii=False, allow_nan=False).encode()
            self.send_response(code); self.send_header('Content-Type', content)
            self.send_header('Content-Length', str(len(body))); self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.send_header('X-Frame-Options', 'DENY')
            self.send_header('Content-Security-Policy', "default-src 'self'; script-src 'self'; style-src 'self'; img-src 'self' blob: data:; connect-src 'self'; frame-ancestors 'none'")
            self.end_headers()
            try: self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError): pass
        def valid_host(self):
            h = urlsplit('http://' + self.headers.get('Host', '')).hostname
            return h in ('127.0.0.1', 'localhost', '::1')
        def do_GET(self):
            if not self.valid_host(): self.send(403, {'error': '仅接受本机或 SSH 隧道访问'}); return
            path = urlsplit(self.path).path; query = parse_qs(urlsplit(self.path).query)
            try:
                if path == '/api/bootstrap': self.send(200, {'token': token, 'demo': control.demo})
                elif path == '/api/status': self.send(200, control.status())
                elif path == '/api/maps': self.send(200, {'maps': control.map_list()})
                elif path == '/api/map.png': self.send(200, control.map_asset(query.get('name', ['live'])[0])[1], 'image/png')
                elif path == '/api/logs': self.send(200, {'text': control.logs(query.get('name', ['console'])[0])})
                elif path in ('/', '/app.js', '/geometry.js', '/style.css'):
                    name = 'index.html' if path == '/' else path[1:]
                    typ = {'index.html': 'text/html; charset=utf-8', 'app.js': 'text/javascript; charset=utf-8', 'geometry.js': 'text/javascript; charset=utf-8', 'style.css': 'text/css; charset=utf-8'}[name]
                    self.send(200, (WEB / name).read_bytes(), typ)
                else: self.send(404, {'error': '接口不存在'})
            except (ValueError, OSError, KeyError, TypeError) as e: self.send(400, {'error': str(e)})
            except Exception as e: self.send(503, {'error': str(e)})
        def do_POST(self):
            if not self.valid_host(): self.send(403, {'error': '访问来源无效'}); return
            origin = self.headers.get('Origin')
            if origin != 'http://' + self.headers.get('Host', '') or not secrets.compare_digest(self.headers.get('X-Console-Token', ''), token):
                self.send(403, {'error': '请求校验失败，请刷新控制台'}); return
            try:
                length = int(self.headers.get('Content-Length', '0'))
                if not 0 < length <= 16384: raise ValueError('请求大小无效')
                data = json.loads(self.rfile.read(length), parse_constant=lambda v: (_ for _ in ()).throw(ValueError('禁止非有限数值')))
                if not isinstance(data, dict): raise ValueError('需要 JSON 对象')
                path = urlsplit(self.path).path; owner = data.get('owner')
                if path == '/api/heartbeat': control.heartbeat(owner); result = {'ok': True}
                elif path == '/api/stop': result = control.stop()
                elif path == '/api/enable': control.enable(owner, data.get('acknowledged')); result = {'ok': True}
                elif path == '/api/manual': control.manual(data.get('action'), owner, data.get('velocity')); result = {'ok': True}
                elif path in ('/api/plan', '/api/navigate', '/api/pose', '/api/session', '/api/save'):
                    result = control.start_job(path.rsplit('/', 1)[-1], data, owner)
                else: self.send(404, {'error': '接口不存在'}); return
                self.send(200, result)
            except (ValueError, TypeError, KeyError) as e: self.send(400, {'error': str(e)})
            except Exception as e: self.send(409, {'error': str(e)})
    return Handler

def main():
    p = argparse.ArgumentParser(description='小车 190754118 · Foxy 网页控制台')
    p.add_argument('--robot-root', default='/home/epic/ros2_ws/src/car_control')
    p.add_argument('--data-root', default=str(DATA_DIR))
    p.add_argument('--port', type=int, default=8000); p.add_argument('--demo', action='store_true')
    args = p.parse_args()
    # Bind before starting ROS, so a duplicate port cannot disturb an existing console.
    server = ThreadingHTTPServer(('127.0.0.1', args.port), BaseHTTPRequestHandler)
    control = None
    try:
        control = Control(args.robot_root, args.data_root, args.demo)
        server.RequestHandlerClass = handler(control, secrets.token_urlsafe(32))
        if not args.demo: control.stop('控制台启动：保持停车')
        def shutdown(signum, frame):
            control.abort.set(); threading.Thread(target=server.shutdown, daemon=True).start()
        signal.signal(signal.SIGINT, shutdown); signal.signal(signal.SIGTERM, shutdown)
        print(('演示模式（未连接实车）' if args.demo else 'Foxy 实车控制台') + ' http://127.0.0.1:%d' % server.server_port, flush=True)
        server.serve_forever(poll_interval=.2)
    finally:
        server.server_close()
        if control: control.close()
