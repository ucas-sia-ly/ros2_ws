"""HTTP ownership/security/map parser tests. Demo runtime never touches ROS."""
import json
import tempfile
import threading
import time
import unittest
from pathlib import Path
from urllib.error import HTTPError
from urllib.request import Request, urlopen
from http.server import ThreadingHTTPServer
from car_console.control import Control
from car_console.server import handler
from car_console.storage import pgm, finite_pose, MapStore

class HttpTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(); self.root = Path(self.temp.name)
        self.control = Control(self.root, self.root/'logs', True)
        self.server = ThreadingHTTPServer(('127.0.0.1',0),handler(self.control,'test-secret'))
        self.thread = threading.Thread(target=self.server.serve_forever,daemon=True);self.thread.start()
        self.url='http://127.0.0.1:%d'%self.server.server_port;self.owner='test_browser_1234567890'

    def tearDown(self):
        self.server.shutdown();self.server.server_close();self.control.close();self.temp.cleanup()

    def request(self,path,data=None,token='test-secret',origin=None,host=None):
        headers={}
        if data is not None:
            headers={'Content-Type':'application/json','X-Console-Token':token,'Origin':origin or self.url}
            data=json.dumps(dict(owner=self.owner,**data)).encode()
        if host:headers['Host']=host
        try:
            r=urlopen(Request(self.url+path,data=data,headers=headers),timeout=5)
        except HTTPError as e:r=e
        body=r.read()
        return r.code,json.loads(body) if 'json' in r.headers.get('Content-Type','') else body

    def wait_job(self):
        end=time.monotonic()+5
        while time.monotonic()<end:
            s=self.request('/api/status')[1]
            if s['job'] and not s['job']['running']:return s['job']
            time.sleep(.02)
        self.fail('job timeout')

    def prepare(self):
        self.request('/api/session',dict(action='start',name='nav',map='demo_room'));self.wait_job()
        self.request('/api/pose',dict(map='demo_room',pose=[0,0,0]));self.wait_job()

    def test_cross_origin_token_and_host_rejected(self):
        self.assertEqual(self.request('/api/stop',{},token='bad')[0],403)
        self.assertEqual(self.request('/api/stop',{},origin='https://evil.example')[0],403)
        self.assertEqual(self.request('/api/status',host='evil.example')[0],403)
        self.assertEqual(self.request('/api/stop',{})[0],200)

    def test_explicit_enable_and_browser_lease(self):
        self.prepare()
        self.assertEqual(self.request('/api/enable',dict(acknowledged=True))[0],409)
        self.request('/api/heartbeat',{})
        self.assertEqual(self.request('/api/enable',dict(acknowledged=False))[0],400)
        self.assertEqual(self.request('/api/enable',dict(acknowledged=True))[0],200)
        self.assertTrue(self.control.bridge.motion_enabled)
        time.sleep(2.3)
        self.assertFalse(self.control.bridge.motion_enabled)
        self.assertIsNone(self.control.owner)

    def test_plan_isolated_and_execution_disables_after_end(self):
        self.prepare();self.request('/api/heartbeat',{})
        self.assertEqual(self.request('/api/plan',dict(map='demo_room',pose=[.1,0,0]))[0],200)
        result=self.wait_job();self.assertFalse(self.control.bridge.motion_enabled)
        self.assertEqual(result['result']['result'],'PLANNED_OUTPUT_ISOLATED')
        self.assertEqual(self.request('/api/navigate',dict(map='demo_room',pose=[.1,0,0]))[0],409)
        self.request('/api/enable',dict(acknowledged=True))
        self.request('/api/navigate',dict(map='demo_room',pose=[.1,0,0]));result=self.wait_job()
        self.assertEqual(result['result']['result'],'DEMO_SUCCEEDED')
        self.assertFalse(self.control.bridge.motion_enabled)

    def test_map_binding_and_command_allowlist(self):
        self.prepare()
        self.assertEqual(self.request('/api/plan',dict(map='wrong',pose=[.1,0,0]))[0],409)
        self.assertEqual(self.request('/api/plan',dict(map='demo_room',pose=[True,0,0]))[0],400)
        self.request('/api/session',dict(action='start',name='shell'))
        self.assertIn('未知会话',self.wait_job()['error'])
        self.assertEqual(self.request('/api/map.png?name=..%2Fsecret')[0],400)
        self.assertEqual(self.request('/geometry.js')[0],200)

    def test_binary_pgm_and_map_path_containment(self):
        pixels=bytes([10,13,32,35,0,255]);p=self.root/'map.pgm'
        p.write_bytes(b'P5\n# comment\n3 2\n255\n'+pixels)
        self.assertEqual(pgm(p),(3,2,pixels))
        (self.root/'room.yaml').write_text('image: map.pgm\nresolution: 0.05\norigin: [0,0,0]\n')
        info,image=MapStore(self.root).assets('room');self.assertTrue(image.startswith(b'\x89PNG'))
        self.assertEqual(info['width'],3)
        with self.assertRaises(ValueError):MapStore(self.root).resolve('../room')
        (self.root/'escape.yaml').write_text('image: /etc/passwd\nresolution: 0.05\norigin: [0,0,0]\n')
        with self.assertRaises(ValueError):MapStore(self.root).assets('escape')

if __name__=='__main__':unittest.main(verbosity=2)
