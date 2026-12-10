#!/usr/bin/env python3
"""Actual Foxy Nav2 + original CommandRouter + HTTP console; virtual base/lidar only.
Run ONLY in DDS domain 88 with ROS_LOCALHOST_ONLY=1. Never opens a serial port.
"""
import os
if os.environ.get('ROS_DOMAIN_ID') != '88' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
    raise SystemExit('Refusing: use ROS_DOMAIN_ID=88 ROS_LOCALHOST_ONLY=1')
import json, math, shutil, signal, subprocess, sys, tempfile, threading, time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
from car_control.common import SENSOR
from car_control.command_router import CommandRouter
from car_console.control import Control
from car_console.server import handler
from http.server import ThreadingHTTPServer
from urllib.request import Request,urlopen
from urllib.error import HTTPError

source=Path(os.environ['CAR_ROOT']);out=Path(__file__).resolve().parents[3]/'runtime/car/tests/console';out.mkdir(parents=True,exist_ok=True)
temp=tempfile.TemporaryDirectory(prefix='car_console_test_');root=Path(temp.name)
shutil.copytree(source/'config',root/'config');shutil.copytree(source/'launch',root/'launch');(root/'maps').mkdir();(root/'logs').mkdir()
size=100;grid=bytearray([254]*(size*size))
for j in range(size):
 for i in range(size):
  x=-2.5+(i+.5)*.05;y=2.5-(j+.5)*.05
  if abs(x)>2.4 or abs(y)>2.4 or (.68<=x<=.92 and .53<=y<=.77):grid[j*size+i]=0
(root/'maps/test_room.pgm').write_bytes(b'P5\n100 100\n255\n'+grid)
(root/'maps/test_room.yaml').write_text('image: test_room.pgm\nresolution: 0.05\norigin: [-2.5,-2.5,0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
os.environ['CAR_ROOT']=str(root)
os.environ['CAR_LOG_DIR']=str(root/'logs')
control=Control(root,root/'console_logs')

class VirtualBase(Node):
 def __init__(self):
  super().__init__('car_base');self.declare_parameter('motion_enabled',False)
  self.x=self.y=self.w=0.;self.cmd=Twist();self.cmd_time=0.;self.last=time.monotonic();self.last_scan=0.;self.nonzero=0
  self.odom=self.create_publisher(Odometry,'/odom',10);self.scan=self.create_publisher(LaserScan,'/scan',SENSOR)
  self.create_subscription(Twist,'/car/base_cmd',self.receive,10)
  self.tf=TransformBroadcaster(self);self.static=StaticTransformBroadcaster(self)
  t=TransformStamped();t.header.frame_id='base_footprint';t.child_frame_id='laser';t.transform.rotation.w=1.;self.static.sendTransform(t)
  self.create_timer(.02,self.tick)
 def receive(self,m):
  self.cmd=m;self.cmd_time=time.monotonic()
  if max(abs(m.linear.x),abs(m.linear.y),abs(m.angular.z))>1e-8:self.nonzero+=1
 def ray(self,a):
  dx,dy=math.cos(a),math.sin(a);hits=[]
  for lowx,lowy,highx,highy in [(-2.4,-2.4,2.4,2.4),(.68,.53,.92,.77)]:
   for x in (lowx,highx):
    if abs(dx)>1e-8:
     t=(x-self.x)/dx;y=self.y+t*dy
     if t>.01 and lowy<=y<=highy:hits.append(t)
   for y in (lowy,highy):
    if abs(dy)>1e-8:
     t=(y-self.y)/dy;x=self.x+t*dx
     if t>.01 and lowx<=x<=highx:hits.append(t)
  return min(hits) if hits else 8.
 def tick(self):
  now=time.monotonic();dt=min(.05,now-self.last);self.last=now
  v=self.cmd if self.get_parameter('motion_enabled').value and now-self.cmd_time<.3 else Twist()
  c,s=math.cos(self.w),math.sin(self.w);self.x+=(v.linear.x*c-v.linear.y*s)*dt;self.y+=(v.linear.x*s+v.linear.y*c)*dt;self.w+=v.angular.z*dt
  stamp=self.get_clock().now().to_msg();t=TransformStamped();t.header.stamp=stamp;t.header.frame_id='odom';t.child_frame_id='base_footprint';t.transform.translation.x=self.x;t.transform.translation.y=self.y;t.transform.rotation.z=math.sin(self.w/2);t.transform.rotation.w=math.cos(self.w/2);self.tf.sendTransform(t)
  o=Odometry();o.header.stamp=stamp;o.header.frame_id='odom';o.child_frame_id='base_footprint';o.pose.pose.position.x=self.x;o.pose.pose.position.y=self.y;o.pose.pose.orientation=t.transform.rotation;o.twist.twist=v;self.odom.publish(o)
  if now-self.last_scan>.08:
   self.last_scan=now;m=LaserScan();m.header.stamp=stamp;m.header.frame_id='laser';m.range_min=.1;m.range_max=8.;m.angle_min=-math.pi;m.angle_increment=math.pi/180;m.angle_max=math.pi-m.angle_increment;m.scan_time=.08
   m.ranges=[float(self.ray(self.w+m.angle_min+i*m.angle_increment)) for i in range(360)];self.scan.publish(m)

base=VirtualBase();gate=CommandRouter()
fixture=SingleThreadedExecutor();fixture.add_node(base);fixture.add_node(gate)
def spin_fixture():
 try:fixture.spin()
 except rclpy.executors.ExternalShutdownException:pass
ft=threading.Thread(target=spin_fixture,daemon=True);ft.start()
server=ThreadingHTTPServer(('127.0.0.1',0),handler(control,'integration-token'));st=threading.Thread(target=server.serve_forever,daemon=True);st.start()
url='http://127.0.0.1:%d'%server.server_port;owner='integration_browser_123456'
def request(path,data=None,token='integration-token'):
 headers={}
 if data is not None:headers={'Content-Type':'application/json','Origin':url,'X-Console-Token':token};data=json.dumps(dict(owner=owner,**data)).encode()
 try:r=urlopen(Request(url+path,data=data,headers=headers),timeout=6)
 except HTTPError as e:r=e
 result=json.loads(r.read());return r.code,result
def until(fn,seconds=20):
 end=time.monotonic()+seconds
 while time.monotonic()<end:
  value=fn()
  if value:return value
  time.sleep(.15)
 raise RuntimeError('condition timeout')
def job_done():
 s=request('/api/status')[1];return s['job'] if s['job'] and not s['job']['running'] else None
heartbeat=threading.Event();quit_hb=threading.Event()
def beat():
 while not quit_hb.wait(.3):
  if heartbeat.is_set():
   try:request('/api/heartbeat',{})
   except Exception:pass
hb=threading.Thread(target=beat,daemon=True);hb.start()
log=open(out/'nav2.log','w')
proc=subprocess.Popen(['ros2','launch',str(root/'launch/navigation.launch.py'),'map:='+str(root/'maps/test_room.yaml')],stdout=log,stderr=subprocess.STDOUT,start_new_session=True,env=dict(os.environ))
ticks=Path('/proc/%d/stat'%proc.pid).read_text().split(') ',1)[1].split()[19]
(root/'logs/session_nav.json').write_text(json.dumps(dict(pid=proc.pid,startticks=ticks,command=['nav','test_room'])))
report={'ros_domain':88,'localhost_only':True,'actual_foxy_nav2':True,'virtual_base_and_lidar':True,'serial_access':False}
try:
 until(lambda:control.bridge.initial_pub.get_subscription_count()>0,20)
 until(lambda:request('/api/status')[1].get('lifecycle',{}).get('amcl')=='active',20)
 for _ in range(3):
  code,_=request('/api/pose',dict(map='test_room',pose=[0.,0.,0.]));assert code==200
  assert not until(job_done)['error']
  time.sleep(.3)
 until(lambda:request('/api/status')[1]['ready'],25)
 request('/api/plan',dict(map='test_room',pose=[.18,0.,0.]));job=until(job_done)
 assert not job['error'] and job['result']['result']=='PLANNED_OUTPUT_ISOLATED',job
 assert base.nonzero==0 and not base.get_parameter('motion_enabled').value
 report['plan_only_zero_motion']=True
 heartbeat.set();request('/api/heartbeat',{})
 enabled=request('/api/enable',dict(acknowledged=True));assert enabled[0]==200,enabled
 assert request('/api/navigate',dict(map='test_room',pose=[.18,0.,0.]))[0]==200
 job=until(job_done,45);assert not job['error'],job
 assert job['result']['result']=='SUCCEEDED',job
 err=math.hypot(base.x-.18,base.y);assert err<.08,(base.x,base.y)
 assert not base.get_parameter('motion_enabled').value
 report['navigation']=dict(result='SUCCEEDED',virtual_pose=[base.x,base.y,base.w],virtual_position_error=err,amcl_error=job['result']['final_error'])
 report['navigation_end_disables_base']=True
 request('/api/heartbeat',{});enabled=request('/api/enable',dict(acknowledged=True));assert enabled[0]==200,enabled
 armed=request('/api/manual',dict(action='start'));assert armed[0]==200,armed
 for _ in range(12):request('/api/manual',dict(action='command',velocity=[.03,0.,0.]));time.sleep(.1)
 heartbeat.clear();time.sleep(2.8)
 until(lambda:not base.get_parameter('motion_enabled').value,5)
 assert control.owner is None and gate.mode=='disarmed'
 assert max(abs(base.cmd.linear.x),abs(base.cmd.linear.y),abs(base.cmd.angular.z))<1e-8
 report['browser_lease_expiry_stops_and_disables']=True
 report['passed']=True
except Exception as e:
 report['passed']=False;report['error']=repr(e);report['virtual_pose']=[base.x,base.y,base.w]
finally:
 heartbeat.clear();quit_hb.set();control.stop('隔离测试结束');server.shutdown();server.server_close()
 control.close();fixture.shutdown();ft.join(timeout=2)
 gate.destroy_node();base.destroy_node()
 try:os.killpg(proc.pid,signal.SIGINT);proc.wait(timeout=6)
 except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
 except ProcessLookupError:pass
 log.close()
 if not report['passed']:
  samples=[json.loads(p.read_text()) for p in (root/'logs/navigation').glob('*.json')]
  (out/'failure_debug.json').write_text(json.dumps(samples,ensure_ascii=False,indent=2))
 elif (out/'failure_debug.json').exists():(out/'failure_debug.json').unlink()
 (out/'result.json').write_text(json.dumps(report,ensure_ascii=False,indent=2));print(json.dumps(report,ensure_ascii=False,indent=2))
 temp.cleanup()
assert report['passed'],report
