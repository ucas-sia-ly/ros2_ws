"""Real explore_lite with mock Nav2 actions on DDS97; no hardware or velocity topic."""
import os
os.environ['ROS_DOMAIN_ID']='97'
os.environ['ROS_LOCALHOST_ONLY']='1'
import json,math,signal,subprocess,threading,time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.action import ActionServer,GoalResponse,CancelResponse
from nav2_msgs.action import NavigateToPose,ComputePathToPose
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import TransformStamped,PoseStamped
from std_msgs.msg import Bool,String
from tf2_ros import TransformBroadcaster
from ament_index_python.packages import get_package_prefix

# Resolve dependencies before creating threads or ROS action servers.
binary=os.environ.get('EXPLORE_TEST_BINARY') or str(Path(get_package_prefix('explore_lite'))/'lib/explore_lite/explore')
if not Path(binary).is_file():raise RuntimeError('Build explore_lite before running exploration retry checks')

rclpy.init();node=Node('exploration_retry_regression');group=ReentrantCallbackGroup()
plan_times=[];plans=[];goals=[];cancelled=[];statuses=[]
allow_plans=False;delay_plan=False;complete_map=False;jitter=False

def accept_plan(request):
    plans.append(request);plan_times.append(time.monotonic())
    if delay_plan:time.sleep(1.5)
    return GoalResponse.ACCEPT

def execute_plan(handle):
    result=ComputePathToPose.Result()
    if handle.is_cancel_requested:
        handle.canceled();return result
    if not allow_plans:
        handle.abort();return result
    result.path.header=handle.request.pose.header
    start=PoseStamped();start.header=result.path.header;start.pose.orientation.w=1.
    result.path.poses=[start,handle.request.pose]
    handle.succeed();return result

def execute_nav(handle):
    deadline=time.monotonic()+20
    while not handle.is_cancel_requested and time.monotonic()<deadline:time.sleep(.02)
    if handle.is_cancel_requested:handle.canceled();cancelled.append(True)
    else:handle.abort()
    return NavigateToPose.Result()

plan_server=ActionServer(node,ComputePathToPose,'compute_path_to_pose',execute_plan,goal_callback=accept_plan,cancel_callback=lambda _:CancelResponse.ACCEPT,callback_group=group)
nav_server=ActionServer(node,NavigateToPose,'navigate_to_pose',execute_nav,goal_callback=lambda g:(goals.append(g) or GoalResponse.ACCEPT),cancel_callback=lambda _:CancelResponse.ACCEPT,callback_group=group)
pub=node.create_publisher(OccupancyGrid,'/map',10);resume=node.create_publisher(Bool,'/explore/resume',10);tf=TransformBroadcaster(node)
node.create_subscription(String,'/explore/status',lambda m:statuses.append(json.loads(m.data)),10)

def publish_map():
    stamp=node.get_clock().now().to_msg();msg=OccupancyGrid();msg.header.frame_id='map';msg.header.stamp=stamp
    msg.info.width=msg.info.height=80;msg.info.resolution=.05;msg.info.origin.position.x=msg.info.origin.position.y=-2.;msg.info.origin.orientation.w=1.
    edge=61 if jitter and int(time.monotonic()*2)%2 else 60
    msg.data=[0 if complete_map or 20<=i<edge and 20<=j<60 else -1 for j in range(80) for i in range(80)]
    pub.publish(msg)
    t=TransformStamped();t.header.frame_id='map';t.child_frame_id='base_footprint';t.header.stamp=stamp;t.transform.rotation.z=math.sin(.7/2);t.transform.rotation.w=math.cos(.7/2);tf.sendTransform(t)

node.create_timer(.1,publish_map);executor=MultiThreadedExecutor(num_threads=5);executor.add_node(node);worker=threading.Thread(target=executor.spin,daemon=True);worker.start()
out=Path(os.environ.get('EXPLORATION_TEST_OUTPUT',str(Path(os.environ.get('CAR_ROOT','/tmp'))/'evidence/exploration_retries')));out.mkdir(parents=True,exist_ok=True)
log=(out/'explorer.log').open('w')
process=subprocess.Popen([binary,'--ros-args','-p','costmap_topic:=/map','-p','goal_costmap_topic:=/map','-p','goal_robot_base_frame:=base_footprint','-p','robot_base_frame:=base_footprint','-p','autostart:=false','-p','planner_frequency:=2.0','-p','min_frontier_size:=0.3'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
report={'physical_hardware':False,'velocity_publishers_created':False,'domain':97}

def until(predicate,seconds,message):
    end=time.monotonic()+seconds
    while time.monotonic()<end:
        if predicate():return
        if process.poll() is not None:raise AssertionError('explorer exited: '+str(process.returncode))
        time.sleep(.03)
    raise AssertionError(message+'; recent states='+json.dumps(statuses[-3:]))

def pause():
    resume.publish(Bool(data=False));until(lambda:statuses and statuses[-1]['state']=='paused',3,'pause not reported')

try:
    until(lambda:any(s['state']=='idle' for s in statuses),12,'startup did not reach idle')
    time.sleep(.5);assert not goals and not plans;report['autostart_off']=True
    resume.publish(Bool(data=True))
    until(lambda:plans and any(s['state']=='waiting' for s in statuses),8,'rejected plan did not wait')
    assert not goals;assert not any(s['state'] in ('blocked','complete') for s in statuses)
    report['unreachable_candidate_waits_without_executing']=True
    allow_plans=True
    until(lambda:len(goals)>0,15,'temporarily failed frontier never retried')
    assert len(plans)>=2;report['transient_plan_failure_retried_without_user_restart']=True
    first,second=plans[0].pose.pose.position,plans[1].pose.pose.position
    assert math.hypot(first.x-second.x,first.y-second.y)>.19
    assert plan_times[1]-plan_times[0]<5
    report['same_frontier_tries_alternate_observation_point']=True
    goal_count=len(goals);plan_count=len(plans);jitter=True;time.sleep(3.2)
    assert len(goals)==goal_count and len(plans)==plan_count
    report['active_goal_survives_map_jitter']=True
    q=goals[-1].pose.pose.orientation;assert abs(math.atan2(2*q.w*q.z,1-2*q.z*q.z)-.7)<1e-4
    report['omni_heading_preserved']=True
    pause();until(lambda:cancelled,3,'active navigation not cancelled');time.sleep(.7)
    assert len(goals)==goal_count;report['pause_stays_paused']=True
    delay_plan=True;before=len(plans);resume.publish(Bool(data=True));until(lambda:len(plans)>before,5,'no delayed plan request')
    pause();time.sleep(2.2);assert len(goals)==goal_count
    report['late_plan_acceptance_cannot_start_navigation']=True
    delay_plan=False;complete_map=True;time.sleep(.4);resume.publish(Bool(data=True))
    before=len(goals);time.sleep(2);assert statuses[-1]['state']!='complete'
    complete_map=False
    until(lambda:len(goals)>before,6,'short map gap was treated as exploration completion')
    report['temporary_empty_frontier_does_not_complete']=True
    pause();until(lambda:len(cancelled)>=2,4,'resumed navigation not cancelled')
    complete_map=True;time.sleep(.4);resume.publish(Bool(data=True))
    until(lambda:statuses[-1]['state']=='complete',14,'stable absence of frontiers did not complete')
    report['stable_empty_map_completes']=True;report['plan_requests']=len(plans);report['navigation_requests']=len(goals);report['passed']=True
except Exception as error:
    report['passed']=False;report['error']=str(error)
finally:
    resume.publish(Bool(data=False));time.sleep(.4)
    if process.poll() is None:os.killpg(process.pid,signal.SIGTERM)
    try:process.wait(timeout=4)
    except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait()
    executor.shutdown();worker.join(timeout=3);plan_server.destroy();nav_server.destroy();node.destroy_node();rclpy.shutdown();log.close()
    (out/'result.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
assert report['passed'],report.get('error')
