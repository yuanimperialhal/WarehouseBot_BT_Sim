"""Opt-in integration check of the running classroom, via its button services."""
import json
import math
import time
from pathlib import Path
import rclpy
from nav_msgs.msg import Odometry
from lifecycle_msgs.srv import GetState
from rcl_interfaces.msg import Log
from std_srvs.srv import Trigger
from visualization_msgs.msg import MarkerArray

rclpy.init()
node=rclpy.create_node('scene_live_check')
logs=[]
odom=[]
labels={}
node.create_subscription(Log,'/rosout',lambda m: logs.append(m.msg) if m.name=='behavior_tree_runner' else None,100)
node.create_subscription(Odometry,'/odom',lambda m: odom.append((m.pose.pose.position.x,m.pose.pose.position.y)),10)
def markers(msg):
    for m in msg.markers:
        if m.text: labels[m.id]=m.text
node.create_subscription(MarkerArray,'/bt_scene/markers',markers,10)
services={name:node.create_client(Trigger,'/bt_scene_control/'+name) for name in ['start_delivery','return_home','low_battery','restore_battery','cancel_task']}

def wait(predicate, seconds):
    until=time.monotonic()+seconds
    while not predicate():
        if time.monotonic()>until:
            raise TimeoutError('Timed out; latest logs: '+repr(logs[-18:]))
        rclpy.spin_once(node,timeout_sec=.05)

def call(name):
    wait(lambda:services[name].service_is_ready(),20)
    deadline=time.monotonic()+4
    while True:
        future=services[name].call_async(Trigger.Request())
        wait(future.done,5)
        if future.result().success: return
        assert time.monotonic()<deadline, name+': '+future.result().message
        observe(.2)

def observe(seconds):
    deadline=time.monotonic()+seconds
    wait(lambda:time.monotonic()>=deadline,seconds+1)

results=[]
try:
    wait(lambda:odom and labels,60)
    lifecycle=node.create_client(GetState,'/bt_navigator/get_state')
    wait(lifecycle.service_is_ready,60)
    deadline=time.monotonic()+60
    while True:
        active=lifecycle.call_async(GetState.Request())
        wait(active.done,5)
        if active.result().current_state.id==3: break
        assert time.monotonic()<deadline, 'Nav2 did not activate'
        observe(.5)
    observe(1.2)
    # Return to the known start before measuring an outbound run.
    first=len(logs)
    call('return_home')
    wait(lambda:'Tree status: SUCCESS' in logs[first:] or 'Tree status: FAILURE' in logs[first:],85)
    assert 'Tree status: SUCCESS' in logs[first:], logs[first:]
    observe(.5)
    first=len(logs)
    start=odom[-1]
    call('start_delivery')
    wait(lambda:'Tree status: SUCCESS' in logs[first:] or 'Tree status: FAILURE' in logs[first:],85)
    assert 'Tree status: SUCCESS' in logs[first:], logs[first:]
    wait(lambda:labels.get(23)=='Tree: SUCCESS',3)
    moved=math.dist(start,odom[-1])
    assert moved>2.5, f'Expected corridor traversal, moved={moved}'
    assert labels.get(20)=='CheckBattery: SUCCESS' and labels.get(21)=='CheckStation: SUCCESS' and labels.get(22)=='MoveRobot: SUCCESS',labels
    results.append({'scenario':'delivery','status':'PASS','displacement_m':round(moved,3)})
    print('PASS delivery: displacement %.3f m; tree and all nodes SUCCESS'%moved,flush=True)
    first=len(logs)
    start=odom[-1]
    call('return_home')
    wait(lambda:any('Move: goal accepted'==s for s in logs[first:]) and math.dist(start,odom[-1])>.5,30)
    call('low_battery')
    wait(lambda:'Tree status: FAILURE' in logs[first:] and 'Move: final result after halt = CANCELED' in logs[first:],10)
    wait(lambda:labels.get(20)=='CheckBattery: FAILURE' and labels.get(22)=='MoveRobot: HALTED' and labels.get(23)=='Tree: FAILURE',3)
    observe(.5)
    parked=odom[-1]
    observe(1.5)
    drift=math.dist(parked,odom[-1])
    assert drift<.06, f'Robot kept moving after cancellation: {drift}'
    results.append({'scenario':'low_battery_cancel','status':'PASS','after_cancel_drift_m':round(drift,4)})
    print('PASS low battery: Tree FAILURE, Move HALTED, remote CANCELED; drift %.4f m'%drift,flush=True)
    first=len(logs)
    call('return_home')
    wait(lambda:'Tree status: SUCCESS' in logs[first:] or 'Tree status: FAILURE' in logs[first:],85)
    assert 'Tree status: SUCCESS' in logs[first:],logs[first:]
    wait(lambda:labels.get(23)=='Tree: SUCCESS',3)
    results.append({'scenario':'restore_and_return','status':'PASS'})
    print('PASS restore and return: new runner succeeds after cancellation',flush=True)
    call('cancel_task')
    wait(lambda:'Shutdown: no pending navigation task' in logs[first:],6)
finally:
    Path('/tmp/bt-visual-scene').mkdir(parents=True, exist_ok=True)
    Path('/tmp/bt-visual-scene/integration-results.json').write_text(json.dumps({'results':results,'runner_logs':logs},ensure_ascii=False,indent=2))
    node.destroy_node()
    rclpy.shutdown()
