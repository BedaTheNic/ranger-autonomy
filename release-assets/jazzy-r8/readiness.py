"""Read-only navigation and gateway checks, run inside the controller container."""
import json
import os
import time
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import Trigger
from rcl_interfaces.srv import GetParameters
from rcl_interfaces.msg import ParameterType

rclpy.init()
node = rclpy.create_node('r8_check', enable_rosout=False)
def query(kind, name, request):
    client = node.create_client(kind, name)
    if not client.wait_for_service(timeout_sec=8):
        raise SystemExit('Unavailable service '+name)
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=8)
    if not future.done():
        raise SystemExit('Timeout '+name)
    return future.result()

def check():
    if not query(Trigger,'/lifecycle_manager_navigation/is_active',Trigger.Request()).success:
        raise SystemExit('Navigation is inactive. Keep the drive disarmed.')
    names=['FollowPath.plugin','FollowPath.guarded_acceleration',
           'FollowPath.footprint_escape_enabled','FollowPath.Holonomic.footprint_escape_enabled',
           'use_sim_time']
    params=query(GetParameters,'/controller_server/get_parameters',GetParameters.Request(names=names)).values
    expected=os.getenv('FOOTPRINT_ESCAPE_ENABLED','false').lower()=='true'
    if (len(params)!=len(names) or params[0].string_value!='ranger_nav_plugins::AdaptiveController'
            or abs(params[1].double_value-.3)>1e-8
            or any(p.type!=ParameterType.PARAMETER_BOOL for p in params[2:])
            or [p.bool_value for p in params[2:]] != [expected,expected,False]):
        raise SystemExit('Unexpected adaptive controller settings. Keep the gateway disarmed.')
    states=[]
    sub=node.create_subscription(String,'/autonomy/drive_status',
        lambda msg: states.append(json.loads(msg.data)),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    deadline=time.monotonic()+7
    while time.monotonic()<deadline and len(states)<3:
        rclpy.spin_once(node,timeout_sec=.15)
    print(json.dumps({'gateway':states[-1] if states else None,'escape':expected,
                      'steering_topic':os.getenv('STEERING_FEEDBACK_TOPIC','/ranger/steering_joint_states'),
                      'obstacle_topic':os.getenv('OBSTACLE_SCAN_TOPIC','/scan_obstacles'),
                      'localization_topic':os.getenv('LOCALIZATION_SCAN_TOPIC','/scan')}))
    if (len(states)<2 or states[-1].get('armed') is not False or states[-1].get('foreign_publishers')
            or states[-1].get('reason')!='READY_DISARMED'
            or len(node.get_publishers_info_by_topic('/cmd_vel'))!=1):
        raise SystemExit('Gateway not ready and disarmed, or competing command publishers. Do not arm.')
try:
    check()
finally:
    node.destroy_node()
    rclpy.shutdown()
