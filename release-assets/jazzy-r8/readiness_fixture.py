"""Validate read-only commissioning checks without any physical transport."""
import os, socket, time, subprocess, json, rclpy
from std_msgs.msg import String
from std_srvs.srv import Trigger
from geometry_msgs.msg import Twist
from rclpy.qos import QoSProfile,DurabilityPolicy
assert {i for _,i in socket.if_nameindex()}=={'lo'}
rclpy.init()
n=rclpy.create_node('controller_server')
n.declare_parameter('FollowPath.plugin','ranger_nav_plugins::AdaptiveController')
n.declare_parameter('FollowPath.guarded_acceleration',0.3)
n.declare_parameter('FollowPath.footprint_escape_enabled',False)
n.declare_parameter('FollowPath.Holonomic.footprint_escape_enabled',False)
p=n.create_publisher(String,'/autonomy/drive_status',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
vel=n.create_publisher(Twist,'/cmd_vel',10)
def ready(req,res):
    res.success=True
    return res
svc=n.create_service(Trigger,'/lifecycle_manager_navigation/is_active',ready)
state=dict(armed=False,reason='READY_DISARMED',foreign_publishers=[])
timer=n.create_timer(.2,lambda:p.publish(String(data=json.dumps(state))))
def check(ok):
    proc=subprocess.Popen(['python3','/kit/readiness.py'])
    deadline=time.monotonic()+18
    while proc.poll() is None:
        assert time.monotonic()<deadline
        rclpy.spin_once(n,timeout_sec=.05)
    assert (proc.returncode==0)==ok
check(True)
state['armed']=True
check(False)
state['armed']=False
foreign=n.create_publisher(Twist,'/cmd_vel',10)
check(False)
print('PASS clean disarmed, armed rejected and second command publisher rejected')
n.destroy_node()
rclpy.shutdown()
