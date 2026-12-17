"""Run in the offline image. Publish only test data in a networkless namespace."""
import os, socket, time, signal, subprocess, json, yaml
from pathlib import Path
assert {i for _,i in socket.if_nameindex()}=={'lo'}
assert os.environ['ROS_DOMAIN_ID']=='211'
import rclpy, rosbag2_py
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, Imu, LaserScan, JointState
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path as Plan
from tf2_msgs.msg import TFMessage
from ranger_msgs.msg import MotionState, SystemState
from std_msgs.msg import String
from nav2_msgs.msg import Costmap
rclpy.init()
node=rclpy.create_node('r8_offline_data')
latched=QoSProfile(depth=10,durability=DurabilityPolicy.TRANSIENT_LOCAL)
types={'/odom':Odometry,'/tf':TFMessage,'/tf_static':TFMessage,'/livox/lidar':PointCloud2,
       '/livox/imu':Imu,'/scan_obstacles':LaserScan,'/scan':LaserScan,'/motion_state':MotionState,
       '/system_state':SystemState,'/ranger/steering_joint_states':JointState,'/cmd_vel':Twist,
       '/cmd_vel_candidate':Twist,'/cmd_vel_nav':Twist,'/navigation_mode_decision':String,
       '/autonomy/drive_status':String,'/plan':Plan,'/footprint_escape_status':Plan,
       '/local_costmap/costmap_raw':Costmap,'/global_costmap/costmap_raw':Costmap}
pubs={t:node.create_publisher(ty,t,latched if t=='/tf_static' or t.endswith('costmap_raw') else
            qos_profile_sensor_data if t.startswith('/scan') else 10) for t,ty in types.items()}
pubs['/tf_static'].publish(TFMessage())
p=subprocess.Popen(['python3','/recorder/bag_record.py'])
try:
 deadline=time.monotonic()+20
 while not all(pub.get_subscription_count() for pub in pubs.values()):
    rclpy.spin_once(node,timeout_sec=.1)
    assert p.poll() is None
    assert time.monotonic()<deadline, [t for t,pub in pubs.items() if not pub.get_subscription_count()]
 time.sleep(.6)
 for i in range(60):
    for topic,pub in pubs.items():
        if topic!='/tf_static':pub.publish(types[topic]())
    time.sleep(.04)
 time.sleep(1)
finally:
 if p.poll() is None:p.send_signal(signal.SIGINT)
 code=p.wait(timeout=85)
 node.destroy_node()
 rclpy.shutdown()
assert code==0
session=max(Path('/bags').glob('ranger-*/.recording-complete'),key=lambda f:f.stat().st_mtime).parent
meta=yaml.safe_load((session/'metadata.yaml').read_text())['rosbag2_bagfile_information']
counts={t['topic_metadata']['name']:t['message_count'] for t in meta['topics_with_message_count']}
reader=rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=str(session),storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
actual={t:0 for t in counts}
while reader.has_next():
    t,msg,stamp=reader.read_next()
    actual[t]+=1
print(json.dumps(actual,sort_keys=True))
assert counts==actual and all(actual[t]==(1 if t=='/tf_static' else 60) for t in types)
assert sum(actual.values())==meta['message_count']
print('PASS',session.name,'messages',sum(actual.values()),'topics',len(types))
