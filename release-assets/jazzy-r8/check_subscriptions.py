"""Check the actual ROS recorder output before a manual test."""
import json, re, sys
from pathlib import Path
console=Path(sys.argv[1]).read_text()
state=json.loads(Path(sys.argv[2]).read_text().splitlines()[-1])
expected={'/livox/lidar','/livox/imu','/odom','/tf','/tf_static','/autonomy/drive_status',
          '/cmd_vel','/cmd_vel_nav','/cmd_vel_candidate','/local_costmap/costmap_raw',
          '/global_costmap/costmap_raw',state['obstacle_topic'],state['steering_topic']}
found=set(re.findall(r"Subscribed to topic '([^']+)'",console))
missing=expected-found
if missing:
    print('Waiting for',', '.join(sorted(missing)))
    raise SystemExit(1)
print('Subscribed to',len(found),'topics. Check counts after finalization.')
for topic in [state['localization_topic'],'/motion_state']:
    if topic not in found:
        print('No recorder subscription yet for',topic)
