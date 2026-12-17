"""Passive diagnostic events, no ROS graph required."""
import unittest
from types import SimpleNamespace
from unittest.mock import Mock

from nav2_msgs.msg import BehaviorTreeLog, BehaviorTreeStatusChange
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
from ranger_logging.recorder import Recorder


class EventTests(unittest.TestCase):
    def setUp(self):
        self.recorder = SimpleNamespace(identities={}, record=Mock(), seen=Mock(), snapshot=Mock())

    def test_normal_conditions_do_not_copy_costmaps(self):
        for name in ['Inverter', 'PathGoalUnchanged', 'KeepCheckedPath', 'GoalUpdated']:
            msg = BehaviorTreeLog(event_log=[BehaviorTreeStatusChange(node_name=name, current_status='FAILURE')])
            Recorder.on_bt(self.recorder, msg)
        self.assertEqual(self.recorder.record.call_count, 4)
        self.recorder.snapshot.assert_not_called()
        msg.event_log[0].node_name = 'FollowPath'
        Recorder.on_bt(self.recorder, msg)
        self.recorder.snapshot.assert_called_once_with('behavior_tree_failure')

    def test_escape_transitions_include_new_path_identity(self):
        msg = Path()
        msg.header.frame_id = 'map'
        msg.header.stamp.sec = 1
        for active in (False, True, True):
            msg.poses = [PoseStamped()] if active else []
            Recorder.on_escape(self.recorder, msg)
        msg.header.stamp.sec = 2
        Recorder.on_escape(self.recorder, msg)
        msg.poses = []
        Recorder.on_escape(self.recorder, msg)
        self.assertEqual(self.recorder.seen.call_count, 5)
        self.assertEqual([c.args[2]['active'] for c in self.recorder.record.call_args_list],
                         [False, True, True, False])
