#!/usr/bin/env python

import rospy
import rostopic

from flexbe_core import EventState, Logger
from flexbe_core.proxy import ProxySubscriberCached

from turtlebot3_msgs.msg import GraspState

class CheckGripperState(EventState):
    '''
    Checks if the gripper contains an object.

    <= object_grasped     The gripper contains an object
    <= no_object          The gripper does not contain an object
    <= failed             The gripper state is unknown

    '''

    def __init__(self):
        super(CheckGripperState, self).__init__(outcomes=['object_grasped','no_object','failed'])

        self._topic = 'joints/gripper_grasp_controller/state'
        self._sub = ProxySubscriberCached({self._topic: GraspState})

    def execute(self, userdata):
        if self._sub.has_msg(self._topic):
            msg = self._sub.get_last_msg(self._topic)
            self._sub.remove_last_msg(self._topic)
            if msg.object_grasped:
              return 'object_grasped'
            else:
              return 'no_object'
        else:
          return 'failed'

    def on_enter(self, userdata):
        pass
