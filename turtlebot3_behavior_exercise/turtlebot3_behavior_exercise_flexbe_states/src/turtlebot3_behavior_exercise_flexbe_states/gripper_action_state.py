#!/usr/bin/env python

import rospy

from flexbe_core import EventState, Logger
from flexbe_core.proxy import ProxyPublisher

from turtlebot3_msgs.msg import GraspState


class GripperActionState(EventState):
    '''
    Sends an action to the grasp controller in order to close or open the gripper.

    -- open_gripper     boolean     Set to True to open gripper, otherwise False.
    -- wait_time        float       Time before exit state.

    <= done     Done sending gripper command.

    '''

    def __init__(self, open_gripper, wait_time=3.0):
        super(GripperActionState, self).__init__(outcomes=['done'])
        self._open_gripper = open_gripper
        self._time = rospy.Duration.from_sec(wait_time)
        self._start_time = rospy.Time()

        self._topic = 'joints/gripper_grasp_controller/command'
        self._pub = ProxyPublisher({self._topic: GraspState})

    def execute(self, userdata):
        if rospy.Time.now() - self._start_time > self._time:
            return 'done'

    def on_enter(self, userdata):
        self._start_time = rospy.Time.now()
        msg = GraspState()
        if self._open_gripper:
            msg.grasp_state = GraspState.OPEN
        else:
            msg.grasp_state = GraspState.CLOSE
        self._pub.publish(self._topic, msg)
