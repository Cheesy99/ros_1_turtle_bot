#!/usr/bin/env python

import rospy

from flexbe_core import EventState, Logger

from geometry_msgs.msg import Pose
from turtlebot3_msgs.msg import MoveItPlanRequest


class CreateMoveItPlanRequestState(EventState):
    '''
    Generates a turtlebot3_msgs/MoveItPlanRequest message based on given pose input.

    ># pose         geometry_msgs/PoseStamped 	          Target endeffector pose.

    #> request      turtlebot3_msgs/MoveItPlanRequest     Generated MoveItPlanRequest msg.

    <= done         Done creating MoveItPlanRequest msg.

    '''

    def __init__(self):
        super(CreateMoveItPlanRequestState, self).__init__(outcomes=['done'],
                                                           input_keys=['pose'],
                                                           output_keys=['request'])
        self._request = MoveItPlanRequest()

    def execute(self, userdata):
        self._request = MoveItPlanRequest()
        self._request.goal_poses.header = userdata.pose.header
        self._request.goal_poses.poses.append(userdata.pose.pose)
        self._request.planning_modes.append(0)

        userdata.request = self._request
        return 'done'
