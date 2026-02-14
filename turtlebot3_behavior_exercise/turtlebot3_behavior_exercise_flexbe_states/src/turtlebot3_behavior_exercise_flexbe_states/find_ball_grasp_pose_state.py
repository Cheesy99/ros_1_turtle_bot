#!/usr/bin/env python
import rospy
import tf

import math
from copy import deepcopy

from tf.transformations import quaternion_from_euler

from flexbe_core import EventState, Logger
from flexbe_core.proxy import ProxyPublisher

from geometry_msgs.msg import PoseStamped


class FindBallGraspPoseState(EventState):
    '''
    Determines a suitable pose for the end effector in order to grasp the ball at given pose.

    -- base_frame       string                      Frame of arm base.
    -- gripper_roll     float                       Gripper roll orientation to use
    -- x_offset         float                       x-Offset (e.g. for pre grasp pose)
    -- y_offset         float                       y-Offset (e.g. for pre grasp pose)
    -- z_offset         float                       z-Offset (e.g. for pre grasp pose)

    ># ball_pose        geometry_msgs/PoseStamped   Pose of ball.

    #> eef_pose         geometry_msgs/PoseStamped   Target pose for robot base.

    <= done             Pose found.
    <= failed           No pose found.

    '''

    def __init__(self, base_frame='arm_link_1', gripper_roll=0.7854, x_offset=0.0, y_offset=0.0, z_offset=0.0):
        super(FindBallGraspPoseState, self).__init__(outcomes=['done', 'failed'],
                                                     input_keys=['ball_pose'],
                                                     output_keys=['eef_pose'])
        self._base_frame = base_frame
        self._gripper_roll = gripper_roll
        self._x_offset = x_offset
        self._y_offset = y_offset
        self._z_offset = z_offset

        self._listener = tf.TransformListener()

        self._topic = 'sm/grasp_pose'
        self._pub = ProxyPublisher({self._topic: PoseStamped})

    def execute(self, userdata):
        return 'done'

    def on_enter(self, userdata):
        ball_pose = deepcopy(userdata.ball_pose)
        ball_pose.header.stamp = rospy.Time()

        target_frame_id = ball_pose.header.frame_id

        # transform data if necessary
        if target_frame_id != self._base_frame:
            try:
                ball_pose = self._listener.transformPose(self._base_frame, ball_pose)
            except Exception as e:
                Logger.logerr('Failed to transform ball pose from frame %s into %s:\n%s' % (target_frame_id, self._base_frame, str(e)))
                return 'failed'

        # get polar coordinates
        angle = math.atan2(ball_pose.pose.position.y, ball_pose.pose.position.x)

        # compute target pose
        eef_pose = ball_pose

        eef_pose.pose.position.x = eef_pose.pose.position.x + self._x_offset
        eef_pose.pose.position.y = eef_pose.pose.position.y + self._y_offset
        eef_pose.pose.position.z = eef_pose.pose.position.z + self._z_offset

        q = quaternion_from_euler(0.5*math.pi, self._gripper_roll, angle)
        eef_pose.pose.orientation.x = q[0]
        eef_pose.pose.orientation.y = q[1]
        eef_pose.pose.orientation.z = q[2]
        eef_pose.pose.orientation.w = q[3]

        userdata.eef_pose = eef_pose

        # publish pose for debug visualization
        self._pub.publish(self._topic, eef_pose)
