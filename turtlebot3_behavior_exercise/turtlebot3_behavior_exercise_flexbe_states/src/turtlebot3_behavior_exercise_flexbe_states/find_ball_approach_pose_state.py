#!/usr/bin/env python
import rospy
import tf

import math
from copy import deepcopy

from flexbe_core import EventState, Logger
from flexbe_core.proxy import ProxyPublisher

from tf.transformations import quaternion_from_euler

from geometry_msgs.msg import PoseStamped


class FindBallApproachPoseState(EventState):
    '''
    Determines a suitable pose for the robot base in order to grasp the ball at given pose.

    -- base_frame       string                      Frame of robot base.
    -- dist             float                       Target distance from frame link to given pose.
    -- angle            float                       Target angle from frame link to given pose.

    ># ball_pose        geometry_msgs/PoseStamped   Pose of ball.

    #> target_pose      geometry_msgs/PoseStamped   Target pose for robot base.

    <= done             Pose found.
    <= failed           No pose found.

    '''

    def __init__(self, base_frame='arm_link_1', dist=0.35, angle=0.0):
        super(FindBallApproachPoseState, self).__init__(outcomes=['done', 'failed'],
                                                        input_keys=['ball_pose'],
                                                        output_keys=['target_pose'])
        self._base_frame = base_frame
        self._dist = dist
        self._angle = angle

        self._listener = tf.TransformListener()

        self._topic = 'sm/approach_pose'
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
        dist = math.sqrt(ball_pose.pose.position.x*ball_pose.pose.position.x + ball_pose.pose.position.y*ball_pose.pose.position.y)
        angle = math.atan2(ball_pose.pose.position.y, ball_pose.pose.position.x)

        dist = dist-self._dist

        # compute target pose
        target_pose = ball_pose
        target_pose.pose.position.x = math.cos(angle) * dist
        target_pose.pose.position.y = math.sin(angle) * dist
        q = quaternion_from_euler(0, 0, angle+self._angle)
        target_pose.pose.orientation.x = q[0]
        target_pose.pose.orientation.y = q[1]
        target_pose.pose.orientation.z = q[2]
        target_pose.pose.orientation.w = q[3]

        # transform data if necessary
        if target_frame_id != self._base_frame:
            try:
                target_pose = self._listener.transformPose(target_frame_id, target_pose)
            except Exception as e:
                Logger.logerr('Failed to transform target pose from frame %s into %s:\n%s' % (self._base_frame, target_frame_id, str(e)))
                return 'failed'

        userdata.target_pose = target_pose

        # publish pose for debug visualization
        self._pub.publish(self._topic, target_pose)
