#!/usr/bin/env python

import rospy
import random

from tf.transformations import quaternion_from_euler

from flexbe_core import EventState, Logger

from geometry_msgs.msg import PoseStamped


class GetRandomPoseStampedState(EventState):
    '''
    Generates a random geometry_msgs/PoseStamped message based on user input.

    -- frame_id     string      Frame ID of reference coordinate system.
    -- min_x        float       Minimal value for x coordinate
    -- min_y        float       Minimal value for y coordinate
    -- min_z        float       Minimal value for z coordinate
    -- max_x        float       Maximal value for x coordinate
    -- max_y        float       Maximal value for y coordinate
    -- max_z        float       Maximal value for z coordinate
    -- min_roll     float       Minimal value for roll angle
    -- min_pitch    float       Minimal value for pitch angle
    -- min_yaw      float       Minimal value for yaw angle
    -- max_roll     float       Maximal value for roll angle
    -- max_pitch    float       Maximal value for pitch angle
    -- max_yaw      float       Maximal value for yaw angle

    #> pose         geometry_msgs/PoseStamped     Generated PoseStamped msg.

    <= done         Done creating PoseStamped msg.

    '''

    def __init__(self, frame_id='world',
                 min_x=0.0, min_y=0.0, min_z=0.0, max_x=0.0, max_y=0.0, max_z=0.0,
                 min_roll=0.0, min_pitch=0.0, min_yaw=0.0, max_roll=0.0, max_pitch=0.0, max_yaw=0.0):
        super(GetRandomPoseStampedState, self).__init__(outcomes=['done'],
                                                        output_keys=['pose'])
        self._min_x = min_x
        self._min_y = min_y
        self._min_z = min_z
        self._max_x = max_x
        self._max_y = max_y
        self._max_z = max_z

        self._min_roll = min_roll
        self._min_pitch = min_pitch
        self._min_yaw = min_yaw
        self._max_roll = max_roll
        self._max_pitch = max_pitch
        self._max_yaw = max_yaw

        self._pose = PoseStamped()

        self._pose.header.stamp = rospy.Time()
        self._pose.header.frame_id = frame_id

    def execute(self, userdata):
        self._pose.pose.position.x = random.uniform(self._min_x, self._max_x)
        self._pose.pose.position.y = random.uniform(self._min_y, self._max_y)
        self._pose.pose.position.z = random.uniform(self._min_z, self._max_z)
        q = quaternion_from_euler(random.uniform(self._min_roll, self._max_roll),
                                  random.uniform(self._min_pitch, self._max_pitch),
                                  random.uniform(self._min_yaw, self._max_yaw))
        self._pose.pose.orientation.x = q[0]
        self._pose.pose.orientation.y = q[1]
        self._pose.pose.orientation.z = q[2]
        self._pose.pose.orientation.w = q[3]

        userdata.pose = self._pose
        return 'done'
