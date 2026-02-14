#!/usr/bin/env python

import rospy

from tf.transformations import quaternion_from_euler

from flexbe_core import EventState, Logger

from geometry_msgs.msg import PoseStamped


class CreatePoseStampedState(EventState):
    '''
    Generates a geometry_msgs/PoseStamped message based on user input.

    -- frame_id     string      Frame ID of reference coordinate system.
    -- x            float       x coordinate
    -- y            float       y coordinate
    -- z            float       z coordinate
    -- roll         float       roll
    -- pitch        float       pitch
    -- yaw          float       yaw

    #> pose         geometry_msgs/PoseStamped     Generated PoseStamped msg.

    <= done         Done creating PoseStamped msg.

    '''

    def __init__(self, frame_id='world', x=0.0, y=0.0, z=0.0, roll=0.0, pitch=0.0, yaw=0.0):
        super(CreatePoseStampedState, self).__init__(outcomes=['done'],
                                                     output_keys=['pose'])
        self._pose = PoseStamped()

        self._pose.header.stamp = rospy.Time()
        self._pose.header.frame_id = frame_id

        self._pose.pose.position.x = x
        self._pose.pose.position.y = y
        self._pose.pose.position.z = z
        q = quaternion_from_euler(roll, pitch, yaw)
        self._pose.pose.orientation.x = q[0]
        self._pose.pose.orientation.y = q[1]
        self._pose.pose.orientation.z = q[2]
        self._pose.pose.orientation.w = q[3]

    def execute(self, userdata):
        userdata.pose = self._pose
        return 'done'
