#!/usr/bin/env python

import rospy
import tf

from flexbe_core import EventState, Logger

from geometry_msgs.msg import PoseStamped, Pose, Point, Quaternion


class GetRobotPoseState(EventState):
    '''
    Looks up the current pose of the robot. Returns the pose as a PoseStamped message.

    -- frame_id     string      Frame ID of reference coordinate system.

    <= done         Done looking up robot pose.
    <= failed       Error has occurred during the lookup.

    '''

    def __init__(self, frame_id='world'):
        super(GetRobotPoseState, self).__init__(outcomes=['done', 'failed'], output_keys=['robot_pose'])
        self._frame_id = frame_id
        self._listener = tf.TransformListener()

    def execute(self, userdata):
        try:
            position, orientation = self._listener.lookupTransform(self._frame_id, '/base_link', rospy.Time(0))
            pose_stamped = PoseStamped()
            pose_stamped.header.frame_id = self._frame_id
            pose_stamped.header.stamp = rospy.Time()
            pose_stamped.pose = Pose(Point(*position), Quaternion(*orientation))
            userdata.robot_pose = pose_stamped
            return 'done'
        except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException) as e:
            Logger.logwarn('Tf lookup failed: ' + str(e))
            return 'failed'
