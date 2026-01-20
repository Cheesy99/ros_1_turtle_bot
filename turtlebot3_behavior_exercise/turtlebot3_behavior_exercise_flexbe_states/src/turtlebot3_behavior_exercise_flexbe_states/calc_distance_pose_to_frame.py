#!/usr/bin/env python
import rospy
import tf

import math
from copy import deepcopy

from flexbe_core import EventState, Logger


class CalcDistancePoseToFrameState(EventState):
    '''
    Calculates distance between a pose a given frame.

    -- frame            string                      Name of coordinate system to compute the distance from.

    ># pose             geometry_msgs/PoseStamped   Pose to calculate to distance to the given fraem.

    #> distance         float                       Distance from frame to pose.
    #> angle            float                       Angle from frame to pose.

    <= done             Calculation done.

    '''

    def __init__(self, frame='base_link'):
        super(CalcDistancePoseToFrameState, self).__init__(outcomes=['done'],
                                                           input_keys=['pose'],
                                                           output_keys=['distance', 'angle'])
        self._frame = frame

        self._listener = tf.TransformListener()

    def execute(self, userdata):
        return 'done'

    def on_enter(self, userdata):
        pose = deepcopy(userdata.pose)
        pose.header.stamp = rospy.Time()

        # transform data if necessary
        if pose.header.frame_id != self._frame:
            try:
                pose = self._listener.transformPose(self._frame, pose)
            except Exception as e:
                Logger.logerr('Failed to transform ball pose from frame %s into %s:\n%s' % (pose.header.frame_id, self._frame, str(e)))
                return 'failed'

        # get polar coordinates
        userdata.distance = math.sqrt(pose.pose.position.x*pose.pose.position.x + pose.pose.position.y*pose.pose.position.y)
        userdata.angle = math.atan2(pose.pose.position.y, pose.pose.position.x)
