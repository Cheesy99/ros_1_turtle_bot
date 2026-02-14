#!/usr/bin/env python
import rospy

from flexbe_core import EventState, Logger
from flexbe_core.proxy import ProxyPublisher

from geometry_msgs.msg import Twist


class SendVelCmdState(EventState):
    '''
    This state sends geometry_msgs/Twist to the diff drive node of the robot.

    -- lin_x            float       linear velocity.
    -- ang_z            float       Name of coordinate system in which the returned data should be represented.
    -- time             float       Time in [s] how long this command should last. Set to 0 for infinity. The state will not block on infinity command.
    -- stop_on_exit     bool        if true, the robot will be stopped as soon as the state terminates.

    <= Done         Command was sent.

    '''

    def __init__(self, lin_x, ang_z, time=0.0, stop_on_exit=True):
        super(SendVelCmdState, self).__init__(outcomes=['done'])
        self._cmd = Twist()
        self._cmd.linear.x = lin_x
        self._cmd.angular.z = ang_z
        self._time = rospy.Duration.from_sec(time)
        self._stop_on_exit = stop_on_exit
        self._start_time = rospy.Time()

        self._topic = 'cmd_vel'
        self._pub = ProxyPublisher({self._topic: Twist})

        self._error = False

    def execute(self, userdata):
        if rospy.Time.now() - self._start_time > self._time:
            return 'done'

    def on_enter(self, userdata):
        self._start_time = rospy.Time.now()
        self._pub.publish(self._topic, self._cmd)

    def on_exit(self, userdata):
        if self._stop_on_exit and self._time.to_sec() > 0.0:
            self._pub.publish(self._topic, Twist())
