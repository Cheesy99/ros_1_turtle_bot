#!/usr/bin/env python
from flexbe_core import EventState, Logger
from flexbe_core.proxy import ProxyActionClient

# example import of required action
from geometry_msgs.msg import PoseStamped
from turtlebot3_exercise_msgs.msg import GetBallStatesAction, GetBallStatesGoal


class GetBestBallPoseState(EventState):
    '''
    This state determines the best reachable ball.

    -- frame_id         string                      Name of coordinate system in which the returned data should be represented.
    -- lower_x          double                      lower border of valid x coordinates
    -- lower_y          double                      lower border of valid y coordinates
    -- lower_z          double                      lower border of valid z coordinates
    -- upper_x          double                      upper border of valid x coordinates
    -- upper_y          double                      upper border of valid y coordinates
    -- upper_z          double                      upper border of valid z coordinates

    #> ball_position    geometry_msgs/PoseStamped   Pose of best reachable ball.

    <= ball_found       Balls have been found.
    <= no_ball_found    No balls have been found.

    '''

    def __init__(self, frame_id='world', lower_x=-1.0, lower_y=-1.0, lower_z=-0.1, upper_x=0.5, upper_y=1.0, upper_z=0.1):
        super(GetBestBallPoseState, self).__init__(outcomes=['ball_found', 'no_ball_found'],
                                                   output_keys=['ball_pose'])
        self._frame_id = frame_id
        self._lower_x = lower_x
        self._lower_y = lower_y
        self._lower_z = lower_z
        self._upper_x = upper_x
        self._upper_y = upper_y
        self._upper_z = upper_z

        self._topic = 'ball_tracking/get_ball_states'
        self._client = ProxyActionClient({self._topic: GetBallStatesAction})

        self._error = False

    def execute(self, userdata):
        if self._error:
            return 'no_ball_found'

        # Check if the action has been finished
        if self._client.has_result(self._topic):
            result = self._client.get_result(self._topic)

            for ball_state in result.ball_states:
                if self._is_in_bounding_box(ball_state.position):
                    pose = PoseStamped()
                    pose.header = ball_state.header
                    pose.pose.position = ball_state.position
                    pose.pose.orientation.w = 1.0
                    userdata.ball_pose = pose
                    Logger.loginfo('Chosen ball %u as best candidate.' % ball_state.uid)
                    return 'ball_found'

            return 'no_ball_found'

    def on_enter(self, userdata):
        goal = GetBallStatesGoal()
        goal.number_nearest_balls = 1
        goal.target_frame = self._frame_id

        self._error = False  # make sure to reset the error state since a previous state execution might have failed
        try:
            self._client.send_goal(self._topic, goal)
        except Exception as e:
            Logger.logwarn('Failed to send the GetBallStates request:\n%s' % str(e))
            self._error = True

    def on_exit(self, userdata):
        if not self._client.has_result(self._topic):
            self._client.cancel(self._topic)
            Logger.loginfo('Cancelled active action goal.')

    def _is_in_bounding_box(self, position):
        if position.x < self._lower_x or position.x > self._upper_x:
            return False
        if position.y < self._lower_y or position.y > self._upper_y:
            return False
        if position.z < self._lower_z or position.z > self._upper_z:
            return False
        return True;
