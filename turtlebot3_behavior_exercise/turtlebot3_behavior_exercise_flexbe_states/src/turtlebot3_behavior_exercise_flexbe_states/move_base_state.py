#!/usr/bin/env python
from flexbe_core import EventState, Logger
from flexbe_core.proxy import ProxyActionClient

from actionlib_msgs.msg import GoalStatus
from turtlebot3_exercise_msgs.msg import MoveBaseAction, MoveBaseGoal


class MoveBaseState(EventState):
    '''
    This state lets move the robot pose to the desired goal position.

	># goal_pose    PoseStamped     Desired goal pose to reach with robot base.

    <= done                         Robot base has reached goal pose successfully.
    <= failed                       Error occurred during execution.

    '''

    def __init__(self):
        super(MoveBaseState, self).__init__(outcomes=['done', 'preempted', 'failed'],
                                            input_keys=['goal_pose'])
        self._topic = 'move_base'
        self._client = ProxyActionClient({self._topic: MoveBaseAction})

        self._error = False

    def execute(self, userdata):
        if self._error:
            return 'failed'

        # Check if the action has been finished
        if self._client.has_result(self._topic):
            state = self._client.get_state(self._topic)

            if state == GoalStatus.SUCCEEDED:
                return 'done'
            elif state == GoalStatus.PREEMPTED:
                Logger.logwarn('MoveBase was preempted')
                return 'preempted'
            else:
                Logger.logwarn('MoveBase failed')
                return 'failed'

    def on_enter(self, userdata):
        goal = MoveBaseGoal()
        goal.goal_pose = userdata.goal_pose

        self._error = False  # make sure to reset the error state since a previous state execution might have failed
        try:
            self._client.send_goal(self._topic, goal)
        except Exception as e:
            Logger.logwarn('Failed to send the MoveBase command:\n%s' % str(e))
            self._error = True

    def on_exit(self, userdata):
        if not self._client.has_result(self._topic):
            self._client.cancel(self._topic)
            Logger.loginfo('Cancelled active action goal.')
