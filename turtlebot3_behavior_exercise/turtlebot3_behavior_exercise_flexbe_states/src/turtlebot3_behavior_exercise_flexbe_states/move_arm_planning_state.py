#!/usr/bin/env python
from flexbe_core import EventState, Logger
from flexbe_core.proxy import ProxyActionClient

from moveit_msgs.msg import MoveItErrorCodes
from turtlebot3_msgs.msg import MoveItPlanAction, MoveItPlanGoal


class MoveArmPlanningState(EventState):
    '''
    This state plans a trajectory for given sequence of end effector poses.

    ># request 	            turtlebot3_msgs/MoveItPlanRequest 	Planning request

    #> joint_trajectory     trajectory_msgs/JointTrajectory     Planned joint trajectory
    #> error_code           int                                 MoveIt error code; 1 when everything worked as expected. Detailed list of codes see here:
                                                                http://docs.ros.org/kinetic/api/moveit_msgs/html/msg/MoveItErrorCodes.html

    <= done                 Planning and execution done successfully.
    <= planning_failed      Invalid goal request.
    <= failed               Error during planning or execution.

    '''

    def __init__(self):
        super(MoveArmPlanningState, self).__init__(outcomes=['done', 'planning_failed', 'failed'],
                                                   input_keys=['request'],
                                                   output_keys=['joint_trajectory', 'error_code'])

        self._topic = 'arm/plan'
        self._client = ProxyActionClient({self._topic: MoveItPlanAction})

        self._error = False

    def execute(self, userdata):
        if self._error:
            return 'failed'

        # Check if the action has been finished
        if self._client.has_result(self._topic):
            result = self._client.get_result(self._topic)
            userdata.joint_trajectory = result.joint_trajectory
            userdata.error_code = result.error_code

            if result.success:
                return 'done'
            else:
                if result.error_code in [MoveItErrorCodes.PLANNING_FAILED,
                                         MoveItErrorCodes.INVALID_MOTION_PLAN,
                                         MoveItErrorCodes.GOAL_IN_COLLISION,
                                         MoveItErrorCodes.GOAL_CONSTRAINTS_VIOLATED,
                                         MoveItErrorCodes.NO_IK_SOLUTION]:
                    Logger.logwarn('MoveIt planning failed with error %i' % result.error_code)
                    return 'planning_failed'
                else:
                    Logger.logwarn('MoveIt failed with error %i' % result.error_code)
                    return 'failed'

    def on_enter(self, userdata):
        goal = MoveItPlanGoal()
        goal.request = userdata.request

        self._error = False  # make sure to reset the error state since a previous state execution might have failed
        try:
            self._client.send_goal(self._topic, goal)
        except Exception as e:
            Logger.logwarn('Failed to send the MoveItPlan command:\n%s' % str(e))
            self._error = True

    def on_exit(self, userdata):
        if not self._client.has_result(self._topic):
            self._client.cancel(self._topic)
            Logger.loginfo('Cancelled active action goal.')
