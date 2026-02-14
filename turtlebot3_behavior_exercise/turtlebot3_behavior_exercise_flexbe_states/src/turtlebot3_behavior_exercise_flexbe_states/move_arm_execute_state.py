#!/usr/bin/env python
from flexbe_core import EventState, Logger
from flexbe_core.proxy import ProxyActionClient

from moveit_msgs.msg import MoveItErrorCodes
from turtlebot3_msgs.msg import MoveItExecuteAction, MoveItExecuteGoal


class MoveArmExecuteState(EventState):
    '''
    This state lets execute previously planned arm motion.

    #> error_code   int     MoveIt error code; 1 when everything worked as expected. Detailed list of codes see here:
                            http://docs.ros.org/kinetic/api/moveit_msgs/html/msg/MoveItErrorCodes.html

    <= done                 Planning and execution done successfully.
    <= preempted            Motion has been preempted.
    <= execution_failed     Error has occurred during execution.
    <= failed               Error during planning or execution.

    '''

    def __init__(self):
        super(MoveArmExecuteState, self).__init__(outcomes=['done', 'preempted', 'execution_failed', 'failed'],
                                                  output_keys=['error_code'])

        self._topic = 'arm/execute'
        self._client = ProxyActionClient({self._topic: MoveItExecuteAction})

        self._error = False

    def execute(self, userdata):
        if self._error:
            return 'failed'

        # Check if the action has been finished
        if self._client.has_result(self._topic):
            result = self._client.get_result(self._topic)
            userdata.error_code = result.error_code

            if result.success:
                return 'done'
            else:
                if result.error_code == MoveItErrorCodes.PREEMPTED:
                    Logger.logwarn('MoveIt execution has been preempted.')
                    return 'preempted'
                if result.error_code in [MoveItErrorCodes.CONTROL_FAILED]:
                    Logger.logwarn('MoveIt execution failed with error %i' % result.error_code)
                    return 'execution_failed'
                else:
                    Logger.logwarn('MoveIt failed with error %i' % result.error_code)
                    return 'failed'

    def on_enter(self, userdata):
        self._error = False  # make sure to reset the error state since a previous state execution might have failed
        try:
            self._client.send_goal(self._topic, MoveItExecuteGoal())
        except Exception as e:
            Logger.logwarn('Failed to send the MoveItToDefaultPose command:\n%s' % str(e))
            self._error = True

    def on_exit(self, userdata):
        if not self._client.has_result(self._topic):
            self._client.cancel(self._topic)
            Logger.loginfo('Cancelled active action goal.')
