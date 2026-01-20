#!/usr/bin/env python
# -*- coding: utf-8 -*-
###########################################################
#               WARNING: Generated code!                  #
#              **************************                 #
# Manual changes may get lost if file is generated again. #
# Only code inside the [MANUAL] tags will be kept.        #
###########################################################

from flexbe_core import Behavior, Autonomy, OperatableStateMachine, ConcurrencyContainer, PriorityContainer, Logger
from turtlebot3_behavior_exercise_flexbe_states.send_vel_cmd_state import SendVelCmdState
# Additional imports can be added inside the following tags
# [MANUAL_IMPORT]

# [/MANUAL_IMPORT]


'''
Created on Fri Jan 19 2018
@author: Alexander Stumpf
'''
class example_turtlebot3SM(Behavior):
	'''
	Example for TurtleBot3 robot
	'''


	def __init__(self):
		super(example_turtlebot3SM, self).__init__()
		self.name = 'example_turtlebot3'

		# parameters of this behavior

		# references to used behaviors

		# Additional initialization code can be added inside the following tags
		# [MANUAL_INIT]
        
        # [/MANUAL_INIT]

		# Behavior comments:



	def create(self):
		# x:30 y:478, x:130 y:478
		_state_machine = OperatableStateMachine(outcomes=['finished', 'failed'])
		_state_machine.userdata.request = None
		_state_machine.userdata.goal_pose = None

		# Additional creation code can be added inside the following tags
		# [MANUAL_CREATE]
        
        # [/MANUAL_CREATE]


		with _state_machine:
			# x:74 y:210
			OperatableStateMachine.add('turn_around',
										SendVelCmdState(lin_x=0.0, ang_z=0.1, time=3.0, stop_on_exit=True),
										transitions={'done': 'finished'},
										autonomy={'done': Autonomy.Off})


		return _state_machine


	# Private functions can be added inside the following tags
	# [MANUAL_FUNC]
    
    # [/MANUAL_FUNC]
