#!/usr/bin/env python
# -*- coding: utf-8 -*-
###########################################################
#               WARNING: Generated code!                  #
#              **************************                 #
# Manual changes may get lost if file is generated again. #
# Only code inside the [MANUAL] tags will be kept.        #
###########################################################

from flexbe_core import Behavior, Autonomy, OperatableStateMachine, ConcurrencyContainer, PriorityContainer, Logger
from turtlebot3_behavior_exercise_flexbe_states.create_moveit_plan_request_state import CreateMoveItPlanRequestState
from turtlebot3_behavior_exercise_flexbe_states.move_arm_execute_state import MoveArmExecuteState
from turtlebot3_behavior_exercise_flexbe_states.move_arm_planning_state import MoveArmPlanningState
# Additional imports can be added inside the following tags
# [MANUAL_IMPORT]

# [/MANUAL_IMPORT]


'''
Created on Sun Jan 21 2018
@author: Alexander Stumpf
'''
class move_armSM(Behavior):
	'''
	Plans and executes arm trajectory based on given endeffector pose.
	'''


	def __init__(self):
		super(move_armSM, self).__init__()
		self.name = 'move_arm'

		# parameters of this behavior

		# references to used behaviors

		# Additional initialization code can be added inside the following tags
		# [MANUAL_INIT]
		
		# [/MANUAL_INIT]

		# Behavior comments:



	def create(self):
		# x:1034 y:114, x:598 y:255, x:752 y:262, x:315 y:250, x:892 y:268
		_state_machine = OperatableStateMachine(outcomes=['finished', 'failed', 'preempted', 'planning_failed', 'execution_failed'], input_keys=['pose'], output_keys=['error_code'])
		_state_machine.userdata.pose = None
		_state_machine.userdata.error_code = None

		# Additional creation code can be added inside the following tags
		# [MANUAL_CREATE]
		
		# [/MANUAL_CREATE]


		with _state_machine:
			# x:92 y:99
			OperatableStateMachine.add('create_request',
										CreateMoveItPlanRequestState(),
										transitions={'done': 'plan'},
										autonomy={'done': Autonomy.Off},
										remapping={'pose': 'pose', 'request': 'request'})

			# x:693 y:102
			OperatableStateMachine.add('execute',
										MoveArmExecuteState(),
										transitions={'done': 'finished', 'preempted': 'preempted', 'execution_failed': 'execution_failed', 'failed': 'failed'},
										autonomy={'done': Autonomy.Off, 'preempted': Autonomy.Off, 'execution_failed': Autonomy.Off, 'failed': Autonomy.Off},
										remapping={'error_code': 'error_code'})

			# x:368 y:100
			OperatableStateMachine.add('plan',
										MoveArmPlanningState(),
										transitions={'done': 'execute', 'planning_failed': 'planning_failed', 'failed': 'failed'},
										autonomy={'done': Autonomy.Off, 'planning_failed': Autonomy.Off, 'failed': Autonomy.Off},
										remapping={'request': 'request', 'joint_trajectory': 'joint_trajectory', 'error_code': 'error_code'})


		return _state_machine


	# Private functions can be added inside the following tags
	# [MANUAL_FUNC]
	
	# [/MANUAL_FUNC]
