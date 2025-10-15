#!/bin/bash

shopt -s expand_aliases
source $ROSWSS_ROOT/setup.bash ""

turtle usb_stick make turtlebot3_ik_solver_exercise turtlebot3_diff_drive_exercise turtlebot3_ball_tracking_exercise turtlebot3_behavior_exercise
