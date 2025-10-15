#!/bin/bash

function check_node
{
  node=$1
  name=$2

  if [[ $(rosnode list | grep $node) ]]; then
    echo_info ">>> $name node found!"
  else
    echo_error ">>> $name node not found!"
  fi
  echo
}

shopt -s expand_aliases
source $ROSWSS_ROOT/setup.bash ""
source $ROSWSS_BASE_SCRIPTS/helper/helper.sh

read -p "Enter turtle number (leave empty for localhost): " number

if [[ $number ]]; then
  echo_info "Checking turtle${number}..."
  turtle master turtle${number}
fi

# check roscore
if [[ $(rosnode list) ]]; then
  echo_info ">>> Roscore found"
else
  echo_error ">>> No Roscore found"
fi
echo

# check opencr
check_node "opencr" "OpenCR"

# check laser
check_node "hlds_node" "Laser"

# check realsense
check_node "camera_nodelet_manager" "RealSense"

# check slam
check_node "slam_gmapping" "SLAM"

# check moveit
check_node "turtlebot3_moveit_planning" "MoveIt"

# check ik solver
check_node "turtlebot3_ik_solver" "IK Solver"

# check diff drive
check_node "turtlebot3_diff_drive" "Diff Drive"

# check ball tracker
check_node "turtlebot3_ball_tracking" "Ball Tracking"

# check behavior
check_node "behavior" "Behavior"
