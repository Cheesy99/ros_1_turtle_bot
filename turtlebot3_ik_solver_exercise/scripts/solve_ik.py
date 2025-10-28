#!/usr/bin/env python
import rospy

import numpy as np
import math
from std_msgs.msg import *
from geometry_msgs.msg import *
from rospy.core import loginfo

from turtlebot3_exercise_msgs.msg import FKRequest, IKRequest, FKResult, IKResult
from turtlebot3_ik_solver_exercise.turtle_arm import turtle_arm_dh

from turtlebot3_ik_solver_exercise.forward_kinematics import forward_kinematics_dh
from turtlebot3_ik_solver_exercise.inverse_kinematics import inverse_kinematics_tb
from turtlebot3_ik_solver_exercise.ik_helper import *

# Define publisher
fk_result_pub = rospy.Publisher('/turtlebot3/fk_result', FKResult, queue_size=1)
ik_result_pub = rospy.Publisher('/turtlebot3/ik_result', IKResult, queue_size=1)

# Set parameters
base_link_name = "arm_link_1"

joint_names = ["arm_joint_1", "arm_joint_2", "arm_joint_3", "arm_joint_4"]
link_names = ["arm_link_1", "arm_link_2", "arm_link_3", "arm_link_4"]

dh = turtle_arm_dh()
q0 = np.array([0.0, 0.0, 0.0, 0.0])
link_length = [dh[0]["d"], dh[1]["a"], dh[2]["a"], dh[3]["a"]]

# Basic self collision check
check_self_collision = True

def trans2pose(T):
    pose = Pose()
    pose.position.x = T[0,3]
    pose.position.y = T[1,3]
    pose.position.z = T[2,3]
    quat = trans2quat(T)
    pose.orientation.x = quat[0]
    pose.orientation.y = quat[1]
    pose.orientation.z = quat[2]
    pose.orientation.w = quat[3]
    return pose

def trans2quat(T):
    w = np.sqrt(1 + T[0,0] + T[1,1] + T[2,2]) / 2
    x = (T[2,1] - T[1,2])/(4*w)
    y = (T[0,2] - T[2,0])/(4*w)
    z = (T[1,0] - T[0,1])/(4*w)
    q = np.array([x, y, z, w])
    return q

def quat2rot(x, y, z, w):
    R = np.array([[(1-2*np.square(y)-2*np.square(z)), (2*x*y - 2*z*w), (2*x*z + 2*y*w)],
		          [(2*x*y + 2*z*w), (1-2*np.square(x)-2*np.square(z)), (2*y*z - 2*x*w)],
		          [(2*x*z - 2*y*w), (2*y*z + 2*x*w), (1-2*np.square(x) - 2*np.square(y))]])
    return R

def smallestAngleDiff(angle1, angle2):
    d = angle1 - angle2
    d = (d + math.pi) % (math.pi * 2) - math.pi
    return abs(d)

def fk_cb(req):
    rospy.loginfo("\n======\nReceived FK request.\n")

    print(req.position)

    # -= Read and convert request message
    msg = FKResult()
    if len(req.position) != 4:
        msg.uid = req.uid
        msg.success = False
        rospy.loginfo("Invalid FK request!\n")
    else:
        # compute forward kinematics
        TM = forward_kinematics_dh(dh, req.position)

        # generate result message
        header = Header()
        header.seq = req.uid
        header.stamp = rospy.Time.now()
        header.frame_id = base_link_name

        poses = []
        for i in range(len(TM)):
            pose = PoseStamped()
            pose.header = header
            pose.pose = trans2pose(TM[i])
            poses.append(pose)

        msg.uid = req.uid
        msg.name = link_names
        msg.pose = poses
        msg.success = True

    # publish result
    fk_result_pub.publish(msg)

def ik_cb(req):
    rospy.loginfo("\n======\nReceived IK request.\nStart solving...\n")

    # -= Read and convert request message
    request_quat_msg = req.goal_pose.pose.orientation
    request_position_msg = req.goal_pose.pose.position
    request_pose = np.eye(4)
    request_position = np.matrix('0.0; 0.0; 0.0')
    R = quat2rot(request_quat_msg.x, request_quat_msg.y, request_quat_msg.z, request_quat_msg.w)
    r = np.array([[request_position_msg.x],[request_position_msg.y],[request_position_msg.z]])
    request_pose[0:3,0:3] = R
    request_pose[0:3,3] = r.T
    request_position = r
    
    # Print request
    rospy.loginfo("Request quaternion:\n")
    rospy.loginfo("\tx:" + str(request_quat_msg.x) + ", y:" + str(request_quat_msg.y) + ", z:" + str(request_quat_msg.z) + ", w:" + str(request_quat_msg.w))
    rospy.loginfo("Request position:\n")
    rospy.loginfo("\tx:" + str(request_position_msg.x) + ", y:" + str(request_position_msg.y) + ", z:" + str(request_position_msg.z))

    # Get seed configuration
    q0 = req.position

    # Compute admissible pitch and yaw from requested rotation matrix
    # pitch is afterward regarded according to manipulator zero position, pointing upward
    request_tcp_direction = np.matmul(request_pose[0:3,0:3],np.matrix('1.0;0.0;0.0'))

    # TODO: Move requested position out of singularity if (x,y) position is (0,0)
    yaw = math.atan2(request_position[1], request_position[0])
    rotation_z = np.array([[math.cos(-yaw), -math.sin(-yaw), 0], [math.sin(-yaw), math.cos(-yaw), 0], [0, 0, 1]])
    tcp_direction_yaw_removed = np.matmul(rotation_z, request_tcp_direction)

    # Compute pitch from projected tcp direction on x-z planerot
    pitch = math.atan2(tcp_direction_yaw_removed[0],tcp_direction_yaw_removed[2])
    
    # Debug info
    rospy.loginfo("\n\tpitch:" + str(pitch) + ", yaw:" + str(yaw))

    # -= Compute inverse kinematics
    py = {'pitch': pitch, 'yaw': yaw} # roll is omitted, since kinematic structure is not suitable
    l = link_length
    # get IK result
    qs = inverse_kinematics_tb(request_position, py, l)
    qs = normalize_angles(qs)
    if len(qs) != 0:
        # first elbow configuration with flipped base
        qs.append(normalize_angles(np.array([qs[0][0]-math.pi, -qs[0][1], -qs[0][2], -qs[0][3]])))
        # second elbow configuration with flipped base
        qs.append(normalize_angles(np.array([qs[1][0]-math.pi, -qs[1][1], -qs[1][2], -qs[1][3]])))

    # -= Regard angle offsets for turtle bot
    turtle_joint_offsets = [0, (math.pi/2 - dh[1]["theta"]), - dh[2]["theta"], 0]
    for i in range(len(qs)):
        qs[i] = normalize_angles(qs[i] + turtle_joint_offsets)

    # -= Show solutions
    result_str = "\nSolutions:\n"
    for i in range(len(qs)):
        result_str += "\t" + str(qs[i]) + "\n"
    rospy.loginfo(result_str)

    # -= Check if solution found
    solution_found = False
    eps = 0.0
    qs_result = []
    if len(qs) > 0:
        solution_found = True

    info_str = "\n-=Filter solutions according to seed:\n\tSeed: " + str(q0)
    rospy.loginfo(info_str)

    # -= Filter solutions according to joint limits
    qs_valid = []
    if solution_found:
        # Limits taken from urdf
        lowerLimits = np.array([-math.pi+0.001, -100 * math.pi / 180, -180 * math.pi / 180, -95 * math.pi / 180])
        upperLimits = np.array([math.pi-0.001, 100 * math.pi / 180, 25 * math.pi / 180, 95 * math.pi / 180])

        for i in range(len(qs)):
            limitsViolated = False
            qs_i = qs[i]
            for j in range(len(qs_i)):
        #for j in range(len(qs)):
                if qs_i[j] > upperLimits[j] or qs_i[j] < lowerLimits[j]:
                    limitsViolated = True
            #if qs[j] > upperLimits[j] or qs[j] < lowerLimits[j]:
             # limitsViolated = True

            # Basic self collision check: Avoid first limb to collide with turtlebot roof
            if check_self_collision:
                if (abs(qs_i[0]) < (69 / 180 * math.pi)) and qs_i[1] > (33 / 180 * math.pi):
                    limitsViolated = True            
                if (abs(qs_i[0]) > (111 / 180 * math.pi)) and qs_i[1] < (-33 / 180 * math.pi):
                    limitsViolated = True

            if not limitsViolated:
                qs_valid.append(qs_i)
            #qs_valid = qs

        result_str = "\nValid solutions according to joint limits:\n"
        if check_self_collision:
            result_str = "\nValid solutions according to joint limits and basic self collision check:\n"
        for i in range(len(qs_valid)):
            result_str += "\t" + str(qs_valid[i]) + "\n"
        rospy.loginfo(result_str)

        solution_found = False
        if len(qs_valid) > 0:
          solution_found = True

    # -= Filter solutions according to requested seed if found
    if solution_found:

        qs_filtered = []
        '''
        # Filter solutions according to base rotation distance
        for i in range(len(qs_valid)):
          if abs(qs_valid[i][0] - q0[0]) < 2*math.pi:
            qs_filtered.append(qs_valid[i])

        result_str = "\nFiltered solutions resulting in a base rotation smaller pi from seed:\n"
        for i in range(len(qs_filtered)):
            result_str += "\t" + str(qs_filtered[i]) + "\n"
        rospy.loginfo(result_str)
        

        # Filter elbow configuration
        solutionIndex = -1
        shoulderDistance = 2*math.pi
        for i in range(len(qs_filtered)):
          if abs(qs_filtered[i][1] - q0[1]) < shoulderDistance:
            shoulderDistance = abs(qs_filtered[i][1] - q0[1])
            solutionIndex = i                    

        if solutionIndex > -1:
          qs_result = qs_filtered[solutionIndex]
        else:
          solution_found = False

        result_str = "\nFiltered solutions according to elbow configuration:\n"
        for i in range(len(qs_result)):
            result_str += "\t" + str(qs_result[i]) + "\n"
        rospy.loginfo(result_str)
        '''
        # Find solution closest to the seed
        solutionIndex = -1
        min_distance = 2*math.pi * (len(qs_valid[0]) + 1)
        for i in range(len(qs_valid)):
          jointDistanceSum = 0
          for j in range(4):
            angle_distance = smallestAngleDiff(qs_valid[i][j], q0[j])
            jointDistanceSum += angle_distance
          if jointDistanceSum < min_distance:
            min_distance = jointDistanceSum
            solutionIndex = i                    

        if solutionIndex > -1:
          qs_result = qs_valid[solutionIndex]
        else:
          solution_found = False

        result_str = "\nFiltered solutions according to seed distance:\n"
        for i in range(len(qs_result)):
            result_str += "\t" + str(qs_result[i]) + "\n"
        rospy.loginfo(result_str)
        

    #-= Compute position error
    if solution_found:
        pose_s = forward_kinematics_dh(dh, qs_result)
        eps = linalg.norm(get_tcp_position(pose_s)-r)

        rospy.loginfo("\nPosition error: " + str(eps))

    # verify result
    if solution_found and (eps < 0.0001):
        rospy.loginfo("Sent IK solution with joint angles:\n\t" + str(qs_result) + ".")
    else:
        rospy.loginfo("No valid solution found!\n")
        if not solution_found:
          rospy.loginfo("Query propably out of reach?")
        else:
          rospy.loginfo("Position error of found configuration too large: " + str(eps))


    msg = IKResult()
    msg.uid = req.uid
    msg.name = joint_names
    msg.position = qs_result
    msg.eps = eps
    msg.success = solution_found
    ik_result_pub.publish(msg)

if __name__ == '__main__':
    rospy.init_node('solve_ik', anonymous=True)

    rospy.Subscriber("/turtlebot3/fk_request", FKRequest, fk_cb)
    rospy.Subscriber("/turtlebot3/ik_request", IKRequest, ik_cb)

    # Check if basic self collision check is disabled
    check_self_collision = rospy.get_param('ik_check_self_collision', True)

    rospy.spin()
