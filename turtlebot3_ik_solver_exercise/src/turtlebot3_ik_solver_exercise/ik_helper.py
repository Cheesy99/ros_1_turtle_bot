#! /usr/bin/python

import math
import numpy as np

from turtlebot3_ik_solver_exercise.turtle_arm import turtle_arm_dh


def normalize_angles(angles):
  '''
  Normalized angles in passed array to interval [-pi, pi]

  INPUT:
    angles              (List) Array of angles in [rad]

  OUTPUT
    angles_normalized   (List) Array of normalized angles
  '''

  angles_normalized = angles

  if isinstance(angles, list):
    for i in range(len(angles_normalized)):
      angles_normalized[i] = np.mod(np.mod(angles_normalized[i], 2.0 * math.pi) + 2.0 * math.pi, 2.0 * math.pi)
      for angle_normalized in np.nditer(angles_normalized[i], op_flags=['readwrite']):
        if angle_normalized > math.pi:
          angle_normalized -= 2.0 * math.pi
  else:
    angles_normalized = np.mod(np.mod(angles_normalized, 2.0 * math.pi) + 2.0 * math.pi, 2.0 * math.pi)
    for angle_normalized in np.nditer(angles_normalized, op_flags=['readwrite']):
      if angle_normalized > math.pi:
        angle_normalized -= 2.0 * math.pi

  return angles_normalized


def get_tcp_position(TM):
  '''
    The method get_tcp_position extracts the endeffector position
    with regard to the base from the data structure of the
    manipulators transformations resulting form forwardKinematicsDH.

    INPUT
      TM:      [N]    List containing all N transformation matrices
      TM[i]:   [4x4]  Transformation matrix (2D python array)
                      of the (i+1)-th robot link with regard to the base
    OUTPUT
      p:       [3x1]  Ende effector position with regard to the base
  '''
  # initialize return value
  p = np.zeros((3, 1))

  # | Implement your code here |
  # v                          v
  lastTransformation = TM[0]
  for matrix in TM[1:]:
    lastTransformation = lastTransformation @ matrix
  # ^                          ^
  # | -------- End ----------- |
  p = lastTransformation[:3, 3:4]

  return p


def compute_transformation_dh(dh, q):
  '''
  The function compute_transformation_dh computes, given the list
  dh containing the DH-Parameter as well as the joint value q, the
  local transformation matrix of one robot link.

  INPUT
    dh:            Dictionary containing four DH-Parameter and one joint type\n
    dh["theta"]:   [1x1]  DH-Parameter theta\n
    dh["d"]:       [1x1]  DH-Parameter d\n
    dh["a"]:       [1x1]  DH-Parameter a\n
    dh["alpha"]:   [1x1]  DH-Parameter alpha\n
    dh["rho"]:     [1x1]  Joint type (0 = prismatic, 1 = revolute)\n
    q:             [1x1]  Joint variable in [rad] or [m] according to the joint type

  OUTPUT
    T:             [4x4]  Transformation matrix (2D python array) of the robot link
  '''
  # initialize return value
  T = np.eye(4)

  # | Implement your code here |
  # v                          v
  theta_z = float(dh["theta"])
  d_z = float(dh["d"])
  a_x = float(dh["a"])
  alpha_x = float(dh["alpha"])
  is_prismatic_joint = int(dh['rho']) == 0

  if is_prismatic_joint:
    d_z += q
  else:
    theta_z += q


  z = np.array([[np.cos(theta_z), -np.sin(theta_z), 0, 0],
                [np.sin(theta_z), np.cos(theta_z), 0, 0],
                [0, 0, 1, d_z],
                [0, 0, 0, 1]])

  x = np.array([[1, 0, 0, a_x],
                [0, np.cos(alpha_x), -np.sin(alpha_x), 0],
                [0, np.sin(alpha_x), np.cos(alpha_x), 0],
                [0, 0, 0, 1]])

  T = z @ x

  # ^                          ^
  # | -------- End ----------- |

  return T