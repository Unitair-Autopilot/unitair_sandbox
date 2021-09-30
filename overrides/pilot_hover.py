#!/usr/bin/env python
"""
Simple guidance scheme for a hover-able UAV
tracking attitude/altitude or pose-waypoints.
Usurps the role of unitair/guidance/planner.

"""
# Math
from __future__ import division
import numpy as np; npl = np.linalg
import tf.transformations as trns

# Communication
import rospy
from unitair.msg import ThrustCmd, AttitudeCmd, State, Joystick
from geometry_msgs.msg import Vector3, Quaternion, PoseStamped

##################################################

# Node
namespace = "guidance"
node_name = "pilot"
rospy.init_node(node_name)

# Publishers
thrust_pub = rospy.Publisher(namespace+"/thrust", ThrustCmd, queue_size=1)
attitude_pub = rospy.Publisher(namespace+"/attitude", AttitudeCmd, queue_size=1)

# Subscribers
joy = None; rospy.Subscriber("hardware/joystick", Joystick, lambda msg: globals().update(joy=msg), queue_size=1)
way = None; rospy.Subscriber("mission/visualizer/clicked/pose2d", PoseStamped, lambda msg: globals().update(way=msg), queue_size=1)

##################################################

# Mode
gradual = True
hardkill = False

# Physical parameters
mass = 1.45  # kg (multirotor: 1.45 | aerobatic: 6.655)
gravity = np.array([0, 0, -9.80665], float)  # m/s^2
ori0 = trns.quaternion_from_euler(0, np.deg2rad(-90), 0)

# Tunable parameters: altitude-loop
if gradual:
    alt_pgain = 1  # N/m
    alt_dgain = 5  # N/(m/s)
    alt_igain = 0  # N/(m*s)
else:
    alt_pgain = 3  # N/m
    alt_dgain = 12  # N/(m/s)
    alt_igain = 0.2  # N/(m*s)
alt_step = 0.5  # m

# Tunable parameters: planar-loop
pln_pgain = 3  # N/m
pln_dgain = 5  # N/(m/s)
pln_clip = 5  # m

# Constraint parameters
roll_limit  = np.deg2rad(20)
pitch_limit = np.deg2rad(20)
yaw_limit   = np.deg2rad(20)
thrust_limit = 130  # N

# Internal state
alt_cmd = 0
alt_set = 0.0  # m
integ = 0.0
last = None

##################################################

# Main behavior
def control(state):
    global alt_cmd, alt_set, integ, last

    # Get first messages
    if joy is None:
        return
    if last is None:
        last = state
        return

    # Unpack pilot attitude command
    roll_cmd = joy.right_stick_east * roll_limit
    pitch_cmd = joy.right_stick_north * pitch_limit
    yaw_cmd = joy.left_stick_east * yaw_limit

    # Unpack pilot altitude command
    if joy.dpad_north and (alt_cmd != 1):  # down to up
        alt_cmd = 1
        alt_set += alt_step
        rospy.loginfo(node_name+": altitude setpoint incremented to {0} meters".format(alt_set))
    elif joy.dpad_south and (alt_cmd != -1):  # up to down
        alt_cmd = -1
        alt_set -= alt_step
        rospy.loginfo(node_name+": altitude setpoint decremented to {0} meters".format(alt_set))
    elif (not joy.dpad_north) and (not joy.dpad_south) and (alt_cmd != 0):  # either to neutral
        alt_cmd = 0

    # Kill switch
    if not joy.switch_east:
        if hardkill:
            thrust_pub.publish(ThrustCmd(stamp=state.stamp, thrust=0.0))
            attitude_pub.publish(AttitudeCmd(stamp=state.stamp))
        return

    # Unpack vehicle state
    pos = np.array([state.pos.__getattribute__(a) for a in "xyz"], float)
    vel = np.array([state.vel.__getattribute__(a) for a in "xyz"], float)
    rot = trns.quaternion_matrix(np.array([state.ori.__getattribute__(a) for a in "xyzw"], float))[:3, :3]

    # Compute altitude state
    alt = pos[-1]
    alt_vel = rot.dot(vel)[-1]

    # Thrust command computed by PIDF on altitude
    dt = (state.stamp - last.stamp).to_sec()
    alt_err = alt_set - alt
    integ += alt_err*dt
    feedforward = np.clip(mass*np.sum(gravity**2)/rot[:, 0].dot(-gravity), 0.0, thrust_limit)
    thrust = alt_pgain*alt_err - alt_dgain*alt_vel + alt_igain*integ
    if not gradual: thrust += feedforward
    thrust_pub.publish(ThrustCmd(stamp=state.stamp, thrust=thrust))

    # Attitude command based on flight mode
    if joy.switch_west and way:
        # Position tracking
        pos_err = np.clip(np.array([way.pose.position.x, way.pose.position.y], float) - pos[:2], -pln_clip, pln_clip)
        vel_err = -rot.dot(vel)[:2]
        dir_set = np.zeros(3, float)
        dir_set[:2] = (pln_pgain*pos_err + pln_dgain*vel_err) / np.clip(thrust, 1e-6, np.inf)
        dir_set[2] = np.sqrt(1 - np.clip(dir_set[0]**2 + dir_set[1]**2, 0, 1))
        dir_set /= npl.norm(dir_set)
        rot_set1 = np.identity(4, float)
        rot_set1[:3, 0] = dir_set
        rot_set1[:3, 1] = trns.rotation_matrix(np.pi/2, [0,0,1])[:3, :3].dot(trns.quaternion_matrix(np.array([way.pose.orientation.__getattribute__(a) for a in "xyzw"], float))[:3, 0])
        rot_set1[:3, 2] = np.cross(rot_set1[:3, 0], rot_set1[:3, 1])
        rot_set0 = rot_set1.copy()
        rot_set0[:3, 1:3] = rot[:3, 1:3]
        ori_set = trns.quaternion_slerp(trns.unit_vector(trns.quaternion_from_matrix(rot_set0)), trns.unit_vector(trns.quaternion_from_matrix(rot_set1)), 1-np.clip(npl.norm(pos_err)/pln_clip, 0, 1))
        attitude_pub.publish(AttitudeCmd(stamp=state.stamp, ori=Quaternion(*ori_set)))
    else:
        # Attitude pass-through
        attitude_pub.publish(AttitudeCmd(stamp=state.stamp,
            ori=Quaternion(*trns.quaternion_multiply(trns.quaternion_from_euler(roll_cmd, pitch_cmd, yaw_cmd), ori0))
        ))

    # Remember last state
    last = state

# Run until killed
state_sub = rospy.Subscriber("navigation/state", State, control, queue_size=1)
rospy.spin()

##################################################
