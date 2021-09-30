#!/usr/bin/env python
"""
Relays joystick inputs as thrust and attitude commands.
Usurps the role of unitair/guidance/planner.

"""
# Math
from __future__ import division
import numpy as np
from tf.transformations import euler_from_quaternion, quaternion_from_euler, quaternion_multiply
assert np.allclose(quaternion_from_euler(0, 0, 0), [0, 0, 0, 1])  # check quaternion convention

# Communication
import rospy
from unitair.msg import ThrustCmd, AttitudeCmd, Joystick, State
from geometry_msgs.msg import Vector3, Quaternion

##################################################

# Establish node
namespace = "guidance"
node_name = "pilot"
rospy.init_node(node_name)
thrust_pub = rospy.Publisher(namespace+"/thrust", ThrustCmd, queue_size=1)
attitude_pub = rospy.Publisher(namespace+"/attitude", AttitudeCmd, queue_size=1)

# Configure parameters
thrust_limit = 19.8  # N
roll_limit  = np.deg2rad(90); rolling_limit  = 3.14  # rad/s
pitch_limit = np.deg2rad(60); pitching_limit = 2.09  # rad/s
yaw_limit   = np.deg2rad(-1); yawing_limit   = 1.57  # rad/s
ori_offset = quaternion_from_euler(0, 0, 0)

# Management variables
class failsafe(object):
    bank = quaternion_from_euler(roll_limit, 0.0, 0.0)
    delay = rospy.Duration(2.0)  # s
    timer = rospy.Duration(0)
    time0 = rospy.get_rostime()
    engaged = False
    @staticmethod
    def check(_):
        now = rospy.get_rostime()
        failsafe.timer = now - failsafe.time0
        if failsafe.timer > failsafe.delay:
            if not failsafe.engaged:
                failsafe.engaged = True
                rospy.logwarn(node_name + ": lost joystick, failsafe engaged")
            thrust_pub.publish(ThrustCmd(stamp=now, thrust=0.0))
            attitude_pub.publish(AttitudeCmd(stamp=now, ori=Quaternion(*failsafe.bank)))

# Main behavior
def relay(joy):
    # Failsafe logic
    if not joy.error:
        failsafe.timer = rospy.Duration(0)
        failsafe.time0 = rospy.get_rostime()
    if failsafe.timer > failsafe.delay:
        return
    elif failsafe.engaged:
        failsafe.engaged = False
        rospy.loginfo(node_name + ": joystick regained, failsafe disengaged")
    # Thrust
    thrust = ThrustCmd(stamp=joy.stamp, thrust=0.5*(joy.left_stick_north+1.0)*thrust_limit)
    thrust_pub.publish(thrust)
    # Attitude
    if not joy.switch_west:
        # Wait for first state message
        if not hasattr(relay, 'state'):
            rospy.logwarn_once(node_name + ": waiting on yaw state")
            return
        # Negative yaw-limit implies indifference to yaw
        if yaw_limit < 0:
            yaw_cmd = euler_from_quaternion([getattr(relay.state.ori, c) for c in "xyzw"])[2]
            yawing_cmd = 0.0  # should this be `relay.state.angvel.z` instead?
        else:
            yaw_cmd = joy.left_stick_east*yaw_limit
            yawing_cmd = 0.0
        # Orientation
        q = quaternion_from_euler(joy.right_stick_east*roll_limit, joy.right_stick_north*pitch_limit, yaw_cmd)
        q = quaternion_multiply(q, ori_offset)
        attitude = AttitudeCmd(stamp=joy.stamp,
                               ori=Quaternion(x=q[0], y=q[1], z=q[2], w=q[3]),
                               angvel=Vector3(x=0.0, y=0.0, z=yawing_cmd))
    else:
        # Angular velocity
        attitude = AttitudeCmd(stamp=joy.stamp, angvel=Vector3(
            x=joy.right_stick_east*rolling_limit,
            y=joy.right_stick_north*pitching_limit,
            z=-joy.left_stick_east*yawing_limit
        ))
    attitude_pub.publish(attitude)

# Run until killed
rospy.Subscriber("navigation/state", State, lambda msg: setattr(relay, 'state', msg), queue_size=1)
rospy.Subscriber("hardware/joystick", Joystick, relay, queue_size=1)
rospy.Timer(rospy.Duration(0.2), failsafe.check)
rospy.spin()

##################################################
