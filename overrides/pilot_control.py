#!/usr/bin/env python
"""
Raw link between the joystick and the actuators.
Usurps the role of unitair/control/allocator.

"""
# Math
from __future__ import division
import numpy as np

# Communication
import rospy
from unitair.msg import Actuation, Joystick

##################################################

# Establish node
namespace = "control"
node_name = "pilot"
rospy.init_node(node_name)
relay_pub = rospy.Publisher(namespace+"/actuation", Actuation, queue_size=1)

# Configure parameters
n = 6
idx = {
    "prop": 0,
    "lail": 1,
    "rail": 2,
    "lelv": 3,
    "relv": 4,
     "rud": 5
}

# Main behavior
def relay(joy):
    act = Actuation(stamp=rospy.get_rostime(), efforts=[0.0]*n)
    act.efforts[idx["prop"]] =  np.clip(joy.right_trigger,     -1, 1)
    act.efforts[idx["lail"]] =  np.clip(joy.left_stick_east,   -1, 1)
    act.efforts[idx["rail"]] =  np.clip(joy.left_stick_east,   -1, 1)
    act.efforts[idx["lelv"]] =  np.clip(joy.right_stick_north, -1, 1)
    act.efforts[idx["relv"]] =  np.clip(joy.right_stick_north, -1, 1)
    act.efforts[idx["rud"]]  =  np.clip(joy.right_stick_east,  -1, 1)
    relay_pub.publish(act)

# Run until killed
rospy.Subscriber("hardware/joystick", Joystick, relay, queue_size=1)
rospy.spin()

##################################################
