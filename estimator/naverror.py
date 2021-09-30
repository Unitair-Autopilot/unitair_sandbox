#!/usr/bin/env python
"""
Publishes the error vector between the navigation state
estimate and the simulation truth state. The vector
is packaged into the stdev fields of a State message.

"""
from __future__ import division
import numpy as np
from tf.transformations import quaternion_multiply, quaternion_inverse, quaternion_matrix, rotation_from_matrix
import rospy
from unitair.msg import State

##################################################

namespace = "navigation"
node_name = "naverror"

rospy.init_node(node_name)
err_pub = rospy.Publisher(namespace+"/error", State, queue_size=1)

sim_msg = None
def sim_cbk(msg):
    global sim_msg
    sim_msg = msg
sim_sub = rospy.Subscriber("simulation/truth/state", State, sim_cbk, queue_size=1)

##################################################

def nav_cbk(msg):
    nav_msg = msg
    if sim_msg is None:
        return

    err_msg = State()
    err_msg.stamp = nav_msg.stamp

    for var in ("pos", "vel", "accel", "angvel", "bias_accel", "bias_angvel", "wind"):
        for coe in "xyz":
            sim = sim_msg.__getattribute__(var).__getattribute__(coe)
            nav = nav_msg.__getattribute__(var).__getattribute__(coe)
            err_msg.__getattribute__(var+"_stdev").__setattr__(coe, sim-nav)

    sim_ori = np.array([sim_msg.ori.__getattribute__(coe) for coe in "xyzw"], float)
    nav_ori = np.array([nav_msg.ori.__getattribute__(coe) for coe in "xyzw"], float)
    err_ori = np.product(rotation_from_matrix(quaternion_matrix(quaternion_multiply(quaternion_inverse(nav_ori), sim_ori)))[:2])
    for i, coe in enumerate("xyz"):
        err_msg.ori_stdev.__setattr__(coe, err_ori[i])

    err_pub.publish(err_msg)

nav_sub = rospy.Subscriber("navigation/state", State, nav_cbk, queue_size=1)
rospy.spin()

##################################################
