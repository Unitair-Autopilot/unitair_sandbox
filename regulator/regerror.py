#!/usr/bin/env python
"""
Publishes the error between the navigation angvel
estimate and the guidance commanded angvel. The
regulator feedback is suppose to make this zero.

"""
from __future__ import division
import rospy
from unitair.msg import State, AttitudeCmd
from geometry_msgs.msg import Vector3

##################################################

namespace = "control"
node_name = "regerror"

rospy.init_node(node_name)
err_pub = rospy.Publisher(namespace+"/error", Vector3, queue_size=1)

cmd_msg = None
def cmd_cbk(msg):
    global cmd_msg
    cmd_msg = msg
cmd_sub = rospy.Subscriber("guidance/attitude", AttitudeCmd, cmd_cbk, queue_size=1)

##################################################

def nav_cbk(msg):
    nav_msg = msg
    if cmd_msg is None:
        return

    err_msg = Vector3()

    err_msg.x = cmd_msg.angvel.x - nav_msg.angvel.x
    err_msg.y = cmd_msg.angvel.y - nav_msg.angvel.y
    err_msg.z = cmd_msg.angvel.z - nav_msg.angvel.z

    err_pub.publish(err_msg)

nav_sub = rospy.Subscriber("navigation/state", State, nav_cbk, queue_size=1)

rospy.spin()

##################################################
