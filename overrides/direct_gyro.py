#!/usr/bin/env python
"""
Raw link between the gyroscope and low-level control.
Usurps the role of unitair/navigation/estimator.

"""
import rospy
from unitair.msg import Gyroscope, State
from geometry_msgs.msg import Vector3
from numpy import array, deg2rad, sin, cos

offset = deg2rad(0.0)
rotmat = array([[cos(offset), -sin(offset), 0],
                [sin(offset),  cos(offset), 0],
                [          0,            0, 1]])

rospy.init_node("estimator")

publisher = rospy.Publisher(
    name="navigation/state",
    data_class=State,
    queue_size=20)

subscriber = rospy.Subscriber(
    name="hardware/gyroscope",
    data_class=Gyroscope,
    callback=lambda gyroscope: publisher.publish(
        State(
            stamp=gyroscope.stamp,
            angvel=Vector3(
                *(rotmat.dot([gyroscope.angvel.x, gyroscope.angvel.y, gyroscope.angvel.z]))))),
    queue_size=20,
    tcp_nodelay=True)

rospy.spin()
