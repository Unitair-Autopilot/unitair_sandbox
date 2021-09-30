#!/usr/bin/env python
"""
Naively converts barometer messages into altitudes for debugging.

"""
import rospy
from std_msgs.msg import Float64
from unitair.msg import Barometer

rospy.init_node("alt_from_bar")

pub = rospy.Publisher("/alt_from_bar",
                      Float64,
                      queue_size=1)

sub = rospy.Subscriber("hardware/barometer",
                       Barometer,
                       lambda msg: pub.publish(Float64(
                           (msg.pressure - 99204.23)/-12.0131 + 260.0)),
                       queue_size=1)

rospy.spin()
