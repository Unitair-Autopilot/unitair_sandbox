#!/usr/bin/env python2

import rospy
import tf2_ros

from geometry_msgs.msg import TransformStamped
from visualization_msgs.msg import Marker

rospy.init_node("test")
pub = rospy.Publisher("box", Marker, queue_size=1)
tfb = tf2_ros.TransformBroadcaster()

pos = 0.0  # m
vel = 0.0  # m/s
topspeed = 10.0  # m/s

freq = 200.0  # Hz
dt = 1.0/freq
rate = rospy.Rate(freq)

def output_tf():
    tf_msg = TransformStamped()
    tf_msg.header.stamp = rospy.get_rostime()
    tf_msg.header.frame_id = "world"
    tf_msg.child_frame_id = "body"
    tf_msg.transform.translation.x = pos
    tf_msg.transform.rotation.w = 1.0
    tfb.sendTransform(tf_msg)

def output_mk():
    mk_msg = Marker()
    mk_msg.header.stamp = rospy.get_rostime()
    mk_msg.header.frame_id = "body"  # or "world"
    mk_msg.pose.position.x = 0.0  # or pos
    mk_msg.pose.orientation.w = 1.0
    mk_msg.type = Marker.CUBE
    mk_msg.scale.x, mk_msg.scale.y, mk_msg.scale.z = [0.5, 0.2, 0.05]  # m
    mk_msg.color.r, mk_msg.color.g, mk_msg.color.b, mk_msg.color.a = [1, 1, 0, 0.8]
    pub.publish(mk_msg)

while not rospy.is_shutdown():
    pos += vel*dt
    vel += (topspeed - vel)*dt
    output_tf()
    output_mk()
    rate.sleep()
