#!/usr/bin/env python
"""
Allows a human to manually pilot the Unitair guidance model.
Leverages the Unitair joystick_node and RViz configuration for UI.

"""
import numpy as np
import rospy
import tf
from unitair.msg import Joystick

################################################## TOOLS

# Exponential map on so3
def so3exp(wdt):
    a = np.linalg.norm(wdt)
    if a > 1e-15:
        return tf.transformations.rotation_matrix(a, wdt/a)[:3,:3]
    else:
        return np.identity(3, float)

# Quaternion from rotation matrix
def quat(R):
    T = np.identity(4, float)
    T[:3,:3] = R
    return tf.transformations.quaternion_from_matrix(T)

################################################## PHYSICS

class Model(object):
    def __init__(self, m, c_d, c_l, u_lim, w_lim):
        # Initialize parameters
        self.m = float(m)  # mass [kg]
        self.c_d = float(c_d)  # coefficient of drag [N/(m/s)]
        self.c_l = float(c_l)  # coefficient of lift [N/(m/s)]
        self.u_lim = float(u_lim)  # collective thrust limit [N]
        self.w_lim = float(w_lim)  # angular-velocity command limit [rad/s]
        self.g = np.array([0, 0, -9.80665], float)  # gravity (world-basis) [m/s^2]
        # Initialize state
        self.t = 0.0  # time [s]
        self.p = np.zeros(3, float)  # position (world-basis) [m]
        self.v = np.zeros(3, float)  # velocity (body-basis) [m/s]
        self.R = np.identity(3, float)  # orientation of body-basis relative to world-basis

    def evolve(self, u, w, dt):
        # Impose input limits
        u = np.clip(u, 0.0, self.u_lim)  # collective thrust
        w = np.clip(w, -self.w_lim, self.w_lim)  # angular-velocity command
        # Compute net force
        f = np.array([
            u-self.c_d*self.v[0],
            0,  # -self.c_d*self.v[1]/10  # can this be ignored?
            -self.c_l*self.v[2]
        ], float)
        # Differentials of Newton-Euler equations
        dp = self.R.dot(self.v)*dt
        dv = (f/self.m + self.R.T.dot(self.g) - np.cross(w, self.v))*dt
        dR = so3exp(w*dt)
        # First-order integration
        self.t = self.t + dt
        self.p = self.p + dp
        self.v = self.v + dv
        self.R = self.R.dot(dR)
        # State constraints (solid ground at height zero)
        if self.p[2] < -0.01:
            self.p[2] = 0
            v_world = self.R.dot(self.v)
            if v_world[2] < 0:
                v_world[2] = 0
                self.v = self.R.T.dot(v_world)
        # Provide state tuple for convenience
        return (self.p, self.v, self.R)

# Specific model values
model = Model(m=6.7,
              c_d=6.5,
              c_l=16,
              u_lim=165,
              w_lim=4)

################################################## UI

# Initialize ROS node
rospy.init_node("fly_model")
tfbr = tf.TransformBroadcaster()

# Listen to joystick for collective thrust and angular-velocity commands
def pilot(msg):
    setattr(pilot, "u", model.u_lim * msg.right_trigger)
    setattr(pilot, "w", model.w_lim * np.array([msg.left_stick_east, msg.right_stick_north, -msg.right_stick_east], float))
pilot_sub = rospy.Subscriber("hardware/joystick", Joystick, pilot, queue_size=1)
rospy.wait_for_message(pilot_sub.name, pilot_sub.data_class)

################################################## MAIN

# Timing management
dt = 0.005
start = rospy.get_rostime()

# Main loop
while not rospy.is_shutdown():
    # Rest and monitor time
    rospy.sleep(dt)
    now = rospy.get_rostime()
    t = (now - start).to_sec()
    # Simulate up to real-time
    while model.t < t:
        p, v, R = model.evolve(pilot.u, pilot.w, dt)
    # Publish state
    tfbr.sendTransform(p, quat(R), now, "body", "world")

##################################################
