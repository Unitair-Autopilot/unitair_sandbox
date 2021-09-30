#!/usr/bin/env python
"""
Sets a path and logs data from a Stokesim simulation of Unitair.

"""
from __future__ import division
import numpy as np; npl = np.linalg
from scipy.interpolate import interp1d
from scipy.spatial.transform import Rotation, Slerp
from matplotlib import pyplot

new = True
file = "slow_forward_left_level.csv"

path_times = [0, 5, 8, 11, 14]
path_points = [(0, 0, 0),
               (0, 0, 5),
               (0, 0, 5),
               (3, 0, 5),
               (3, 3, 5)]

if new:
    import rospy
    from geometry_msgs.msg import Point, WrenchStamped
    from unitair.msg import State, ThrustCmd, AttitudeCmd
    from unitair.srv import SetPath, SetPathRequest

    rospy.init_node("logsim")
    start = rospy.get_rostime()

    data = {}
    def logmsg(msg, name):
        try:
            if msg._type == "unitair/ThrustCmd":
                data[name].append(((msg.stamp-start).to_sec(), msg.thrust))
            elif msg._type == "unitair/AttitudeCmd":
                data[name].append(((msg.stamp-start).to_sec(), np.array((msg.angvel.x, msg.angvel.y, msg.angvel.z))))
            elif msg._type == "unitair/State":
                suffix = "_est" if name == "estimate" else ""
                data["pos"+suffix].append(((msg.stamp-start).to_sec(), np.array((msg.pos.x, msg.pos.y, msg.pos.z))))
                data["vel"+suffix].append(((msg.stamp-start).to_sec(), np.array((msg.vel.x, msg.vel.y, msg.vel.z))))
                data["ori"+suffix].append(((msg.stamp-start).to_sec(), np.array((msg.ori.x, msg.ori.y, msg.ori.z, msg.ori.w))))
                data["angvel"+suffix].append(((msg.stamp-start).to_sec(), np.array((msg.angvel.x, msg.angvel.y, msg.angvel.z))))
            elif msg._type == "geometry_msgs/WrenchStamped":
                data[name].append(((msg.header.stamp-start).to_sec(), msg.wrench.force.x))
            else:
                raise ValueError("No logmsg implemented for type '{}'.".format(msg._type))
        except KeyError as keyerror:
            data[keyerror.args[0]] = []

    rospy.Subscriber("/simulation/truth/wrench/back_left", WrenchStamped, lambda msg: logmsg(msg, "thrust_back_left"), queue_size=1)
    rospy.Subscriber("/simulation/truth/wrench/back_right", WrenchStamped, lambda msg: logmsg(msg, "thrust_back_right"), queue_size=1)
    rospy.Subscriber("/simulation/truth/wrench/front_left", WrenchStamped, lambda msg: logmsg(msg, "thrust_front_left"), queue_size=1)
    rospy.Subscriber("/simulation/truth/wrench/front_right", WrenchStamped, lambda msg: logmsg(msg, "thrust_front_right"), queue_size=1)
    rospy.Subscriber("simulation/truth/state", State, lambda msg: logmsg(msg, "state"), queue_size=1)

    rospy.Subscriber("guidance/thrust", ThrustCmd, lambda msg: logmsg(msg, "thrust_cmd"), queue_size=1)
    rospy.Subscriber("guidance/attitude", AttitudeCmd, lambda msg: logmsg(msg, "angvel_cmd"), queue_size=1)
    rospy.Subscriber("navigation/state", State, lambda msg: logmsg(msg, "estimate"), queue_size=1)

    setpath = rospy.ServiceProxy("/guidance/setpath", SetPath)
    try:
        req = SetPathRequest()
        req.times = path_times
        req.path = list(map(lambda p: Point(*p), path_points))
        req.speed = 0
        req.loop_index = -1
        res = setpath(req)
        if res.issue != 0: print(res)
    except rospy.ServiceException as exc:
        print("SetPath failed: " + str(exc))
        quit()

    duration = path_times[-1] + 2.0  # s
    rospy.sleep(duration)

    timestep = 0.01  # s
    times = np.arange(0.0, duration, timestep)
    def lerp(name):
        t, x = zip(*data[name])
        return interp1d(t, x, fill_value="extrapolate", axis=0)(times)
    def slerp(name):
        t, q = map(list, zip(*data[name]))
        if t[0] > 0.0: t.insert(0, 0.0); q.insert(0, q[0])
        if t[-1] < duration: t.append(duration); q.append(q[-1])
        return Slerp(t, Rotation.from_quat(q))(times).as_quat()

    table = np.column_stack((
        times,
        lerp("thrust_cmd"),
        lerp("thrust_back_left") + lerp("thrust_back_right") + lerp("thrust_front_left") + lerp("thrust_front_right"),
        lerp("angvel_cmd"),
        lerp("angvel"),
        lerp("pos"),
        lerp("pos_est"),
        lerp("vel"),
        lerp("vel_est"),
        slerp("ori"),
        slerp("ori_est"),
    ))

    header = ("t,"
              "u*,"
              "u,"
              "wx*,wy*,wz*,"
              "wx,wy,wz,"
              "px,py,pz,"
              "px^,py^,pz^,"
              "vx,vy,vz,"
              "vx^,vy^,vz^,"
              "qx,qy,qz,q1,"
              "qx^,qy^,qz^,q1^")
    np.savetxt(file, table, delimiter=',', comments="", header=header)

else:
    table = np.genfromtxt(file, delimiter=',', skip_header=True)

    pyplot.rcParams["axes.grid"] = True
    pyplot.rcParams["font.size"] = 18

    figure = pyplot.figure()
    axis = figure.add_subplot(2,1,1)
    axis.plot(table[:,0], table[:,1], label='u*', color='tab:orange', linestyle=":")
    axis.plot(table[:,0], table[:,2], label='u', color='tab:orange')
    axis.legend()
    axis.set_ylabel("Thrust (N)")
    axis = figure.add_subplot(2,1,2)
    axis.plot(table[:,0], np.rad2deg(table[:,3]), label='w_x*', color='r', linestyle=":")
    axis.plot(table[:,0], np.rad2deg(table[:,6]), label='w_x', color='r')
    axis.plot(table[:,0], np.rad2deg(table[:,4]), label='w_y*', color='g', linestyle=":")
    axis.plot(table[:,0], np.rad2deg(table[:,7]), label='w_y', color='g')
    axis.plot(table[:,0], np.rad2deg(table[:,5]), label='w_z*', color='b', linestyle=":")
    axis.plot(table[:,0], np.rad2deg(table[:,8]), label='w_z', color='b')
    axis.legend()
    axis.set_ylabel("Angvel (deg/s)")
    axis.set_xlabel("Time (s)")

    err_thrust = table[:,1] - table[:,2]
    err_angvel = table[:,3:6] - table[:,6:9]

    l2n_thrust = np.zeros_like(err_thrust)
    l2n_angvel = np.zeros_like(err_angvel)
    for t in range(len(table)):
        if t + 100 < len(table):
            l2n_thrust[t] = npl.norm(err_thrust[t:t+100])
            l2n_angvel[t] = npl.norm(err_angvel[t:t+100], axis=0)

    figure = pyplot.figure()
    axis = figure.add_subplot(2,1,1)
    axis.hist(l2n_thrust, density=True, bins="auto", color="tab:orange")
    axis.set_xlabel("Thrust (N)")
    axis.set_ylabel("Density")
    axis = figure.add_subplot(2,1,2)
    axis.hist(np.rad2deg(l2n_angvel), density=True, bins="auto", color=('r','g','b'))
    axis.set_xlabel("Angvel (deg/s)")
    axis.set_ylabel("Density")
    pyplot.show()
