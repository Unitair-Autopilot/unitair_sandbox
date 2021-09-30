#!/usr/bin/env python
"""
Generates a path.

"""
import sys

import numpy as np
from matplotlib import pyplot
from mpl_toolkits.mplot3d import Axes3D

import rospy
from geometry_msgs.msg import Point
from unitair.srv import SetPath, SetPathRequest

mode = sys.argv[1]
h = float(sys.argv[2])

##################################################

if mode == "circ":
    speed = 0.0
    n = 200
    v = 8.0
    r = 8.0
    w = v/r
    T = np.linspace(0.0, 2*np.pi/w, n)
    X = r*np.cos(w*T)
    Y = r*np.sin(w*T)
    Z = np.full(len(T), h)
    loop_index = 0

if mode == "elip":
    speed = 0.0
    n = 200
    v = 8.0
    rx = 8.0
    ry = 6.0
    w = v/ry
    T = np.linspace(0.0, 2*np.pi/w, n)
    X = rx*np.cos(w*T)
    Y = ry*np.sin(w*T)
    Z = np.full(len(T), h)
    T = [0.0]
    for i in range(len(X)-1):
        p1 = np.array([X[i], Y[i], Z[i]])
        p2 = np.array([X[i+1], Y[i+1], Z[i+1]])
        T.append(T[i] + np.linalg.norm(p2-p1)/v)
    loop_index = 0

if mode == "lemni":
    speed = 0.0
    n = 200
    v = 5.0
    r = 8.0
    w = v/r
    T = np.linspace(0.0, 2*np.pi/w, n)
    o = T[-1]/2.0
    X = 2.0*r*np.cos(w*(T+o))/(1.0 + np.sin(w*(T+o))**2) + 20.0
    Y = 2.0*r*np.sin(w*(T+o))*np.cos(w*(T+o))/(1 + np.sin(w*(T+o))**2)
    Z = np.full(len(T), h)
    loop_index = 0

if mode == "lemnifancy":
    speed = 0.0
    n = 200
    v = 4.0
    r = 8.0
    w = v/r
    T = np.linspace(0.0, 2*np.pi/w, n)
    o = T[-1]*0.75
    X = 2.0*r*np.cos(w*(T+o))/(1.0 + np.sin(w*(T+o))**2)
    Y = 2.0*r*np.sin(w*(T+o))*np.cos(w*(T+o))/(1 + np.sin(w*(T+o))**2)
    Z = h + 2*np.cos(3*w*T)
    loop_index = 0

if mode == "abort":
    speed = 8.0
    X = [15, 15]
    Y = [0, 0]
    Z = [h, h+3]
    T = [0, 1]
    loop_index = -1

##################################################

fig = pyplot.figure()
ax0 = fig.add_subplot(111, projection='3d')
ax0.plot(X, Y, Z)
ax0.scatter(X[0], Y[0], Z[0], c='r')

#pyplot.show()

##################################################

times = []
path = []
for t, x, y, z in zip(T, X, Y, Z):
    times.append(t)
    path.append(Point(x, y, z))

##################################################

srv = rospy.ServiceProxy("/guidance/setpath", SetPath)
try:
    req = SetPathRequest()
    req.times = times
    req.path = path
    req.speed = speed
    req.loop_index = loop_index
    res = srv(req)
    print(res)
except rospy.ServiceException as exc:
    print("Service did not process request: " + str(exc))

##################################################
