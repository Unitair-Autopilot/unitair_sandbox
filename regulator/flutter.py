#!/usr/bin/env python3
"""
Examining the effect of aeroelastic flutter on basic angular velocity control.

"""
import numpy as np

##################################################

class AngvelController:
    def __init__(self, feedback_gains):
        self.feedback_gains = np.array(feedback_gains, dtype=float)

    def control(self, angvel, angvel_ref):
        # return 0.2*angvel_ref
        error = np.subtract(angvel_ref, angvel)
        feedback = self.feedback_gains*error
        return feedback

##################################################

class AttitudeSimulator:
    def __init__(self, attitude0, angvel0, inertia, center, lindrag, angdrag, backtorque):
        self.attitude = np.array(attitude0, dtype=float)
        self.angvel = np.array(angvel0, dtype=float)
        self.inertia = np.array(inertia, dtype=float)
        self.inertia_inv = np.linalg.inv(self.inertia)
        self.center = np.array(center, dtype=float)
        self.lindrag = np.array(lindrag, dtype=float)
        self.angdrag = np.array(angdrag, dtype=float)
        self.aerovel = np.zeros(3, dtype=float)
        self.backtorque = np.array(backtorque, dtype=float)

    def update(self, control, wind, flutter, timestep):
        self.aerovel = self._rotate(self._invert(self.attitude), -wind)
        dist = self.backtorque + np.cross(self.center, self.lindrag*np.abs(self.aerovel)*self.aerovel) - self.angdrag*self.angvel
        angaccel = self.inertia_inv.dot(control*flutter + dist - np.cross(self.angvel, self.inertia.dot(self.angvel)))
        self.angvel += angaccel*timestep
        self.attitude = self._compose(self.attitude, self._exp(self.angvel*timestep + 0.5*angaccel*timestep**2))

    def _compose(self, ql, qr):
        return np.array([-ql[1]*qr[1] - ql[2]*qr[2] - ql[3]*qr[3] + ql[0]*qr[0],
                          ql[1]*qr[0] + ql[2]*qr[3] - ql[3]*qr[2] + ql[0]*qr[1],
                         -ql[1]*qr[3] + ql[2]*qr[0] + ql[3]*qr[1] + ql[0]*qr[2],
                          ql[1]*qr[2] - ql[2]*qr[1] + ql[3]*qr[0] + ql[0]*qr[3]])

    def _invert(self, q):
        return np.array([q[0], -q[1], -q[2], -q[3]])

    def _rotate(self, q, v):
        return self._compose(self._compose(q, np.insert(v, 0, 0)), self._invert(q))[1:]

    def _exp(self, v):
        mag = np.linalg.norm(v)
        if np.isclose(mag, 0): return np.array([1, 0, 0, 0])
        angle_by_2 = np.mod(mag, 2*np.pi) / 2
        axis = np.divide(v, mag)
        return np.insert(np.sin(angle_by_2)*axis, 0, np.cos(angle_by_2))

##################################################

if __name__ == "__main__":
    from matplotlib import pyplot

    attitude0 = [1.0, 0.0, 0.0, 0.0]
    angvel0 = [0.0, 0.0, 0.0]

    inertia = [[ 0.084314190,-0.000311527,-0.000780425],
               [-0.000311527, 0.061676423, 0.000016117],
               [-0.000780425, 0.000016117, 0.143994168]]

    center = [0.02, 0.0, 0.0]
    lindrag = [0.1, 1.0, 5.0]
    angdrag = [0.2, 0.2, 0.2]
    backtorque = [-0.1, 0.0, 0.0]
    simulator = AttitudeSimulator(attitude0, angvel0, inertia, center, lindrag, angdrag, backtorque)

    feedback_gains = [1.0]*3
    controller = AngvelController(feedback_gains)

    timestep = 0.005
    time = np.arange(0.0, 6.0, timestep)

    angvel_refs = np.column_stack((
        (np.clip(100*np.sin(2.0*time), -1.0, 1.0)+1)/2,
        np.sin(3.0*time),
        np.zeros_like(time)))
    angaccel_refs = np.gradient(angvel_refs, timestep, axis=0)

    angvels = np.zeros((len(time), 3), dtype=float)
    controls = np.zeros((len(time), 3), dtype=float)

    winds = 10.0*np.column_stack((np.sin(4*time), np.sin(np.pi*time), np.zeros_like(time)))
    flutters = np.ones_like(time) + np.sin(40.0*time)

    for i, t in enumerate(time):
        controls[i] = controller.control(simulator.angvel, angvel_refs[i])
        simulator.update(controls[i], winds[i], flutters[i], timestep)
        angvels[i] = simulator.angvel

    figure = pyplot.figure()
    figure.suptitle("Angvel Control", fontsize=22)
    labels = ["x"]
    axis = None
    for i, l in enumerate(labels):
        axis = figure.add_subplot(len(labels), 1, i+1, sharex=axis, sharey=axis)
        axis.plot(time, angvels[:, i], color='k', label="actual")
        axis.plot(time, angvel_refs[:, i], color='g', label="desired")
        # axis.plot(time, controls[:, i], color='r', linestyle="--", linewidth=1, label="effort")
        axis.set_ylabel(l[0], fontsize=22)
        axis.grid(True)
    axis.set_xlabel("t", fontsize=22)
    axis.legend()
    pyplot.show()
