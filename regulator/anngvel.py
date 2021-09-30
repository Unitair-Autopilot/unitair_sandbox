#!/usr/bin/env python3
"""
Testing out neural adaptive control for aerial angular velocity tracking.

"""
from autograd import numpy as np, grad  # https://github.com/HIPS/autograd

##################################################

class FeedforwardNeuralNetwork:
    def __init__(self, dimensions, stdev0=1e-6):
        self.parameters = [(np.random.normal(0.0, stdev0, size=(outdim, indim)),
                            np.random.normal(0.0, stdev0, size=outdim))
                           for indim, outdim in zip(dimensions[:-1], dimensions[1:])]
        self._de = grad(self._e)

    def predict(self, inputs):
        return self._f(self.parameters, inputs)

    def correct(self, inputs, dual, step):
        gradients = self._de(self.parameters, inputs, dual)
        for (W, b), (dW, db) in zip(self.parameters, gradients):
            W -= step*dW
            b -= step*db

    def _f(self, parameters, inputs):
        for W, b in parameters:
            outputs = np.dot(W, inputs) + b
            inputs = np.tanh(outputs)
        return outputs

    def _e(self, parameters, inputs, dual):
        return np.dot(dual, self._f(parameters, inputs))

##################################################

class AngvelController:
    def __init__(self, inertia, feedback_gains, adaptation_gains, hidden_dimensions):
        self.inertia = np.array(inertia, dtype=float)
        self.inertia_inv = np.linalg.inv(self.inertia)
        self.feedback_gains = np.array(feedback_gains, dtype=float)
        self.adaptation_gains = np.array(adaptation_gains, dtype=float)
        self.predictor = FeedforwardNeuralNetwork([6]+hidden_dimensions+[3])

    def control(self, angvel, angvel_ref, angaccel_ref, aerovel, timestep):
        error = np.subtract(angvel_ref, angvel)
        state = np.concatenate((angvel, aerovel))
        dual = (self.adaptation_gains*error).dot(self.inertia_inv)
        self.predictor.correct(state, dual, timestep)
        feedback = self.inertia.dot(angaccel_ref + self.feedback_gains*error)
        feedforward = np.cross(angvel, self.inertia.dot(angvel)) - self.predictor.predict(state)
        return feedback + feedforward

##################################################

class AttitudeSimulator:
    def __init__(self, attitude0, angvel0, inertia, center, lindrag, angdrag, wind):
        self.attitude = np.array(attitude0, dtype=float)
        self.angvel = np.array(angvel0, dtype=float)
        self.inertia = np.array(inertia, dtype=float)
        self.inertia_inv = np.linalg.inv(self.inertia)
        self.center = np.array(center, dtype=float)
        self.lindrag = np.array(lindrag, dtype=float)
        self.angdrag = np.array(angdrag, dtype=float)
        self.wind = np.array(wind, dtype=float)
        self.aerovel = np.zeros(3, dtype=float)

    def update(self, control, timestep):
        self.aerovel = self._rotate(self._invert(self.attitude), -self.wind)
        dist = np.cross(self.center, self.lindrag*np.abs(self.aerovel)*self.aerovel) - self.angdrag*self.angvel
        angaccel = self.inertia_inv.dot(control + dist - np.cross(self.angvel, self.inertia.dot(self.angvel)))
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
    from matplotlib import pyplot  # https://matplotlib.org/

    attitude0 = [1.0, 0.0, 0.0, 0.0]
    angvel0 = [0.0, 0.0, 0.0]

    inertia = [[ 0.084314190,-0.000311527,-0.000780425],
               [-0.000311527, 0.061676423, 0.000016117],
               [-0.000780425, 0.000016117, 0.143994168]]
    # inertia = [[ 0.01, 0.001, 0.002],
    #            [0.001,  0.02, 0.003],
    #            [0.002, 0.003,  0.03]]

    center = [0.02, 0.0, 0.0]
    lindrag = [0.1, 1.0, 5.0]
    angdrag = [0.5, 0.5, 0.5]
    wind = [10.0, 1.0, 0.0]
    simulator = AttitudeSimulator(attitude0, angvel0, inertia, center, lindrag, angdrag, wind)

    feedback_gains = [10.0]*3
    adaptation_gains = [1.0]*3
    hidden_dimensions = []
    controller = AngvelController(inertia, feedback_gains, adaptation_gains, hidden_dimensions)

    timestep = 0.005
    time = np.arange(0.0, 5.0, timestep)

    angvel_refs = np.column_stack((np.sin(2.0*time), 2.0*np.sin(3.0*time), np.zeros_like(time)))
    angaccel_refs = np.gradient(angvel_refs, timestep, axis=0)

    angvels = np.zeros((len(time), 3), dtype=float)
    controls = np.zeros((len(time), 3), dtype=float)

    for i, t in enumerate(time):
        controls[i] = controller.control(simulator.angvel, angvel_refs[i], angaccel_refs[i], simulator.aerovel, timestep)
        simulator.update(controls[i], timestep)
        angvels[i] = simulator.angvel

    figure = pyplot.figure()
    figure.suptitle("Angvel Control", fontsize=22)
    axis = None
    for i, l in enumerate(["x", "y", "z"]):
        axis = figure.add_subplot(3, 1, i+1, sharex=axis, sharey=axis)
        axis.plot(time, angvels[:, i], color='k', label="actual")
        axis.plot(time, angvel_refs[:, i], color='g', label="desired")
        axis.plot(time, controls[:, i], color='r', linestyle="--", linewidth=1, label="effort")
        axis.set_ylabel(l[0], fontsize=22)
        axis.grid(True)
    axis.set_xlabel("t", fontsize=22)
    axis.legend()
    pyplot.show()
