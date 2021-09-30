#!/usr/bin/env python3
"""
Verification of various Jacobians for functions on SO3 represented as the unit-quaternions.
Quaternions here are stored as arrays [w, i, j, k] with w>0. (NOT the ROS TF convention).

"""
import numpy as np
npl = np.linalg
PI = np.pi

np.set_printoptions(suppress=True)

##################################################

def arbitrary():
    """
    Returns an arbitrary (reasonably random) unit-quaternion.

    """
    q = np.random.sample(4)
    q = q / npl.norm(q)
    if q[0] < 0: q = -q
    return q

def amod(v):
    """
    Maps the magnitude of a rotation-vector v onto [-PI, PI].

    """
    mag = npl.norm(v)
    if np.isclose(mag, 0.0): return np.zeros(3, float)
    return (np.mod(mag+np.pi, 2*np.pi) - np.pi) * v/mag

# For use in tests
arbq = arbitrary()
arbv = np.random.normal(0.0, 10.0, 3)
assert np.allclose(npl.norm(arbq), 1.0) and arbq.shape == (4,)

##################################################

def compose(ql, qr):
    """
    Returns the product of two quaternions as ql*qr.

    """
    return np.array([-ql[1]*qr[1] - ql[2]*qr[2] - ql[3]*qr[3] + ql[0]*qr[0],
                      ql[1]*qr[0] + ql[2]*qr[3] - ql[3]*qr[2] + ql[0]*qr[1],
                     -ql[1]*qr[3] + ql[2]*qr[0] + ql[3]*qr[1] + ql[0]*qr[2],
                      ql[1]*qr[2] - ql[2]*qr[1] + ql[3]*qr[0] + ql[0]*qr[3]], float)

def invert(q):
    """
    Returns the inverse of a unit-quaternion q.

    """
    return np.array([q[0], -q[1], -q[2], -q[3]], float)

def act(q, v):
    """
    Returns the transformation (rotation) of a vector v by a unit-quaternion q.

    """
    return compose(compose(q, np.insert(v, 0, 0.0)), invert(q))[1:]

# Test compose and invert
assert np.allclose(compose(arbq, invert(arbq)), [1.0, 0.0, 0.0, 0.0])

##################################################

def rotmat(q):
    """
    Returns the orthonormal matrix equivalent to the unit-quaternion q.

    """
    mag2 = np.dot(q, q)
    if np.isclose(mag2, 0): return np.identity(3, float)
    Q = (2.0/mag2)*np.outer(q, q)
    return np.array([[1.0-Q[2, 2]-Q[3, 3],     Q[1, 2]-Q[3, 0],     Q[1, 3]+Q[2, 0]],
                     [    Q[1, 2]+Q[3, 0], 1.0-Q[1, 1]-Q[3, 3],     Q[2, 3]-Q[1, 0]],
                     [    Q[1, 3]-Q[2, 0],     Q[2, 3]+Q[1, 0], 1.0-Q[1, 1]-Q[2, 2]]], float)

def crossmat(v):
    """
    Returns the skew-symmetric matrix representation of a given rotation-vector v.

    """
    return np.array([[  0.0 , -v[2]  ,  v[1] ],
                     [ v[2] ,   0.0  , -v[0] ],
                     [-v[1] ,  v[0]  ,   0.0 ]])

# Test rotmat and act
assert np.allclose(rotmat(arbq).T.dot(rotmat(arbq)), np.identity(3, float))
assert np.allclose(rotmat(arbq).dot(arbv), act(arbq, arbv))

##################################################

def exp(v):
    """
    Returns the unit-quaternion corresponding to a rotation-vector v.

    """
    mag = npl.norm(v)
    if np.isclose(mag, 0): return np.array([1, 0, 0, 0], float)
    angle_by_2 = np.mod(mag, 2*PI) / 2
    axis = np.divide(v, mag)
    return np.insert(np.sin(angle_by_2)*axis, 0, np.cos(angle_by_2))

def log(q):
    """
    Returns a rotation-vector corresponding to a unit-quaternion q.

    """
    vnorm = npl.norm(q[1:])
    if np.isclose(vnorm, 0): return np.zeros(3, float)
    if q[0] < 0: q = -q
    qnorm = npl.norm(q)
    return 2*np.arccos(q[0]/qnorm)*(q[1:]/vnorm)

# Test exp and log
assert np.allclose(exp(log(arbq)), arbq)
assert np.allclose(exp([0.0, 0.0, PI/2.0]),
                   [np.sqrt(2.0)/2.0, 0.0, 0.0, np.sqrt(2.0)/2.0])
assert np.allclose(exp([PI, 0.0, 0.0]),
                   [0.0, 1.0, 0.0, 0.0])

##################################################

def xplus(q, v):
    """
    Generalized "box-plus" operator for Lie groups.

    """
    return compose(q, exp(v))

def xminus(ql, qr):
    """
    Generalized "box-minus" operator for Lie groups (ql-qr).

    """
    return log(compose(invert(qr), ql))

# Test xplus and xminus
assert np.allclose(xminus(xplus(arbq, arbv), arbq), amod(arbv))

##################################################

def dv2_dv1(f, v1, eps):
    """
    Finite-difference of f : V -> V.

    """
    return np.column_stack([(f(v1+eps*d) - f(v1)) / eps for d in np.identity(3, float)])

def dq_dv(f, v, eps):
    """
    Lie-algebraic finite-difference of f : V -> SO3.

    """
    return np.column_stack([xminus(f(v+eps*d), f(v)) / eps for d in np.identity(3, float)])

def dv_dq(f, q, eps):
    """
    Lie-algebraic finite-difference of f : SO3 -> V.

    """
    return np.column_stack([(f(xplus(q, eps*d)) - f(q)) / eps for d in np.identity(3, float)])

def dq2_dq1(f, q1, eps):
    """
    Lie-algebraic finite-difference of f : SO3 -> SO3.

    """
    return np.column_stack([xminus(f(xplus(q1, eps*d)), f(q1)) / eps for d in np.identity(3, float)])

# For use in tests
eps = 1e-6

##################################################

def integrate(q, v, dt):
    """
    Integrates an SO3 trajectory currently at q forward by dt
    time under constant angular velocity v.

    """
    return compose(q, exp(v*dt))

def d_dq_integrate(q, v, dt):
    """
    Analytical derivative of integrate with respect to q.

    """
    return rotmat(exp(v*dt)).T

def d_dv_integrate(q, v, dt):
    """
    Analytical derivative of integrate with respect to v.

    """
    return np.diag([dt]*3)

# For use in tests
dt = 0.08

# Test Jacobians of integrate
# print("==============")
# print("d_dq_integrate")
# print("====")
analytical = d_dq_integrate(arbq, arbv, dt)
numerical = dq2_dq1(lambda q: integrate(q, arbv, dt), arbq, eps)
assert np.allclose(analytical, numerical, rtol=5e-4) and np.all(np.sign(analytical) == np.sign(numerical))
# print("Analytical\n", analytical)
# print("Numerical\n", numerical)
# print("==============")
# print("d_dv_integrate")
# print("====")
analytical = d_dv_integrate(arbq, arbv, dt)
numerical = dq_dv(lambda v: integrate(arbq, v, dt), arbv, eps)
assert np.allclose(analytical, numerical, atol=0.1) and np.all(np.sign(np.diag(analytical)) == np.sign(np.diag(numerical)))
# print("Analytical\n", analytical)
# print("Numerical\n", numerical)
# print("==============")

##################################################

def d_dq_act(q, v):
    """
    Analytical derivative of act with respect to q.

    """
    return -rotmat(q).dot(crossmat(v))

def d_dv_act(q, v):
    """
    Analytical derivative of act with respect to v.

    """
    return rotmat(q)

# Test Jacobians of act
# print("==============")
# print("d_dq_act")
# print("====")
analytical = d_dq_act(arbq, arbv)
numerical = dv_dq(lambda q: act(q, arbv), arbq, eps)
assert np.allclose(analytical, numerical, rtol=5e-4)
# print("Analytical\n", analytical)
# print("Numerical\n", numerical)
# print("==============")
# print("d_dv_act")
# print("====")
analytical = d_dv_act(arbq, arbv)
numerical = dv2_dv1(lambda v: act(arbq, v), arbv, eps)
assert np.allclose(analytical, numerical, rtol=5e-4)
# print("Analytical\n", analytical)
# print("Numerical\n", numerical)
# print("==============")

##################################################

def d_dq_invert(q):
    """
    Analytical derivative of invert with respect to q.

    """
    return -rotmat(q)

# Test Jacobians of invert
# print("==============")
# print("d_dq_invert")
# print("====")
analytical = d_dq_invert(arbq)
numerical = dq2_dq1(invert, arbq, eps)
assert np.allclose(analytical, numerical, rtol=5e-4)
# print("Analytical\n", analytical)
# print("Numerical\n", numerical)
# print("==============")

##################################################

def acti(q, v):
    return act(invert(q), v)

def d_dq_acti(q, v):
    """
    Analytical derivative of act(q^-1, v) with respect to q.

    """
    return crossmat(act(invert(q), v))
    # Equivalently
    # R = rotmat(q)
    # return R.T.dot(crossmat(v)).dot(R)

# Test Jacobians of acti
# print("==============")
# print("d_dq_acti")
# print("====")
analytical = d_dq_acti(arbq, arbv)
numerical = dv_dq(lambda q: acti(q, arbv), arbq, eps)
assert np.allclose(analytical, numerical, rtol=1e-3)
# print("Analytical\n", np.round(analytical, 3))
# print("Numerical\n", np.round(numerical, 3))
# print("==============")

##################################################

# Test full 6DOF dynamical model

class State:
    n = 24
    POS_X, POS_Y, POS_Z = 0, 1, 2
    VEL_X, VEL_Y, VEL_Z = 3, 4, 5
    ACCEL_X, ACCEL_Y, ACCEL_Z = 6, 7, 8
    ORI_X, ORI_Y, ORI_Z = 9, 10, 11
    ANGVEL_X, ANGVEL_Y, ANGVEL_Z = 12, 13, 14
    BIAS_ACCEL_X, BIAS_ACCEL_Y, BIAS_ACCEL_Z = 15, 16, 17
    BIAS_ANGVEL_X, BIAS_ANGVEL_Y, BIAS_ANGVEL_Z = 18, 19, 20
    WIND_X, WIND_Y, WIND_Z = 21, 22, 23
    def __init__(self, arbitrary=False):
        if arbitrary: init = lambda: 20*(np.random.sample(3)-0.5)
        else: init = lambda: np.zeros(3, float)
        self.pos = init()  # position in world-coordinates of the body-origin
        self.vel = init()  # velocity in body-coordinates of the body-origin relative to the world-frame
        self.accel = init()  # acceleration in body-coordinates of the body-origin relative to the world-frame
        self.ori = exp(init())  # orientation of body-coordinates relative to world-coordinates
        self.angvel = init()  # angular velocity in body-coordinates of the body-frame relative to the world-frame
        self.bias_accel = init()  # bias of the inertial acceleration information source
        self.bias_angvel = init()  # bias of the inertial angular velocity information source
        self.wind = init()  # velocity in world-coordinates of the local wind relative to the world-frame
        ### not really state, just here for convenience
        self.input_accel = init()  # accelerometer reading
        self.input_angvel = init()  # gyroscope reading
        self.input_accel_ori = exp(init())  # orientation of accelerometer-coordinates relative to body-coordinates
        self.input_angvel_ori = exp(init())  # orientation of gyroscope-coordinates relative to body-coordinates
        ###
    def xplus(self, d):
        result = State()
        result.pos         = self.pos         + d[self.POS_X:self.POS_Z+1]
        result.vel         = self.vel         + d[self.VEL_X:self.VEL_Z+1]
        result.accel       = self.accel       + d[self.ACCEL_X:self.ACCEL_Z+1]
        result.ori         = compose(self.ori , exp(d[self.ORI_X:self.ORI_Z+1]))
        result.angvel      = self.angvel      + d[self.ANGVEL_X:self.ANGVEL_Z+1]
        result.bias_accel  = self.bias_accel  + d[self.BIAS_ACCEL_X:self.BIAS_ACCEL_Z+1]
        result.bias_angvel = self.bias_angvel + d[self.BIAS_ANGVEL_X:self.BIAS_ANGVEL_Z+1]
        result.wind        = self.wind        + d[self.WIND_X:self.WIND_Z+1]
        ### again just convenience
        result.input_accel = self.input_accel.copy()
        result.input_angvel = self.input_angvel.copy()
        result.input_accel_ori = self.input_accel_ori.copy()
        result.input_angvel_ori = self.input_angvel_ori.copy()
        ###
        return result
    def xminus(self, other):
        return np.concatenate((self.pos - other.pos,
                               self.vel - other.vel,
                               self.accel - other.accel,
                               log(compose(invert(other.ori), self.ori)),
                               self.angvel - other.angvel,
                               self.bias_accel - other.bias_accel,
                               self.bias_angvel - other.bias_angvel,
                               self.wind - other.wind))
    def print(self, res=3):
        print("====")
        print("        pos:", np.round(self.pos, res))
        print("        vel:", np.round(self.vel, res))
        print("      accel:", np.round(self.accel, res))
        print("        ori:", np.round(self.ori, res))
        print("     angvel:", np.round(self.angvel, res))
        print(" bias_accel:", np.round(self.bias_accel, res))
        print("bias_angvel:", np.round(self.bias_angvel, res))
        print("       wind:", np.round(self.wind, res))
        print("====")

g = np.array([0, 0, -9.81])
def evolve(old, dt):
    new = State()
    new.pos    = old.pos + act(old.ori, dt*old.vel + 0.5*dt**2*old.accel)
    new.vel    = old.vel + dt*old.accel
    new.accel  = act(old.input_accel_ori, old.input_accel - old.bias_accel) + act(invert(old.ori), g) - np.cross(old.angvel, old.vel)# - earth - levers
    new.ori    = compose(old.ori, exp(dt*old.angvel))
    new.angvel = act(old.input_angvel_ori, old.input_angvel - old.bias_angvel)# - earth
    new.bias_accel  = old.bias_accel.copy()
    new.bias_angvel = old.bias_angvel.copy()
    new.wind        = old.wind.copy()
    ### again just convenience
    new.input_accel      = old.input_accel.copy()
    new.input_angvel     = old.input_angvel.copy()
    new.input_accel_ori  = old.input_accel_ori.copy()
    new.input_angvel_ori = old.input_angvel_ori.copy()
    ###
    return new

def dnew_dold(old, dt):
    jac = np.zeros((State.n, State.n), float)

    jac[State.POS_X:State.POS_Z+1, State.POS_X:State.POS_Z+1] = np.identity(3)
    jac[State.POS_X:State.POS_Z+1, State.VEL_X:State.VEL_Z+1] = rotmat(old.ori)*dt
    jac[State.POS_X:State.POS_Z+1, State.ACCEL_X:State.ACCEL_Z+1] = rotmat(old.ori)*0.5*dt**2
    jac[State.POS_X:State.POS_Z+1, State.ORI_X:State.ORI_Z+1] = -rotmat(old.ori).dot(crossmat(dt*old.vel + 0.5*dt**2*old.accel))

    jac[State.VEL_X:State.VEL_Z+1, State.VEL_X:State.VEL_Z+1] = np.identity(3)
    jac[State.VEL_X:State.VEL_Z+1, State.ACCEL_X:State.ACCEL_Z+1] = dt*np.identity(3)

    jac[State.ACCEL_X:State.ACCEL_Z+1, State.VEL_X:State.VEL_Z+1] = -crossmat(old.angvel)
    jac[State.ACCEL_X:State.ACCEL_Z+1, State.ORI_X:State.ORI_Z+1] = crossmat(act(invert(old.ori), g))
    jac[State.ACCEL_X:State.ACCEL_Z+1, State.ANGVEL_X:State.ANGVEL_Z+1] = crossmat(old.vel)
    jac[State.ACCEL_X:State.ACCEL_Z+1, State.BIAS_ACCEL_X:State.BIAS_ACCEL_Z+1] = -rotmat(old.input_accel_ori)

    jac[State.ORI_X:State.ORI_Z+1, State.ORI_X:State.ORI_Z+1] = rotmat(exp(dt*old.angvel)).T
    jac[State.ORI_X:State.ORI_Z+1, State.ANGVEL_X:State.ANGVEL_Z+1] = dt*np.identity(3)

    jac[State.ANGVEL_X:State.ANGVEL_Z+1, State.BIAS_ANGVEL_X:State.BIAS_ANGVEL_Z+1] = -rotmat(old.input_angvel_ori)

    jac[State.BIAS_ACCEL_X:State.BIAS_ACCEL_Z+1, State.BIAS_ACCEL_X:State.BIAS_ACCEL_Z+1] = np.identity(3)
    jac[State.BIAS_ANGVEL_X:State.BIAS_ANGVEL_Z+1, State.BIAS_ANGVEL_X:State.BIAS_ANGVEL_Z+1] = np.identity(3)
    jac[State.WIND_X:State.WIND_Z+1, State.WIND_X:State.WIND_Z+1] = np.identity(3)

    return jac

def approx_dnew_dold(old, dt):
    nominal = evolve(old, dt)
    return np.column_stack([evolve(old.xplus(eps*d), dt).xminus(nominal) / eps for d in np.identity(State.n, float)])

old = State(arbitrary=True)
new = evolve(old, dt)
analytical = dnew_dold(old, dt)
numerical = approx_dnew_dold(old, dt)

for wrong in zip(*np.where(abs(analytical - numerical) > 1e-3)):
    assert np.isclose(analytical[wrong], numerical[wrong], atol=0.1)

##################################################

print("Verified!")
