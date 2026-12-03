"""Experimental offline planar EKF; no camera, serial or actuator dependencies.
State: target-frame robot axle midpoint x,y [m], yaw psi [rad], gyro bias [rad/s].
Inputs: signed encoder forward increment ds [m], mean body yaw rate [rad/s].
Observation: independently transformed camera robot pose [m,m,rad].
Positive yaw is counterclockwise. No raw camera/IMU frame assumptions here.
"""
import math
import numpy as np


def wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


def motion(x, ds, gyro, dt):
    """Midpoint integration; suitable for small, synchronized intervals."""
    theta = (gyro - x[3]) * dt
    a = x[2] + theta / 2
    y = np.array(x, dtype=float, copy=True)
    y[0] += ds * math.cos(a)
    y[1] += ds * math.sin(a)
    y[2] = wrap(y[2] + theta)
    return y


def jacobians(x, ds, gyro, dt):
    """F=df/dx, G=df/d[ds, integrated gyro angle]."""
    a = x[2] + (gyro - x[3]) * dt / 2
    c, s = math.cos(a), math.sin(a)
    F = np.eye(4)
    F[0, 2], F[1, 2] = -ds*s, ds*c
    F[0, 3], F[1, 3], F[2, 3] = ds*s*dt/2, -ds*c*dt/2, -dt
    G = np.array([[c, -ds*s/2], [s, ds*c/2], [0, 1], [0, 0]])
    return F, G


def covariance(matrix, n, positive=False):
    a = np.array(matrix, dtype=float, copy=True)
    if a.shape != (n, n) or not np.all(np.isfinite(a)) or not np.allclose(a, a.T, atol=1e-12, rtol=1e-9):
        raise ValueError('Invalid covariance shape, symmetry or values')
    eig = np.linalg.eigvalsh(a)
    if (positive and eig[0] <= 0) or eig[0] < -1e-12:
        raise ValueError('Invalid covariance eigenvalues')
    return (a+a.T)/2


class RelativeEKF:
    def __init__(self, x0, P0):
        self.x = np.array(x0, dtype=float, copy=True)
        if self.x.shape != (4,) or not np.all(np.isfinite(self.x)):
            raise ValueError('Expected four finite initial states')
        self.x[2] = wrap(self.x[2])
        self.P = covariance(P0, 4)

    def predict(self, ds, gyro, dt, sigma_ds, sigma_dtheta, sigma_bias_rw):
        """Noise arguments: std of distance increment [m], angle increment [rad],
        bias random-walk intensity [rad/s/sqrt(s)]. Caller must calibrate them.
        Bias diffusion is approximated as a discrete end-of-step perturbation.
        """
        if not all(map(math.isfinite, (ds,gyro,dt,sigma_ds,sigma_dtheta,sigma_bias_rw))) or dt <= 0 or min(sigma_ds,sigma_dtheta,sigma_bias_rw) < 0:
            raise ValueError('Invalid prediction inputs')
        F, G = jacobians(self.x, ds, gyro, dt)
        Q = G @ np.diag([sigma_ds**2, sigma_dtheta**2]) @ G.T
        Q[3,3] += sigma_bias_rw**2 * dt
        self.x = motion(self.x, ds, gyro, dt)
        P = F @ self.P @ F.T + Q
        self.P = (P+P.T)/2
        return self.x.copy()

    def update_camera(self, pose, R, gate=11.345):
        """3-DOF pose update; default 99% chi-square threshold (3 DOF).
        Returns accepted flag and normalized innovation squared (NIS).
        R is covariance of the already transformed target-frame robot pose.
        """
        z = np.asarray(pose, dtype=float)
        if z.shape != (3,) or not np.all(np.isfinite(z)) or not math.isfinite(gate) or gate <= 0:
            raise ValueError('Invalid camera pose or gate')
        R = covariance(R, 3, positive=True)
        H = np.eye(4)[:3]
        residual = z - self.x[:3]
        residual[2] = wrap(residual[2])
        S = H @ self.P @ H.T + R
        nis = float(residual @ np.linalg.solve(S, residual))
        if nis > gate:
            return False, nis
        K = np.linalg.solve(S, H @ self.P).T
        self.x += K @ residual
        self.x[2] = wrap(self.x[2])
        A = np.eye(4) - K @ H
        P = A @ self.P @ A.T + K @ R @ K.T
        self.P = (P+P.T)/2
        return True, nis
