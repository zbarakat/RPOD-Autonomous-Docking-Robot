#!/usr/bin/env python3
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

# Read-only live adapter for the motion-locked NAV firmware.
import argparse
import csv
import time
from datetime import datetime
from pathlib import Path

M_PER_COUNT = math.pi * 0.070 / 1440
TRACK = 0.140
GYRO_SCALE = math.pi / (180 * 131)
# Measured short-term rate noise; other uncertainty parameters provisional.
GYRO_SIGMA = math.radians(0.0675)
BIAS_RW = math.radians(0.01)


def parse_nav(line):
    f = line.strip().split(',')
    if len(f) != 12 or f[0] != 'NAV':
        return None
    try:
        a = tuple(map(int, f[1:]))
    except ValueError:
        return None
    if not (0 <= a[0] < 2**32 and 0 <= a[1] < 2**32):
        return None
    return a


def interval(a, b):
    if (b[0]-a[0]) % (2**32) != 1:
        raise RuntimeError('NAV sequence discontinuity; stopping recording')
    dt = ((b[1]-a[1]) % (2**32))*1e-6
    if not 0.005 <= dt <= 0.1:
        raise RuntimeError(f'Unexpected NAV interval {dt:.6f} s')
    return dt


def advance(ekf, a, b):
    dt = interval(a, b)
    dl, dr = [((b[j]-a[j]+2**31) % 2**32-2**31)*M_PER_COUNT for j in (2,3)]
    ds = (dl+dr)/2
    gyro = (a[10]+b[10])*0.5*GYRO_SCALE
    # Conservative illustrative process noise, not validated covariance.
    sigma_ds = math.hypot(M_PER_COUNT/2, 0.05*abs(ds))
    ekf.predict(ds, gyro, dt, sigma_ds, GYRO_SIGMA*dt, BIAS_RW)
    return dt, dl, dr, gyro


def main():
    import serial
    p=argparse.ArgumentParser(description='Read-only RPOD v5 prediction and telemetry capture')
    p.add_argument('--port', default='/dev/ttyUSB0')
    p.add_argument('--warmup', type=float, default=60)
    p.add_argument('--seconds', type=float, default=50)
    a=p.parse_args()
    if not math.isfinite(a.seconds) or not math.isfinite(a.warmup) or not 5<=a.seconds<=600 or not 0<=a.warmup<=300:
        p.error('seconds 5..600; warmup 0..300')
    folder=Path.home()/'RPOD'/'control'/'logs'
    folder.mkdir(parents=True, exist_ok=True)
    path=folder/('nav_prediction_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.csv')
    with serial.Serial(a.port,115200,timeout=0.2) as ser:
        def sample():
            deadline=time.monotonic()+2
            while time.monotonic()<deadline:
                line=ser.readline().decode('ascii',errors='replace').strip()
                s=parse_nav(line)
                if s is not None: return s
                if line.startswith(('ERROR','IMU_ERROR')): raise RuntimeError(line)
            raise RuntimeError('No valid NAV packet in 2 seconds')
        # Allow Nano USB autoreset and wait for locked firmware banner.
        print('Waiting for motion-locked firmware banner...',flush=True)
        deadline=time.monotonic()+12
        locked=False
        while time.monotonic()<deadline:
            line=ser.readline().decode('ascii',errors='replace').strip()
            if 'MOTION LOCKED' in line:
                locked=True; break
        if not locked:
            raise RuntimeError('Motion-locked banner not seen; reconnect USB or reset Nano and retry')
        print(f'Keep robot still. Warmup {a.warmup:g} s...',flush=True)
        last=sample(); start=time.monotonic()
        while time.monotonic()-start<a.warmup:
            s=sample(); interval(last,s); last=s
        print('Stationary bias calibration: 10 seconds. Do not touch robot.',flush=True)
        stationary=[last]; start=time.monotonic()
        while time.monotonic()-start<10:
            s=sample(); interval(stationary[-1],s); stationary.append(s)
        arr=np.array(stationary,dtype=float)
        if np.any(np.ptp(arr[:,2:4],axis=0)!=0):
            raise RuntimeError('Encoders moved during calibration; retry stationary')
        rates=arr[:,10]*GYRO_SCALE
        if len(rates)<400 or np.std(rates,ddof=1)>math.radians(0.25):
            raise RuntimeError('Stationary gyro calibration not stable; retry')
        bias=float(np.mean(rates))
        print(f'Bias {math.degrees(bias):+.4f} deg/s; noise {math.degrees(np.std(rates,ddof=1)):.4f} deg/s',flush=True)
        ekf=RelativeEKF([0,0,0,bias],np.diag([0.,0.,0.,math.radians(0.1)**2]))
        last=stationary[-1]; elapsed=0.; enc_yaw=0.; n=0; report=5
        print(f'RECORDING {a.seconds:g} seconds. Initial pose is (0,0,0).',flush=True)
        print('Output: '+str(path),flush=True)
        with path.open('w',newline='') as f:
            w=csv.writer(f)
            w.writerow(['elapsed_s','seq','t_us','countL','countR','ax','ay','az','temp','gx','gy','gz','dt_s','dl_m','dr_m','gyro_rad_s','x_m','y_m','yaw_rad','bias_rad_s','encoder_yaw_rad','Pxx','Pyy','Ppsi','Pbias'])
            w.writerow([0,*last,0,0,0,last[10]*GYRO_SCALE,*ekf.x,0,*np.diag(ekf.P)])
            try:
                while elapsed<a.seconds:
                    s=sample(); dt,dl,dr,gyro=advance(ekf,last,s)
                    elapsed+=dt; enc_yaw+=(dr-dl)/TRACK
                    w.writerow([elapsed,*s,dt,dl,dr,gyro,*ekf.x,enc_yaw,*np.diag(ekf.P)])
                    last=s; n+=1
                    if elapsed>=report:
                        x,y,psi,_=ekf.x
                        print(f'{report:2d}s | x={x:+.3f} m y={y:+.3f} m yaw={math.degrees(psi):+.2f} deg | encoder yaw={math.degrees(enc_yaw):+.2f} deg',flush=True)
                        f.flush(); report+=5
            except KeyboardInterrupt:
                print('Stopped by user; partial recording retained.',flush=True)
            finally:
                print(f'Saved {n+1} rows to {path}',flush=True)
        print('Prediction only: no camera corrections, no motor commands.',flush=True)

if __name__=='__main__':
    main()
