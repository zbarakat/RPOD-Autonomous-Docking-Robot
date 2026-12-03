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

# Shared navigation adapter for the supervised powered pulse.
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
    p=argparse.ArgumentParser(description="One supervised forward left-turn arc; no autonomous docking")
    p.add_argument('--port',default='/dev/ttyUSB0')
    p.add_argument('--arm',action='store_true',help='Explicitly permit one left 10 / right 15 RPM, 1000 ms pulse')
    a=p.parse_args()
    if not a.arm: p.error('No motion authorized. Use --arm only on a clear floor with supervision.')
    if input('Clear floor, Pololu ON, hands clear, ready to switch OFF? Type GO: ').strip()!='GO':
        print('Cancelled; no commands sent.'); return
    folder=Path.home()/'RPOD'/'control'/'logs'; folder.mkdir(parents=True,exist_ok=True)
    path=folder/('nav_turn_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.csv')
    events_path=path.with_suffix('.txt')
    with serial.Serial(a.port,115200,timeout=0.1,write_timeout=0.2) as ser, events_path.open('w') as events:
        pending=[]
        def send(cmd):
            events.write('TX '+cmd+'\n'); events.flush()
            ser.write((cmd+'\n').encode('ascii'))
        def read():
            line=ser.readline().decode('ascii',errors='replace').strip()
            if not line: return None
            if line.startswith(('FAULT','ERROR')): raise RuntimeError(line)
            v=parse_nav(line)
            if v is None:
                events.write('RX '+line+'\n'); events.flush(); pending.append(line)
            return v
        def sample():
            deadline=time.monotonic()+1
            while time.monotonic()<deadline:
                v=read()
                if v is not None: return v
            raise RuntimeError('NAV timeout')
        try:
            print('Waiting for powered bench firmware...',flush=True)
            deadline=time.monotonic()+12
            while time.monotonic()<deadline:
                read()
                if 'RPOD V5 POWERED BENCH; DISARMED' in pending and any(x.startswith('IMU_READY,') for x in pending): break
            else: raise RuntimeError('Correct firmware banner and IMU readiness not received')
            send('S'); deadline=time.monotonic()+2
            while time.monotonic()<deadline:
                read()
                if 'STOPPED' in pending: break
            else: raise RuntimeError('No initial STOPPED acknowledgment')
            print('Keep still. Warmup 60 seconds...',flush=True)
            last=sample(); t=time.monotonic()
            while time.monotonic()-t<60:
                v=sample(); interval(last,v); last=v
            print('Stationary bias calibration: 10 seconds...',flush=True)
            stationary=[last]; t=time.monotonic()
            while time.monotonic()-t<10:
                v=sample(); interval(stationary[-1],v); stationary.append(v)
            arr=np.array(stationary,dtype=float); rates=arr[:,10]*GYRO_SCALE
            if np.any(np.ptp(arr[:,2:4],axis=0)) or len(rates)<400 or np.std(rates,ddof=1)>math.radians(0.25):
                raise RuntimeError('Calibration not stationary; no pulse issued')
            bias=float(np.mean(rates)); print(f'Bias {math.degrees(bias):+.4f} deg/s',flush=True)
            ekf=RelativeEKF([0,0,0,bias],np.diag([0.,0.,0.,math.radians(0.1)**2]))
            last=stationary[-1]; initial=last; elapsed=0.; ey=0.; phase='PRE'; n=0; sent_at=None; done_at=None
            pending.clear()
            print('Recording. One left-turn arc in 3 seconds; keep clear.',flush=True)
            print('Output: '+str(path),flush=True)
            with path.open('w',newline='') as f:
                w=csv.writer(f); w.writerow(['elapsed_s','seq','t_us','countL','countR','ax','ay','az','temp','gx','gy','gz','dt_s','dl_m','dr_m','gyro_rad_s','x_m','y_m','yaw_rad','bias_rad_s','encoder_yaw_rad','Pxx','Pyy','Ppsi','Pbias','phase'])
                w.writerow([0,*last,0,0,0,last[10]*GYRO_SCALE,*ekf.x,0,*np.diag(ekf.P),phase])
                while elapsed<12:
                    v=sample(); dt,dl,dr,gyro=advance(ekf,last,v); elapsed+=dt; ey+=(dr-dl)/TRACK; last=v
                    if phase=='PRE' and (v[2:4]!=initial[2:4] or abs(gyro-bias)>math.radians(2)):
                        raise RuntimeError('Movement before pulse; cancelling')
                    if phase=='PRE' and elapsed>=3:
                        send('ARM'); phase='ARM'; sent_at=time.monotonic()
                    elif phase=='ARM' and 'ARMED ONE PULSE; 10 SEC' in pending:
                        send('V 10 15 1000'); phase='COMMAND'; sent_at=time.monotonic()
                    elif phase=='COMMAND' and 'START' in pending:
                        phase='RUN'; sent_at=time.monotonic()
                        print('START acknowledged',flush=True)
                    if phase in ('COMMAND','RUN') and 'DONE STOPPED' in pending:
                        phase='POST'; done_at=elapsed; send('S'); sent_at=time.monotonic()
                        print('DONE STOPPED acknowledged',flush=True)
                    if phase=='ARM' and time.monotonic()-sent_at>1: raise RuntimeError('ARM timeout')
                    if phase=='COMMAND' and time.monotonic()-sent_at>1: raise RuntimeError('START timeout')
                    if phase=='RUN' and time.monotonic()-sent_at>2: raise RuntimeError('DONE timeout')
                    if phase=='POST' and time.monotonic()-sent_at>1 and 'STOPPED' not in pending: raise RuntimeError('Final STOP acknowledgment missing')
                    w.writerow([elapsed,*v,dt,dl,dr,gyro,*ekf.x,ey,*np.diag(ekf.P),phase]); f.flush(); n+=1
                    if phase=='POST' and elapsed-done_at>=3 and 'STOPPED' in pending: break
                if phase!='POST' or 'STOPPED' not in pending: raise RuntimeError('Test incomplete')
            print(f'Saved {n+1} rows to {path}',flush=True)
            print('Events: '+str(events_path),flush=True)
            print(f'Final x={ekf.x[0]:+.4f} m y={ekf.x[1]:+.4f} m yaw={math.degrees(ekf.x[2]):+.3f} deg | encoder yaw={math.degrees(ey):+.3f} deg',flush=True)
            print(f'Encoder changes L={last[2]-initial[2]} R={last[3]-initial[3]}',flush=True)
        except KeyboardInterrupt:
            print('Interrupted. Partial files retained. Switch motor power OFF.',flush=True)
        finally:
            try: send('S')
            except Exception: print('STOP transmission failed: switch motor power OFF immediately.',flush=True)
            print('Switch Pololu board OFF. Stop transmission alone does not prove physical stop.',flush=True)

if __name__=='__main__': main()
