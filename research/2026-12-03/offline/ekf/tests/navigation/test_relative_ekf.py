"""Repeatable synthetic tests only; run from any working directory."""
import sys
from pathlib import Path
import unittest
import math
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'software/raspberry-pi/navigation'))
from relative_ekf import RelativeEKF, motion, jacobians, wrap


class Tests(unittest.TestCase):
    def test_jacobians(self):
        x = np.array([0.1,-0.2,0.7,0.03]); ds, gyro, dt = .012,.5,.05
        F,G = jacobians(x,ds,gyro,dt)
        eps = 1e-6
        Fnum = np.column_stack([(motion(x+e,ds,gyro,dt)-motion(x-e,ds,gyro,dt))/(2*eps) for e in eps*np.eye(4)])
        Gnum = np.column_stack([(motion(x,ds+eps,gyro,dt)-motion(x,ds-eps,gyro,dt))/(2*eps), (motion(x,ds,gyro+eps/dt,dt)-motion(x,ds,gyro-eps/dt,dt))/(2*eps)])
        np.testing.assert_allclose(F,Fnum,atol=1e-8)
        np.testing.assert_allclose(G,Gnum,atol=1e-8)

    def test_angle_wrap(self):
        f = RelativeEKF([0,0,math.pi-.01,0],np.eye(4)*.01)
        accepted,nis = f.update_camera([0,0,-math.pi+.01],np.eye(3)*.001)
        self.assertTrue(accepted); self.assertLess(nis,1)
        self.assertLess(abs(wrap(f.x[2]-(-math.pi+.01))),.02)

    def test_gate(self):
        f = RelativeEKF([0,0,0,0],np.eye(4)*.001)
        before = f.x.copy(); P = f.P.copy()
        accepted,nis = f.update_camera([10,10,0],np.eye(3)*.001)
        self.assertFalse(accepted); self.assertGreater(nis,11.345)
        np.testing.assert_array_equal(f.x,before); np.testing.assert_array_equal(f.P,P)

    def test_dropout(self):
        f = RelativeEKF([0,0,0,0],np.diag([.01,.01,.001,.001]))
        prior = f.P[2,2]
        for _ in range(100): f.predict(.001,0,.05,.0002,.001,.0001)
        self.assertGreater(f.P[2,2],prior)
        self.assertGreaterEqual(np.linalg.eigvalsh(f.P).min(),-1e-12)

    def test_synthetic_fusion(self):
        rng = np.random.default_rng(44)
        dt=.05; sigma_ds=.0002; sigma_dtheta=.0008; bias=.025
        R=np.diag([.005**2,.005**2,math.radians(1)**2])
        truth=np.array([-.6,.1,-.3,0.]); dead=truth.copy()
        f=RelativeEKF(truth,np.diag([.005**2,.005**2,.02**2,.05**2]))
        errs=[]; accepted=0; count=0
        for k in range(240):
            ds=.04*dt; omega=.2*math.sin(k*dt*.6)
            truth=motion(truth,ds,omega,dt)
            measured_ds=ds+rng.normal(0,sigma_ds)
            gyro=omega+bias+rng.normal(0,sigma_dtheta)/dt
            dead=motion(dead,measured_ds,gyro,dt)
            f.predict(measured_ds,gyro,dt,sigma_ds,sigma_dtheta,.0001)
            if k%10==0 and k<160:  # last ~4 s without camera
                count+=1
                ok,_=f.update_camera(truth[:3]+rng.multivariate_normal(np.zeros(3),R),R)
                accepted+=ok
            errs.append((np.linalg.norm(f.x[:2]-truth[:2]),np.linalg.norm(dead[:2]-truth[:2])))
        rms=np.sqrt(np.mean(np.square(errs),axis=0))
        print(f'\nSynthetic only: camera accepted {accepted}/{count}; position RMSE EKF={rms[0]*100:.3f} cm, uncorrected gyro+encoder={rms[1]*100:.3f} cm; estimated gyro bias={f.x[3]:.5f} rad/s (true {bias:.5f})')
        self.assertLess(rms[0],rms[1]); self.assertLess(abs(f.x[3]-bias),.015)
        self.assertGreaterEqual(np.linalg.eigvalsh(f.P).min(),-1e-12)

if __name__=='__main__': unittest.main(verbosity=2)
