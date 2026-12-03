"""Offline ideal kinematic planner/tracker. No serial, camera or motor commands."""
import numpy as np
from pathlib import Path
D, B, T, SETTLE = .070, .140, .300, .350
R = .0825
INNER = .085725
KMAX = 2/B*(35-10)/(35+10)
GOAL = np.array([-.16, 0., 0.])  # pre-dock, assumed axle frame

def wrap(a): return (a+np.pi)%(2*np.pi)-np.pi

def clearance(x,y):
    # Distance from axle to ideal semicircular inner wall, minus robot radius.
    return np.where(x>=0,abs(np.hypot(x,y)-INNER),np.hypot(x,abs(y)-INNER))-R

def plan(start):
    u=np.linspace(0,1,1001)[:,None]; delta=GOAL[:2]-start[:2]; dist=np.linalg.norm(delta)
    if dist<.02 or start[0]>=GOAL[0]: raise ValueError('start must precede pre-dock')
    best=None
    for a in [.4,.6,.8,1.,1.2,1.5]:
      for b in [.4,.6,.8,1.,1.2,1.5]:
        p0=start[:2]; p3=GOAL[:2]; p1=p0+a*dist/3*np.array([np.cos(start[2]),np.sin(start[2])]); p2=p3-b*dist/3*np.array([1.,0.])
        p=(1-u)**3*p0+3*(1-u)**2*u*p1+3*(1-u)*u*u*p2+u**3*p3
        v=3*((1-u)**2*(p1-p0)+2*(1-u)*u*(p2-p1)+u*u*(p3-p2))
        acc=6*((1-u)*(p2-2*p1+p0)+u*(p3-2*p2+p1))
        speed=np.linalg.norm(v,axis=1)
        if min(speed)<1e-6: continue
        k=(v[:,0]*acc[:,1]-v[:,1]*acc[:,0])/speed**3
        if max(abs(k))>KMAX or min(clearance(*p.T))<.005 or max(p[:,0])>GOAL[0]+1e-9 or min(v[:,0])<=0: continue
        s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1))]
        cost=s[-1]+.005*np.sum((k[1:]**2+k[:-1]**2)*np.diff(s)/2)
        if best is None or cost<best[0]: best=(cost,np.column_stack((p,np.arctan2(v[:,1],v[:,0]),s,k)))
    if best is None: raise ValueError('No feasible sampled cubic path; reposition or expand planner')
    return best[1]

def track(start,path):
    left,right=np.meshgrid(np.arange(10,36),np.arange(10,36)); pairs=np.column_stack((left.ravel(),right.ravel()))
    v=pairs.mean(axis=1)*np.pi*D/60; w=(pairs[:,1]-pairs[:,0])*np.pi*D/(60*B)
    state=start.copy(); rows=[[0,*state,0,0,float(np.linalg.norm(state[:2]-GOAL[:2])),abs(wrap(state[2]))]]; idx=0; outcome='PULSE_LIMIT'
    for n in range(1,121):
        if np.linalg.norm(state[:2]-GOAL[:2])<=.008 and abs(wrap(state[2]))<=np.deg2rad(3): outcome='PRE_DOCK_REACHED'; break
        if state[0]>=GOAL[0]+.008: outcome='OVERSHOOT'; break
        idx+=np.argmin(np.linalg.norm(path[idx:,:2]-state[:2],axis=1)); remain=path[-1,3]-path[idx,3]
        refidx=np.searchsorted(path[:,3],path[idx,3]+min(.017,remain)); refidx=min(refidx,len(path)-1); ref=path[refidx]
        dtheta=w*T; ds=v*T; sinc=np.sinc(dtheta/(2*np.pi)); mid=state[2]+dtheta/2
        nxt=np.column_stack((state[0]+ds*sinc*np.cos(mid),state[1]+ds*sinc*np.sin(mid),wrap(state[2]+dtheta)))
        cost=np.sum((nxt[:,:2]-ref[:2])**2,axis=1)+.025**2*wrap(nxt[:,2]-ref[2])**2
        for frac in np.linspace(0,1,11):
            a=dtheta*frac; ss=ds*frac*np.sinc(a/(2*np.pi)); x=state[0]+ss*np.cos(state[2]+a/2); y=state[1]+ss*np.sin(state[2]+a/2)
            cost[clearance(x,y)<.005]=np.inf
        j=np.argmin(cost)
        if not np.isfinite(cost[j]): outcome='CLEARANCE_STOP'; break
        state=nxt[j]; rows.append([n*(T+SETTLE),*state,*pairs[j],np.linalg.norm(state[:2]-GOAL[:2]),abs(wrap(state[2]))])
    return np.array(rows),outcome

if __name__=='__main__':
    root=Path(__file__).resolve().parents[3]; out=root/'data/simulation'; out.mkdir(parents=True,exist_ok=True)
    cases=[[-.60,0,0],[-.60,-.11,np.deg2rad(25)],[-.60,.20,np.deg2rad(-20)],[-.60,-.20,np.deg2rad(-20)]]
    for i,case in enumerate(cases,1):
        start=np.array(case); p=plan(start); h,status=track(start,p)
        print(i,status,'pulses',len(h)-1,'error mm',round(h[-1,6]*1000,2),'yaw deg',round(np.rad2deg(h[-1,3]),2),'max curvature',round(max(abs(p[:,4])),3))
        np.savetxt(out/f'case{i}_path.csv',p,delimiter=',',header='x_m,y_m,yaw_rad,s_m,curvature_1_m',comments='')
        np.savetxt(out/f'case{i}_track.csv',h,delimiter=',',header='time_s,x_m,y_m,yaw_rad,rpm_L,rpm_R,goal_error_m,abs_yaw_rad',comments='')
