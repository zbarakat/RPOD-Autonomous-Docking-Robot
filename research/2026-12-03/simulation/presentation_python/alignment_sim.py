"""Offline pre-dock simulation; no hardware interfaces. All noise assumed."""
import numpy as np
from pathlib import Path
import csv
from relative_ekf import RelativeEKF, motion, wrap
from guidance_offline import D,B,T,SETTLE,GOAL,plan,clearance
MPC=np.pi*D/1440
R=np.diag([.005**2,.005**2,np.deg2rad(1)**2])
L,U=np.meshgrid(np.arange(10,36),np.arange(10,36)); pairs=np.c_[L.ravel(),U.ravel()]
v=pairs.mean(axis=1)*np.pi*D/60; w=(pairs[:,1]-pairs[:,0])*np.pi*D/(60*B)
cases=np.array([[-.6,0,0],[-.6,-.11,np.deg2rad(25)],[-.6,.2,np.deg2rad(-20)],[-.6,-.2,np.deg2rad(-20)]])
def advance(x,ds,a):
    s=ds*np.sinc(a/(2*np.pi)); return np.stack((x[0]+s*np.cos(x[2]+a/2),x[1]+s*np.sin(x[2]+a/2),wrap(x[2]+a)),axis=-1)
def run(start,mode,seed,heading_weight=.025,terminal_weight=None):
    rng=np.random.default_rng(seed); noise=rng.normal(size=(3961,5)); slip=rng.normal(size=(120,2))
    initial=start+np.sqrt(np.diag(R))*noise[0,:3]; p=plan(initial)
    f=RelativeEKF([*initial,0],np.diag([.005**2,.005**2,np.deg2rad(1)**2,.05**2])); dead=np.array([*initial,0.]); true=start.copy()
    cum=np.zeros(2); last=cum.copy(); idx=tick=accepted=attempted=0; t=0.; bias=.025; cutoff=False; loss=np.nan; status='PULSE_LIMIT'; mc=float(clearance(*true[:2])); rows=[]
    def record(rpm,cam):
        e=f.x if mode=='EKF' else dead
        rows.append([t,*true,*e[:3],e[3],*rpm,cam,*(np.sqrt(np.maximum(np.diag(f.P),0)) if mode=='EKF' else [np.nan]*4)])
    record([0,0],0)
    for n in range(120):
        x=(f.x if mode=='EKF' else dead)[:3]
        if np.linalg.norm(x[:2]-GOAL[:2])<=.008 and abs(wrap(x[2]))<=np.deg2rad(3): status='ESTIMATED_REACHED'; break
        if x[0]>=GOAL[0]+.008: status='ESTIMATED_OVERSHOOT'; break
        idx+=np.argmin(np.linalg.norm(p[idx:,:2]-x[:2],axis=1)); ref=p[min(np.searchsorted(p[:,3],min(p[idx,3]+.017,p[-1,3])),len(p)-1)]
        nx=advance(x,v*T,w*T); hw=heading_weight if terminal_weight is None else heading_weight+(terminal_weight-heading_weight)*np.clip(1-(GOAL[0]-x[0])/.10,0,1); cost=np.sum((nx[:,:2]-ref[:2])**2,axis=1)+hw**2*wrap(nx[:,2]-ref[2])**2
        for z in np.linspace(0,1,11):
            sub=advance(x,v*T*z,w*T*z); cost[clearance(sub[:,0],sub[:,1])<.005]=np.inf
        j=np.argmin(cost)
        if not np.isfinite(cost[j]): status='ESTIMATED_CLEARANCE_STOP'; break
        rpm=pairs[j]
        for k,dt in enumerate([.02]*32+[.01]):
            tick+=1; t+=dt; z=noise[tick]; active=k<15
            wheel=(rpm*np.pi*D/60*dt*np.array([.98,1.02])) if active else np.zeros(2)
            ground=wheel*np.clip(.975+.025*slip[n],.85,1.05); a=(ground[1]-ground[0])/B
            true=advance(true,ground.mean(),a); mc=min(mc,float(clearance(*true[:2])))
            cum+=wheel/MPC; counts=np.rint(cum); ds=(counts-last).mean()*MPC; last=counts
            bias+=.0002*np.sqrt(dt)*z[3]; gyro=a/dt+bias+.008*z[4]
            if mode=='EKF': f.predict(ds,gyro,dt,.00012+abs(ds)*.04,.008*dt,.0002)
            dead=motion(dead,ds,gyro,dt)
            if not cutoff and true[0]>=-.30: cutoff=True; loss=t
            cam=0
            if mode=='EKF' and tick%10==0 and not cutoff:
                pose=true+np.sqrt(np.diag(R))*z[:3]
                if tick%70==0: pose+=np.array([.05,-.05,.15])
                ok,_=f.update_camera(pose,R); accepted+=int(ok); attempted+=1; cam=1 if ok else -1
            record(rpm if active else [0,0],cam)
            if mc<=0: status='TRUE_CLEARANCE_VIOLATION'; break # simulation oracle only
        if status=='TRUE_CLEARANCE_VIOLATION': break
    h=np.array(rows); error=np.linalg.norm(h[:,1:3]-h[:,4:6],axis=1); final=np.linalg.norm(true[:2]-GOAL[:2]); yaw=np.rad2deg(wrap(true[2])); success=final<=.008 and abs(yaw)<=3 and mc>0
    return p,h,[mode,seed,status,int(success),1000*final,1000*true[1],yaw,1000*np.sqrt(np.mean(error**2)),1000*mc,accepted,attempted,loss]

def main():
    import matplotlib; matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    out=Path(__file__).resolve().parent/'results'; out.mkdir(exist_ok=True)
    fig,axs=plt.subplots(2,2,figsize=(10,8),layout='constrained'); results=[]
    for i,start in enumerate(cases,1):
        ax=axs.flat[i-1]
        for mode in ['DR','EKF']:
            p,h,r=run(start,mode,100+i); results.append([i,*r]); np.savetxt(out/f'case{i}_{mode}.csv',h,delimiter=',',header='time_s,true_x,true_y,true_yaw,est_x,est_y,est_yaw,est_bias,rpm_l,rpm_r,camera_update,sigma_x,sigma_y,sigma_yaw,sigma_bias',comments='')
            if mode=='DR': ax.plot(p[:,0],p[:,1],'--',label='Reference'); np.savetxt(out/f'case{i}_ref.csv',p,delimiter=',',header='x,y,yaw,s,curvature',comments='')
            ax.plot(h[:,1],h[:,2],label=mode+' true')
            if mode=='EKF': ax.plot(h[:,4],h[:,5],':',label='EKF estimated')
        ax.axvline(-.30,ls=':'); ax.plot(*GOAL[:2],'kx'); ax.set_aspect('equal'); ax.grid(alpha=.25); ax.set(title=f'Case {i}',xlabel='x (m)',ylabel='y (m)'); ax.legend(fontsize=8)
    fig.suptitle('Simulated sensor fusion and closed-loop pre-dock approach'); fig.savefig(out/'fusion_paths.png',dpi=150); plt.close(fig)
    fig,ax=plt.subplots(figsize=(9,4),layout='constrained')
    for mode in ['DR','EKF']:
        h=np.loadtxt(out/f'case4_{mode}.csv',delimiter=',',skiprows=1); ax.plot(h[:,0],1000*np.linalg.norm(h[:,1:3]-h[:,4:6],axis=1),label=mode)
    ax.axvline(results[-1][-1],ls='--',label='EKF camera loss'); ax.set(xlabel='Time (s)',ylabel='Position estimation error (mm)',title='Case 4: simulation only'); ax.grid(alpha=.25); ax.legend(); fig.savefig(out/'fusion_error.png',dpi=150); plt.close(fig)
    for i,start in enumerate(cases,1):
        for seed in range(200,205):
            for mode in ['DR','EKF']:
                try: _,_,r=run(start,mode,seed)
                except ValueError: r=[mode,seed,'NO_PATH',0]+[np.nan]*8
                results.append([i,*r])
    with (out/'summary.csv').open('w',newline='') as file:
        wr=csv.writer(file); wr.writerow('case mode seed status true_success final_mm lateral_mm yaw_deg position_rmse_mm min_clearance_mm accepted attempted dropout_s'.split()); wr.writerows(results)
    for mode in ['DR','EKF']:
        a=[r for r in results if r[1]==mode and r[2]>=200]; print(mode,'success',sum(r[4] for r in a),'/',len(a),'RMSE mm',np.nanmean([r[8] for r in a]),'final mm',np.nanmean([r[5] for r in a]))
    for r in results[:8]: print(r)
if __name__=='__main__': main()
