"""Reproduce heading-weight tuning and held-out comparison. Offline only."""
import csv
from pathlib import Path
import numpy as np
import alignment_sim as a
from guidance_offline import GOAL, INNER, R

def evaluate():
    out=Path(__file__).parent/'results'; out.mkdir(exist_ok=True)
    fields=['split','case_id','seed','controller','status','success','final_mm','lateral_mm','yaw_deg','rmse_mm','min_clearance_mm','accepted','attempted','dropout_s','entry_bound_mm','entry_gate']
    results=[]
    for split,seeds,weights in [('tuning',range(200,205),[.025,.05,.075,.10,.15]),('holdout',range(300,310),[.025,.15])]:
        for weight in weights:
            for i,s in enumerate(a.cases,1):
                for seed in seeds:
                    _,h,r=a.run(s,'EKF',seed,terminal_weight=weight)
                    # Conservative first-order lateral projection for straight entry.
                    # This is a screening diagnostic, not a collision guarantee.
                    end=h[-1]; remaining=max(0,-end[4]); bound=abs(end[5])+remaining*abs(np.tan(end[6]))+3*(end[12]+remaining*end[13]); gate=bound<=INNER-R
                    results.append([split,i,seed,weight,*r[2:],1000*bound,int(gate)])
    with (out/'alignment_summary.csv').open('w',newline='') as f:
        wr=csv.writer(f); wr.writerow(fields); wr.writerows(results)
    for split in ['tuning','holdout']:
        for weight in sorted(set(r[3] for r in results if r[0]==split)):
            rs=[r for r in results if r[0]==split and r[3]==weight]
            print(split,weight,'success',sum(r[5] for r in rs),'/',len(rs),'mean pos',np.mean([r[6] for r in rs]),'mean abs yaw',np.mean([abs(r[8]) for r in rs]),'entry screens passed',sum(r[-1] for r in rs))
    return results
if __name__=='__main__': evaluate()
