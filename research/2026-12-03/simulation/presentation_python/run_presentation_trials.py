"""New paired pre-dock Monte Carlo trials, using prior offline v5 model."""
import csv
import numpy as np
from alignment_sim import run,cases
from pathlib import Path
out=Path(__file__).parent/'presentation_results';out.mkdir(exist_ok=True)
fields=['case','seed','controller','status','success','final_mm','lateral_mm','yaw_deg','rmse_mm','min_clearance_mm','accepted','attempted','camera_loss_s']
with (out/'trials.csv').open('w',newline='') as f:
 w=csv.writer(f);w.writerow(fields)
 for i,case in enumerate(cases,1):
  for seed in range(400,410):
   for label,weight in [('baseline',.025),('terminal_weighted',.15)]:
    try:
     p,h,r=run(case,'EKF',seed,terminal_weight=weight)
     row=[i,seed,label,*r[2:]]
     if seed==400 and label=='terminal_weighted':
      np.savetxt(out/f'case{i}_path.csv',h,delimiter=',',header='t_s,true_x,true_y,true_yaw,est_x,est_y,est_yaw,est_bias,rpm_l,rpm_r,camera_update,sigma_x,sigma_y,sigma_yaw,sigma_bias',comments='')
    except ValueError:
     row=[i,seed,label,'NO_PATH',0]+[float('nan')]*8
    w.writerow(row);f.flush()
  print('case',i,'complete',flush=True)
