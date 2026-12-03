RPOD Monte Carlo simulation (MATLAB)
Extract the entire ZIP and open rpod_monte_carlo.m in MATLAB R2020b or newer.
Click Run, or type rpod_monte_carlo in the Command Window.
Default mode 'rerun' executes the native MATLAB model for all 80 trials.
The trial_noise.mat file contains the exact Gaussian draws from the original
NumPy PCG64 runs (seeds 400-409), not fabricated trial outcomes.
The script compares its outputs with the original trials.csv. The original
case1_path.csv through case4_path.csv are the seed-400 weighted trajectories.
Change mode to 'archived' to plot and summarize the exact original simulation
records without rerunning the dynamics. Outputs saved to matlab_<mode>_results.

Original results: baseline 25/40, weighted 33/40; final position error means
6.865255 and 5.880236 mm; mean absolute yaw errors 2.544745 and 1.175532 deg.
Success means <=8 mm from the assumed pre-dock goal (-0.16,0) and <=3 deg
absolute heading error, with positive modeled clearance. The model assumes
wheel slip, camera pose noise, gyro bias and noise, dropout and a planar
idealized dock. It does not model the physical ramp or magnetic capture.
Wheel commands in the simulation use 10-35 RPM (not the later bench limit).
Native MATLAB port has been source-reviewed, not executed in MATLAB here.
Floating-point differences can affect discrete command selection; use the
archived mode for exact numerical reproduction of the presentation.
