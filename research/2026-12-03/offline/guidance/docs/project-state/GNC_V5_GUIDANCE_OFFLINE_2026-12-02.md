# GN&C v5 guidance simulation — 2026-12-02

This is an additive, offline-only development overlay. No changes to v4.4, wheel PI firmware or existing EKF. The MATLAB script and Python reference implement the same sampled cubic Bezier search and one-pulse lookahead controller. MATLAB R2019b or later recommended; MATLAB was not available in the authoring runtime. Python/NumPy execution produced the included CSVs and plot.

## Run
From MATLAB, open `software/matlab/rpod_guidance_sim.m` and press Run. From a terminal with NumPy installed, `python software/raspberry-pi/navigation/guidance_offline.py`. The Python script regenerates the CSVs in `data/simulation`.

## Model and limitations
- Nominal wheel diameter 70 mm and approximate track 140 mm; integer wheel commands 10–35 RPM on both wheels, 300 ms movement and 350 ms settle, based on v4.4/firmware. Wheel dynamics are idealized as instantaneous speed changes and zero movement while settling; not a fit to actual PI transients.
- Target frame +x toward dock, +y left, CCW heading. Docked axle origin and 160 mm pre-dock standoff are assumptions. Ideal circular robot envelope radius 82.5 mm, nominal station inner radius 85.725 mm, ideal semicircular wall in x>=0. Only forward approach outside the station is considered. Approximate sampled clearance guard (5 mm), not a certified swept-volume collision test; no ramp, protrusions, outer walls, or obstacle map. The guard intentionally exceeds nominal final radial clearance, so the simulation does not enter the station.
- Candidate Bezier paths match initial/final heading, require monotonically increasing x, bound sampled curvature to 7.9365 1/m (forward-wheel speed ratio constraint), and prefer shorter, smoother paths. Search is finite and does not prove that other paths cannot exist.
- Tracker uses perfect simulated pose feedback and discrete wheel-pair search at each pulse. It stops at pre-dock if position error <=8 mm and absolute heading error <=3 degrees. These are preliminary simulation thresholds, NOT docking acceptance criteria. Wheel speed changes are not acceleration-limited. No EKF, motor dynamics, camera dropout, slip, or Monte Carlo yet. No hardware commands.
- Four deterministic synthetic cases reached pre-dock in Python; not physical docking successes. Actual station clearance and camera/axle geometry must be measured before terminal entry can be designed. Next add measured wheel response, sensor timing/noise and EKF pose feedback, then terminal alignment and station collision checks.
