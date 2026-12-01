# RPOD project checkpoint — 2026-12-01

## Status and architecture
Romi differential-drive ground robot, inspired by spacecraft rendezvous and docking. Raspberry Pi Zero 2 W handles high-level Python guidance and camera navigation; Arduino Nano handles encoder counting and wheel speed control. Pololu motor driver/power distribution board supplies the two motors. This is a planar analog, not a simulation of actual orbital dynamics.

- Wireless SSH, USB serial, wheel encoder feedback and independent PI velocity control demonstrated.
- Ground commands for straight and curved motion completed without reported faults; physical trajectory accuracy has not been quantified.
- MATLAB steady-state and first-order motor models identified from unloaded bench tests. Improved feedforward and 50 Hz updates are proposed, not deployed.
- IMX219 camera initializes. Prior standalone AprilTag detection/pose reporting succeeded; integrated preview on the latest log reported no reliable ID 0 pose. Metric accuracy and camera-to-body alignment remain unvalidated.
- New 2.1 mm pilot/oversized-hole camera bracket is being printed; fit not yet verified. Ribbon at top implies camera rotated 180 degrees from the assumed upright orientation. Correct bearing sign (and vertical coordinate) or apply the camera-to-body transform before enabling motion. Do not arm the current approach script in this configuration.
- IMU, EKF, full pose alignment, optimized trajectories and physical docking not yet demonstrated.

## Firmware and wiring
Nano pins: D5 left PWM, D7 left DIR, D6 right PWM, D9 right DIR; encoder A/B left D2/D4, right D3/D8; common ground. Confirm physical connections with power disconnected before changing them. Pi and Nano powered via USB power bank; motor board via AA pack. Do not tie unrelated power rails together. Right reverse remains unresolved: negative left counts but positive right counts in reverse commands. Current PI firmware deliberately forward-only, no reverse or spin-in-place. No change to original PWM cap (50/255), allowable positive targets 10–35 RPM, duration 300–2000 ms. Keep board off except supervised tests. Motor tests bounded in firmware; motion faults stop runs. Original bench comments predate the subsequent hardware tests.

PI firmware uses `KP=0.7`, `KI=2.0`, nominal 100 ms update (10 Hz), actual interval for integration and RPM, nominal 1440 encoder counts per wheel revolution (not independently calibrated). Initial feedforward L=10+0.8*target, R=10+target for nonzero target. Conditional integral update prevents windup against PWM bounds; zero target resets integral. Logged PWM is the PWM applied over the **preceding measurement interval**, not the newly calculated PWM. PI stands for proportional-integral, not Raspberry Pi.

## Network recovery
Pi-hosted WPA2 hotspot `RPOD-Romi`, Pi 10.42.0.1, Windows laptop observed 10.42.0.238. SSH `ssh robot@10.42.0.1` from Windows PowerShell while connected to the hotspot. Pi venv `~/rpod-venv` includes pyserial 3.5. USB CH340 port number can change; both bench clients auto-detect VID 1A86 PID 7523. Windows internet available separately through iPhone USB tether when enabled; Pi hotspot itself does not provide Internet. No credentials stored here.

## Experimental results
See `data/wheel-tests/README.md`. Repeat test V30 final 10 right-wheel samples MAE 0.751 RPM versus original 10.872 RPM (93.1% improvement); cause of original disturbance not established. Repeat V30 peak measured interval-average speed 41.25 RPM (37.5% overshoot), final both 29.58 RPM. Unloaded linear fits L=1.123942*PWM−0.892211; R=1.069505*PWM−6.117526. First-order time constant estimates at PWM35: L 44 ms, R 41 ms, using interval-average response fit. Fits limited to measured conditions and PWM range 25–50; sampling coarse relative to transient. Proposed inverse feedforward not deployed.

## Integration next
1. Secure camera and cables; check screw fit and tag size. Keep motor power off for camera tests.
2. Diagnose no reliable ID 0 pose: distinguish raw detection failure from pose rejection, verify full tag visible, check camera calibration/stream match, measure known camera-to-tag distances. Validate steering sign with ribbon-up orientation and correct camera-to-body transform.
3. Run supervised finite-pulse approach only after reliable preview and alignment verified. Start with conservative physical stand-off and clear floor, then add full alignment and docking if feasible. Current script is a stationary-tag approach prototype, not complete docking.
4. After submission revisit discrete PI simulation/tuning, higher-rate encoder measurements, odometry, IMU, EKF process/measurement models and covariance, trajectory optimization and reference frames. Preserve distinctions between demonstrated and proposed functionality.
