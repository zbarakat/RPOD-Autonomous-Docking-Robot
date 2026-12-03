# RPOD research snapshot — 2026-12-03

Historical research checkpoint, not a production release. This is an additive folder for the existing RPOD repository; it does not replace main or select a new firmware to flash. The earlier README and source tree remain untouched. Each archived implementation retains its original behavior. Hardware remains disconnected; do not energize a board that previously overheated until the cause is isolated and corrected.

## Contents
- `firmware/`: original wheel PI, ramp variant, locked IMU variants (including the original missing-service-call version), powered bench and asymmetric turning firmware. Each Arduino sketch is in its own correctly named directory.
- `pi/`: manual driving, three live docking variants, sensor loggers, navigation scripts and camera survey.
- `offline/`: independent EKF, guidance, fusion, alignment/tag-frame and IMU diagnostic packages; overlapping historical source versions intentionally retained to preserve reproducibility.
- `simulation/`: original paired 80-trial Python study and MATLAB port with its exact random inputs and archived results. Pre-dock alignment only; not a physical docking rate or a ramp/contact simulation.
- `calibration/`: actual 640x480 camera NPZ and printable 50 mm black-square markers for future surveyed three-tag setup. The old docking code uses an empirical 39.1 mm marker model; do not silently substitute new tags or scales.
- `data/hardware/`: original supplied physical CSVs and event logs. `data/serial-excerpts/` and `data/terminal-excerpts/` are selected transcript lines, not complete synchronized raw recordings; repeated pasted segments may overlap.
- `hardware/cad/`: supplied STEP files (not checked against physical measurements).
- `docs/`: current state and learning plan, plus the historical handoff (historical details may be stale).

## Compatibility, not deployment instructions
| Pi program | Arduino source | Notes |
|---|---|---|
| rpod_wasd.py / rpod_docking_v4_4_live.py | wheel_pi_bench | Old forward-only motor interface |
| rpod_docking_v4_4_ramp_live.py | wheel_pi_ramp | Experimental ramp assist; no IMU |
| rpod_docking_v4_5_imu_live.py | rpod_v5_turn_bench | Camera bearing approach; gyro heading during terminal phase; unstable full approach |
| rpod_v5_live_nav.py | rpod_v5_telemetry_locked_fix1 | Read-only prediction |
| rpod_v5_powered_nav.py / rpod_v5_turn_nav.py | rpod_v5_turn_bench | Bounded single-pulse powered tests |

The firmware originally named rpod_v5_telemetry_locked (without fix1) is retained for history only: its loop omitted serviceNav(). The actual currently flashed firmware and live Pi file hashes are not verified; last known ramp demonstration used ramp firmware. Do not deploy any archived script blindly.

## Verification at snapshot creation
All included Python source files passed Python syntax compilation; the standalone EKF tests (5) and tag-frame tests (4) passed on the authoring machine. Baseline wheel PI and WASD source match the previously supplied repository archive, ignoring CRLF. MATLAB port not executed in MATLAB; its archived data is verified. No new Arduino compile or live hardware checks. No remote Git state inspected or changed. See SHA256SUMS.txt for snapshot integrity.

Large original videos and classroom slides are in a separate local evidence archive, not intended for routine Git commits. Check privacy and publication permissions before sharing publicly.
