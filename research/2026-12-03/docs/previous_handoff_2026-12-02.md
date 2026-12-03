# RPOD Autonomous Docking Robot — full continuation handoff
**Prepared December 2, 2026 | Last documented hardware tests: night of November 30–December 1, 2026**

## 1. Instructions for the next ChatGPT conversation

I am Zein Barakat, a UCF aerospace/mechanical engineering student developing a spacecraft rendezvous, proximity operations and docking (RPOD) analogue on a differential-drive ground robot for EGN4060C. This is a continuation of a very long project conversation and its copy. Treat this handoff as the working context, not as a request to restart the project. Read it entirely and use the actual repository and files to resolve implementation details. Do not invent source code, pretend to have accessed my Pi, or claim hardware tests or GitHub pushes that I have not performed.

I have already achieved two consecutive autonomous magnetic dockings using v4.4, including an end-to-end camera-guided approach from 47 cm. **Do not rewrite v4.4 or make me repeat the earlier docking experiments.** Freeze the known-good implementation, preserve its logs, and develop future improvements on a separate version/branch. The long-term goal is a technically rigorous GN&C project, not merely getting a robot to drive straight into a magnet.

Workflow: I want ChatGPT to handle as much coding, file creation, math and debugging as possible, while explaining the engineering so I understand it. Give exact file names, commands, expected output, and a clear next action. I use Windows PowerShell on my laptop and SSH into a Raspberry Pi. Distinguish commands for those two environments. If creating a replacement script, provide a complete downloadable file and deployment commands rather than a pile of manual line edits. Use existing files rather than generating incompatible replacements. Avoid repeating questions already answered, unnecessary trial-and-error, overly verbose generic explanations and em dashes. Be rigorous about measured versus estimated quantities and actual versus planned capabilities. Maintain a running project state and preserve versions in GitHub. Do not require me to recopy an entire console history every time; the newest command output is enough unless earlier data are genuinely needed.

## 2. Project objective and roadmap

The ground robot emulates planar spacecraft RPOD: relative navigation, guided approach, terminal proximity operations, magnetic docking, stopping and eventually improved pose/state estimation and trajectory tracking. The mobile robot is the chaser; a stationary AprilTag/magnetic docking fixture represents the target. Stationary docking is the first mission; moving-target rendezvous is a possible future extension, not a demonstrated feature.

Intended final architecture: calibrated camera/AprilTag relative pose + wheel encoder odometry + IMU measurements → consistent relative-state estimation (planned EKF) → guidance/trajectory generation → closed-loop differential-drive velocity and heading tracking → terminal capture/stop logic. The Arduino executes low-level wheel velocity PI control; the Pi performs high-level vision, guidance and terminal decisions. A future trajectory should support initial lateral/heading offsets, curved approaches, and alignment to the target docking-face orientation, rather than simply driving along a line of sight. Keep engineering claims realistic: a differential-drive terrestrial rover is a kinematic analogue, not a dynamically faithful orbital spacecraft.

## 3. Current hardware and interfaces

- Chassis: Pololu Romi #3500 differential-drive robot.
- Motor board: Pololu Romi motor driver/power distribution #3543 (DRV8838 drivers).
- Encoders: Pololu #3542 quadrature motor encoders, nominal 12 counts per motor revolution per manufacturer counting convention; current software uses **1,440 counts per wheel revolution**. Verify exact physical counting convention against source/calibration before changing it.
- Controller: ELEGOO Arduino Nano, connected to Raspberry Pi over USB using CH340 interface.
- High-level computer: Raspberry Pi Zero 2 W, hostname `romi-pi`, Linux/Raspbian armv7l.
- Camera: Arducam IMX219, 640×480 RGB stream, Picamera2/libcamera, calibrated OpenCV intrinsics.
- IMU: GY-521 MPU-6050 available; integrated IMU telemetry, orientation verification and fusion are not yet established.
- Power: six NiMH AA batteries for Romi motor board; Anker USB power bank for Pi. Nano USB connection to Pi. Earlier design notes emphasize common ground and avoiding competing regulated power supplies. Verify actual wiring with power off rather than assuming every earlier wiring plan was implemented.
- Docking: passive magnetic capture; no dedicated capture/contact sensor. Operator can physically verify engagement after stopping.

### Pinout from the earlier encoder/PI wiring plan

| Interface | Arduino pin |
|---|---|
| Left motor DIR | D7 |
| Left motor PWM | D5 |
| Right motor DIR | D9 |
| Right motor PWM | D6 |
| Left encoder A/B | D2 / D4 |
| Right encoder A/B | D3 / D8 |
| IMU SDA/SCL (reserved) | A4 / A5 |

This pinout is from earlier project records, not a fresh electrical inspection. Match it to the actual flashed sketch before changing firmware. Forward motion and differential steering are verified; right motor reverse behavior remains unresolved. The working wheel PI bench interface is intentionally forward-only. Do not rely on reverse or in-place turns until independently verified. Do not reflash the Arduino just to reproduce v4.4.

### Nominal kinematics used by the current controller

- Wheel diameter: 0.070 m; effective track width: 0.140 m (approximate model parameters, not independently validated precise values).
- Encoder scale: `m_per_count = pi * 0.070 / 1440 ≈ 0.0001527 m/count`.
- `dL = m_per_count * delta_counts_L`, `dR = m_per_count * delta_counts_R`.
- Forward distance increment: `ds = (dL + dR)/2`.
- The v4.x printed terminal heading uses a right-positive convention: `dtheta = (dL - dR)/track` in radians. Conventional left-positive yaw is the opposite sign; handle camera/body/IMU sign conventions explicitly.
- Wheel RPM: `delta_counts / 1440 * 60 / delta_t_seconds`.
- Wheel heading is relative to the handoff orientation, not an independently measured absolute heading. No-slip odometry is an approximation, especially during magnetic capture.

## 4. Computer setup and code locations

GitHub repository: https://github.com/zbarakat/RPOD-Autonomous-Docking-Robot

Windows local repository:
`C:\Users\zbara\Downloads\EGN4060C Robotics Project\RPOD-Autonomous-Docking-Robot`

Workflow: Windows laptop is the primary development machine, GitHub is version control, and Pi is the execution machine. Pi connection:

```powershell
ssh robot@10.42.0.1
```

Pi user/home: `robot`, `/home/robot`. Python virtual environment: `~/rpod-venv/bin/python`. Control folder: `~/RPOD/control/`. Runtime logs: `~/RPOD/control/logs/`. Historical camera scripts: `~/ArduCam/Scripts/`. Camera calibration: `~/ArduCam/Calibration/camera_640x480_constrained.npz`. Arduino device: `/dev/ttyUSB0`, 115200 baud (check if enumeration changes). No passwords need to be stored in the repo or this handoff.

Transfer a new script from Windows, only when needed:

```powershell
scp "$env:USERPROFILE\Downloads\SCRIPT_NAME.py" robot@10.42.0.1:/home/robot/RPOD/control/
```

Run Linux paths only after SSH, at `robot@romi-pi:~ $`, not the Windows `PS C:\Users\zbara>` prompt. A PowerShell error saying `~/rpod-venv/bin/python` is not recognized means I am on Windows rather than the Pi.

### Relevant repository and runtime files

- `software/arduino/encoder_bench/encoder_bench.ino`: historical encoder bench sketch.
- `software/arduino/wheel_pi_bench/wheel_pi_bench.ino`: latest known wheel PI firmware source; Pi runner `~/RPOD/control/wheel_pi_bench.py`. Verify source/flash correspondence if necessary; hardware responded with the expected PI bench banner.
- `software/raspberry-pi/control/`: `rpod_wasd.py`, `rpod_approach_demo_v2.py`, `rpod_approach_demo_v3.py`, `rpod_docking_v4.py`, `rpod_docking_v4_1.py`, `rpod_docking_v4_2.py`, `rpod_docking_v4_3.py`, `rpod_docking_v4_4.py` (previous update package).
- Other established folders include `software/raspberry-pi/camera/`, `hardware/CAD/`, `tests/arduino/`, `_local/`, and project-state documentation.

The exact tested v4.4 source is on the Pi and was included in the previous downloadable GitHub ZIP. It is not embedded in this handoff. Obtain that exact source before editing or deriving new controllers. Do not invent its functions or arguments beyond the verified interface below.

## 5. Camera and relative navigation

Camera calibration used 48 images; constrained reprojection RMS was 0.864 px. The existing 640×480 calibration NPZ is essential for the actual controller. Keep it paired with the camera resolution and mounting. AprilTag family 36h11, ID 0; the previous v4.4 documentation identifies an **empirical tag scale of 0.0391 m**. This is not a verified physical tag dimension. Inspect the actual script/calibration and measure the tag and docking offsets before treating scale as physical truth.

OpenCV PnP supplies relative translation `(X,Y,Z)` in the camera frame. Logged bearing is consistent with `atan2(X,Z)` (degrees). Positive X/bearing means target to the camera's right. Z is optical-axis depth, not automatically the magnetic-face gap; camera extrinsics, target geometry, scale and encoder bias matter. Reprojection RMS is a quality indicator in pixels, not a direct metric position uncertainty. For a future EKF, use consistent robot/target frames and derive measurement uncertainty empirically; do not mistake pixel RMS for range accuracy.

Existing vision-guided controller approaches a roughly 0.25 m stand-off and gates the transition based on acceptable depth, bearing and pose quality. When camera guidance hands off, the terminal controller uses wheel odometry and the frozen visual bearing reference. The camera is not providing continuous terminal pose feedback in that phase. No full visual/encoder/IMU fusion, target-face yaw tracking or EKF has yet been demonstrated.

## 6. Low-level motor/serial interface (verified working)

Pi bench script:

```bash
~/rpod-venv/bin/python ~/RPOD/control/wheel_pi_bench.py
```

Expected banner `RPOD WHEEL PI BENCH READY`. Supported commands (forward only):

- `P leftPWM rightPWM ms` (PWM 0–50, bounded duration 300–2000 ms).
- `V leftRPM rightRPM ms` (each RPM 10–35 or 0, bounded duration 300–2000 ms).
- `C` reads cumulative counts; `S` stops; `Q` exits the Python bench and requests stop. `X` is invalid.
- Telemetry lines look like `DATA,100,V,12,12,100,14,15,5.83,6.25,20,22` and are followed by `DONE STOPPED` after timed motion. Fields are elapsed ms, mode, left/right command, interval ms, left/right counts in the interval, measured left/right RPM, left/right PWM. Confirm exact parser against source.

Observed at 12 RPM: startup lag during the first 100–200 ms, normal 300-ms pulses approximately 0.9–1.1 cm at the configured odometry scale, and modest left/right asymmetry even with equal speed targets. The system uses wheel PI, not an integrated full robot PID. Equal RPM commands alone were insufficient to keep perfect alignment. Contact can produce one-wheel overspeed, one-wheel stall, low motion or abrupt asymmetric counts. Do not assume any one encoder signature uniquely establishes capture.

## 7. Development history (do NOT repeat it)

| Version/test | Result and significance |
|---|---|
| v4.1, 4 cm cap | Estimated 2.98 cm travel; stopped conservatively. |
| v4.1, 15 cm cap | 13.89 cm estimated travel; about 12 cm physical gap. Equal-wheel motion drifted. |
| Bench wheel PI | Repeated 12 RPM tests showed startup transient and unequal wheel motion; robot went right and missed one manual docking attempt. |
| v4.2, 15 cm cap | Introduced encoder heading hold; estimated 13.61 cm travel, about 11 cm physical gap, wheel-distance difference -0.8 mm. |
| v4.2, 20 cm cap | 18.78 cm estimated travel; less than 7 cm physical gap, aligned. Manual bench pulses completed docking afterward (not autonomous end-to-end). |
| v4.3, 25 cm cap | 23.66 cm estimated travel; approx. 2 cm short. Two manual 300-ms pulses achieved capture. |
| v4.3, 26 cm cap + 1.5 cm allowance | 24.56 cm estimated travel; still about 1.5 cm short. A manual 10 RPM pulse was tested. |
| v4.4 | Added slower terminal final phase, adjusted range budget/reserve, late wheel anomaly detection and serial exclusivity. Two autonomous captures without additional manual driving. |

The earlier 4.x versions stopped shy of the target due to conservative travel budgeting plus mismatch between estimated range/travel and true docking-face gap. Increasing a limit alone did not solve the whole problem. v4.4 is the known-good baseline for this specific fixture and setup. The additional range is empirical, not a calibrated universal geometric correction.

## 8. Latest verified milestone: two autonomous v4.4 dockings

Both successful trials took place early December 1, 2026, according to Pi log timestamps. Operator confirmed physical magnetic docking in both runs and the program acknowledged STOP. Neither trial needed manual wheel commands after arming. The second started at 47 cm and performed vision guidance before terminal handoff. The test was supervised with a stationary target; neither was an independent, unattended mission with a capture sensor.

| Quantity | Trial A: terminal from stand-off | Trial B: full vision + terminal |
|---|---:|---:|
| Pi log suffix | 001051 | 001441 |
| Initial camera Z | 24.8 cm | 47.0 cm |
| Handoff camera Z | 24.8 cm | 24.8 cm |
| Handoff X | +0.002 m | -0.009 m |
| Handoff Y | +0.012 m | +0.012 m |
| Handoff bearing reference | +0.41° | -2.18° |
| Handoff reprojection RMS (printed) | 0.28 px | 0.14 px |
| Requested terminal budget | 27.84 cm | 27.83 cm |
| Cruise pulses | 20 | 21 |
| Final pulses | 7 | 8 |
| Total terminal pulses | 27 | 29 |
| Encoder-estimated terminal travel | 25.66 cm | 25.66 cm |
| Wheel-distance difference | +0.0057 m | +0.0147 m |
| Stop reason | FINAL_ASYMMETRIC_OVERSPEED | BOTH_WHEELS_LOW_MOTION |
| Software result | TERMINAL_WHEEL_ANOMALY_CAPTURE_UNVERIFIED | TERMINAL_WHEEL_ANOMALY_CAPTURE_UNVERIFIED |
| STOP acknowledged | Yes | Yes |
| Physical docking confirmed by operator | Yes | Yes |

Trial B vision approach reduced camera depth from 0.470 m to 0.248 m (22.2 cm reduction). Initial commands were `(15,15)` RPM, later mostly `(12,12)` with differential corrections. Terminal heading hold then used a -2.18° frozen bearing reference. At roughly 4–5 cm estimated nominal remaining range, v4.4 switched from cruise (12 RPM base with trim) to final (10 RPM base with trim; some commands 10/12 or 12/10). The final pulses showed abrupt encoder asymmetry consistent with interaction with the docking fixture:

- Trial A pulse 27: commanded 10/10 RPM, counts 54/89, estimated 1.09 cm increment, heading -2.31°, triggered asymmetric-overspeed stop.
- Trial B pulse 28: commanded 10/12 RPM, counts 33/83, heading -4.62°. Pulse 29: commanded 12/10 RPM, counts 3/25, estimated 0.21 cm increment, heading -6.00°, triggered low-motion stop.

These are contact-like observations, not independent confirmation of capture. Magnetic pull-in, physical constraints or slip may explain sudden encoder behavior. Do not claim the exact contact instant or interpret the final encoder yaw as verified actual rotation. Before contact-like anomalies, heading error was generally around one degree or less after the initial correction. Both runs ended at the same rounded encoder-estimated terminal distance; that is encouraging but not proof of perfect repeatability or a statistically established docking success rate. Report **two consecutive successful supervised trials (2/2 observed)**, not an established 100% success probability.

Original raw logs on Pi:

```text
/home/robot/RPOD/control/logs/docking_v4_4_20261201_001051.csv
/home/robot/RPOD/control/logs/docking_v4_4_20261201_001441.csv
```

## 9. Known-good invocation and safety

For reproducibility, the exact successful command was:

```bash
~/rpod-venv/bin/python ~/RPOD/control/rpod_docking_v4_4.py --arm --terminal-limit 0.28 --terminal-extra 0.035
```

The argument cap is 0.280 m, empirical extra range 0.035 m. Actual planned budget at handoff was about 0.278 m. The `remaining_est` column represents nominal estimated remaining range, whereas `budget_left` includes the additional allowed travel. A negative remaining estimate does not itself establish contact. Keep these separate in plots and explanations.

This command is recorded for the **tested clear, secured, aligned, supervised magnetic fixture only**, not a request to run it immediately. Do not increase the limits or disable the anomaly/STOP checks casually. With motor power off, the corresponding preview is:

```bash
~/rpod-venv/bin/python ~/RPOD/control/rpod_docking_v4_4.py --terminal-limit 0.28 --terminal-extra 0.035 --preview-seconds 10
```

Preview performs no serial connection or motor commands, and will time out if it is outside the stand-off threshold because it cannot actually move the robot. This is expected, not a broken controller. Only enable motor power when the fixture is clear and secured, independent cutoff accessible, stop handshake verified and operator ready. Switch motor power off after each test, after capture/obstruction/misalignment, or if communication is lost. No-motion, bad pose and failed stop handshake are legitimate aborts. The motor watchdog/STOP behavior must be retained; do not rely on SSH for emergency stopping. The robot has no physical capture sensor.

## 10. Recurring connectivity and debugging issues

SSH frequently disconnects with `client_loop: send disconnect: Connection reset`, and reconnect may temporarily give `port 22: Unknown error`. These occurred even between tests. Exact root cause is not established; don't assume a Pi power failure, reboot or bad firmware without evidence. Treat a disconnected process as potentially still running. Turn motor power off and reconnect before investigating.

One actual failure was an abandoned `wheel_pi_bench.py` process (PID 9023 at the time) retaining `/dev/ttyUSB0` after disconnect. v4.3 then aborted its firmware/stop handshake. Killing that specific old process freed the port and restored the handshake. PID 9023 is historical; do not kill it blindly now. With motor power off, check current process and serial owners:

```bash
ps -eo pid,args | grep -E 'wheel_pi_bench|rpod_docking|rpod_wasd' | grep -v grep
sudo fuser -v /dev/ttyUSB0
```

Terminate only a verified stale process (prefer graceful stop where available) and recheck. An empty `fuser` result means no process was reported using that device. v4.4 was documented as adding exclusive serial opening. Do not bypass the STOP handshake. A transient NumPy/OpenCV import error occurred after pressing Ctrl+C during startup; the next attempt loaded successfully. Do not reinstall the environment because of that old interrupted import unless a new persistent error is reproduced. Picamera2 imports can take several seconds. The no-forward-encoder-motion abort was also observed once; the subsequent powered run moved successfully.

## 11. GitHub state and preserving the milestone

Last earlier known commit from recovered project notes: `2869f88` (`Implement wheel PI control, motor identification, and vision approach prototype`). This is historical, not a verified current HEAD.

At the end of the last chat, ChatGPT prepared `RPOD_Autonomous_Docking_Update_2026-12-01.zip` (13 files), containing exact v4.4 source, earlier controller files, three reconstructed data CSVs (terminal A/B and vision B), and project-state documentation. ChatGPT did not push to GitHub because GitHub was not connected. I have not yet confirmed whether the ZIP was extracted, committed or pushed. Do not claim it was uploaded. If the ZIP is unavailable, recover exact sources from the Pi or laptop, not from an imagined reconstruction.

If the ZIP is downloaded, the previously supplied workflow was to extract it into the local repo, stage control/data/docs, commit and push. First inspect `git status`, `git log -1 --oneline`, and `git diff`/`git diff --cached`; avoid overwriting unrelated work or staging secrets. Prior suggested commands (only if appropriate after checking state):

```powershell
cd "$env:USERPROFILE\Downloads\EGN4060C Robotics Project\RPOD-Autonomous-Docking-Robot"
git status
git log -1 --oneline
# Only if update has not yet been applied, review ZIP contents and existing changes first:
Expand-Archive -Path "$env:USERPROFILE\Downloads\RPOD_Autonomous_Docking_Update_2026-12-01.zip" -DestinationPath "." -Force
git add software/raspberry-pi/control/ data/docking-tests/ docs/project-state/
git diff --cached --stat
git status
git commit -m "Achieve autonomous rendezvous and magnetic docking with v4.4"
git push origin main
```

Assume `main` only after checking current branch. No force-push. Preserve the actual tested source. Reconstructed console CSVs are not original timestamped logs; no synthetic timestamps or missing samples were generated. Copy original logs from Pi separately, preserving names and keeping them distinct from reconstructed CSVs. The calibration NPZ was not included in that ZIP. For example, from Windows (create destination folder first if needed):

```powershell
cd "$env:USERPROFILE\Downloads\EGN4060C Robotics Project\RPOD-Autonomous-Docking-Robot"
New-Item -ItemType Directory -Force data/docking-tests/raw | Out-Null
scp robot@10.42.0.1:/home/robot/RPOD/control/logs/docking_v4_4_20261201_001051.csv data/docking-tests/raw/
scp robot@10.42.0.1:/home/robot/RPOD/control/logs/docking_v4_4_20261201_001441.csv data/docking-tests/raw/
```

Archive the actual calibration, firmware and current controller as well, following the existing repo layout. Verify dependencies against files rather than reinstalling or recreating them. If the Pi is not available, software design and log analysis can proceed without it.

## 12. Resume here: what remains to do

Priority order below is the recommended continuation, not a claim that these upgrades are already implemented.

1. **Freeze v4.4 and repository state.** Confirm actual git status and copy raw trial logs, calibration, exact working scripts and firmware. Back up the stable baseline and make a separate development branch/version. No more arbitrary terminal-limit tuning and no need to rerun the successful trials just to reestablish context.
2. **Quantify baseline performance.** Analyze both logged trajectories, bearing/heading errors, wheel RPM tracking, estimated range vs travel, final-phase behavior and contact-like stop. Distinguish ground truth, camera measurements, encoder estimates and operator observations. Add plots, data provenance, and system architecture to documentation. Address range-scale and camera-to-docking-face geometry systematically rather than relying on extra range alone. Two runs are preliminary evidence, not a statistical validation campaign.
3. **IMU integration.** Inspect the Nano wiring/firmware, verify MPU-6050 I2C and orientation, log static gyro bias and yaw-rate data, establish sampling timestamps and sign conventions. Do not alter the stable Arduino firmware until its source is backed up. The 6-axis MPU-6050 has no magnetometer, so gyro-integrated yaw drifts; accelerometers do not provide an absolute yaw reference. Consider vibration/tilt and magnetic docking effects. Verify reverse separately if needed for later guidance.
4. **Relative state estimation.** Establish coordinate frames, camera-to-body extrinsics, target-fixed frame, and measurement models. Begin with a planar state such as `[x, y, psi, v, b_g]` if supported by available sensors; choose final state/process model based on observability and data. Propagate with differential-drive odometry/gyro and update with validated relative camera pose; use uncertainty, timestamps, innovation gating and covariance growth when vision becomes unavailable. Decide whether encoders serve as process inputs or measurements, and avoid counting their information twice. Derive Jacobians and tune Q/R from evidence; do not call current deterministic odometry an EKF. Develop/test offline against logs and simulation before motor integration.
5. **Guidance and trajectory tracking.** Design a smooth feasible approach to an aligned pre-dock pose then terminal capture, accounting for nonholonomic differential drive and target-face orientation. Evaluate curved trajectories and tracking control, wheel velocity mapping, speed/acceleration constraints, and feasible stopping. Continue using the verified low-level PI controller where possible. Do not assume in-place/reverse capability until resolved. Retain the working capture/abort logic or make a separately validated improvement.
6. **Later validation.** When hardware is available, conduct meaningful repeatability/off-axis trials and measure actual poses/gaps, capture outcome, stop behavior and failure modes. A dedicated contact sensor (e.g. suitable mechanical or magnetic sensing) could provide independent capture evidence if added and validated. Moving target is a later extension. No independent capture confirmation is currently implemented.

### First response expected from the new chat

Acknowledge the actual milestone (two v4.4 autonomous captures, one from 47 cm), identify the current open work and give the next concrete step without repeating the older tests. If I ask to continue technical development, focus on the next agreed engineering task (baseline archival/log analysis, IMU integration and EKF architecture, then trajectory guidance). If I am away from the robot, use the time for offline work rather than requiring physical tests. If I ask to update GitHub, check the actual available repo/files and whether the prior ZIP was applied before giving further commit instructions. Use the exact original files for code-dependent changes. Do not confuse this project with my separate ASRL ROME research or NASA internship.

## 13. Provenance and uncertainty

This handoff combines the console outputs provided in the copied conversation, the prior GitHub package documentation, and recovered earlier project notes. The latest docking results and commands are directly supported by console logs and operator observations. Some wiring, nominal model constants, source filenames and project plan details came from historical notes; verify against current hardware and exact repository files where necessary. No direct Pi or GitHub access was available while preparing this handoff. Current git HEAD, actual uploaded ZIP status, raw CSV contents and exact current source implementation were not independently inspected. No passwords are included.
