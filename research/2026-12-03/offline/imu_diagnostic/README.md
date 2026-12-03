# RPOD v5 — standalone IMU diagnostic

No motor actuation. Do not modify v4.4 or the original wheel PI sketch. Disconnect motor power physically; do not rely on software. With all power disconnected, check GY-521 breakout supply and logic-level requirements and wiring. SDA=A4, SCL=A5, common ground; voltage depends on breakout. Use compatible I2C levels/pullups. Verify original wheel firmware is available and restorable before flashing. Open `software/arduino/imu_diagnostic/imu_diagnostic.ino` in Arduino IDE with the existing Nano board/processor/port settings. Requires an Arduino AVR Boards core supporting Wire timeout. No external Arduino libraries. Upload only when safe. Keep motor power disconnected throughout. Close serial monitor before opening logger. Return the Nano USB cable to Pi after flashing. Copy `imu_log.py` into `~/RPOD/control/` on Pi. Use the existing venv:

```
~/rpod-venv/bin/python ~/RPOD/control/imu_log.py --seconds 60 --label static
```

Keep stationary for entire recording. For a separate yaw test, manually turn the unpowered robot slowly about vertical (90 degrees counterclockwise then back, no motor commands):

```
~/rpod-venv/bin/python ~/RPOD/control/imu_log.py --seconds 20 --label yaw
```

Logs include raw accelerometer, temperature, gyro, MCU read-start time (not exact sensor conversion time) and host receive monotonic time (not synchronized). Gyro scale nominal 131 counts/(degree/s). Sampling configured 50 Hz, DLPF setting 3. Sequence gaps track missing serial records but do not prove all sensor conversions captured. Do not infer absolute yaw from gravity or assume raw Z sign until verified. Static SD does not determine bias random walk. Restore original `software/arduino/wheel_pi_bench/wheel_pi_bench.ino` before any v4.4 run. Verify restoration with motor power off. No hardware testing or Arduino compilation performed in authoring environment.
