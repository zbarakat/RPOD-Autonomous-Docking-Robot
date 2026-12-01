"""RPOD forward-only wheel bench client. Bounded tests; raised wheels only."""
import csv
import time
from datetime import datetime
from pathlib import Path
import serial
from serial.tools import list_ports


def find_arduino():
    ports = [p.device for p in list_ports.comports()
             if (p.vid, p.pid) == (0x1A86, 0x7523)]
    if len(ports) != 1:
        raise SystemExit(f"Expected one CH340 Arduino, found {ports}")
    return ports[0]


def valid_command(cmd):
    fields = cmd.split()
    if fields in (["S"], ["C"]):
        return True
    if len(fields) != 4 or fields[0] not in ("P", "V"):
        return False
    try:
        l, r, ms = map(int, fields[1:])
    except ValueError:
        return False
    limit = 50 if fields[0] == "P" else 35
    return (0 <= l <= limit and 0 <= r <= limit and (l or r)
            and 300 <= ms <= 2000
            and (fields[0] == "P" or all(x == 0 or x >= 10 for x in (l, r))))


def main():
    port = find_arduino()
    print("Arduino detected:", port)
    folder = Path.home() / "RPOD/control/logs"
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / datetime.now().strftime("wheel_bench_%Y%m%d_%H%M%S.csv")
    with serial.Serial(port, 115200, timeout=0.1, write_timeout=0.5) as arduino:
        try:
            deadline = time.monotonic() + 5
            while time.monotonic() < deadline:
                if arduino.readline().decode(errors="replace").strip() == "RPOD WHEEL PI BENCH READY":
                    print("RPOD WHEEL PI BENCH READY")
                    break
            else:
                print("Wrong firmware or no startup response. No movement sent.")
                return
            with path.open("w", newline="") as f:
                writer = csv.writer(f)
                writer.writerow(["test", "elapsed_ms", "mode", "target_L", "target_R", "dt_ms",
                                 "delta_L", "delta_R", "rpm_L", "rpm_R", "pwm_L", "pwm_R"])
                print("Log:", path)
                print("P leftPWM rightPWM ms | V leftRPM rightRPM ms | S | C | Q")
                print("Forward only. PWM <= 50, RPM 10-35 or 0, duration 300-2000 ms.")
                test = 0
                while True:
                    cmd = " ".join(input("Command: ").upper().split())
                    if cmd == "Q":
                        break
                    if not valid_command(cmd):
                        print("Invalid command or out of range.")
                        continue
                    test += 1
                    arduino.write((cmd + "\n").encode("ascii"))
                    deadline = time.monotonic() + 3.5
                    while time.monotonic() < deadline:
                        line = arduino.readline().decode(errors="replace").strip()
                        if not line:
                            continue
                        print(line)
                        if line.startswith("DATA,"):
                            values = line.split(",")[1:]
                            if len(values) == 11:
                                writer.writerow([test] + values)
                                f.flush()
                        elif line.startswith(("DONE", "STOPPED", "COUNTS", "ERROR", "FAULT", "BUSY")):
                            if line.startswith(("FAULT", "BUSY", "ERROR")):
                                print("Test ended; switch motor power OFF before investigating.")
                                return
                            break
                    else:
                        print("No completion response; turn motor power OFF.")
                        break
        except (KeyboardInterrupt, EOFError):
            pass
        finally:
            try:
                arduino.write(b"S\n")
                print("Stop requested. Turn motor board OFF.")
            except serial.SerialException:
                print("Stop delivery failed. Turn motor board OFF immediately.")


if __name__ == "__main__":
    try:
        main()
    except serial.SerialException as exc:
        print(f"Serial error: {exc}. Turn motor board OFF.")
