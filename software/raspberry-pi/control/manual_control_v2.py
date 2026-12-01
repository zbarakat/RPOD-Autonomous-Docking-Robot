"""RPOD v2: raised-wheel manual tests and encoder telemetry."""
import time
import serial

PORT = "/dev/ttyUSB0"
BAUD = 115200
COMMANDS = {"F", "B", "L", "R", "A", "D", "S", "C"}


def wait_response(arduino):
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline:
        line = arduino.readline().decode(errors="replace").strip()
        if line:
            print("Arduino:", line)
            if line.startswith(("DONE ", "STOPPED", "COUNTS ", "BUSY", "UNKNOWN")):
                return line
    return None


def main():
    with serial.Serial(PORT, BAUD, timeout=0.15, write_timeout=0.5) as arduino:
        try:
            deadline = time.monotonic() + 4.0
            ready = False
            while time.monotonic() < deadline:
                line = arduino.readline().decode(errors="replace").strip()
                if line:
                    print(line)
                if line == "RPOD ENCODER BENCH V2 READY":
                    ready = True
                    break
            if not ready:
                print("Expected v2 firmware startup not received. No movement commands sent.")
                return
            print("F forward | B backward | L/R turn | A/D spin | S stop | C counts | Q quit")
            while True:
                cmd = input("Command: ").strip().upper()
                if cmd == "Q":
                    break
                if cmd not in COMMANDS:
                    print("Invalid command")
                    continue
                arduino.write(cmd.encode("ascii"))
                arduino.flush()
                if wait_response(arduino) is None:
                    print("No response; ending test. Switch motor power OFF.")
                    break
        except (KeyboardInterrupt, EOFError):
            pass
        finally:
            try:
                arduino.write(b"S")
                arduino.flush()
                print("Stop command sent. Turn motor board OFF.")
            except serial.SerialException:
                print("Could not send stop; turn motor board OFF immediately.")


if __name__ == "__main__":
    main()
