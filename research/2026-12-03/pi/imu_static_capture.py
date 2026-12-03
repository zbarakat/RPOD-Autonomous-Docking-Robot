#!/usr/bin/env python3
"""Read-only capture of RPOD IMU diagnostic serial stream."""
import argparse
import csv
import time
from datetime import datetime
from pathlib import Path
import serial


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--port', default='/dev/ttyUSB0')
    p.add_argument('--seconds', type=float, default=60)
    p.add_argument('--warmup', type=float, default=60)
    p.add_argument('--label', default='static')
    a = p.parse_args()
    if a.seconds <= 0 or a.warmup < 0 or not a.label.replace('_','').isalnum():
        p.error('Use positive seconds, nonnegative warmup and an alphanumeric/underscore label')
    folder = Path.home() / 'RPOD' / 'control' / 'logs'
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / ('imu_' + a.label + '_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f') + '.csv')
    with serial.Serial(a.port, 115200, timeout=0.2) as ser:
        print('Connected. Keep robot still. Waiting for IMU data...', flush=True)
        def read_sample():
            raw = ser.readline().decode('ascii', errors='replace').strip()
            fields = raw.split(',')
            if len(fields) == 10 and fields[0] == 'IMU':
                try:
                    return [int(v) for v in fields[1:]]
                except ValueError:
                    pass
            if raw.startswith(('ERROR', 'IMU_READY')):
                print(raw, flush=True)
            return None
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            if read_sample() is not None:
                break
        else:
            raise SystemExit('No valid IMU samples in 10 seconds. Check firmware, USB and serial port.')
        print(f'Warming up for {a.warmup:g} seconds...', flush=True)
        end = time.monotonic() + a.warmup
        while time.monotonic() < end:
            read_sample()
        print(f'Recording for {a.seconds:g} seconds...', flush=True)
        n = 0
        start = time.monotonic()
        report = 10
        try:
            with path.open('w', newline='') as f:
                w = csv.writer(f)
                w.writerow(['host_elapsed_s','seq','t_us','ax','ay','az','temp','gx','gy','gz'])
                while time.monotonic() - start < a.seconds:
                    s = read_sample()
                    t = time.monotonic() - start
                    if s is not None and t < a.seconds:
                        w.writerow([f'{t:.6f}', *s])
                        n += 1
                    if t >= report:
                        print(f'{t:.0f}s: {n} samples', flush=True)
                        report += 10
        except KeyboardInterrupt:
            print('Stopped by user; preserving recorded samples.', flush=True)
        print(f'Saved {n} samples to {path}', flush=True)
        if n == 0:
            raise SystemExit('No samples recorded; check USB connection.')

if __name__ == '__main__':
    main()
