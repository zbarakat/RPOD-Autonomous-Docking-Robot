"""Read-only diagnostic logger; no motor commands. Requires pyserial."""
import argparse, csv, math, statistics, time
from pathlib import Path
from datetime import datetime

def parse(line):
    p=line.strip().split(',')
    if len(p)!=10 or p[0]!='IMU': return None
    try: a=list(map(int,p[1:]))
    except ValueError: return None
    if not (0<=a[0]<2**32 and 0<=a[1]<2**32 and all(-32768<=v<=32767 for v in a[2:])): return None
    return a

def main():
    import serial
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--port',default='/dev/ttyUSB0'); p.add_argument('--seconds',type=float,default=60)
    p.add_argument('--label',choices=['static','yaw'],default='static')
    a=p.parse_args()
    if not math.isfinite(a.seconds) or not 1<=a.seconds<=300: p.error('seconds must be 1..300')
    folder=Path.home()/'RPOD/control/logs'; folder.mkdir(parents=True,exist_ok=True)
    path=folder/f'imu_{a.label}_{datetime.now():%Y%m%d_%H%M%S}.csv'
    rows=[]; gaps=0; elapsed_us=0; prev=None; intervals=[]
    with serial.Serial(a.port,115200,timeout=.25,exclusive=True) as ser, path.open('x',newline='') as file:
        w=csv.writer(file); w.writerow(['seq','mcu_t_us','elapsed_us','host_rx_monotonic_ns','ax_raw','ay_raw','az_raw','temp_raw','gx_raw','gy_raw','gz_raw'])
        print('Listening for diagnostic firmware. Motor power must remain OFF.',flush=True)
        start=None; deadline=time.monotonic()+10
        while time.monotonic()<deadline:
            line=ser.readline().decode('ascii',errors='replace').strip(); host=time.monotonic_ns()
            if line.startswith('ERROR:'): raise RuntimeError(line)
            data=parse(line)
            if data is None: continue
            if start is None: start=time.monotonic(); deadline=start+a.seconds
            seq,t,*raw=data
            if prev is not None:
                dseq=(seq-prev[0])%(2**32); dt=(t-prev[1])%(2**32)
                if dseq==0 or dt==0 or dt>5_000_000 or dseq>1000: raise RuntimeError('Timestamp/sequence discontinuity; inspect log')
                gaps+=dseq-1; elapsed_us+=dt; intervals.append(dt)
            prev=(seq,t); rows.append(raw); w.writerow([seq,t,elapsed_us,host,*raw]); file.flush()
    print('Log:',path)
    if len(rows)<2: raise RuntimeError('Insufficient diagnostic samples; check port and firmware')
    print(f'Samples={len(rows)}, observed rate={(len(rows)-1)*1e6/elapsed_us:.2f} Hz, missing sequence IDs={gaps}, largest read interval={max(intervals)/1000:.1f} ms')
    if a.label=='static':
        for i,axis in enumerate('XYZ',4):
            values=[r[i]*math.pi/(180*131) for r in rows]
            print(f'Gyro {axis}: mean={statistics.mean(values):+.6f} rad/s, sample SD={statistics.stdev(values):.6f} rad/s')
        print('Means are bias estimates only if the sensor remained stationary. SD is not a calibrated bias random-walk parameter.')
if __name__=='__main__': main()
