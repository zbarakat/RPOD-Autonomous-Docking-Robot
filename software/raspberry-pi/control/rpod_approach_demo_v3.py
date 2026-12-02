#!/usr/bin/env python3
"""Stationary-tag approach demonstration. Preview by default; finite pulses only.
Uses existing RPOD WHEEL PI BENCH firmware. Optional bounded right-turn acquisition.
Not a full pose/docking controller.
"""
import argparse
import math
import time
from pathlib import Path


def guidance(z, bearing, stop_depth):
    """Positive camera bearing means tag to the robot's right (aligned camera assumed)."""
    if z <= stop_depth:
        return None, 'Stand-off reached'
    if not (0 < z <= 3.0) or abs(bearing) > 20:
        return None, 'Outside validated approach envelope'
    base = 15 if z > stop_depth + 0.20 else 12
    turn = max(-(base-10), min(base-10, 0.30*bearing))
    return (round(base+turn), round(base-turn)), 'Approach'


def search_command(diagnostic, enabled, misses, searches, limit, last_z, stop):
    """Search only for an absent tag, not for rejected/invalid pose measurements."""
    if not enabled or diagnostic != "No tag detected":
        return None, "STOP/no movement", False
    if last_z is not None and last_z <= stop + 0.15:
        return None, "Near stand-off: STOP/no blind search", False
    if searches >= limit:
        return None, "Search pulse limit reached: STOP", False
    if misses < 2:
        return None, "Waiting for second missing frame", True
    # Forward-only firmware: left wheel driven, right wheel commanded zero.
    return (15, 0), "SEARCH RIGHT (300 ms)", True

def read_pose(camera, detect, cv2, np, obj, K, dist, camera_roll):
    frame = camera.capture_array()
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = detect(gray)
    if ids is None:
        return None, "No tag detected"
    if 0 not in ids.flatten():
        return None, f"Detected IDs {ids.flatten().tolist()}, but not ID 0"
    i = np.flatnonzero(ids.flatten() == 0)[0]
    pts = np.ascontiguousarray(corners[i].reshape(4, 2), dtype=np.float32)
    ok, rv, tv = cv2.solvePnP(obj, pts, K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok or not np.isfinite(tv).all() or not np.isfinite(rv).all():
        return None, "ID 0 detected, pose solver failed"
    x, y, z = map(float, tv.reshape(3))
    if z <= 0:
        return None, "ID 0 detected, invalid depth"
    proj, _ = cv2.projectPoints(obj, rv, tv, K, dist)
    rms = float(np.sqrt(np.mean(np.sum((proj.reshape(4,2)-pts)**2, axis=1))))
    if not math.isfinite(rms) or rms > 3.0:
        return None, f"ID 0 detected, rejected reprojection error {rms:.2f} px"
    # Preserve native image/calibration coordinates; correct physical roll after PnP.
    if camera_roll == 180:
        x, y = -x, -y
    return (x, y, z, math.degrees(math.atan2(x,z)), rms), "OK"


def open_controller():
    import serial
    from serial.tools import list_ports
    ports = [p.device for p in list_ports.comports() if (p.vid,p.pid)==(0x1a86,0x7523)]
    if len(ports) != 1:
        raise RuntimeError(f'Expected one CH340 Arduino, found {ports}')
    s = serial.Serial(ports[0],115200,timeout=0.1,write_timeout=0.5)
    try:
        end = time.monotonic()+5
        while time.monotonic()<end:
            if s.readline().decode(errors='replace').strip() == 'RPOD WHEEL PI BENCH READY':
                s.write(b'S\n')
                end2=time.monotonic()+1.5
                while time.monotonic()<end2:
                    if s.readline().decode(errors='replace').strip()=='STOPPED':
                        return s
                break
        raise RuntimeError('Firmware or stop handshake failed')
    except BaseException:
        s.close()
        raise


def pulse(s, left, right):
    s.write(f'V {left} {right} 300\n'.encode('ascii'))
    end=time.monotonic()+2.0
    started=False
    while time.monotonic()<end:
        line=s.readline().decode(errors='replace').strip()
        if line=='START':
            started=True
        elif line.startswith(('FAULT','ERROR','BUSY')):
            raise RuntimeError(line)
        elif line=='DONE STOPPED' and started:
            return
    raise RuntimeError('No valid completion response')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--camera-roll',type=int,choices=[0,180],required=True,help='Physical camera roll relative to upright orientation')
    p.add_argument('--preview-seconds',type=float,default=60,help='Preview duration in seconds')
    p.add_argument('--arm',action='store_true',help='Enable motion only after physical validation')
    p.add_argument('--stop-depth',type=float,default=None,help='Measured camera-to-tag Z at safe stand-off, metres')
    p.add_argument('--tag-size',type=float,default=0.100,help='Outer black square width, metres')
    p.add_argument('--max-pulses',type=int,default=5,choices=range(1,26),metavar='1..25')
    p.add_argument('--search-right',action='store_true',help='Opt in to bounded right-turn search when no tag is visible')
    p.add_argument('--max-search-pulses',type=int,default=4,choices=range(1,9),metavar='1..8',help='Maximum search pulses across the entire armed session')
    p.add_argument('--calibration',type=Path,default=Path.home()/'ArduCam/Calibration/camera_640x480_constrained.npz')
    a=p.parse_args()
    if not (1 <= a.preview_seconds <= 300):
        p.error('Preview duration must be 1 to 300 seconds')
    if a.arm and a.stop_depth is None:
        p.error('--arm requires measured --stop-depth')
    stop=a.stop_depth if a.stop_depth is not None else 0.50
    if not (0.15<=stop<=2.0 and 0.03<=a.tag_size<=0.5):
        p.error('Invalid depth or tag size')
    import cv2
    import numpy as np
    from picamera2 import Picamera2
    with np.load(a.calibration) as cal:
        K,dist=cal['K'].copy(),cal['dist'].copy()
        if (int(cal['width']),int(cal['height']))!=(640,480):
            raise RuntimeError('Calibration must be 640x480')
    aruco=cv2.aruco
    dictionary=aruco.getPredefinedDictionary(aruco.DICT_APRILTAG_36h11)
    detect=aruco.ArucoDetector(dictionary).detectMarkers if hasattr(aruco,'ArucoDetector') else lambda im: aruco.detectMarkers(im,dictionary)
    h=a.tag_size/2
    obj=np.array([[-h,h,0],[h,h,0],[h,-h,0],[-h,-h,0]],np.float32)
    camera=Picamera2()
    s=None
    running=False
    try:
        camera.configure(camera.create_preview_configuration(main={'size':(640,480),'format':'RGB888'}))
        camera.start();running=True;time.sleep(2)
        if a.arm:
            s=open_controller()
            print('Arduino handshake OK. Check clear floor, supported camera and safe stand-off.')
            if input('Turn motor board ON only if ready; type ARM to proceed: ').strip()!='ARM':
                return
        else:
            print('PREVIEW ONLY: no serial connection, no motor commands.')
        print(f'Stop depth: {stop:.3f} m; tag width: {a.tag_size:.3f} m')
        print(f'Calibration: {a.calibration}; camera roll: {a.camera_roll} deg', flush=True)
        deadline=time.monotonic()+a.preview_seconds
        k=0
        searches=0
        misses=0
        last_z=None
        # Bound both the number of motor pulses and the elapsed armed time.
        if a.arm: deadline=time.monotonic()+90
        while time.monotonic() < deadline and (not a.arm or k < a.max_pulses):
            pose,diagnostic=read_pose(camera,detect,cv2,np,obj,K,dist,a.camera_roll)
            if pose is None:
                misses = misses+1 if diagnostic == "No tag detected" else 0
                cmd, reason, can_continue = search_command(diagnostic,a.search_right,misses,searches,a.max_search_pulses,last_z,stop)
                print(f'{diagnostic}. {reason} | {cmd}',flush=True)
                if a.arm:
                    if not can_continue: break
                    if cmd is not None:
                        searches+=1
                        k+=1
                        print(f'Search pulse {searches}/{a.max_search_pulses}; total pulse {k}/{a.max_pulses}',flush=True)
                        pulse(s,*cmd)
                        time.sleep(.35)
                    else:
                        time.sleep(.3)
                else:
                    time.sleep(.3)
                continue
            misses=0
            x,y,z,bearing,rms=pose
            last_z=z
            cmd,reason=guidance(z,bearing,stop)
            print(f'Xright={x:+.3f} Ydown={y:+.3f} Z={z:.3f} m | bearing={bearing:+.1f} deg | reproj={rms:.2f}px | {reason} | {cmd}',flush=True)
            if a.arm:
                if cmd is None: break
                k+=1
                print(f'Approach pulse {k}/{a.max_pulses}',flush=True)
                pulse(s,*cmd)
                time.sleep(.35)
            else:
                time.sleep(.3)
        if a.arm: print(f'Completed session: {k} requested pulses ({searches} search).')
        print('Session finished. No further movement requested.')
    except KeyboardInterrupt:
        print('Interrupted by operator.')
    finally:
        if s is not None:
            try: s.write(b'S\n')
            except Exception: print('Stop delivery failed; switch motor board OFF immediately.')
            s.close()
        if running: camera.stop()
        print('Keep motor board OFF when not testing.')


if __name__=='__main__':
    main()
