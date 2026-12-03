#!/usr/bin/env python3
"""RPOD v4.4 Ramp Assist: supervised docking with bounded low-speed ramp support.
Keeps v3 camera pose and bearing guidance; uses existing wheel PI firmware.
Preview by default. Terminal travel is opt-in and limited. No capture sensor.
Wheel anomalies cause a stop, not a declaration of magnetic capture.
The 0.0391 m tag model is an empirical scale correction, not a physical tag size.
"""
import argparse
import csv
import math
import re
import time
from datetime import datetime
from pathlib import Path

DOCK_DEPTH = 0.005  # measured lens-to-tag depth when physically docked, m
HANDOFF_DEPTH = 0.25  # earlier handoff after observed tag loss at 0.227 m
METRES_PER_COUNT = math.pi * 0.070 / 1440  # nominal diameter / encoder resolution
FINAL_ZONE = .045  # nominal gap below which to slow down, m
MAX_TERMINAL = .28
MAX_EXTRA = .035
RAMP_ZONE = .12  # nominal final 12 cm; not a measured ramp location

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
    s = serial.Serial(ports[0],115200,timeout=0.1,write_timeout=0.5,exclusive=True)
    try:
        end = time.monotonic()+5
        while time.monotonic()<end:
            if s.readline().decode(errors='replace').strip() == 'RPOD WHEEL PI RAMP READY':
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



def read_counts(s):
    """C queries cumulative counts without resetting them, per bench logs."""
    s.write(b'C\n')
    deadline = time.monotonic() + 1.5
    while time.monotonic() < deadline:
        line = s.readline().decode(errors='replace').strip()
        if line.startswith(('FAULT', 'ERROR', 'BUSY')):
            raise RuntimeError(line)
        match = re.fullmatch(r'COUNTS L=(-?\d+) R=(-?\d+)', line)
        if match:
            return tuple(map(int, match.groups()))
    raise RuntimeError('No valid encoder count response')


def pulse(s, left, right, telemetry=None, ramp=False):
    """Keep the verified 300 ms firmware command; require completion and motion."""
    if not (0 <= left <= 20 and 0 <= right <= 20 and (left or right)):
        raise RuntimeError('Unsafe wheel command')
    if any(0 < rpm < 10 for rpm in (left, right)):
        raise RuntimeError('Wheel target below validated limit')
    if ramp and not (10 <= left <= 14 and 10 <= right <= 14):
        raise RuntimeError('Ramp wheel command outside limits')
    before = read_counts(s)
    mode = 'R' if ramp else 'V'
    s.write(f'{mode} {left} {right} 300\n'.encode('ascii'))
    end = time.monotonic() + 2.0
    started = False
    samples = 0
    while time.monotonic() < end:
        line = s.readline().decode(errors='replace').strip()
        if line == 'START':
            started = True
        elif line.startswith(('FAULT', 'ERROR', 'BUSY')):
            raise RuntimeError(line)
        elif line.startswith('DATA,') and started:
            fields = line.split(',')
            if len(fields) != 12 or fields[2] != mode or tuple(map(int,fields[3:5])) != (left,right):
                raise RuntimeError('Malformed or mismatched wheel telemetry')
            if any(not 0 <= int(v) <= 50 for v in fields[10:12]):
                raise RuntimeError('PWM exceeds expected limit')
            samples += 1
            if telemetry is not None:
                elapsed, dt, dl_sample, dr_sample = map(int, (fields[1], fields[5], fields[6], fields[7]))
                if not (0 < dt <= 200):
                    raise RuntimeError('Invalid telemetry interval')
                telemetry.append((elapsed, dt, dl_sample, dr_sample, int(fields[10]), int(fields[11])))
        elif line == 'DONE STOPPED' and started:
            break
    else:
        raise RuntimeError('No valid completion response')
    if samples == 0 or (telemetry is not None and (len(telemetry) < 3 or telemetry[-1][0] < 250)):
        raise RuntimeError('Incomplete wheel telemetry during pulse')
    time.sleep(.35)  # let the robot settle before measuring cumulative counts
    after = read_counts(s)
    dl, dr = (after[0]-before[0], after[1]-before[1])
    if any(rpm > 0 and dn <= 0 for rpm, dn in zip((left, right), (dl, dr))):
        raise RuntimeError(f'No forward encoder motion: L={dl}, R={dr}')
    if max(abs(dl), abs(dr)) > 300:
        raise RuntimeError(f'Implausible encoder delta: L={dl}, R={dr}')
    return dl, dr


def handoff_ok(pose):
    if pose is None:
        return False
    x, y, z, bearing, rms = pose
    return (all(math.isfinite(v) for v in pose) and
            HANDOFF_DEPTH - .02 <= z <= HANDOFF_DEPTH and abs(x) <= .010 and abs(y) <= .025
            and abs(bearing) <= 3 and rms <= 2.0)


def terminal_goal(poses, cap, extra=0.0):
    """Three stationary observations must agree before committing to dead reckoning."""
    if len(poses) != 3 or not all(handoff_ok(p) for p in poses):
        raise RuntimeError('Terminal handoff rejected: depth, bearing or pose quality')
    depths = [p[2] for p in poses]
    if max(depths)-min(depths) > .005 or max(p[3] for p in poses)-min(p[3] for p in poses) > 1.0:
        raise RuntimeError('Terminal handoff rejected: inconsistent depth or bearing')
    z = sorted(depths)[1]
    return z, min(cap, z-DOCK_DEPTH+extra)


def heading_command(heading_deg, reference_deg, final=False):
    """Right-positive heading. Positive error drives L faster than R."""
    error = reference_deg - heading_deg
    trim = max(-2, min(2, round(0.8 * error)))
    if final:
        # Keep both wheels at or above the firmware minimum of 10 RPM.
        # 10/10 straight, 12/10 or 10/12 if a heading correction is needed.
        return (12, 10) if trim > 0 else (10, 12) if trim < 0 else (10, 10)
    return (12 + trim, 12 - trim)


def pulse_reserve(cmd, ramp=False):
    """Nominal conservative encoder budget reserve, not a physical travel guarantee."""
    return .020 if ramp else (.012 if cmd == (10, 10) else .014)


def wheel_anomaly(samples, cmd=(12, 12), final=False):
    """Heuristic for late-pulse stall or strong asymmetry, not a contact sensor.
    Counts normalized to a 100 ms interval. Ignore startup transient.
    """
    for elapsed, dt, dl, dr, *_ in samples:
        if elapsed < 250:
            continue
        lo, hi = sorted((dl * 100 / dt, dr * 100 / dt))
        if lo <= 4 and hi >= 20:
            return 'ASYMMETRIC_LOW_MOTION'
        if hi <= 4:
            return 'BOTH_WHEELS_LOW_MOTION'
        if final:
            # Empirical contact-like signature: a wheel accelerates substantially
            # beyond command while left/right tracking diverges. Not proof of capture.
            rpm_l = dl * 60000 / (1440 * dt)
            rpm_r = dr * 60000 / (1440 * dt)
            ratio_l, ratio_r = rpm_l / cmd[0], rpm_r / cmd[1]
            if max(ratio_l, ratio_r) >= 1.30 and abs((rpm_l-cmd[0])-(rpm_r-cmd[1])) >= 5.0 - 1e-9:
                return 'FINAL_ASYMMETRIC_OVERSPEED'
    return None


class DemoView:
    """Read-only camera mirror; no serial or motor access. Drop frames rather than queue."""
    def __init__(self, cv2, roll, port):
        import threading
        import queue
        from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
        self.cv2, self.roll = cv2, roll
        self.pending = queue.Queue(maxsize=1)
        self.stop_event = threading.Event()
        self.lock = threading.Lock()
        self.jpg = None
        self.status = ('WAITING FOR ARM / PREVIEW', 'Motors are not commanded by this web page.', time.monotonic())
        self.last_frame = 0.0
        self.reported = False
        view = self
        page = b'''<!doctype html><html><head><meta charset="utf-8"><title>RPOD | Live docking</title><meta name="viewport" content="width=device-width,initial-scale=1"><style>body{background:#101821;color:#e8eef5;font:17px system-ui;max-width:920px;margin:24px auto;padding:0 18px}h1{margin-bottom:4px}p{color:#b6c5d6}img{width:100%;max-width:800px;background:#182535;border:1px solid #526277;border-radius:8px}small{color:#b6c5d6}</style></head><body><h1>RPOD | Live docking</h1><p>Onboard camera &middot; AprilTag guidance &middot; wheel odometry</p><img id="cam" alt="Waiting for live camera frames"><p id="status">Connecting...</p><small>Read-only display. Pose values are the last guidance sample, not a new estimate on every video frame. During terminal approach, position feedback is encoder-based.</small><script>const im=document.getElementById('cam'),st=document.getElementById('status');async function frame(){try{const r=await fetch('/frame.jpg',{cache:'no-store'});if(!r.ok)throw Error();const age=Number(r.headers.get('X-Frame-Age'));const blob=await r.blob();const url=URL.createObjectURL(blob);const old=im.src;im.src=url;if(old.startsWith('blob:'))URL.revokeObjectURL(old);st.textContent=age>1?'STALE FRAME - camera not updating':'LIVE | frame age '+age.toFixed(2)+' s';}catch(e){st.textContent='Stream unavailable / controller stopped';}setTimeout(frame,220);}frame();</script></body></html>'''
        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args): pass
            def do_GET(self):
                if self.path == '/':
                    data, content, age = page, 'text/html; charset=utf-8', None
                elif self.path == '/frame.jpg':
                    with view.lock:
                        item = view.jpg
                    if item is None:
                        self.send_error(503); return
                    data, stamp = item
                    content, age = 'image/jpeg', time.monotonic()-stamp
                else:
                    self.send_error(404); return
                self.send_response(200)
                self.send_header('Content-Type', content)
                self.send_header('Content-Length', str(len(data)))
                self.send_header('Cache-Control', 'no-store')
                if age is not None: self.send_header('X-Frame-Age', f'{age:.3f}')
                self.end_headers()
                try: self.wfile.write(data)
                except OSError: pass
        self.server = ThreadingHTTPServer(('127.0.0.1', port), Handler)
        self.server.daemon_threads = True
        self.http_thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.worker = threading.Thread(target=self.encode_loop, daemon=True)
        self.worker.start(); self.http_thread.start()
        print(f'LIVE VIEW: http://localhost:{port} via SSH tunnel', flush=True)

    def update(self, state, detail=''):
        with self.lock:
            self.status = (state, detail, time.monotonic())

    def callback(self, request):
        # Picamera2 callback: copy only, never call capture_array here.
        now = time.monotonic()
        if self.stop_event.is_set() or now-self.last_frame < .2 or self.pending.full(): return
        self.last_frame = now
        try:
            self.pending.put_nowait((request.make_array('main').copy(), now))
        except Exception as exc:
            if not self.reported:
                print('Live view callback warning:', exc, flush=True); self.reported = True

    def encode_loop(self):
        import queue
        c = self.cv2
        while not self.stop_event.is_set():
            try: frame, stamp = self.pending.get(timeout=.2)
            except queue.Empty: continue
            try:
                if self.roll == 180: frame = c.rotate(frame, c.ROTATE_180)
                with self.lock: state, detail, updated = self.status
                c.rectangle(frame,(0,0),(639,84),(12,20,30),-1)
                c.putText(frame,state[:68],(8,22),c.FONT_HERSHEY_SIMPLEX,.55,(100,240,170),1,c.LINE_AA)
                c.putText(frame,detail[:92],(8,45),c.FONT_HERSHEY_SIMPLEX,.45,(240,240,240),1,c.LINE_AA)
                c.putText(frame,f'Last status {max(0,stamp-updated):.1f} s old | display only',(8,69),c.FONT_HERSHEY_SIMPLEX,.45,(200,210,220),1,c.LINE_AA)
                c.drawMarker(frame,(320,240),(180,220,255),c.MARKER_CROSS,16,1)
                ok, buf = c.imencode('.jpg',frame,[c.IMWRITE_JPEG_QUALITY,70])
                if ok:
                    with self.lock: self.jpg=(buf.tobytes(),stamp)
            except Exception as exc:
                if not self.reported:
                    print('Live view encoding warning:', exc, flush=True); self.reported=True

    def close(self):
        self.stop_event.set()
        self.server.shutdown(); self.server.server_close()
        self.worker.join(timeout=1)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--view-port', type=int, default=8002)
    p.add_argument('--camera-roll', type=int, choices=[0,180], default=180)
    p.add_argument('--tag-size', type=float, default=.0391)
    p.add_argument('--preview-seconds', type=float, default=10)
    p.add_argument('--arm', action='store_true')
    p.add_argument('--search-right', action='store_true')
    p.add_argument('--max-search-pulses', type=int, choices=range(1,9), default=8)
    p.add_argument('--max-pulses', type=int, choices=range(1,26), default=25,
                   help='Maximum vision and search pulses, separate from terminal budget')
    p.add_argument('--terminal-limit', type=float, default=0.0,
                   help='Maximum encoder travel in metres; 0 disables terminal movement')
    p.add_argument('--terminal-extra', type=float, default=0.0,
                   help='Optional supervised range allowance in metres (max .035); default 0')
    p.add_argument('--wheel-track', type=float, default=.140,
                   help='Wheel centre-to-centre track in metres (default approximate 0.140)')
    p.add_argument('--calibration', type=Path, default=Path.home()/'ArduCam/Calibration/camera_640x480_constrained.npz')
    a = p.parse_args()
    if not (1 <= a.preview_seconds <= 300 and .03 <= a.tag_size <= .5 and 0 <= a.terminal_limit <= MAX_TERMINAL and 0 <= a.terminal_extra <= MAX_EXTRA and .10 <= a.wheel_track <= .20):
        p.error('Invalid preview duration, tag size or terminal travel cap')
    import cv2
    import numpy as np
    from picamera2 import Picamera2
    with np.load(a.calibration) as cal:
        K, dist = cal['K'].copy(), cal['dist'].copy()
        if (int(cal['width']), int(cal['height'])) != (640,480):
            raise RuntimeError('Calibration must be 640x480')
    aruco = cv2.aruco
    dictionary = aruco.getPredefinedDictionary(aruco.DICT_APRILTAG_36h11)
    detect = aruco.ArucoDetector(dictionary).detectMarkers if hasattr(aruco,'ArucoDetector') else lambda im: aruco.detectMarkers(im,dictionary)
    h = a.tag_size/2
    obj = np.array([[-h,h,0],[h,h,0],[h,-h,0],[-h,-h,0]],np.float32)
    camera = Picamera2()
    s = None
    running = False
    f = None
    view = None
    try:
        camera.configure(camera.create_preview_configuration(main={'size':(640,480),'format':'RGB888'}))
        view = DemoView(cv2, a.camera_roll, a.view_port)
        camera.post_callback = view.callback
        camera.start(); running=True; time.sleep(2)
        if a.arm:
            s = open_controller()
            print('Ramp firmware handshake OK. Clear floor; target secured; switch accessible.')
            print('Ramp assist: final 12 cm nominal; PWM <=50; no automatic stall retries.')
            print(f'Terminal travel cap: {a.terminal_limit:.3f} m. Range allowance: {a.terminal_extra:.3f} m. No capture sensor.')
            if a.terminal_extra > 0:
                print('Extra range is unvalidated: use only on a clear, aligned, supervised magnetic-docking fixture.')
            if input('Power fault resolved, board electrically safe, path clear? Type ARM to proceed: ').strip() != 'ARM':
                return
        else:
            print('PREVIEW ONLY: no serial connection, no motor commands.')
        folder = Path.home()/'RPOD/control/logs'
        folder.mkdir(parents=True, exist_ok=True)
        path = folder/datetime.now().strftime('docking_v4_4_ramp_%Y%m%d_%H%M%S.csv')
        f = path.open('x', newline='')
        writer = csv.writer(f)
        writer.writerow(['time_s','state','pulse','x_m','y_m','z_m','bearing_deg','reproj_px','rpm_L_cmd','rpm_R_cmd','delta_L','delta_R','step_m','terminal_travel_m','reason'])
        print('Log:', path, flush=True)
        start = time.monotonic()
        deadline = start + (90 if a.arm else a.preview_seconds)
        k = searches = misses = 0
        last_z = None
        outcome = 'TIME_LIMIT'
        def log(state, index, pose=None, cmd=None, counts=None, travel=None, reason=''):
            step = sum(counts)*METRES_PER_COUNT/2 if counts is not None else ''
            writer.writerow([round(time.monotonic()-start,3),state,index,
                             *(pose or ['']*5),*(cmd or ['']*2),
                             *(counts if counts is not None else ['']*2),step,
                             travel if travel is not None else '',reason])
            f.flush()
            # Display telemetry only; never feed display state back into guidance.
            if state == 'VISION' and pose is not None:
                x,y,z,bearing,rms = pose
                view.update('VISION GUIDANCE' if a.arm else 'VISION PREVIEW',
                            f'Z {z*100:.1f} cm | X {x*100:+.1f} cm | bearing {bearing:+.1f} deg | RMS {rms:.2f} px')
            elif state == 'SEARCH':
                view.update('TARGET NOT ACQUIRED / STOP', reason)
            elif state == 'HANDOFF':
                view.update('VISION HANDOFF', reason)
            elif state == 'TERMINAL':
                view.update('RAMP ASSIST / ENCODER ODOMETRY' if 'ramp=1' in reason else 'TERMINAL / ENCODER ODOMETRY', f'Travel {travel*100:.1f} cm | command L/R {cmd[0]}/{cmd[1]} RPM | pulse {index}')
            elif state in ('STOP','ABORT'):
                view.update(state, reason)
        def get_pose():
            return read_pose(camera, detect, cv2, np, obj, K, dist, a.camera_roll)
        while time.monotonic() < deadline:
            pose, diagnostic = get_pose()
            if pose is None:
                misses = misses+1 if diagnostic == 'No tag detected' else 0
                # Only search BEFORE first acquisition. No blind search after loss.
                cmd, reason, can_continue = search_command(diagnostic,a.search_right and last_z is None,misses,searches,a.max_search_pulses,last_z,HANDOFF_DEPTH)
                print(f'SEARCH/STOP: {diagnostic}. {reason} | {cmd}',flush=True)
                log('SEARCH',k,cmd=cmd,reason=reason)
                if a.arm:
                    if not can_continue:
                        outcome='VISION_LOST_OR_SEARCH_LIMIT'; break
                    if cmd is not None:
                        if k >= a.max_pulses:
                            outcome='VISION_PULSE_LIMIT'; break
                        k+=1; searches+=1
                        counts=pulse(s,*cmd)
                        log('SEARCH_PULSE',k,cmd=cmd,counts=counts)
                    else:
                        time.sleep(.3)
                else:
                    time.sleep(.3)
                continue
            misses=0
            x,y,z,bearing,rms=pose
            last_z=z
            cmd,reason=guidance(z,bearing,HANDOFF_DEPTH)
            print(f'VISION X={x:+.3f} Y={y:+.3f} Z={z:.3f} m bearing={bearing:+.1f} deg RMS={rms:.2f} px | {reason} | {cmd}',flush=True)
            log('VISION',k,pose,cmd,reason=reason)
            if z <= HANDOFF_DEPTH:
                # Remain stationary and confirm the vision pose before any blind travel.
                poses=[pose]
                for _ in range(2):
                    time.sleep(.3)
                    nxt, diag=get_pose()
                    poses.append(nxt)
                    log('HANDOFF_CHECK',k,nxt,reason=diag)
                try:
                    z0, goal=terminal_goal(poses,a.terminal_limit,a.terminal_extra)
                except RuntimeError as exc:
                    print(exc,flush=True)
                    outcome='HANDOFF_REJECTED'; break
                print(f'HANDOFF accepted: Z={z0:.3f} m; requested terminal travel={goal:.3f} m',flush=True)
                log('HANDOFF',k,pose,travel=0,reason=f'goal_m={goal:.5f}')
                if not a.arm or goal <= 0:
                    outcome='HANDOFF_PREVIEW' if not a.arm else 'STANDOFF_ONLY'; break
                # Hold the last camera line-of-sight heading with wheel odometry.
                # This is not a measurement of the target's docking-face orientation.
                reference_deg=sorted(p[3] for p in poses)[1]
                travel=0.0
                diff=0.0
                heading_deg=0.0
                print(f'HEADING HOLD: reference={reference_deg:+.2f} deg; track={a.wheel_track:.3f} m',flush=True)
                log('HEADING_REFERENCE',k,reason=f'ref_deg={reference_deg:.4f};track_m={a.wheel_track:.4f}')
                for j in range(1,41):
                    if time.monotonic() >= deadline:
                        outcome='TIME_LIMIT'; break
                    # Slow the last few centimetres, including the bounded range
                    # allowance. Never issue a pulse just because capture is absent.
                    final = z0-DOCK_DEPTH-travel <= FINAL_ZONE
                    cmd=heading_command(heading_deg,reference_deg,final=final)
                    ramp = z0-DOCK_DEPTH-travel <= RAMP_ZONE
                    if goal-travel < pulse_reserve(cmd, ramp=ramp):
                        outcome='TERMINAL_BUDGET_REACHED_CAPTURE_UNVERIFIED'; break
                    telemetry=[]
                    counts=pulse(s,*cmd,telemetry=telemetry,ramp=ramp)
                    step=sum(counts)*METRES_PER_COUNT/2
                    travel+=step
                    diff+=(counts[1]-counts[0])*METRES_PER_COUNT
                    heading_deg=math.degrees(-diff/a.wheel_track)
                    heading_error=reference_deg-heading_deg
                    print(f'TERMINAL {j}: {"FINAL" if final else "CRUISE"} RPM={cmd} ramp={int(ramp)} dL={counts[0]} dR={counts[1]} step={step*100:.2f} cm travel={travel*100:.2f}/{goal*100:.2f} cm heading={heading_deg:+.2f} deg error={heading_error:+.2f} deg remaining_est={(z0-DOCK_DEPTH-travel)*100:.2f} cm budget_left={(goal-travel)*100:.2f} cm',flush=True)
                    log('TERMINAL',j,cmd=cmd,counts=counts,travel=travel,
                        reason=f'heading_deg={heading_deg:.4f};error_deg={heading_error:.4f};ref_deg={reference_deg:.4f};final={int(final)};ramp={int(ramp)};budget_left_m={goal-travel:.5f}')
                    anomaly=wheel_anomaly(telemetry,cmd,final=final)
                    for elapsed, dt, dl_sample, dr_sample, pwm_l, pwm_r in telemetry:
                        log('TERMINAL_SAMPLE',j,cmd=cmd,counts=(dl_sample,dr_sample),travel=travel,
                            reason=f'elapsed_ms={elapsed};dt_ms={dt};pwm_L={pwm_l};pwm_R={pwm_r};ramp={int(ramp)}')
                    if anomaly:
                        print(f'CONTACT-LIKE STOP: {anomaly}; verify capture or obstruction physically.',flush=True)
                        outcome='TERMINAL_WHEEL_ANOMALY_CAPTURE_UNVERIFIED'; break
                    if abs(heading_error) > 5.0 or abs(heading_deg)>8.0:
                        outcome='TERMINAL_HEADING_LIMIT'; break
                    if step < .003:
                        outcome='TERMINAL_LOW_MOTION_CAPTURE_UNVERIFIED'; break
                    if step > .020:
                        outcome='TERMINAL_UNEXPECTED_MOTION'; break
                    if travel > a.terminal_limit:
                        outcome='TERMINAL_CAP_EXCEEDED'; break
                    if travel >= goal:
                        outcome='TERMINAL_BUDGET_REACHED_CAPTURE_UNVERIFIED'; break
                else:
                    outcome='TERMINAL_PULSE_LIMIT'
                print(f'Estimated terminal travel: {travel:.4f} m; wheel distance difference: {diff:.4f} m',flush=True)
                break
            if not a.arm:
                time.sleep(.3); continue
            if cmd is None:
                outcome='OUTSIDE_APPROACH_ENVELOPE'; break
            if k >= a.max_pulses:
                outcome='VISION_PULSE_LIMIT'; break
            k+=1
            counts=pulse(s,*cmd)
            log('APPROACH_PULSE',k,pose,cmd,counts)
        print('RESULT:',outcome,flush=True)
        log('STOP',k,reason=outcome)
        print('Motion complete or aborted. Verify magnetic capture physically; no automatic confirmation.')
    except KeyboardInterrupt:
        print('Interrupted by operator.')
    except Exception as exc:
        print(f'ABORT: {exc}. Switch motor board OFF.',flush=True)
        if f is not None:
            log('ABORT',0,reason=str(exc))
    finally:
        if s is not None:
            try:
                s.write(b'S\n')
                end=time.monotonic()+1.5
                while time.monotonic()<end:
                    if s.readline().decode(errors='replace').strip() == 'STOPPED':
                        print('STOP acknowledged.',flush=True); break
                else:
                    print('STOP not acknowledged; switch motor board OFF immediately.',flush=True)
            except Exception: print('Stop delivery failed; switch motor board OFF immediately.')
            s.close()
        if f is not None: f.close()
        if running: camera.stop()
        if view is not None: view.close()
        print('Keep motor board OFF when not testing.')


if __name__=='__main__':
    main()
