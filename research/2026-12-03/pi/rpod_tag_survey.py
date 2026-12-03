#!/usr/bin/env python3
"""Read-only AprilTag survey for RPOD v5. No serial or motor access."""
import argparse
import csv
import math
import time
from pathlib import Path
import cv2
import numpy as np

def detector():
    aruco = cv2.aruco
    dictionary = aruco.getPredefinedDictionary(aruco.DICT_APRILTAG_36h11)
    if hasattr(aruco, "ArucoDetector"):
        return aruco.ArucoDetector(dictionary).detectMarkers
    return lambda im: aruco.detectMarkers(im, dictionary)

def survey(gray, detect, K, dist, size):
    corners, ids, _ = detect(gray)
    if ids is None:
        return []
    h = size / 2
    obj = np.array([[-h,h,0],[h,h,0],[h,-h,0],[-h,-h,0]],np.float32)
    rows = []
    for tag, corner in zip(ids.flatten(), corners):
        if int(tag) not in (0,1,2):
            continue
        pts = np.ascontiguousarray(corner.reshape(4,2), dtype=np.float32)
        result = cv2.solvePnPGeneric(obj, pts, K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        candidates = []
        if result[0]:
            for rv,tv in zip(result[1],result[2]):
                rv,tv = rv.reshape(3),tv.reshape(3)
                if not np.isfinite(np.r_[rv,tv]).all():
                    continue
                R,_=cv2.Rodrigues(rv)
                if np.any((obj @ R.T + tv)[:,2] <= 0):
                    continue
                proj,_ = cv2.projectPoints(obj,rv,tv,K,dist)
                rms = float(np.sqrt(np.mean(np.sum((proj.reshape(4,2)-pts)**2,axis=1))))
                if math.isfinite(rms):
                    candidates.append((rms,rv,tv))
        candidates.sort(key=lambda c:c[0])
        if not candidates:
            rows.append([int(tag),-1,0,*([float("nan")]*7),*pts.flatten()])
        for j,(rms,rv,tv) in enumerate(candidates):
            rows.append([int(tag),j,len(candidates),*tv,*rv,rms,*pts.flatten()])
    return rows

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--tag-size-mm", type=float, default=50, help="Measured black-square boundary in mm, not white margin")
    ap.add_argument("--seconds",type=float,default=20)
    ap.add_argument("--label",default="survey")
    ap.add_argument("--calibration",type=Path,default=Path.home()/"ArduCam/Calibration/camera_640x480_constrained.npz")
    ap.add_argument("--output",type=Path,default=Path.home()/"RPOD/control/logs")
    args=ap.parse_args()
    if not (0<args.tag_size_mm<=200 and 0<args.seconds<=600):
        ap.error("Invalid size or duration")
    from picamera2 import Picamera2
    with np.load(args.calibration,allow_pickle=False) as cal:
        K=cal["K"]; dist=cal["dist"]
        if int(cal["width"])!=640 or int(cal["height"])!=480:
            raise ValueError("Calibration resolution mismatch")
    detect=detector()
    args.output.mkdir(parents=True,exist_ok=True)
    label="".join(c for c in args.label if c.isalnum() or c in "-_") or "survey"
    path=args.output/f"tag_survey_{label}_{time.strftime('%Y%m%d_%H%M%S')}.csv"
    camera=Picamera2()
    started=False
    try:
        camera.configure(camera.create_preview_configuration(main={"size":(640,480),"format":"RGB888"}))
        camera.start(); started=True
        time.sleep(2)
        start=time.monotonic()
        next_print=start
        seq=0
        with path.open("w",newline="") as f:
            w=csv.writer(f)
            w.writerow(["frame","host_time_s","tag_size_mm","id","branch","branch_count",
                        "tx_m","ty_m","tz_m","rx_rad","ry_rad","rz_rad","reproj_px",
                        "u0","v0","u1","v1","u2","v2","u3","v3"])
            while time.monotonic()-start<args.seconds:
                frame=camera.capture_array()
                t=time.monotonic()-start
                gray=cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY)
                rows=survey(gray,detect,K,dist,args.tag_size_mm/1000)
                if not rows:
                    w.writerow([seq,t,args.tag_size_mm,-1,-1,0]+[float("nan")]*15)
                for row in rows:
                    w.writerow([seq,t,args.tag_size_mm,*row])
                if time.monotonic()>=next_print:
                    good=[(f"ID {r[0]} z={r[5]*100:.1f} cm rms={r[9]:.2f}px" if r[9]<=3 else f"ID {r[0]} rejected: rms={r[9]:.2f}px") for r in rows if r[1]==0]
                    print(f"{t:.1f}s | "+("; ".join(good) or "No usable tag pose"),flush=True)
                    f.flush()
                    next_print=time.monotonic()+1
                seq+=1
                time.sleep(.10)
    finally:
        if started: camera.stop()
        camera.close()
        print(f"CSV: {path}",flush=True)

if __name__=="__main__":
    main()
