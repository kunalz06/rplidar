#!/usr/bin/env python3
"""Real-time LiDAR-only SLAM with BreezySLAM, browser map, live saving and replay."""
import argparse
import csv
import io
import json
import math
import statistics
import os
import subprocess
import sys
import threading
import time
import webbrowser
from collections import defaultdict
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

from PIL import Image, ImageDraw
from breezyslam.algorithms import RMHC_SLAM
from breezyslam.sensors import Laser
from rplidar import RPLidar

HERE = Path(__file__).resolve().parent
HTML = (HERE / "viewer.html").read_bytes()
class State:
    def __init__(self, output):
        self.lock = threading.RLock()
        self.stopping = threading.Event()
        self.output = output
        self.status = {"phase":"starting","scans":0,"valid_points":0,"pose":None,
                       "elapsed_s":0,"matched_scans":0,"last_error":"","output":str(output),"saved_at":None}
        self.png = None
        self.raw_map = None
        self.positions = []
        self.meters = 24
        self.pixels = 800
        self.last_save = 0
        self.start = time.monotonic()

    def save(self):
        with self.lock:
            if self.raw_map is None:
                return False
            self.output.mkdir(parents=True, exist_ok=True)
            # BreezySLAM image rows run downward; invert for ROS occupancy map PGM.
            base = Image.frombytes("L",(self.pixels,self.pixels),self.raw_map)
            base.transpose(Image.Transpose.FLIP_TOP_BOTTOM).save(self.output/"map.pgm")
            (self.output/"map.yaml").write_text(
                f"image: map.pgm\nresolution: {self.meters/self.pixels:.7f}\n"
                f"origin: [{-self.meters/2:.3f}, {-self.meters/2:.3f}, 0.0]\n"
                "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")
            if self.png:
                (self.output/"live_map.png").write_bytes(self.png)
            with (self.output/"trajectory.csv").open("w",newline="") as f:
                w=csv.writer(f)
                w.writerow(["time_s","x_m","y_m","theta_deg"])
                w.writerows(self.positions)
            self.status["saved_at"]=datetime.now().isoformat(timespec="seconds")
            (self.output/"status.json").write_text(json.dumps(self.status,indent=2))
            self.last_save=time.monotonic()
            return True

state = None

class Handler(BaseHTTPRequestHandler):
    def log_message(self, *_):
        return
    def respond(self, code, body, kind):
        self.send_response(code)
        self.send_header("Content-Type",kind)
        self.send_header("Cache-Control","no-store")
        self.send_header("Content-Length",str(len(body)))
        self.end_headers()
        try: self.wfile.write(body)
        except (BrokenPipeError,ConnectionResetError): pass
    def do_GET(self):
        path=urlparse(self.path).path
        if path == "/":
            return self.respond(200,HTML,"text/html; charset=utf-8")
        if path == "/state":
            with state.lock: b=json.dumps(state.status).encode()
            return self.respond(200,b,"application/json")
        if path == "/map.png":
            with state.lock: b=state.png
            if b is None: return self.respond(404,b"No map yet","text/plain")
            return self.respond(200,b,"image/png")
        return self.respond(404,b"Not found","text/plain")
    def do_POST(self):
        path=urlparse(self.path).path
        if path=="/save":
            ok=state.save()
            return self.respond(200 if ok else 409,json.dumps({"saved":ok}).encode(),"application/json")
        if path=="/stop":
            state.stopping.set()
            return self.respond(200,b'{"stopping":true}',"application/json")
        return self.respond(404,b"Not found","text/plain")

def draw_map(raw,trajectory,meters,pixels):
    img=Image.frombytes("L",(pixels,pixels),raw).convert("RGB")
    dr=ImageDraw.Draw(img)
    pixelposes=[(x/meters*pixels,y/meters*pixels) for _,x,y,_ in trajectory]
    if len(pixelposes)>1:
        dr.line(pixelposes,fill=(215,60,60),width=3)
    if pixelposes:
        x,y=pixelposes[-1]
        theta=math.radians(trajectory[-1][3])
        size=12
        dr.ellipse((x-7,y-7,x+7,y+7),fill=(255,35,40),outline=(0,0,0),width=2)
        dr.line((x,y,x+size*math.cos(theta),y+size*math.sin(theta)),fill=(0,115,255),width=4)
    half=pixels//2
    dr.ellipse((half-4,half-4,half+4,half+4),fill=(30,180,45))
    sink=io.BytesIO()
    img.save(sink,format="PNG",optimize=False)
    return sink.getvalue()

def scan_signature(scan):
    # A low-noise signature allows unchanged, stationary scans to be ignored,
    # preventing random-match drift while the scanner is sitting still.
    ranges = defaultdict(list)
    for a,d in scan:
        ranges[int(a // 3) % 120].append(d)
    return {sector: statistics.median(v) for sector,v in ranges.items()}

def is_same_scene(current,previous):
    if previous is None: return False
    shared=current.keys() & previous.keys()
    if len(shared)<35: return False
    changes=sorted(abs(current[k]-previous[k]) for k in shared)
    return changes[len(changes)//2] < 35 and changes[int(.75*len(changes))] < 120

def replay_scans(file,max_scans):
    with Path(file).open(newline="") as f:
        reader=csv.DictReader(f)
        prev=None
        scan=[]
        for row in reader:
            scanid=int(row["scan_id"])
            if prev is not None and scanid!=prev:
                if scan:yield scan
                if max_scans and prev+1>=max_scans:return
                scan=[]
            prev=scanid
            scan.append((int(row["quality"]),float(row["angle_deg"]),float(row["distance_mm"])))
        if scan:yield scan

def run(args):
    global state
    output=Path(args.output).expanduser().resolve()
    state=State(output)
    state.meters=args.map_meters
    state.pixels=args.pixels
    laser=Laser(scan_size=1024,scan_rate_hz=10,detection_angle_degrees=360,
                distance_no_detection_mm=12000,detection_margin=0,offset_mm=0)
    slam=RMHC_SLAM(laser,args.pixels,args.map_meters,
                   random_seed=42,max_search_iter=args.iterations,
                   sigma_xy_mm=100,sigma_theta_degrees=12,hole_width_mm=200)
    buffer=bytearray(args.pixels*args.pixels)
    server=ThreadingHTTPServer(("127.0.0.1",args.web_port),Handler)
    server.daemon_threads=True
    threading.Thread(target=server.serve_forever,daemon=True).start()
    url=f"http://127.0.0.1:{args.web_port}/"
    print(f"Live map viewer: {url}",flush=True)
    if not args.no_browser:
        # Browser startup is best-effort (may be unavailable in remote terminal).
        try: subprocess.Popen(["xdg-open",url],stdout=subprocess.DEVNULL,
                              stderr=subprocess.DEVNULL,start_new_session=True)
        except Exception as ex: print(f"Open browser manually: {ex}",flush=True)
    lidar=None
    frame_time=0.0
    scan_count=0
    matched_scans=0
    last_signature=None
    print(f"Output directory: {output}",flush=True)
    try:
        state.status["phase"]="replaying" if args.replay else "connecting"
        if args.replay:
            scans=replay_scans(args.replay,args.max_scans)
        else:
            lidar=RPLidar(args.port,baudrate=args.baud,timeout=2)
            lidar.start_motor()
            time.sleep(1)
            print("Device:",lidar.get_info(),flush=True)
            print("Health:",lidar.get_health(),flush=True)
            scans=lidar.iter_scans(max_buf_meas=3000,min_len=5)
        state.status["phase"]="mapping"
        for raw_scan in scans:
            if state.stopping.is_set():break
            if args.max_scans and scan_count>=args.max_scans:break
            scan=[(a,d) for q,a,d in raw_scan if q>0 and args.min_range_mm <= d <= args.max_range_mm]
            if len(scan)<args.min_points:
                continue
            # Provide actual measurement angles; the points may not form a uniform grid.
            angles=[a for a,d in scan]
            distances=[d for a,d in scan]
            signature=scan_signature(scan)
            unchanged=is_same_scene(signature,last_signature)
            if not unchanged:
                slam.update(distances,scan_angles_degrees=angles)
                matched_scans+=1
                last_signature=signature
            x,y,theta=slam.getpos()   # millimetres in map coordinates
            elapsed=time.monotonic()-state.start
            pose=(round(x/1000-args.map_meters/2,3),
                  round(y/1000-args.map_meters/2,3),
                  round(theta,2))
            scan_count+=1
            with state.lock:
                state.positions.append((round(elapsed,2),round(x/1000,3),round(y/1000,3),round(theta,2)))
                state.status.update(scans=scan_count,matched_scans=matched_scans,valid_points=len(scan),
                                    elapsed_s=round(elapsed,1),pose=pose)
            if time.monotonic()-frame_time>=args.refresh:
                slam.getmap(buffer)
                raw=bytes(buffer)
                with state.lock:
                    state.raw_map=raw
                    state.png=draw_map(raw,state.positions,args.map_meters,args.pixels)
                frame_time=time.monotonic()
            if time.monotonic()-state.last_save>=args.autosave:
                state.save()
            if scan_count%10==0:
                print(f"scans={scan_count}, matched={matched_scans}, points={len(scan)}, pose={pose}",flush=True)
            if args.replay and args.replay_delay>0:
                time.sleep(args.replay_delay)
        state.status["phase"]="stopped"
    except KeyboardInterrupt:
        state.status["phase"]="stopped"
    except Exception as exc:
        state.status["phase"]="error"
        state.status["last_error"]=f"{type(exc).__name__}: {exc}"
        print("SLAM ERROR:",state.status["last_error"],file=sys.stderr,flush=True)
    finally:
        if scan_count:
            slam.getmap(buffer)
            with state.lock:
                state.raw_map=bytes(buffer)
                state.png=draw_map(state.raw_map,state.positions,args.map_meters,args.pixels)
            state.save()
        if lidar is not None:
            for fn in (lidar.stop,lidar.stop_motor,lidar.disconnect):
                try: fn()
                except Exception: pass
        print(f"Finished {scan_count} scans, saved in {output}",flush=True)
        # Keep page available after a completed or failed scan session.
        if not args.exit_on_finish:
            print("Viewer remains open. Press Ctrl+C to exit.",flush=True)
            try:
                while not state.stopping.is_set(): time.sleep(.5)
            except KeyboardInterrupt: pass
        server.shutdown()
        server.server_close()
    return 0 if scan_count>0 and state.status["phase"]!="error" else 1

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--port",default="/dev/ttyUSB0")
    p.add_argument("--baud",type=int,default=256000)
    p.add_argument("--web-port",type=int,default=8765)
    p.add_argument("--output",default=str(HERE/"live_output"))
    p.add_argument("--map-meters",type=float,default=24)
    p.add_argument("--pixels",type=int,default=800)
    p.add_argument("--refresh",type=float,default=.5)
    p.add_argument("--autosave",type=float,default=15)
    p.add_argument("--iterations",type=int,default=250)
    p.add_argument("--max-range-mm",type=float,default=11000)
    p.add_argument("--min-range-mm",type=float,default=230)
    p.add_argument("--min-points",type=int,default=70)
    p.add_argument("--max-scans",type=int,default=0)
    p.add_argument("--replay",help="Replay an existing scan_data.csv without connecting hardware")
    p.add_argument("--replay-delay",type=float,default=.04)
    p.add_argument("--no-browser",action="store_true")
    p.add_argument("--exit-on-finish",action="store_true")
    args=p.parse_args()
    if args.pixels<100 or args.map_meters<=0 or args.refresh<=0:
        p.error("invalid map size or refresh interval")
    raise SystemExit(run(args))

if __name__=="__main__":
    main()
