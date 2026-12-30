#!/usr/bin/env python3
"""Stationary RPLIDAR capture: raw CSV, point-cloud PNG, occupancy PGM + ROS YAML."""
import argparse
import csv
import math
import sys
import time
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from rplidar import RPLidar

def save_outputs(records, folder, resolution, max_m):
    folder.mkdir(parents=True, exist_ok=True)
    csv_path = folder / "scan_data.csv"
    with csv_path.open("w", newline="") as fp:
        writer = csv.writer(fp)
        writer.writerow(["scan_id", "quality", "angle_deg", "distance_mm", "x_m", "y_m"])
        writer.writerows(records)
    n = int(math.ceil(2 * max_m / resolution)) + 1
    if n > 2401:
        raise ValueError("Map too large; increase --res or decrease --max-dist")
    center = n // 2
    # PGM follows ROS map conventions: bottom row represents lowest Y.
    grid = np.full((n, n), 205, dtype=np.uint8)  # unknown
    endpoints = set()
    points = []
    for _, quality, angle, distance, x, y in records:
        col = round(x / resolution) + center
        row = round(y / resolution) + center
        if not (0 <= col < n and 0 <= row < n):
            continue
        points.append((x, y))
        endpoints.add((row, col))
        # Trace free ray from sensor origin to measured endpoint.
        steps = max(abs(col - center), abs(row - center), 1)
        for i in range(steps):
            rr = round(center + (row - center) * i / steps)
            cc = round(center + (col - center) * i / steps)
            if (rr, cc) not in endpoints:
                grid[rr, cc] = 254  # free
    for row, col in endpoints:
        grid[row, col] = 0  # occupied
    pgm = folder / "occupancy_grid.pgm"
    with pgm.open("wb") as f:
        f.write(f"P5\n{n} {n}\n255\n".encode("ascii"))
        f.write(grid.tobytes())
    (folder / "occupancy_grid.yaml").write_text(
        f"image: occupancy_grid.pgm\nresolution: {resolution}\n"
        f"origin: [{-center * resolution:.6f}, {-center * resolution:.6f}, 0.0]\n"
        "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n"
    )
    fig, axes = plt.subplots(1, 2, figsize=(13, 6), constrained_layout=True)
    x, y = np.asarray(points).T
    axes[0].scatter(x, y, s=0.6, color="royalblue")
    axes[0].plot(0, 0, marker="*", color="red", markersize=12)
    axes[0].set_title("Stationary RPLIDAR point cloud")
    axes[1].imshow(grid, origin="lower", extent=[-center*resolution, (n-center)*resolution, -center*resolution, (n-center)*resolution], cmap="gray", vmin=0, vmax=255, interpolation="nearest")
    axes[1].plot(0, 0, marker="*", color="red", markersize=12)
    axes[1].set_title("Occupancy map (black=obstacle, white=free)")
    for ax in axes:
        ax.set_xlabel("X (m)")
        ax.set_ylabel("Y (m)")
        ax.set_aspect("equal")
        ax.set_xlim(-max_m, max_m)
        ax.set_ylim(-max_m, max_m)
        ax.grid(alpha=0.15)
    fig.savefig(folder / "stationary_map.png", dpi=180)
    plt.close(fig)
    print(f"Saved {len(records)} valid points to {folder.resolve()}", flush=True)

def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--port", default="/dev/ttyUSB0")
    p.add_argument("--baud", type=int, default=256000)
    p.add_argument("--scans", type=int, default=25)
    p.add_argument("--max-dist", type=float, default=8000, help="Distance cutoff in millimeters")
    p.add_argument("--res", type=float, default=0.05, help="Grid resolution in meters")
    p.add_argument("--timeout", type=float, default=40, help="Maximum capture duration in seconds")
    p.add_argument("--output", default="output")
    args = p.parse_args()
    if args.scans < 1 or args.max_dist <= 0 or args.res <= 0 or args.timeout <= 0:
        p.error("scans, max-dist, res, and timeout must be positive")
    records = []
    lidar = None
    try:
        print(f"Connecting to {args.port} at {args.baud} baud...", flush=True)
        lidar = RPLidar(args.port, baudrate=args.baud, timeout=2)
        # Motor control must be commanded explicitly; A1 uses DTR,
        # while A2 uses PWM through compatible USB adapter boards.
        lidar.start_motor()
        time.sleep(1.0)
        print("Device info:", lidar.get_info(), flush=True)
        print("Health:", lidar.get_health(), flush=True)
        start = time.monotonic()
        for scan_id, scan in enumerate(lidar.iter_scans(max_buf_meas=1000, min_len=5)):
            for quality, angle, dist in scan:
                if not 0 < dist <= args.max_dist:
                    continue
                a = math.radians(angle)
                x, y = dist * math.cos(a) / 1000, dist * math.sin(a) / 1000
                records.append((scan_id, quality, round(angle, 4), round(dist, 2), round(x, 6), round(y, 6)))
            print(f"Scan {scan_id+1}/{args.scans}: {len(scan)} returns, {len(records)} valid points", flush=True)
            if scan_id + 1 >= args.scans or time.monotonic() - start >= args.timeout:
                break
        if not records:
            raise RuntimeError("No valid distance measurements received")
        save_outputs(records, Path(args.output), args.res, args.max_dist / 1000)
    except Exception as exc:
        print(f"ERROR: {type(exc).__name__}: {exc}", file=sys.stderr, flush=True)
        return 1
    finally:
        if lidar is not None:
            for fn in (lidar.stop, lidar.stop_motor, lidar.disconnect):
                try:
                    fn()
                except Exception:
                    pass
    return 0

if __name__ == "__main__":
    sys.exit(main())
