# Slamtec RPLIDAR stationary 2D mapping test

This project samples a **stationary** RPLIDAR at 256000 baud on `/dev/ttyUSB0`. It measures the visible room surfaces around the device. It does **not** perform SLAM or detect areas obscured by walls.

## Run

Open Terminal and run:

```bash
cd ~/Desktop/rplidar_map_test
./run.sh --port /dev/ttyUSB0 --baud 256000 --scans 25
```

The Python virtual environment `.venv` already contains `rplidar`, `pyserial`, `numpy`, and `matplotlib`.

## Saved results

On success, `output/` will contain:

- `stationary_map.png`: two-panel image (point cloud and occupancy grid)
- `scan_data.csv`: all valid scan hits, angles and distances
- `occupancy_grid.pgm`: 8-bit occupancy map, black obstacle / white free / gray unknown
- `occupancy_grid.yaml`: ROS map_server metadata (map origin is at the LiDAR)

Options: `--max-dist 8000` sets maximum range in millimeters; `--res 0.05` sets grid resolution in meters; `--timeout 40` sets maximum duration after scanning begins; `--output path` selects output directory.

## Connection troubleshooting

The USB bridge is currently detected as `/dev/ttyUSB0` (CP2102), but the RPLIDAR's own protocol queries returned **zero bytes** at 115200 baud during the setup test. The bridge being detected does not prove the LiDAR head is receiving power or communicating.

- Check whether the LiDAR head is powered and spinning, and whether its adapter has a power switch or a separate 5V supply requirement. Use the correct official voltage/current specification for your exact model.
- Check the cable between adapter and sensor for secure alignment and correct wiring. With a generic CP2102 board, TX/RX must be crossed and GND shared; motor power/control must also be wired correctly.
- Use a direct laptop USB connection; check whether another app has the port open (`fuser /dev/ttyUSB0`).
- Confirm the model and required baud rate in its label/manual; different RPLIDAR models may need different baud rates.

Do not infer that an occupancy map was generated unless `output/stationary_map.png` actually exists. This script reports an error if the device does not respond, rather than generating fabricated readings.

## Follow-up diagnostic: motor rotates, but no scan data (19 Nov 2026)

The user confirmed that the LiDAR motor rotated when the software commanded `start_motor()`. A raw serial probe still received **0 bytes** in response to GET_INFO, GET_HEALTH and SCAN requests at 115200 baud. Additional GET_INFO probes at 256000, 460800 and 1000000 baud also received **0 bytes**. The OS detects the CP2102, but this alone verifies only the USB-serial bridge, **not** the RPLIDAR's UART signal path. A1 models may be motor-powered just by a DTR change, even if sensor serial TX/RX are not connected. Inspect the exact model, sensor-to-adapter cable, sensor logic supply, and serial TX/RX connection before making wiring changes.

## Latest test (256000 baud, 19 Nov 2026)

On `/dev/ttyUSB0`, the serial port opened normally and the motor-start command was sent. `GET_INFO`, `GET_HEALTH`, and `SCAN` each returned zero bytes at 256000 baud. Software scan capture remains blocked until a valid serial response is obtained. Check exact model and the sensor-to-USB-adapter data cable, and verify sensor power.

## Confirmed hardware: RPLIDAR A2M12

The user confirmed the model is **Slamtec RPLIDAR A2M12**. Official Slamtec specifications identify serial communication as **256000 baud, 8N1**, with **5V** supply. Photos show the black SLAMTEC adapter's green LED on, a micro-USB cable, a barrel-style power connection, and a white multi-wire sensor cable. These visual signs do not prove that LiDAR sensor UART TX/RX is working. The earlier raw-command tests on the same laptop returned 0 bytes from `GET_INFO`, `GET_HEALTH`, and `SCAN` at 256000 baud.

Hardware checks (with power disconnected): inspect and reseat the white sensor-to-adapter plug; check for bent pins, loose wires, and damaged cable. Verify the 256000 DIP setting from the adapter label/manual. Reconnect both adapter power and USB data; use a suitable regulated **5V** supply matched to the device requirements (do not guess barrel polarity or use a higher-voltage supply). If the issue persists, test with a known-good matching SLAMTEC adapter/cable or contact manufacturer support. Do not attempt mapping until actual scans arrive.

# Live mapping with LiDAR-only SLAM (BreezySLAM)

The **live SLAM** workflow is independent from the earlier stationary scan tool. It uses scan matching to estimate position and construct a continuously updated occupancy map, but does not perform global loop closure. It does not use ROS or wheel odometry.

## Start live SLAM

In a terminal on this laptop:

```bash
cd ~/Desktop/rplidar_map_test
./run_live.sh
```

A browser should open automatically at **http://127.0.0.1:8765/**. If not, open that address manually **on the same laptop**. The server binds only to loopback and is not public on the network. As you walk, keep the LiDAR level, move slowly with overlapping scans, and avoid fast spinning and featureless corridors. If the environment appears unchanged, the stationary-scene filter suppresses needless pose updates to reduce drift. You can change sensitivity in `is_same_scene` inside `live_slam.py`.

The page shows a live 2D occupancy map, estimated X and Y, heading, processed scan count, scan matching count, current points, and travel path. It offers **Save map now** and **Stop scanner**. The scanner must stay connected to the laptop and powered at the A2M12's rated 5V. The sensor runs at **256000 baud**.

Run the same command again to start a fresh mapping session. If browser port 8765 is in use, specify `./run_live.sh --web-port 8766` and open http://127.0.0.1:8766/ . Press **Ctrl+C** in the terminal to save and stop if the browser Stop button is unavailable.

## Output files

Saved into `live_output/` automatically (approximately every 15 seconds) and again on normal stop:

- `live_map.png`: currently visible map with red estimated trail and heading
- `map.pgm`: occupancy map image with no trajectory overlay, inverted vertically for ROS map-server pixel orientation
- `map.yaml`: resolution and map origin metadata
- `trajectory.csv`: estimated trajectory (`time_s`, `x_m`, `y_m`, `theta_deg`) in BreezySLAM map coordinates
- `status.json`: last saved acquisition metadata

The default map covers **24 × 24 meters at 3 cm/cell** (800 × 800 pixels), with LiDAR beginning in the middle. Positions are only relative estimates and may drift. For larger areas use `--map-meters 36` (same pixels, lower resolution), and for lower CPU load use `--iterations 150 --refresh 1`.

## Replay old scan data without hardware

```bash
./run_live.sh --replay output/scan_data.csv --no-browser --max-scans 100 --exit-on-finish --web-port 8766 --output /tmp/rplidar_slam_replay
```

A successful offline replay is **not** a substitute for live movement testing. The replay of stationary scans is a basic smoke test only.

## Implementation notes and limitations

- Uses the open-source **BreezySLAM (LGPL)** engine in `vendor/BreezySLAM`, with a custom A2 laser configuration and the existing `rplidar-roboticia` serial reader.
- BreezySLAM was compiled for Ubuntu's Python 3.14 using locally extracted headers from Ubuntu's `python3.14-dev` packages, installed into the existing `.venv`. Rebuilding from scratch requires matching Python headers and `gcc`.
- Pose matching without wheel encoders/IMU is sensitive to weak scene features, moving obstacles and fast motion. **There is no global pose-graph loop closure**, so large loops may not align. Do not use the result for safe robot navigation or collision avoidance.
- If you need loop closure and a robust long-term robot map, move to an appropriate ROS 2 distribution with `slam_toolbox` and provide odometry/IMU integration where possible.
