# UWB ↔ LiDAR calibration tools

The rover's global frame `map` is the frame of the UWB anchors. The LiDAR localization
works in `lidar_map`, the frame of the GLIM map. The static transform between the two
frames lives in
[`mivia_rover_localization_bringup/config/map_to_lidar_map.yaml`](../src/mivia_rover_localization_bringup/config/map_to_lidar_map.yaml).
It holds only for one map and one anchor set-up. **If you move the anchors, change their
coordinates or use a new map, measure it again.** This folder has the tools for that.

| Tool | Where | What it does |
|---|---|---|
| `check_uwb.py` | rover | Checks the UWB set-up: tag fixes, noise, range residuals, push test for the axes |
| `calibrate_uwb.sh` | PC | Bag → `map_to_lidar_map.yaml`, running the three tools below |
| `global_init.py` | PC | Finds the rover pose in the map from one scan, without an initial guess |
| `replay_lidar_localization.sh` | PC | Replays a bag through the rover's LiDAR localization and records `/pcl_pose` |
| `compare_uwb.py` | PC | Fits the UWB track to the LiDAR one, writes the YAML and reports the UWB error |

## Overview

1. **New place only:** build the map with GLIM.
2. Place and configure the anchors.
3. Check the UWB on the rover.
4. Record a bag of about 5 min with LiDAR and UWB.
5. On the PC: `calibrate_uwb.sh`, check the result, copy the YAML into the bringup.

If only the anchors change, skip step 1. Once the bag is on the PC, step 5 takes about
half an hour.

## Requirements

- **PC:** a workspace with this repo and `lidar_localization_ros2` + `ndt_omp_ros2`
  (from `mivia_rover.repos`), built and sourced. Python: `numpy`, `scipy`, `matplotlib`.
- **Build `ndt_omp_ros2` in Release** (`colcon build --cmake-args
  -DCMAKE_BUILD_TYPE=Release`). It has no default build type, and without the flag
  one alignment takes about 80 s on the Jetson.
- **Rover:** `check_uwb.py` copied to the Jetson, for example
  `scp tools/check_uwb.py <user>@<jetson>:~/`.

## 1. Map (new place only)

Map the place with [glim_mapping](https://github.com/miviawarefoundation/glim_mapping) as for the lab:

1. Record a bag that covers the whole place slowly, with `/velodyne_points`,
   `/imu/data`, `/tf` and `/tf_static`.
2. Make a dataset profile like `datasets/mivia_rover_lab.env`, with configuration
   `config/mivia_rover` (keyframes by displacement) and `FRAME=glim`.
3. Run `./glim map`, then `./glim export`. The output is `<run>/export/map.pcd`.
4. Copy it to the rover as `~/mivia_rover_maps/<place>/map.pcd` and pass it to the
   bringup with `lidar_map_path:=` (or to `lidar_localization.launch.py` with `map_path:=`).

## 2. Anchors

- **Placement:**
  - put all anchors at the same height, well above the rover (about 1.4 m);
  - keep a clear line of sight to the area the rover will drive in;
  - use a rectangle that covers that area.
- **Coordinates:** enter them in the DRTLS app as measured with a tape. If you use the
  app's auto-measure, check the result: it can return a **mirrored** layout, and no
  rotation can fix a mirror.
- **Rule against mirroring:** stand on the origin anchor, facing the anchor on +x. The
  anchors on +y must be on your **left**: all y values positive.
- **Network:** at least one anchor must be an initiator, and all must be on the tag's
  network (PAN).
- **Measure all distances:** with 4 anchors there are 6 (4 sides and 2 diagonals).
  Compare them with the coordinates: an error here becomes UWB error.

## 3. Check on the rover

With the rover services running and `ROS_DOMAIN_ID` set:

```bash
python3 ~/check_uwb.py           # rover still: must end with OK
python3 ~/check_uwb.py --watch   # push test: towards the +x anchor x grows, towards +y y grows
```

- **`NO DATA`:** the driver configures the tag only at startup. If the tag was reset or
  reconfigured from the app afterwards, restart the driver.
- **`PROBLEM: the tag computes no position`:** the anchor coordinates do not agree with
  the measured ranges. Fix them in the app.

## 4. Recording

- Battery charged. A Jetson that powers off while recording corrupts the bag (see
  Troubleshooting).
- Until boot-time-sync is installed, run `sudo systemctl stop chrony` before recording
  and `sudo systemctl start chrony` after.
- **The rover must stand still for the first 15 s.** The initial pose is found from a
  scan taken 5 s into the bag.

```bash
ros2 bag record -d 60 -o uwb_calib_$(date +%Y%m%d_%H%M) \
  /velodyne_points /imu/data /tf /tf_static \
  /mivia_rover_base_controller/odom /joint_states /uwb/pose \
  $(ros2 topic list | grep dwm1001_les_mode)
```

`-d 60` splits the bag into 1-minute files, so a power cut loses at most the last minute.
At startup, check that the `Subscribed to topic` lines include the `dwm1001_les_mode`
topics: tag and anchors, with `range`.

**Driving (5–10 min, about 0.2 m/s):**
1. Still for 15 s.
2. Inside the anchor rectangle, cover the whole area, near every anchor.
3. Make one slow turn on the spot in 3–4 different points. The UWB error depends on the
   rover heading, so the fit needs every heading.
4. Drive a loop outside the rectangle, then come back inside.
5. Still for 5 s.

## 5. Calibration on the PC

```bash
source <workspace>/install/setup.bash
tools/calibrate_uwb.sh <bag> <map.pcd> <out_dir>
```

Before using the result, check three things:

1. **`<out_dir>/global_init.png`:** the scan (magenta) must lie on the walls (grey). A
   `WARNING` in the output means the two best poses scored alike. Try another scan time
   (`GLOBAL_INIT_ARGS="--t 12"`) or check the picture. In a place without high walls,
   change the height band (`--zmin/--zmax`, by default 1.0–2.5 m above `base_link`).
2. **The `LiDAR NDT fitness` line of `report.txt`:** median around 0.01 and no
   `WARNING`. A fitness of 0.1 or more means the LiDAR was not locked, and the fit is
   meaningless.
3. **`<out_dir>/tracks.png`:** the two tracks must overlap.

Then copy the YAML into the bringup and rebuild:

```bash
cp <out_dir>/map_to_lidar_map.yaml src/mivia_rover_localization_bringup/config/
colcon build --packages-select mivia_rover_localization_bringup
```

## What to expect

From the lab, 2026-12-11 (4 anchors in a 3.6 × 3.5 m rectangle, tag on the sensor box):

- **LiDAR:** within 1–2 cm, fitness about 0.003.
- **UWB against LiDAR:** median 25 cm, p95 67 cm (inside the rectangle: 24 cm, p95
  47 cm).
- **With the rover still**, the UWB moves only 1–2 cm, but around a point 20–30 cm
  off. This offset changes with position and especially with heading: at the same
  spot, turning the rover changed it from 1 to 28 cm. The rover body or sensors
  probably block the tag's line of sight to some anchors.
- **Consequence:** the calibration is known to about 0.2 m and 2°. In the EKF, give
  the UWB a standard deviation of about 0.3 m, not its 2 cm of noise.

## Using it in another place

The tools take the map and the bag as arguments and read the anchor coordinates from
the bag. Nothing in them is tied to the lab, but three things were tuned there:

- **Height band of `global_init.py`** (1.0–2.5 m above `base_link`). It expects walls
  or tall cupboards around the rover at the start of the bag. Outdoors, or in an open
  hall, pick a band with structure in it (`--zmin/--zmax`) and check `global_init.png`.
- **Size of the map for `global_init.py`.** It tries every pose on a 0.2 m grid of the
  whole map: about 15 s on a laptop for the lab map (25 × 10 m), and the time grows
  with the area. A map 10 times larger takes minutes.
- **NDT parameters of the localization** (`ndt_resolution: 0.5` in the bringup's
  `lidar_localization.yaml`) suit a small room. In a large open place a coarser
  resolution (1.0) may hold better. Check the fitness in the report.

The rover-specific values (LiDAR height `--lidar-z`, `base_link` height in GLIM maps
`--base-z`, tag lever arm `--lever` of `compare_uwb.py`) come from the URDF. They change
only if the sensors are moved.

## Troubleshooting

- **The fit leaves residuals of 1 m or more and a large UWB delay:** the anchor layout
  is probably mirrored. Do the `--watch` push test. In the lab, the mirrored set-up gave
  103 cm (rigid fit) against 19 cm with a reflection.
- **The LiDAR localization gets lost in the replay:** the initial pose is wrong. See
  check 1 above.
- **Bag left without `metadata.yaml` after a power cut:** run
  `ros2 bag reindex <bag_dir>` (Humble: no storage argument). If that crashes, the
  last `.db3` file is truncated. With `-d 60` the earlier files are intact.
