# Lunar south pole: Earth Rover + Moonfall hopper

A Gazebo Harmonic / PX4 twin of a 512 m patch of the Shackleton - de Gerlache
connecting ridge (LOLA Site01), with an Earth Rover carrying a Moonfall hopper on
its landing pad. Both vehicles run PX4 in a GPS-denied local frame and share one
site map. Built on the Locutus image (`digital-twin-locutus:llm`).

## What is in the world

- **Terrain.** NASA PGDA product 78 (LOLA 5 m, Site01) resampled to 0.25 m posts,
  with an equilibrium population of synthetic craters from 0.8 to 16 m
  (N(>D) = 0.079 D^-2 per m^2, fresh depth/diameter 0.17, aged by size-scaled
  diffusion), 3.5 cm fractal roughness and about 200 boulders from fresh-crater
  ejecta. Median slope 6 deg at 0.25 m, 5 deg at 2 m.
- **Far field.** The rest of the 16 km DEM tile as a mesh around the patch, with
  cast shadows baked for the chosen sun azimuth, so the horizon is real terrain.
- **Lighting.** Directional sun at 1.5 deg elevation (azimuth 45 deg by default,
  eight baked choices), black sky, near-zero ambient, regolith albedo 0.20 with
  a tiled normal map. About 41 % of the patch is in direct sun. Rover headlights,
  a pad lamp and a hopper down lamp light the shadows.
- **Gravity.** The world keeps 9.8 m/s^2 so IMUs read 1 g and PX4's estimator is
  consistent; the `LunarGravity` world system lifts every free link by
  m (9.8 - 1.62), so bodies move under 1.62 m/s^2.

## Vehicles

| | Rover (`lunar_rover_0`, ns `/rover`) | Hopper (`moonfall_hopper_1`, ns `/dreams`) |
|---|---|---|
| PX4 | instance 0, airframe 4025 (Ackermann) | instance 1, airframe 4091 (16 nozzles, offboard thrust + torque) |
| Sensors | stereo pair 1024x768, same focal length, 0.2794 m (11 in) baseline, 10 Hz; 16-beam lidar 10 Hz; front camera | nadir camera, forward camera |
| Extras | landing pad with AprilTag 36h11 id 1 | latched to the pad by `LinkAttacher` |

## GPS-denied estimation and the shared map

No GPS, magnetometer or barometer exists in the models or the estimator
(`EKF2_GPS_CTRL 0`, `EKF2_BARO_CTRL 0`, `EKF2_MAG_TYPE 5`, `SYS_HAS_* 0`).
EKF2 fuses external vision only (`EKF2_EV_CTRL 15`, `EKF2_HGT_REF 3`).

The **site frame** is the Gazebo world frame: origin on the ridge summit, +X/+Y
along the polar-stereographic grid, +Z up. It is not a compass frame. Both
vehicles' estimators run in it, so anything one vehicle maps is in the other's
coordinates with no alignment step. PX4 local NED (n, e, d) = site (e, n, -d).

By default the odometry comes from Gazebo's `OdometryPublisher` (ground truth
plus optional noise). To replace it with a real SLAM front end (for example
R3LIVE++ or FAST-LIVO2 on the stereo pair and lidar), generate the models with
`--no-sim-odometry` and publish `px4_msgs/VehicleOdometry` on
`/<ns>/fmu/in/vehicle_visual_odometry`.

## Install and run

```bash
./install.sh [ssh-host] [container]   # or: ./install.sh --local, inside the container
start_lunar.sh                        # in the container; --headless for no GUI
stop_lunar.sh
```

`install.sh` generates the models and airframes, builds the terrain (about 15 s),
compiles the three Gazebo plugins and installs the ROS nodes. Environment:
`LUNAR_MODEL_ARGS` (passed to `mk_models.py`), `LUNAR_TERRAIN_ARGS` (passed to
`make_terrain.py`, e.g. `--sun-az 135`), `LUNAR_KEEP_TERRAIN=1` to skip the
terrain build. Rebuilding `terrain/connecting_ridge.npz` from the DEM needs
`rasterio` and is done once with `terrain/extract_dem.py`.

ROS domain 32 (`LUNAR_ROS_DOMAIN_ID`), gz partition `lunar_south_pole`.
Logs: `/root/log/lunar_*.log`.

## ROS interface

| Topic | Type | |
|---|---|---|
| `/rover/cmd` | String | `goto X Y`, `stop` (site metres) |
| `/dreams/cmd` | String | `takeoff [H]`, `goto X Y Z [YAW]`, `hold`, `land` (returns to the pad wherever the rover is, and latches) |
| `/rover/state`, `/dreams/state` | String (JSON) | mode, armed, site position, yaw, speed, pad state |
| `/rover/odom`, `/dreams/odom`, `/tf` | Odometry, TF | frame `site`, sensors under `<ns>/base_link` |
| `/rover/stereo/{left,right}/{image,camera_info}` | Image | |
| `/rover/velodyne_points` | PointCloud2 | |
| `/rover/camera/*`, `/dreams/down_camera/*`, `/dreams/fwd_camera/*` | Image | |
| `/lunar/pad/state` | String | `attached` / `detached` |

Sensor bridges are lazy: a camera or the lidar is only rendered while
something subscribes to its ROS topic.

```bash
python3 /root/lunar_south_pole/tools/cmd.py dreams "takeoff 10" 30
python3 /root/lunar_south_pole/tools/cmd.py rover "goto -52 -45" 60
python3 /root/lunar_south_pole/tools/cmd.py dreams "land" 90
```

## Tools

- `tools/grab.py NAME [OUT.png]`: save one frame from a gz camera.
- `tools/probe_terrain.py`: check that physics and rendering both match
  `height.npy` (run with the twin stopped).
- `tools/sensor_cost.py`: real-time factor and render CPU per set of subscribed sensors.

## Performance notes

With every sensor subscribed the sim runs at about 0.8x real time on one
RTX 2080 Ti; with the default lazy bridges and nothing subscribed it runs at
1.0x. Two things mattered: the stereo pair is 8-bit RGB (16-bit `L16` output is
converted pixel by pixel on the CPU and cost two thirds of real time; pass
`--stereo-format L16` to `mk_models.py` if you need it), and the boulders are
merged into three static meshes rather than one model each.
