# Lunar south pole: Earth Rover + Moonfall hopper

A Gazebo Harmonic / PX4 twin of a 512 m patch of the Shackleton - de Gerlache
connecting ridge (LOLA Site01), with an Earth Rover carrying a Moonfall hopper on
its landing pad. Both vehicles run PX4 in a GPS-denied local frame and share one
site map. Built on the Locutus image (`digital-twin-locutus:llm`).

![Moonbase mission: Gazebo beside the AR HUD](media/moonbase_reel.gif)

One run of the moonbase mission at 3-12x speed, started from the chat with
"execute south pole moonbase mission" ([MP4](media/moonbase_reel.mp4)).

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
- **Moonbase.** The DeepGIS moon app's lunar base ("lunar base" by popo57,
  CC BY 4.0), fetched once from deepgis.org by `moonbase/mk_moonbase.py`:
  turned Z-up, its ground slab dropped, 50 box colliders from its parts
  (`MOONBASE_URL` overrides the source). `make_terrain.py` places it 90-150 m from
  the rover's start on the flattest, sunniest pad with an easy drive to it
  (currently 92 m away, apron 46 m out on the drive line), levels the ground
  under it and keeps boulders off the pad and the drive line. `site.json`
  `moonbase` has its pose, pad radius, apron and footprint.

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
start_lunar.sh                        # in the container; --headless for no GUI or HUD
stop_lunar.sh
```

`install.sh` generates the models and airframes, fetches and converts the
moonbase once (pip-installs `trimesh` if missing), builds the terrain (about 15 s),
compiles the three Gazebo plugins, installs the ROS nodes and (re)starts the
mission supervisor. Environment:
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

## Moonbase mission, HUD and the language door

`ros/moonbase_mission.py LOG.jsonl [--alt 20] [--radius 65] [--points 12]` flies
the demo: the hopper lifts off the rover's pad, the rover drives to the base's
apron, the hopper flies a survey ring round the base with its forward camera on
it, comes back over the parked rover and lands on its pad. It publishes the plan
(latched) on `/lunar/mission/plan` and its progress on `/lunar/mission/state`, and
ends with `RESULT completed|failed|stopped {json}`. Navigation is Gazebo truth
for now; the vision modes are in development.

With the GUI, `start_lunar.sh` also lays out the VNC desktop (`desktop_layout.sh`:
Gazebo on the left, a full-height column on the right) and opens
`rqt_image_view` on `/lunar/hud/image`, the AR HUD from `ros/lunar_hud.py`
(640x1200 at 5 Hz, `LUNAR_HUD=0` to turn it off): the rover's front camera and the
hopper's forward camera, each overlaid with the base's footprint box and range,
the apron, the survey ring and next waypoint, the other vehicle, the rover's
path to its goal, a horizon line and a heading tape; under them a site map with
both tracks and a panel with the mission stage, each vehicle's nav source, mode,
speed, position and distance to goal, and the sun.

`ops/lunar_supervisor.py` (respawn loop `lunar_supervisor.sh`, started by
`install_inner.sh` and `start_lunar.sh`, outside `ros/` so resets leave it up)
speaks the dreams_llm_ros2 mission-supervisor contract for callsign
**southpole**:

| Topic | |
|---|---|
| `/southpole/mission_supervisor/operator_command` | in: JSON `{type: instruction\|abort\|reset, id, text, dry_run}` |
| `/southpole/mission_supervisor/status` | out: phase, mission stage, `last_operator_command` (result, message, plan, steps) |
| `/southpole/drone_context/summary` | out: one paragraph on both vehicles and the base, 1 Hz |

Instructions are parsed by `ops/lunar_skills.py` against `registry/skills.yaml`
(deterministic, `python3 -m pytest lunar_south_pole/ops/test_lunar_skills.py`):
`moonbase_mission` ("execute south pole moonbase mission", "moonbase survey at 25 m,
80 m radius", "... from here" to skip the reset; altitude 10-30 m, radius 60-90 m,
8-24 points), `abort` (the hopper holds, the rover stops) and `reset`. A mission
runs `ops/run_mission.sh` (reset with the GUI and HUD, wait for both executors,
fly), about 6 min in all; runs are logged to `/root/lunar_south_pole/runs/`.

## Tools

- `tools/grab.py NAME [OUT.png]`: save one frame from a gz camera.
- `tools/probe_terrain.py`: check that physics and rendering both match
  `height.npy` (run with the twin stopped).
- `tools/sensor_cost.py`: real-time factor and render CPU per set of subscribed sensors.
- `media/make_reel/`: the reel above. `reel_run.sh` (in the twin, desktop up) starts
  the mission and `reel_rec.py`, which steers the GUI camera per stage with `cam.sh`
  and grabs the Gazebo window and `/lunar/hud/image` every 0.4 s;
  `compose.py FRAMES OUT "RESULT"` lays them side by side, speeds each stage up and
  writes the MP4, GIF and poster.

## Performance notes

With every sensor subscribed the sim runs at about 0.8x real time on one
RTX 2080 Ti; with the default lazy bridges and nothing subscribed it runs at
1.0x. Two things mattered: the stereo pair is 8-bit RGB (16-bit `L16` output is
converted pixel by pixel on the CPU and cost two thirds of real time; pass
`--stereo-format L16` to `mk_models.py` if you need it), and the boulders are
merged into three static meshes rather than one model each.
