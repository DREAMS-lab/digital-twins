# hab — balloon payload in the Locutus world

<img src="media/tracking_hud.png" width="100%" alt="hab camera looking down at the Bishop scarp, with the debug HUD">

The bottom camera and `/hab/hud/image` during the climb: attitude, altitude,
wheel spin, and the offboard yaw and pitch commands. The same view in rqt is
[`media/rqt_hud.png`](media/rqt_hud.png).

Callsign **hab**. Shares container `digital-twin-locutus` with kestrel
(PX4 instance 0) and badger (PX4 instance 1). This is instance 2.
ROS domain 53.

The shape is the EEE 489 autonomous high-altitude balloon payload
(Clemens, Mata, Padgett, Correa): a tall CubeSat-style frame, two reaction
wheels on the yaw axis, and a Pixracer Pro. The poster’s frame is a 2U
(100 × 100 × 227 mm). This one is **10 × 10 × 40 cm**.

## What is in the model

The body origin is the geometric centre. Four 8.5 mm rails and two end
plates leave the sides open. The upper wheel sits at z = +10 cm, the lower
at z = −10 cm. Both spin about +Z. A red tick marks the upper wheel and a
blue tick the lower, so the spin is visible. The Pixracer Pro is the 36 mm
green board at mid-body. The camera hangs under the bottom plate, dead
center, and pitches from horizontal to straight down. That is the dreams
pod layout: the imager is the bottom level.

The balloon is a 1.3 m helium sphere on a 1.2 m tether. `HabLift` adds the
Archimedes force of that sphere in sea-level air (13.8 N) plus quadratic
drag, so the whole vehicle climbs and levels off near 1 m/s. It hovers at
the spawn height until the offboard mission releases it. The payload
yaws on `tether_yaw`. The camera pitches on `camera_pitch`. 0° is
horizontal and −90° is straight down. This PX4 gimbal driver still clips
nose-up at +45°, and its output is limited to half of `MNT_RANGE_PITCH`,
so that parameter is 180. The gimbal reads `camera_imu` and commands the joint.

PX4 sees the same sensor names as the rover: `imu_sensor`,
`air_pressure_sensor`, `magnetometer_sensor`, `navsat_sensor` on `base_link`.

Airframe `22010_gz_hab_payload` is `MAV_TYPE` free balloon and runs the
multicopter attitude controller, because that is what an offboard attitude
setpoint reaches. The two wheels are the yaw motors. `offboard_mission.py`
publishes the attitude setpoint and, through the gimbal module, the camera
pitch. The pitch joint axis is −Y, so a negative angle looks down, matching
PX4. The yaw setpoint is the bearing to the rover plus the offset between
the PX4 heading estimate and the nose. The log is `/root/log/hab_offboard.log`.

## Layout

| path | installs to |
|---|---|
| `models/hab_payload/` | `PX4-Autopilot/Tools/simulation/gz/models/hab_payload/` |
| `airframe/22010_gz_hab_payload` | PX4 posix airframes, source and the sitl build tree |
| `start_hab.sh` | `/root/start_hab.sh` |
| `offboard_mission.py` | `/root/hab_offboard_mission.py` |
| `hud.py` | `/root/hab_hud.py` |
| `plugin/HabLift.cc` | `libHabLiftHold.so` in the gz-sim plugin directory |
| `plugin/HabWheels.cc` | `libHabWheels.so` in the gz-sim plugin directory |

Spawn pose is `5, -6, 1.20` (body centre), so it sits clear of kestrel at the
origin and badger at `-8, 6`.

## Install

```bash
cd digital-twins/hab
bash install.sh          # C=digital-twin-locutus by default
```

Does not restart the twin and does not clear a hold. The Locutus launch
(`terrain_mapping.launch.py`) starts `/root/start_hab.sh` next to the rover, so
the next `simctl start` brings hab up with kestrel and badger. If the world is
already up:

```bash
docker exec -d digital-twin-locutus /root/start_hab.sh
```

`/hab/px4/*`, `/hab/camera/*` and `/hab/hud/image` stay inside the container.
The Locutus zenoh allow-list is still kestrel and badger.

## Demo

`start_hab.sh` starts the offboard mission with PX4 and `--track earth_rover_1`.
The balloon hovers at the spawn height until yaw has held the rover for 75 s
(or 120 s after arming, whichever comes first), then climbs. Yaw turns the
payload toward badger and the gimbal pitches the camera onto it, from
horizontal to straight down (−90°…+45°). Open `/hab/hud/image` in rqt. The camera is on the left. The panel
shows roll, pitch, yaw and yaw rate, the offboard attitude and camera
setpoints, altitude, whether lift is holding or climbing, range, and each
reaction wheel's spin direction and rate (positive is CCW about +Z, seen
from above) with the mixer torque command under it. The raw camera is still
`/hab/camera/image`. The log shows yaw, heading error, camera pitch, pitch
error, and range. Without `--track` the mission still does the 8 s hold and
the 90° / −20° step, and releases the climb as soon as it is armed.

Yaw torque is the wheels’ angular acceleration. PX4 commands that torque.
The gimbal module commands the camera angle.

Instance 2 shares the one MicroXRCEAgent on UDP 8888 with kestrel and badger.
A second client has frozen kestrel before. If `/kestrel/px4/*` goes silent
while hab is up, restart the twin the same way as for the rover.
