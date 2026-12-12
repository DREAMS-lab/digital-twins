# Kestrel gimbal: color frames + synthetic IMX636-style events

The [EVK4 HD](https://docs.prophesee.ai/stable/hw/evk/evk4.html) is an **event-only** camera. This optional Gazebo Harmonic profile keeps Kestrel’s original 1280×720 RGB camera, bridge, and calibration for the HUD and AprilTag detector. It adds a 1280×720 monochrome render at the same gimbal pose, with the same lens and clip planes. The new ROS 2 node takes its input **only from that faster render**, not from the 30 Hz color images. No Metavision SDK, device, EVT3 decoder, or changes to PX4 are required.

| ROS 2 topic | Type | Meaning |
|---|---|---|
| `/kestrel/camera/image` | `sensor_msgs/msg/Image` | Original simulated RGB reference; still available when nothing moves |
| `/kestrel/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | Original calibration, also applicable to the co-located events |
| `/kestrel/camera/events` | [`kestrel_event_camera/msg/EventArray`](kestrel_event_camera/msg/EventArray.msg) | Decoded contrast events, grouped by source-render interval |

## Run it

From the repository root, with ROS 2 Jazzy and Gazebo Harmonic installed (including ROSIDL, `gz_transport_vendor` and `gz_msgs_vendor`):

```bash
source /opt/ros/jazzy/setup.bash
pkg="$PWD/kestrel/evk4"
ws="$HOME/kestrel-event-ws"
colcon --log-base "$ws/log" build --base-paths "$pkg/kestrel_event_camera" \
  --build-base "$ws/build" --install-base "$ws/install" \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source "$ws/install/setup.bash"
```

In the environment that **starts the Gazebo server**, select the profile **before** the model loads. Set `PX4_MODELS` to the actual installed PX4 Gazebo models directory, not the vehicle’s airframe configuration directory:

```bash
overlay=$(python3 "$pkg/tools/prepare_overlay.py" "$PX4_MODELS/gimbal") || exit 1
export GZ_SIM_RESOURCE_PATH="$overlay:$PX4_MODELS${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
# Now start the usual Kestrel world with its existing RGB bridge in this environment.
```

The helper prints a fresh directory containing `gimbal/model.sdf` and links to the stock resources; it does not edit the installed model. An alternative sampling rate can be requested with `--rate-hz 90`, for example. In a launch file, prepend the same overlay to `GZ_SIM_RESOURCE_PATH` for the process that starts Gazebo. This affects `model://gimbal` resolution in that **server**, not just a ROS namespace. Use one profiled Kestrel per partition. An already-loaded model is not updated. To revert, start the next session without the overlay and without the converter.

In another terminal, source ROS and `"$ws/install/setup.bash"`, use the same Gazebo partition and ROS domain as Kestrel, then run:

```bash
ros2 run kestrel_event_camera event_camera_node
```

By default the node consumes Gazebo `/kestrel/evk4/render` and publishes ROS events with the calibrated reference frame `x500_gimbal_0/camera_link/camera`. If your instance uses another frame, read `/kestrel/camera/camera_info` and pass `--ros-args -p frame_id:=<that_frame>`. Other startup parameters: `gz_topic`, `on_threshold`, `off_threshold`, `max_events`, `max_gap_ns`. Use `ros2 interface show kestrel_event_camera/msg/EventArray` to inspect the installed interface.

## Using the arrays

For index `i`, the pixel is `(x[i], y[i])` from the top left, `polarity[i]` is `1` for brighter and `0` for darker, and `dt_ns[i]` is the offset from `header.stamp` in **simulation time**. Arrays are equal in length and sorted by time. `end_stamp` is the current Gazebo sample stamp. Use image header stamps to align events to RGB; packets need not start or end at a color exposure. Subscribe with sensor-data (best-effort) QoS. For example, inside a Python ROS subscriber callback:

```python
import numpy as np

def events(msg):
    base_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
    t_ns = base_ns + np.asarray(msg.dt_ns, dtype=np.int64)
    x, y, on = map(np.asarray, (msg.x, msg.y, msg.polarity))
    # x, y, on, t_ns are ready to bin into the desired image-time window.
```

For a **matched RGB pair and event arrays on disk**, run `python3 "$pkg/tools/capture_pair.py" ./new-sample` in the sourced environment. This saves two lossless PNGs and `events.npz` with `x`, `y`, `polarity`, absolute `t_ns`, and the two RGB timestamps. The exporter requires matching geometry, consecutive RGB publication sequence numbers and continuous, non-truncated event coverage; it selects events in `(first image stamp, second image stamp]`. Use `numpy.load("new-sample/events.npz", allow_pickle=False)` to read them.

For continuous data, record with `ros2 bag record /kestrel/camera/image /kestrel/camera/camera_info /kestrel/camera/events /clock`. A still scene can produce valid empty packets. `reset` marks a new reference after startup, a time rewind, a large gap or a size change. `truncated` flags the per-interval output cap (default 500,000); on overload only the retained crossings are reported, not an unbiased sample of the whole frame. A jump in `sample_index` exposes missing intervals at the subscriber; it does not count dropped renders upstream of the converter.

## What this measures

Each pixel accumulates changes in log L8 brightness (codes 0 and 1 share a floor). Crossing the ON or OFF threshold (default 0.2 log units each) emits an event. A large change can generate several events. Their times are interpolated between successive renders: the nanosecond *representation* is not nanosecond sensor accuracy. A feature that arrives and disappears entirely between samples can still be missed. This is not a calibrated model of IMX636 latency, noise, refractory behavior, HDR or a particular EVK4 lens.

To reproduce the moving-checker test without flying PX4 or starting a shared world:

```bash
ctest --test-dir "$ws/build/kestrel_event_camera" --output-on-failure
python3 -m unittest discover -s "$pkg/tools" -p 'test_*.py'
# Use an unused local ROS domain. Needs the distro Python, gz Python bindings,
# NumPy, psutil, ros_gz_bridge and a working Ogre2/EGL renderer.
python3 "$pkg/test/moving_checker.py" "$PX4_MODELS/gimbal" \
  --full-models "$PX4_MODELS" --ros --domain-id 97 --seconds 12
```

**Measured, not configured:** In an isolated test with the full `x500_gimbal_0` held still facing a rotating checker (RTX 3060 Laptop GPU), the ROS subscriber received **124.08 event packets and 30.30 RGB frames per simulated second**, but **22.93 packets and 5.60 frames per wall second** (real-time factor 0.185). The requested render rates were 120/30 Hz; simulation stepping affects the achieved rates. All 275 received packet end stamps and 67 received RGB stamps matched Gazebo, both polarities occurred, no packet was truncated, and the subscriber missed two packet indices. Both optical calibrations matched. These are measurements of this scene, not a real-time throughput guarantee or a Bishop flight test.
