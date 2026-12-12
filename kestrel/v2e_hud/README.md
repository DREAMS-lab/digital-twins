# Kestrel v2e event-camera HUD (2026-12-12)

![HUD during a ±25° gimbal yaw sweep, drone landed, gimbal at nadir](sample_gimbal_yaw_sweep.png)

The sample above was taken during a ±25° gimbal yaw sweep, with the drone landed and the gimbal at nadir.
It is one v2e step: 364 ms of sim time, 242k ON and 271k OFF events. Measured gimbal yaw (+3.7°)
trails the command (+22.7°) because the gimbal lags on a fast sweep.

`kestrel_v2e_hud.py` runs the v2e DVS emulator (`v2ecore.emulator.EventEmulator`)
on Kestrel's gimbal RGB camera and publishes a debug HUD on
`/kestrel/hud/event_debug_image` (rgb8, 5 Hz):

    [ intensity (luma fed to v2e) | event-integrated image (ON red / OFF blue) | panel ]

The panel shows drone roll / pitch / heading (NED/FRD, from the Gazebo model pose)
and gimbal roll / pitch / yaw. Gimbal angles are the measured joint angles, recovered
from the cgo3 link poses in `dynamic_pose/info` because no joint_state is published
for x500_gimbal_0. The last `/model/x500_gimbal_0/command/gimbal_*` value is shown
next to each one. Sign convention: + is yaw right, roll right side down, pitch up.
Nadir reads pitch −90.

## Run (inside digital-twin-locutus)

    bash /root/kestrel-tools/run_kestrel_v2e_hud.sh                       # live HUD topic
    bash /root/kestrel-tools/run_kestrel_v2e_hud.sh --sample /tmp/hud.png # max-event frame of 60 steps, then exit

Options: `--pos-thres/--neg-thres/--sigma-thres` (0.2/0.2/0.03), `--leak-rate-hz` (0.1),
`--shot-noise-hz` (0), `--cutoff-hz` (0, no photoreceptor low-pass), `--window-ms`
(0 = all events of the latest v2e step), `--image <ros topic>` to use ROS instead of Gazebo.

## Design notes

- The camera is read from Gazebo transport
  (`/world/default/model/x500_gimbal_0/link/camera_link/sensor/camera/image`). Through
  rclpy, best-effort 2.7 MB frames arrived at about 2 Hz, and sometimes not at all.
- The frame time is the sim-time header stamp. v2e starts its clock at t=0 and only sets it after
  the first frame. Without seeding `emu.t_previous`, the first frame integrates hours of leak
  ("Too many events ... num_iter=2154").
- There is no SuperSloMo interpolation, so this is equivalent to `--disable_slomo`. Frames are
  dropped while v2e is busy. On CPU torch, a 1280×720 frame takes about 50 ms when static and
  about 250 ms at about 500k events per step, so steps are 70–360 ms of sim time. CUDA torch would cut this.
- `dynamic_pose/info` is throttled to 20 Hz (pure-Python protobuf otherwise starves the GIL).

## Install (re-apply after container recreate)

v2e 1.7.0 is the last release supporting Python 3.10 (1.8.x needs 3.14). It is not on PyPI.
Everything lives in `/root/v2e-libs` (~1.3 GB), so the system Python, which has numpy 2.1.3
and a cv2/torch built for numpy 1, stays as it is:

    pip3 install --target /root/v2e-libs "numpy<2" torch torchvision \
        --index-url https://download.pytorch.org/whl/cpu --extra-index-url https://pypi.org/simple
    pip3 install --target /root/v2e-libs --no-deps git+https://github.com/SensorsINI/v2e.git@v2e-1.7.0
    pip3 install --target /root/v2e-libs "numpy<2" engineering-notation numba screeninfo easygui \
        h5py "opencv-python-headless<4.12" tqdm argcomplete coverage
    docker cp kestrel_v2e_hud.py   digital-twin-locutus:/root/kestrel-tools/
    docker cp run_kestrel_v2e_hud.sh digital-twin-locutus:/root/kestrel-tools/

`coverage` is needed because numba's tracer breaks on the system's old coverage. The run script puts
`/root/v2e-libs/torch/lib` first on LD_LIBRARY_PATH, because the system path carries libtorch 1.8.

Related: PR #5 (`kestrel/imx636-gimbal-events`) is a separate C++ IMX636-style emulator. It
renders a faster monochrome camera through a gimbal model overlay, which means restarting Gazebo.
This v2e HUD needs no restart and reads the existing RGB camera. In digital-twin-locutus
(Humble), the PR #5 colcon configure failed as of 2026-12-12, because it targets Jazzy.
