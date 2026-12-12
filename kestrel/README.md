# kestrel — x500 with gimbal on the Bishop scarp

Callsign **kestrel**, shares container `digital-twin-locutus` with badger and hab, ROS domain 53, panel port 40088.

## What this folder ships

This note, the site template below, and `media/`: a 30 s camera fly-around of
the Locutus world with kestrel and badger parked
([`locutus_flyaround.mp4`](media/locutus_flyaround.mp4), GIF at 2x speed), made by
`media/make_reel/` (`orbit_rec.py` circles the Gazebo GUI camera and grabs display :1,
`xwin.py` enlarges the Gazebo window first, `compose.py` crops and encodes).
The vehicle itself is the stock PX4 Gazebo model
`x500_gimbal` (airframe `4019_gz_x500_gimbal`) from
[PX4/PX4-gazebo-models](https://github.com/PX4/PX4-gazebo-models).

Lab-specific pieces live elsewhere:

| piece | home |
|---|---|
| Twin image (ROS, relays, entrypoint) | [`Open-UAV/openuav-turbovnc`](https://github.com/Open-UAV/openuav-turbovnc) `Dockerfile.twin`, `start_twin.sh` |
| Bishop fault-scarp terrain + GPS origin | same repo, `terrain/bishop_scarp/` (generated assets, ~360 MB, not in git) |
| Callsign / topic roots (`PX4_UXRCE_DDS_NS=kestrel`) | [`DREAMS-lab/dreams_llm_ros2`](https://github.com/DREAMS-lab/dreams_llm_ros2) |
| Surface / mission executor | `dreams_robot_agent` in that repo |

`v2e_hud/` runs the [v2e](https://github.com/SensorsINI/v2e) DVS emulator on the
gimbal camera. It publishes a debug HUD (intensity | integrated events | drone and
gimbal attitude) on `/kestrel/hud/event_debug_image`. It does not change the model
or restart Gazebo.

If a future change makes the airframe or model diverge from upstream, put the
delta here the same way `../badger/` holds `earth_rover`.

## Site template (AI Pilot create_twin)

`worlds/site_template/` is the Gazebo world shell filled by
[`../twin_builder`](../twin_builder) for on-demand twins at a Cesium look-at.
Session callsigns are `ktwin-*` and never replace Locutus.
