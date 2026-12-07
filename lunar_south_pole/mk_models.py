#!/usr/bin/env python3
"""Generate the lunar south pole vehicles and their PX4 airframes.

    lunar_rover      the Earth Rover trike (badger/models/earth_rover) fitted for
                     the Moon: no GPS, compass or barometer; the Earth Rover
                     sensor rig (stereo pair, 11 in baseline, one focal length,
                     16 bit; Velodyne Puck LITE between the cameras); headlights
                     and a pad lamp, because the sun is on the horizon.
    moonfall_hopper  the moonfall-dreams craft (moonfall/mk_models.py) for the
                     surface: gravity on, legs, a nadir and a forward camera,
                     3 N nozzles (it weighs 3.2 N here).

Both carry gz-sim's OdometryPublisher. PX4's gz_bridge turns its output into
vehicle_visual_odometry, the only aiding EKF2 gets (see EV_ONLY below): pose
and velocity in the site frame, as a lidar/visual SLAM front end would supply.
Pass --no-sim-odometry to leave the plugin out and feed
/<ns>/fmu/in/vehicle_visual_odometry from your own estimator instead.

usage: mk_models.py X500_BASE_SDF EARTH_ROVER_DIR OUT_DIR [--no-sim-odometry]
                    [--odometry-noise SIGMA] [--stereo-format R8G8B8]
"""
import argparse
import importlib.util
import json
import math
import os
import re
import shutil

HERE = os.path.dirname(os.path.abspath(__file__))
_spec = importlib.util.spec_from_file_location("moonfall_models", os.path.join(HERE, "..", "moonfall", "mk_models.py"))
mm = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(mm)

INCH = 0.0254
BASELINE = 11 * INCH                 # 0.2794 m
STEREO = {"x": 0.15, "z": 1.575, "pitch": 0.17, "hfov": 1.0716, "width": 1024, "height": 768, "rate": 10}
LIDAR = {"x": 0.15, "z": 1.65}
FRONT_CAM = {"x": 0.05, "z": 1.20, "pitch": 0.20}
MAX_THRUST = 3.0                     # N per nozzle
FAR_CLIP = 20000
# Hopper cameras in its body frame. The nadir camera's image top is the nose.
DOWN_CAM = {"x": 0.06, "z": -0.02, "hfov": 1.6}
FWD_CAM = {"x": 0.09, "z": 0.03, "pitch_down": 0.35, "hfov": 1.2}
RANGE = {"x": -0.03, "z": -0.035}                         # laser altimeter, pointing down
LEG = {"xy": 0.10, "foot_z": -0.058, "foot_r": 0.012}      # feet touch at z = -0.070

# No GPS, no magnetometer, no barometer. EKF2 is aided by external odometry
# only: position, height, velocity and yaw in the site frame.
EV_ONLY = """
param set-default SENS_EN_GPSSIM 0
param set-default SENS_EN_BAROSIM 0
param set-default SENS_EN_MAGSIM 0
param set-default SYS_HAS_GPS 0
param set-default SYS_HAS_MAG 0
param set-default SYS_HAS_BARO 0
param set-default EKF2_GPS_CTRL 0
param set-default EKF2_BARO_CTRL 0
param set-default EKF2_MAG_TYPE 5
param set-default EKF2_EV_CTRL 15
param set-default EKF2_HGT_REF 3
param set-default EKF2_EV_NOISE_MD 1
param set-default EKF2_EVP_NOISE 0.05
param set-default EKF2_EVV_NOISE 0.10
param set-default EKF2_EVA_NOISE 0.03
param set-default EKF2_EV_DELAY 0
param set-default COM_ARM_WO_GPS 1
"""

NO_OPERATOR = """
param set-default COM_RC_IN_MODE 4
param set-default NAV_RCL_ACT 0
param set-default NAV_DLL_ACT 0
param set-default COM_LOW_BAT_ACT 0
param set-default COM_OF_LOSS_T 2.0
param set-default GF_ACTION 0
param set-default UXRCE_DDS_SYNCT 0
param set-default SDLOG_MODE -1
"""

# LUNAR_NAV=vision (start_lunar.sh sets it per vehicle): Gazebo's odometry no
# longer reaches PX4. The rover's EKF2 takes position, height and heading from
# its lidar SLAM (ros/slam_ev.py), the hopper's from its down camera and laser
# altimeter (ros/hopper_vo.py), each with the variances it reports.
VISION = """
if [ "$LUNAR_NAV" = vision ]
then
	param set-default EKF2_EV_CTRL 11
	param set-default EKF2_EV_NOISE_MD 0
	# the SLAM pose lands 80 ms after its scan at the median, 190 ms at worst
	param set-default EKF2_DELAY_MAX 300
fi
"""

TINY = ("<inertial><mass>0.05</mass><inertia><ixx>1e-5</ixx><ixy>0</ixy><ixz>0</ixz>"
        "<iyy>1e-5</iyy><iyz>0</iyz><izz>1e-5</izz></inertia></inertial>")


def odometry_plugin(noise):
    extra = f"\n      <gaussian_noise>{noise}</gaussian_noise>" if noise > 0 else ""
    return f"""
    <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
      <dimensions>3</dimensions>
      <odom_frame>site</odom_frame>
      <robot_base_frame>base_link</robot_base_frame>
      <odom_publish_frequency>50</odom_publish_frequency>{extra}
    </plugin>"""


def strip_sensors(text, kinds=("air_pressure", "magnetometer", "navsat")):
    for kind in kinds:
        text = re.sub(rf'\s*<sensor name="[^"]*" type="{kind}">.*?</sensor>', "", text, flags=re.S)
    return text


def spot(name, pose, intensity, rng, inner, outer):
    return f"""
      <light name="{name}" type="spot">
        <pose>{pose}</pose>
        <diffuse>1 0.97 0.9 1</diffuse>
        <specular>0.2 0.2 0.2 1</specular>
        <intensity>{intensity}</intensity>
        <attenuation><range>{rng}</range><constant>1.0</constant><linear>0.03</linear><quadratic>0.012</quadratic></attenuation>
        <direction>1 0 0</direction>
        <spot><inner_angle>{inner}</inner_angle><outer_angle>{outer}</outer_angle><falloff>1.0</falloff></spot>
        <cast_shadows>false</cast_shadows>
      </light>"""


def camera(name, frame, hfov, width, height, rate, fmt, noise=0.004):
    return f"""
      <sensor name="{name}" type="camera">
        <gz_frame_id>{frame}</gz_frame_id>
        <camera>
          <horizontal_fov>{hfov}</horizontal_fov>
          <image><width>{width}</width><height>{height}</height><format>{fmt}</format></image>
          <clip><near>0.05</near><far>{FAR_CLIP}</far></clip>
          <noise><type>gaussian</type><mean>0</mean><stddev>{noise}</stddev></noise>
        </camera>
        <always_on>1</always_on>
        <update_rate>{rate}</update_rate>
        <visualize>false</visualize>
      </sensor>"""


def rover(src, stereo_format, odometry):
    text = open(os.path.join(src, "model.sdf")).read()
    text = text.replace('<model name="earth_rover">', '<model name="lunar_rover">')
    text = re.sub(r"<!-- Earth Rover in the Locutus world\.",
                  "<!-- Generated by lunar_south_pole/mk_models.py from badger/models/earth_rover; edit there.\n"
                  "     Earth Rover on the Moon.", text, count=1)
    text = strip_sensors(text)
    # The old mast and bar make way for the Earth Rover sensor rig.
    for name in ("mast", "sensor_bar", "camera_left", "camera_right"):
        text = re.sub(rf'\s*<visual name="{name}">.*?</visual>', "", text, flags=re.S)
    metal = "<material><ambient>0.55 0.55 0.52 1</ambient><diffuse>0.75 0.75 0.70 1</diffuse></material>"
    black = "<material><ambient>0.02 0.02 0.02 1</ambient><diffuse>0.06 0.06 0.06 1</diffuse></material>"
    s, half = STEREO, BASELINE / 2
    rig = f"""
      <!-- Sensor rig: camera axes {s["z"]} m above the ground, {BASELINE:.4f} m (11 in) apart,
           lidar on the bar between them. -->
      <visual name="mast">
        <pose>-0.18 0 1.0875 0 0 0</pose>
        <geometry><cylinder><radius>0.016</radius><length>0.935</length></cylinder></geometry>
        {metal}
      </visual>
      <visual name="rig_arm">
        <pose>-0.015 0 1.54 0 0 0</pose>
        <geometry><box><size>0.37 0.04 0.02</size></box></geometry>
        {metal}
      </visual>
      <visual name="sensor_bar">
        <pose>{s["x"]} 0 1.54 0 0 0</pose>
        <geometry><box><size>0.06 {BASELINE + 0.10:.3f} 0.02</size></box></geometry>
        {black}
      </visual>
      <visual name="lidar_riser">
        <pose>{LIDAR["x"]} 0 1.58 0 0 0</pose>
        <geometry><cylinder><radius>0.03</radius><length>0.06</length></cylinder></geometry>
        {black}
      </visual>{spot("headlight_left", f"{s['x'] + 0.04} {half + 0.07:.3f} 1.50 0 0.30 0.10", 4.0, 45, 0.6, 1.1)}{spot("headlight_right", f"{s['x'] + 0.04} {-half - 0.07:.3f} 1.50 0 0.30 -0.10", 4.0, 45, 0.6, 1.1)}{spot("pad_lamp", "-0.20 0 1.52 0 0.75 3.14159", 2.5, 8, 0.7, 1.2)}"""
    text = text.replace('      <sensor name="imu_sensor" type="imu">', rig.lstrip("\n") + '\n      <sensor name="imu_sensor" type="imu">', 1)
    # The Earth Rover's IMU is noise free. Parked on regolith in lunar gravity it
    # reads exactly zero rate, which PX4 rejects as a stuck sensor ("Gyro #0
    # fail: STALE") and the estimator never starts. Same noise as the x500 IMU.
    axes = lambda sd: "".join(f"<{a}><noise type=\"gaussian\"><mean>0</mean><stddev>{sd}</stddev></noise></{a}>" for a in "xyz")
    imu = ('<sensor name="imu_sensor" type="imu">\n        <always_on>1</always_on>\n'
           '        <update_rate>250</update_rate>\n')
    assert imu in text, "earth_rover IMU block changed"
    text = text.replace(imu, imu + f"""        <imu>
          <angular_velocity>{axes(0.0008726646)}</angular_velocity>
          <linear_acceleration>{axes(0.00637)}</linear_acceleration>
        </imu>
""", 1)
    text = text.replace("<clip><near>0.1</near><far>300</far></clip>", f"<clip><near>0.1</near><far>{FAR_CLIP}</far></clip>")
    text = text.replace('<sensor name="camera" type="camera">',
                        '<sensor name="camera" type="camera">\n        <gz_frame_id>rover/front_camera_optical</gz_frame_id>', 1)

    links = ""
    for side, y in (("left", half), ("right", -half)):
        links += f"""
    <link name="stereo_{side}_link">
      <pose>{s["x"]} {y:.4f} {s["z"]} 0 {s["pitch"]} 0</pose>
      {TINY}
      <visual name="body">
        <geometry><box><size>0.08 0.045 0.045</size></box></geometry>
        {black}
      </visual>{camera(f"stereo_{side}", f"rover/stereo_{side}_optical", s["hfov"], s["width"], s["height"], s["rate"], stereo_format)}
    </link>
    <joint name="stereo_{side}_joint" type="fixed"><parent>base_link</parent><child>stereo_{side}_link</child></joint>"""
    links += f"""
    <!-- Velodyne Puck LITE: 16 beams over +/-15 deg, 1800 per turn, 10 Hz. -->
    <link name="velodyne_link">
      <pose>{LIDAR["x"]} 0 {LIDAR["z"]} 0 0 0</pose>
      <inertial><mass>0.59</mass><inertia><ixx>1e-3</ixx><ixy>0</ixy><ixz>0</ixz><iyy>1e-3</iyy><iyz>0</iyz><izz>1e-3</izz></inertia></inertial>
      <visual name="velodyne_visual">
        <geometry><cylinder><radius>0.0517</radius><length>0.0717</length></cylinder></geometry>
        <material><ambient>0.2 0.2 0.2 1</ambient><diffuse>0.3 0.3 0.3 1</diffuse></material>
      </visual>
      <sensor name="velodyne" type="gpu_lidar">
        <gz_frame_id>rover/velodyne</gz_frame_id>
        <lidar>
          <scan>
            <horizontal><samples>1800</samples><resolution>1</resolution><min_angle>-3.14159</min_angle><max_angle>3.14159</max_angle></horizontal>
            <vertical><samples>16</samples><resolution>1</resolution><min_angle>-0.2618</min_angle><max_angle>0.2618</max_angle></vertical>
          </scan>
          <range><min>0.4</min><max>100</max><resolution>0.01</resolution></range>
          <noise><type>gaussian</type><mean>0</mean><stddev>0.015</stddev></noise>
        </lidar>
        <always_on>1</always_on>
        <update_rate>10</update_rate>
        <visualize>false</visualize>
      </sensor>
    </link>
    <joint name="velodyne_joint" type="fixed"><parent>base_link</parent><child>velodyne_link</child></joint>
"""
    marker = '    <plugin filename="gz-sim-joint-controller-system"'
    text = text.replace(marker, links + "\n" + marker, 1)
    if odometry is not None:
        text = text.replace("  </model>", odometry_plugin(odometry) + "\n  </model>")
    return text


def hopper(x500, odometry):
    body = strip_sensors(mm.x500_body(x500))
    legs = ""
    for i, (sx, sy) in enumerate(mm.TIPS):
        x, y = sx * LEG["xy"], sy * LEG["xy"]
        legs += f"""
      <collision name="foot_{i}">
        <pose>{x} {y} {LEG["foot_z"]} 0 0 0</pose>
        <geometry><sphere><radius>{LEG["foot_r"]}</radius></sphere></geometry>
        <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
      </collision>
      <visual name="leg_{i}">
        <pose>{x} {y} -0.03 0 0 0</pose>
        <geometry><cylinder><radius>0.006</radius><length>0.07</length></cylinder></geometry>
        <material><ambient>0.6 0.6 0.6 1</ambient><diffuse>0.8 0.8 0.8 1</diffuse></material>
      </visual>
      <visual name="foot_{i}">
        <pose>{x} {y} {LEG["foot_z"]} 0 0 0</pose>
        <geometry><sphere><radius>{LEG["foot_r"]}</radius></sphere></geometry>
        <material><ambient>0.1 0.1 0.1 1</ambient><diffuse>0.15 0.15 0.15 1</diffuse></material>
      </visual>"""
    lens = """
      <visual name="lens">
        <pose>0 0 0 0 1.5707963 0</pose>
        <geometry><cylinder><radius>0.012</radius><length>0.02</length></cylinder></geometry>
        <material><ambient>0.05 0.05 0.05 1</ambient><diffuse>0.05 0.05 0.05 1</diffuse></material>
      </visual>"""
    return f"""<?xml version="1.0" encoding="UTF-8"?>
<!-- Generated by lunar_south_pole/mk_models.py; edit there. -->
<sdf version="1.9">
  <model name="moonfall_hopper">
    <self_collide>false</self_collide>
    <link name="base_link">{mm.INERTIAL}{mm.COLLISION}{legs}{body}{mm.nozzle_visuals()}
      <visual name="foil">
        <pose>0 0 -0.02 0 0 0</pose>
        <geometry><box><size>0.14 0.14 0.03</size></box></geometry>
        <material><ambient>0.85 0.65 0.2 1</ambient><diffuse>0.9 0.7 0.25 1</diffuse>
          <specular>0.9 0.8 0.5 1</specular></material>
      </visual>{spot("down_lamp", "0 0 -0.04 0 1.5707963 0", 2.0, 20, 0.9, 1.4)}
    </link>
    <link name="down_camera_link">
      <pose>{DOWN_CAM["x"]} 0 {DOWN_CAM["z"]} 0 1.5707963 0</pose>
      {TINY.replace("0.05", "0.01")}{lens}{camera("down_camera", "dreams/down_camera_optical", DOWN_CAM["hfov"], 640, 480, 10, "R8G8B8")}
    </link>
    <joint name="down_camera_joint" type="fixed"><parent>base_link</parent><child>down_camera_link</child></joint>
    <link name="fwd_camera_link">
      <pose>{FWD_CAM["x"]} 0 {FWD_CAM["z"]} 0 {FWD_CAM["pitch_down"]} 0</pose>
      {TINY.replace("0.05", "0.01")}{lens}{camera("fwd_camera", "dreams/fwd_camera_optical", FWD_CAM["hfov"], 640, 480, 10, "R8G8B8")}
    </link>
    <joint name="fwd_camera_joint" type="fixed"><parent>base_link</parent><child>fwd_camera_link</child></joint>
    <link name="range_link">
      <pose>{RANGE["x"]} 0 {RANGE["z"]} 0 1.5707963 0</pose>
      {TINY.replace("0.05", "0.01")}
      <sensor name="range" type="gpu_lidar">
        <gz_frame_id>dreams/range</gz_frame_id>
        <always_on>1</always_on>
        <update_rate>20</update_rate>
        <lidar>
          <scan><horizontal><samples>1</samples><resolution>1</resolution><min_angle>0</min_angle><max_angle>0</max_angle></horizontal></scan>
          <range><min>0.06</min><max>100</max><resolution>0.01</resolution></range>
          <noise type="gaussian"><mean>0</mean><stddev>0.02</stddev></noise>
        </lidar>
      </sensor>
    </link>
    <joint name="range_joint" type="fixed"><parent>base_link</parent><child>range_link</child></joint>
    <plugin filename="moonfall-dynamics-system" name="moonfall::MoonfallDynamics">
      <link_name>base_link</link_name>
      <max_thrust>{MAX_THRUST}</max_thrust>
      <arm>{mm.ARM}</arm>
      <arm_z>{mm.ARM_Z}</arm_z>
      <orbit_scale>0.0</orbit_scale>
    </plugin>{odometry_plugin(odometry) if odometry is not None else ""}
  </model>
</sdf>
"""


def rover_airframe(src):
    text = open(src).read()
    text = text.replace("@name Gazebo Earth Rover", "@name Gazebo Earth Rover, lunar south pole")
    text = text.replace("PX4_GZ_WORLD:=default", "PX4_GZ_WORLD:=lunar_south_pole")
    text = text.replace("PX4_SIM_MODEL:=gz_earth_rover", "PX4_SIM_MODEL:=gz_lunar_rover")
    text = re.sub(r"# Gazebo GPS has no transport delay.*?param set-default EKF2_GPS_CHECK 863\n", "", text, flags=re.S)
    # 1.62 m/s^2 on regolith: a sixth of the traction, so accelerate, brake and turn gently. At 1 m/s
    # the 2.6 m turn loads the body sideways as a 13 deg tilt would; at 0.6 m/s it is 5 deg.
    for key, val in (("RO_ACCEL_LIM", "0.4"), ("RO_DECEL_LIM", "0.5"), ("RO_SPEED_LIM", "0.6"),
                     ("RO_YAW_RATE_LIM", "30"), ("RA_ACC_RAD_MAX", "3")):
        text = re.sub(rf"param set-default {key} \S+", f"param set-default {key} {val}", text)
    return (text.rstrip("\n") + "\n\n# --- Lunar south pole: generated by lunar_south_pole/mk_models.py ---\n"
            "# GPS-denied local frame: no GPS, magnetometer or barometer in the estimator.\n"
            + EV_ONLY + VISION + NO_OPERATOR)


def hopper_airframe():
    lines = [f"""#!/bin/sh
#
# @name moonfall-dreams hopper (Gazebo, lunar south pole)
#
# @type Underwater Robot
# @class Underwater Robot
#
# The moonfall-dreams craft on the surface: x500 frame, 16 cold-gas nozzles of
# {MAX_THRUST} N in four blocks, seen by PX4 as 8 reversible motors (1-4 tangent, 5-8 body
# z). Generated by lunar_south_pole/mk_models.py; edit there.
#
# The ROS controller sends offboard thrust_and_torque; uuv_att_control is
# skipped. GPS-denied local frame: no GPS, magnetometer or barometer in the
# estimator, only external odometry in the site frame.

. ${{R}}/etc/init.d/rc.uuv_defaults

PX4_SIMULATOR=${{PX4_SIMULATOR:=gz}}
PX4_GZ_WORLD=${{PX4_GZ_WORLD:=lunar_south_pole}}
PX4_SIM_MODEL=${{PX4_SIM_MODEL:=moonfall_hopper}}

param set-default SIM_GZ_EN 1
{EV_ONLY}{VISION}{NO_OPERATOR}
param set-default COM_ARM_CHK_ESCS 0
param set-default FD_ESCS_EN 0
param set-default FD_FAIL_P 0
param set-default FD_FAIL_R 0
param set-default COM_ACT_FAIL_ACT 0

param set-default MAV_TYPE 12
param set-default CA_AIRFRAME 7
param set-default CA_METHOD 2
param set-default CA_ROTOR_COUNT 8
param set-default CA_R_REV 255
"""]
    for k, (p, a) in enumerate(mm.nozzle_channels()):
        px, py, pz = p[0], -p[1], -p[2]          # FLU (Gazebo) -> FRD (PX4)
        ax, ay, az = a[0], -a[1], -a[2]
        lines.append(f"# motor {k + 1}: {'tangent' if k < 4 else 'body z'} at arm {k % 4}")
        for key, v in (("PX", px), ("PY", py), ("PZ", pz), ("AX", ax), ("AY", ay), ("AZ", az),
                       ("KM", 0.0), ("CT", 1.0)):
            lines.append(f"param set-default CA_ROTOR{k}_{key} {v + 0.0:.4f}")
    for i in range(1, 9):
        lines.append(f"param set-default SIM_GZ_EC_FUNC{i} {100 + i}")
        lines.append(f"param set-default SIM_GZ_EC_MIN{i} 1100")
        lines.append(f"param set-default SIM_GZ_EC_MAX{i} 1900")
    lines.append("\nparam set-default UUV_SKIP_CTRL 1\n")
    return "\n".join(lines)


def config(name, desc):
    return f"""<?xml version="1.0"?>
<model>
  <name>{name}</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <description>{desc}</description>
</model>
"""


def sensor_frames():
    """Sensor poses in each vehicle's base_link (x y z roll pitch yaw), for TF."""
    half = BASELINE / 2
    s = STEREO
    fx = s["width"] / 2 / math.tan(s["hfov"] / 2)
    return {
        "rover": {
            "stereo_left": [s["x"], half, s["z"], 0, s["pitch"], 0],
            "stereo_right": [s["x"], -half, s["z"], 0, s["pitch"], 0],
            "velodyne": [LIDAR["x"], 0, LIDAR["z"], 0, 0, 0],
            "front_camera": [FRONT_CAM["x"], 0, FRONT_CAM["z"], 0, FRONT_CAM["pitch"], 0],
        },
        "dreams": {
            "down_camera": [DOWN_CAM["x"], 0, DOWN_CAM["z"], 0, math.pi / 2, 0],
            "fwd_camera": [FWD_CAM["x"], 0, FWD_CAM["z"], 0, FWD_CAM["pitch_down"], 0],
            "range": [RANGE["x"], 0, RANGE["z"], 0, math.pi / 2, 0],
        },
        "down_camera": {"hfov_rad": DOWN_CAM["hfov"], "width": 640, "height": 480},
        "cameras": ["stereo_left", "stereo_right", "front_camera", "down_camera", "fwd_camera"],
        "stereo": {"baseline_m": BASELINE, "focal_px": fx, "width": s["width"], "height": s["height"],
                   "hfov_rad": s["hfov"]},
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("x500")
    ap.add_argument("earth_rover")
    ap.add_argument("out")
    ap.add_argument("--no-sim-odometry", action="store_true")
    ap.add_argument("--odometry-noise", type=float, default=0.0)
    ap.add_argument("--stereo-format", default="R8G8B8")
    a = ap.parse_args()
    odometry = None if a.no_sim_odometry else a.odometry_noise

    d = os.path.join(a.out, "models", "lunar_rover")
    os.makedirs(d, exist_ok=True)
    open(os.path.join(d, "model.sdf"), "w").write(rover(a.earth_rover, a.stereo_format, odometry))
    open(os.path.join(d, "model.config"), "w").write(config("lunar_rover", "Earth Rover, lunar south pole"))
    shutil.copytree(os.path.join(a.earth_rover, "materials"), os.path.join(d, "materials"), dirs_exist_ok=True)

    d = os.path.join(a.out, "models", "moonfall_hopper")
    os.makedirs(d, exist_ok=True)
    open(os.path.join(d, "model.sdf"), "w").write(hopper(a.x500, odometry))
    open(os.path.join(d, "model.config"), "w").write(config("moonfall_hopper", "moonfall-dreams surface hopper"))

    os.makedirs(os.path.join(a.out, "airframe"), exist_ok=True)
    open(os.path.join(a.out, "airframe", "4025_gz_lunar_rover"), "w").write(
        rover_airframe(os.path.join(HERE, "..", "badger", "airframe", "4024_gz_earth_rover")))
    open(os.path.join(a.out, "airframe", "4091_gz_moonfall_hopper"), "w").write(hopper_airframe())
    json.dump(sensor_frames(), open(os.path.join(a.out, "sensors.json"), "w"), indent=1)
    print(f"models and airframes -> {a.out} (stereo {a.stereo_format}, baseline {BASELINE:.4f} m, "
          f"sim odometry {'off' if odometry is None else 'on'})")


if __name__ == "__main__":
    main()
