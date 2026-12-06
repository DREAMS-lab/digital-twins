#!/usr/bin/env python3
"""Generate the moonfall-dreams craft models and their PX4 airframe.

Both craft are an x500 frame with the propellers removed and an Apollo-style
block of four nozzles at each arm tip: a +/- tangent pair and a +/- body-z pair.
PX4 drives them as 8 reversible "rotors" (CA_AIRFRAME 7, 6-DOF motors), one per
nozzle pair, so the nozzle table below is written into both the Gazebo models
(visuals, MoonfallDynamics) and the airframe (CA_ROTORn_*), in their own frames.

    moonfall_dreams   chaser: up-looking camera and docking probe on top, and a
                      forward camera pitched up 25 deg for the approach
    moonfall_station  target: tag plate (the docking port) on the belly, solar wings,
                      and one side tag (13) on the -x face, tilted 35 deg down

usage: mk_models.py X500_BASE_SDF OUT_DIR
"""
import math
import os
import re
import shutil
import sys

ARM = 0.174
ARM_Z = 0.032
MAX_THRUST = 1.0
TIPS = [(1, 1), (-1, 1), (1, -1), (-1, -1)]
# Chaser body origin in the station frame while docked (LinkAttacher nest_pose).
NEST_Z = -0.17
# Side tag (approach beacon): centre and pitch in the station frame; the face
# looks along -x and 35 deg down, toward a chaser coming in below the station.
SIDE_TAG = {"id": 13, "x": -0.26, "z": 0.03, "pitch": -2.18166, "edge": 0.25}
# Forward camera: position in the chaser body and pitch above the horizon.
FWD_CAM = {"x": 0.09, "z": 0.03, "pitch_up": 0.43633, "hfov": 1.0}


def nozzle_channels():
    """(position, axis) per PX4 channel, FLU body frame. 0-3 tangent, 4-7 body z."""
    out = []
    for sx, sy in TIPS:
        r = (sx / math.sqrt(2), sy / math.sqrt(2))
        out.append(((sx * ARM, sy * ARM, ARM_Z), (-r[1], r[0], 0.0)))
    for sx, sy in TIPS:
        out.append(((sx * ARM, sy * ARM, ARM_Z), (0.0, 0.0, 1.0)))
    return out


def x500_body(path):
    """base_link visuals and sensors of the x500, without collisions or legs."""
    text = open(path).read()
    body = re.search(r'<link name="base_link">(.*?)</link>', text, re.S).group(1)
    body = re.sub(r"<inertial>.*?</inertial>", "", body, flags=re.S)
    body = re.sub(r"<collision.*?</collision>", "", body, flags=re.S)
    body = re.sub(r"<gravity>true</gravity>", "", body)
    # The frame mesh includes landing gear that hangs below the station's docking
    # port and hides its tags; draw the arms and hub instead.
    body = re.sub(r'<visual name="base_link_visual">.*?</visual>', frame_visuals(), body, flags=re.S)
    return body


def frame_visuals():
    carbon = "<material><ambient>0.08 0.08 0.09 1</ambient><diffuse>0.1 0.1 0.11 1</diffuse></material>"
    out = [f"""
      <visual name="hub">
        <pose>0 0 0.03 0 0 0</pose>
        <geometry><box><size>0.13 0.13 0.03</size></box></geometry>
        {carbon}
      </visual>"""]
    for i, (sx, sy) in enumerate(TIPS):
        out.append(f"""
      <visual name="arm_{i}">
        <pose>{sx * ARM / 2:.4f} {sy * ARM / 2:.4f} 0.03 0 0 {math.atan2(sy, sx):.5f}</pose>
        <geometry><box><size>{ARM * math.sqrt(2):.4f} 0.022 0.014</size></box></geometry>
        {carbon}
      </visual>""")
    return "".join(out)


def _pose_toward(axis):
    """rpy turning a cylinder's +z onto axis."""
    ax, ay, az = axis
    pitch = math.acos(max(-1.0, min(1.0, az)))
    yaw = math.atan2(ay, ax)
    return f"0 {pitch:.5f} {yaw:.5f}"


def nozzle_visuals():
    out = []
    for i, (sx, sy) in enumerate(TIPS):
        x, y = sx * (ARM + 0.02), sy * (ARM + 0.02)
        out.append(f"""
      <visual name="quad_{i}">
        <pose>{x:.4f} {y:.4f} {ARM_Z} 0 0 {math.atan2(sy, sx):.5f}</pose>
        <geometry><box><size>0.04 0.04 0.04</size></box></geometry>
        <material><ambient>0.75 0.75 0.78 1</ambient><diffuse>0.75 0.75 0.78 1</diffuse></material>
      </visual>""")
    for k, (pos, axis) in enumerate(nozzle_channels()):
        for sign, tag in ((1, "p"), (-1, "m")):
            # A nozzle pushing along +axis exhausts toward -axis.
            ex = tuple(-sign * a for a in axis)
            block = (ARM + 0.02) / ARM
            cx = pos[0] * block + ex[0] * 0.03
            cy = pos[1] * block + ex[1] * 0.03
            cz = pos[2] + ex[2] * 0.03
            out.append(f"""
      <visual name="nozzle_{k}{tag}">
        <pose>{cx:.4f} {cy:.4f} {cz:.4f} {_pose_toward(ex)}</pose>
        <geometry><cylinder><radius>0.007</radius><length>0.02</length></cylinder></geometry>
        <material><ambient>0.25 0.22 0.2 1</ambient><diffuse>0.25 0.22 0.2 1</diffuse></material>
      </visual>""")
    return "".join(out)


def tag_visual(name, tag_id, x, y, z, scale, model, rpy="3.14159265359 0 0"):
    return f"""
      <visual name="{name}">
        <pose>{x} {y} {z} {rpy}</pose>
        <cast_shadows>false</cast_shadows>
        <geometry><mesh><uri>model://{model}/meshes/tag_plane.obj</uri>
          <scale>{scale} {scale} 1</scale></mesh></geometry>
        <material>
          <ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><emissive>1 1 1 1</emissive>
          <pbr><metal>
            <albedo_map>model://{model}/materials/textures/apriltag36h11_{tag_id}.png</albedo_map>
            <emissive_map>model://{model}/materials/textures/apriltag36h11_{tag_id}.png</emissive_map>
            <roughness>1.0</roughness><metalness>0.0</metalness>
          </metal></pbr>
        </material>
      </visual>"""


def dynamics_plugin():
    return f"""
    <plugin filename="moonfall-dynamics-system" name="moonfall::MoonfallDynamics">
      <link_name>base_link</link_name>
      <max_thrust>{MAX_THRUST}</max_thrust>
      <arm>{ARM}</arm>
      <arm_z>{ARM_Z}</arm_z>
      <mean_motion>8.892e-4</mean_motion>
      <orbit_scale>1.0</orbit_scale>
    </plugin>"""


INERTIAL = """
      <inertial>
        <mass>2.0</mass>
        <inertia>
          <ixx>0.02166666666666667</ixx><ixy>0</ixy><ixz>0</ixz>
          <iyy>0.02166666666666667</iyy><iyz>0</iyz><izz>0.04</izz>
        </inertia>
      </inertial>"""

COLLISION = """
      <collision name="body">
        <pose>0 0 0.007 0 0 0</pose>
        <geometry><box><size>0.30 0.30 0.06</size></box></geometry>
      </collision>"""


def chaser(body):
    return f"""<?xml version="1.0" encoding="UTF-8"?>
<sdf version="1.9">
  <model name="moonfall_dreams">
    <self_collide>false</self_collide>
    <link name="base_link">{INERTIAL}
      <gravity>false</gravity>
      <velocity_decay/>{COLLISION}{body}{nozzle_visuals()}
      <visual name="foil">
        <pose>0 0 -0.035 0 0 0</pose>
        <geometry><box><size>0.14 0.14 0.05</size></box></geometry>
        <material><ambient>0.85 0.65 0.2 1</ambient><diffuse>0.9 0.7 0.25 1</diffuse>
          <specular>0.9 0.8 0.5 1</specular></material>
      </visual>
      <visual name="probe">
        <pose>0 0 0.10 0 0 0</pose>
        <geometry><cylinder><radius>0.012</radius><length>0.07</length></cylinder></geometry>
        <material><ambient>0.9 0.9 0.9 1</ambient><diffuse>0.9 0.9 0.9 1</diffuse></material>
      </visual>
    </link>
    <link name="camera_link">
      <pose>-0.06 0 0.075 0 -1.5707963 0</pose>
      <gravity>false</gravity>
      <inertial><mass>0.01</mass>
        <inertia><ixx>1e-5</ixx><ixy>0</ixy><ixz>0</ixz><iyy>1e-5</iyy><iyz>0</iyz><izz>1e-5</izz></inertia>
      </inertial>
      <visual name="lens">
        <pose>0 0 0 0 1.5707963 0</pose>
        <geometry><cylinder><radius>0.012</radius><length>0.02</length></cylinder></geometry>
        <material><ambient>0.05 0.05 0.05 1</ambient><diffuse>0.05 0.05 0.05 1</diffuse></material>
      </visual>
      <sensor name="up_camera" type="camera">
        <always_on>1</always_on>
        <update_rate>15</update_rate>
        <camera>
          <horizontal_fov>1.6</horizontal_fov>
          <image><width>640</width><height>480</height><format>R8G8B8</format></image>
          <clip><near>0.03</near><far>5000</far></clip>
        </camera>
      </sensor>
    </link>
    <joint name="camera_joint" type="fixed">
      <parent>base_link</parent>
      <child>camera_link</child>
    </joint>
    <link name="fwd_camera_link">
      <pose>{FWD_CAM["x"]} 0 {FWD_CAM["z"]} 0 {-FWD_CAM["pitch_up"]:.5f} 0</pose>
      <gravity>false</gravity>
      <inertial><mass>0.01</mass>
        <inertia><ixx>1e-5</ixx><ixy>0</ixy><ixz>0</ixz><iyy>1e-5</iyy><iyz>0</iyz><izz>1e-5</izz></inertia>
      </inertial>
      <visual name="lens">
        <pose>0 0 0 0 1.5707963 0</pose>
        <geometry><cylinder><radius>0.012</radius><length>0.02</length></cylinder></geometry>
        <material><ambient>0.05 0.05 0.05 1</ambient><diffuse>0.05 0.05 0.05 1</diffuse></material>
      </visual>
      <sensor name="fwd_camera" type="camera">
        <always_on>1</always_on>
        <update_rate>15</update_rate>
        <camera>
          <horizontal_fov>{FWD_CAM["hfov"]}</horizontal_fov>
          <image><width>640</width><height>480</height><format>R8G8B8</format></image>
          <clip><near>0.03</near><far>5000</far></clip>
        </camera>
      </sensor>
    </link>
    <joint name="fwd_camera_joint" type="fixed">
      <parent>base_link</parent>
      <child>fwd_camera_link</child>
    </joint>{dynamics_plugin()}
  </model>
</sdf>
"""


def station(body):
    plate_z = -0.045
    tags = (tag_visual("apriltag_10", 10, 0, 0, plate_z - 0.006, 0.35, "moonfall_station")
            + tag_visual("apriltag_11", 11, 0.11, 0.11, plate_z - 0.006, 0.125, "moonfall_station")
            + tag_visual("apriltag_12", 12, -0.11, -0.11, plate_z - 0.006, 0.125, "moonfall_station"))
    st = SIDE_TAG
    # The backing board sits 6 mm behind the tag face (the face normal is
    # (sin p, 0, cos p) for pitch p) and gives the tag its white quiet zone.
    nx, nz = math.sin(st["pitch"]), math.cos(st["pitch"])
    tags += f"""
      <visual name="side_board">
        <pose>{st["x"] - 0.006 * nx:.4f} 0 {st["z"] - 0.006 * nz:.4f} 0 {st["pitch"]} 0</pose>
        <geometry><box><size>0.31 0.31 0.006</size></box></geometry>
        <material><ambient>0.95 0.95 0.95 1</ambient><diffuse>0.95 0.95 0.95 1</diffuse>
          <emissive>0.9 0.9 0.9 1</emissive></material>
      </visual>"""
    tags += tag_visual("apriltag_13", st["id"], st["x"], 0, st["z"], st["edge"] / 0.4, "moonfall_station",
                       rpy=f"0 {st['pitch']} 0")
    wings = "".join(f"""
      <visual name="wing_{n}">
        <pose>0 {s * 0.52} 0.04 0 0 0</pose>
        <geometry><box><size>0.22 0.6 0.008</size></box></geometry>
        <material><ambient>0.08 0.12 0.35 1</ambient><diffuse>0.1 0.15 0.45 1</diffuse>
          <specular>0.6 0.6 0.8 1</specular></material>
      </visual>""" for n, s in (("port", 1), ("starboard", -1)))
    return f"""<?xml version="1.0" encoding="UTF-8"?>
<sdf version="1.9">
  <model name="moonfall_station">
    <self_collide>false</self_collide>
    <link name="base_link">{INERTIAL}
      <gravity>false</gravity>
      <velocity_decay/>{COLLISION}{body}{nozzle_visuals()}{wings}
      <visual name="dock_plate">
        <pose>0 0 {plate_z} 0 0 0</pose>
        <geometry><box><size>0.30 0.30 0.01</size></box></geometry>
        <material><ambient>0.95 0.95 0.95 1</ambient><diffuse>0.95 0.95 0.95 1</diffuse>
          <emissive>0.9 0.9 0.9 1</emissive></material>
      </visual>
      <visual name="dome">
        <pose>0 0 0.07 0 0 0</pose>
        <geometry><sphere><radius>0.06</radius></sphere></geometry>
        <material><ambient>0.85 0.85 0.88 1</ambient><diffuse>0.85 0.85 0.88 1</diffuse></material>
      </visual>{tags}
    </link>{dynamics_plugin()}
  </model>
</sdf>
"""


def config(name, desc):
    return f"""<?xml version="1.0"?>
<model>
  <name>{name}</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <description>{desc}</description>
</model>
"""


def airframe():
    lines = ["""#!/bin/sh
#
# @name moonfall-dreams spacecraft (Gazebo, lunar orbit)
#
# @type Underwater Robot
# @class Underwater Robot
#
# x500 frame, no propellers, 16 cold-gas nozzles in four Apollo-style blocks.
# PX4 sees 8 reversible motors (one per nozzle pair): 1-4 tangent at arms 0-3,
# 5-8 body z at arms 0-3. Generated by moonfall/mk_models.py; edit there.
#
# Gravity is offloaded in Gazebo (links have gravity off), so the craft floats
# while the IMU still reads 1 g and EKF2 aligns as usual. Position comes from
# GPS (a navigation oracle in orbit). The ROS controller sends offboard
# thrust_and_torque; uuv_att_control is skipped.

. ${R}/etc/init.d/rc.uuv_defaults

PX4_SIMULATOR=${PX4_SIMULATOR:=gz}
PX4_GZ_WORLD=${PX4_GZ_WORLD:=lunar_orbit}
PX4_SIM_MODEL=${PX4_SIM_MODEL:=moonfall_dreams}

param set-default SIM_GZ_EN 1
param set-default SENS_EN_GPSSIM 1
param set-default SENS_EN_BAROSIM 1
param set-default SENS_EN_MAGSIM 1

param set-default EKF2_GPS_CTRL 7
param set-default EKF2_EV_CTRL 0
param set-default EKF2_HGT_REF 1
param set-default EKF2_BARO_CTRL 1

param set-default COM_ARM_CHK_ESCS 0
param set-default FD_ESCS_EN 0
param set-default FD_FAIL_P 0
param set-default FD_FAIL_R 0
param set-default COM_ACT_FAIL_ACT 0
param set-default COM_LOW_BAT_ACT 0
param set-default NAV_DLL_ACT 0
param set-default GF_ACTION 1
param set-default NAV_RCL_ACT 0
param set-default COM_RC_IN_MODE 4
param set-default COM_OF_LOSS_T 2.0

param set-default MAV_TYPE 12
param set-default CA_AIRFRAME 7
param set-default CA_METHOD 2
param set-default CA_ROTOR_COUNT 8
param set-default CA_R_REV 255
"""]
    for k, (p, a) in enumerate(nozzle_channels()):
        # FLU (Gazebo) -> FRD (PX4): y and z flip.
        px, py, pz = p[0], -p[1], -p[2]
        ax, ay, az = a[0], -a[1], -a[2]
        lines.append(f"# motor {k + 1}: {'tangent' if k < 4 else 'body z'} at arm {k % 4}")
        for key, v in (("PX", px), ("PY", py), ("PZ", pz), ("AX", ax), ("AY", ay), ("AZ", az),
                       ("KM", 0.0), ("CT", 1.0)):
            lines.append(f"param set-default CA_ROTOR{k}_{key} {v + 0.0:.4f}")
    for i in range(1, 9):
        lines.append(f"param set-default SIM_GZ_EC_FUNC{i} {100 + i}")
        lines.append(f"param set-default SIM_GZ_EC_MIN{i} 1100")
        lines.append(f"param set-default SIM_GZ_EC_MAX{i} 1900")
    lines.append("""
param set-default UUV_SKIP_CTRL 1
param set-default UXRCE_DDS_SYNCT 0
param set-default SDLOG_MODE 0
""")
    return "\n".join(lines)


def main():
    x500, out = sys.argv[1], sys.argv[2]
    here = os.path.dirname(os.path.abspath(__file__))
    tags = os.path.join(here, "..", "udrone", "model", "heron")
    body = x500_body(x500)
    for name, sdf, desc in (("moonfall_dreams", chaser(body), "moonfall-dreams chaser"),
                            ("moonfall_station", station(body), "moonfall-dreams target")):
        d = os.path.join(out, "models", name)
        os.makedirs(d, exist_ok=True)
        open(os.path.join(d, "model.sdf"), "w").write(sdf)
        open(os.path.join(d, "model.config"), "w").write(config(name, desc))
    st = os.path.join(out, "models", "moonfall_station")
    os.makedirs(os.path.join(st, "meshes"), exist_ok=True)
    os.makedirs(os.path.join(st, "materials", "textures"), exist_ok=True)
    shutil.copy(os.path.join(tags, "meshes", "tag_plane.obj"), os.path.join(st, "meshes"))
    for t in (10, 11, 12):
        shutil.copy(os.path.join(tags, "materials", "textures", f"apriltag36h11_{t}.png"),
                    os.path.join(st, "materials", "textures"))
    shutil.copy(os.path.join(here, "model", "textures", f"apriltag36h11_{SIDE_TAG['id']}.png"),
                os.path.join(st, "materials", "textures"))
    os.makedirs(os.path.join(out, "airframe"), exist_ok=True)
    open(os.path.join(out, "airframe", "4090_gz_moonfall_dreams"), "w").write(airframe())
    print("nest_pose 0 0", NEST_Z)


if __name__ == "__main__":
    main()
