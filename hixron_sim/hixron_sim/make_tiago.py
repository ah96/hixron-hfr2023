"""Builds the simulated TIAGo from PAL Robotics' description.

    python3 -m hixron_sim.make_tiago

``models/tiago/`` is PAL's TIAGo, unmodified: the expanded URDF and the meshes it
refers to, with PAL's licences and the commits it came from. This script turns
it into ``models/tiago_gz.urdf``, which the current Gazebo drives without PAL's
control stack:

* The ros2_control block, the transmissions and PAL's Gazebo plugins and sensors
  are removed.
* The arm, the torso, the tilt of the head and the gripper are fixed in a tucked
  posture, so that no controller has to hold them.
* The head turns to the side on ``/head_pan``, for the expressive explanations.
* Gazebo's DiffDrive system drives the two wheels from ``/cmd_vel``.
* The odometry comes from Gazebo's OdometryPublisher, which reads the pose of the
  robot in the simulator, in the coordinates of the world. The odometry that
  DiffDrive integrates from the wheels drifts on this model.
* A lidar on ``base_laser_link`` publishes ``/scan`` from -100 to +100 degrees. The
  laser of the real robot covers more, but the simulated one then sees the base
  of the robot itself as an obstacle.
"""

from __future__ import annotations

import math
import os
import re
import sys
import xml.etree.ElementTree as ET
from typing import Dict, List, Sequence

MODELS = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "models")
PAL = os.path.join(MODELS, "tiago")
SOURCE = os.path.join(PAL, "tiago.urdf")
OUT = os.path.join(MODELS, "tiago_gz.urdf")

# the arm tucked in front of the torso, the head looking slightly down
TUCKED: Dict[str, float] = {
    "torso_lift_joint": 0.15, "arm_1_joint": 0.20, "arm_2_joint": -1.34,
    "arm_3_joint": -0.20, "arm_4_joint": 1.94, "arm_5_joint": -1.57,
    "arm_6_joint": 1.37, "arm_7_joint": 0.0,
    "head_2_joint": -0.3, "gripper_left_finger_joint": 0.04,
    "gripper_right_finger_joint": 0.04}
WHEEL_JOINTS = ("wheel_left_joint", "wheel_right_joint")
HEAD_JOINT = "head_1_joint"
WHEEL_SEPARATION = 0.4044
WHEEL_RADIUS = 0.0985
PLUGINS = """
  <gazebo>
    <plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">
      <left_joint>wheel_left_joint</left_joint>
      <right_joint>wheel_right_joint</right_joint>
      <wheel_separation>{sep}</wheel_separation>
      <wheel_radius>{radius}</wheel_radius>
      <max_linear_acceleration>1.0</max_linear_acceleration>
      <min_linear_acceleration>-1.0</min_linear_acceleration>
      <max_angular_acceleration>2.0</max_angular_acceleration>
      <min_angular_acceleration>-2.0</min_angular_acceleration>
      <topic>/cmd_vel</topic>
      <!-- the wheel odometry is not used, see make_tiago.py -->
      <odom_topic>/model/tiago/wheel_odometry</odom_topic>
      <tf_topic>/model/tiago/wheel_tf</tf_topic>
      <frame_id>odom</frame_id>
      <child_frame_id>base_footprint</child_frame_id>
      <odom_publish_frequency>30</odom_publish_frequency>
    </plugin>
    <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
      <odom_frame>odom</odom_frame>
      <robot_base_frame>base_footprint</robot_base_frame>
      <odom_topic>/odom</odom_topic>
      <tf_topic>/tf</tf_topic>
      <dimensions>2</dimensions>
      <odom_publish_frequency>30</odom_publish_frequency>
    </plugin>
    <plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher">
      <topic>/joint_states</topic>
      <joint_name>wheel_left_joint</joint_name>
      <joint_name>wheel_right_joint</joint_name>
      <joint_name>head_1_joint</joint_name>
    </plugin>
    <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
      <joint_name>head_1_joint</joint_name>
      <topic>/head_pan</topic>
      <use_velocity_commands>true</use_velocity_commands>
      <cmd_max>1.5</cmd_max>
    </plugin>
  </gazebo>
  <gazebo reference="base_laser_link">
    <sensor name="base_laser" type="gpu_lidar">
      <always_on>1</always_on>
      <visualize>false</visualize>
      <update_rate>10</update_rate>
      <topic>/scan</topic>
      <gz_frame_id>base_laser_link</gz_frame_id>
      <lidar>
        <scan>
          <horizontal>
            <samples>610</samples>
            <resolution>1</resolution>
            <min_angle>-1.7453292519943295</min_angle>
            <max_angle>1.7453292519943295</max_angle>
          </horizontal>
        </scan>
        <range>
          <min>0.15</min>
          <max>10.0</max>
          <resolution>0.01</resolution>
        </range>
      </lidar>
    </sensor>
  </gazebo>
"""


# ------------------------------------------------------------- rotations
Mat = List[List[float]]


def _mul(a: Mat, b: Mat) -> Mat:
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def _rpy_matrix(r: float, p: float, y: float) -> Mat:
    """URDF's convention: R = Rz(yaw) Ry(pitch) Rx(roll)."""
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


def _matrix_rpy(m: Mat):
    """The inverse of `_rpy_matrix`."""
    p = math.atan2(-m[2][0], math.hypot(m[0][0], m[1][0]))
    if abs(math.cos(p)) < 1e-9:                         # gimbal lock: fold yaw into roll
        return math.atan2(-m[1][2], m[1][1]), p, 0.0
    return math.atan2(m[2][1], m[2][2]), p, math.atan2(m[1][0], m[0][0])


def _axis_angle(axis: Sequence[float], q: float) -> Mat:
    """Rodrigues: rotation by q about a unit axis."""
    x, y, z = axis
    c, s, t = math.cos(q), math.sin(q), 1.0 - math.cos(q)
    return [[t * x * x + c, t * x * y - s * z, t * x * z + s * y],
            [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
            [t * x * z - s * y, t * y * z + s * x, t * z * z + c]]


def _floats(text: str, default: str) -> List[float]:
    return [float(t) for t in (text or default).split()]


def freeze(joint: ET.Element, q: float) -> None:
    """Make a joint fixed at value q: compose q into the origin."""
    origin = joint.find("origin")
    xyz = _floats(origin.get("xyz") if origin is not None else "", "0 0 0")
    rpy = _floats(origin.get("rpy") if origin is not None else "", "0 0 0")
    rot = _rpy_matrix(*rpy)
    axis_el = joint.find("axis")
    axis = _floats(axis_el.get("xyz") if axis_el is not None else "", "1 0 0")
    norm = math.sqrt(sum(a * a for a in axis)) or 1.0
    axis = [a / norm for a in axis]
    kind = joint.get("type")
    if kind in ("revolute", "continuous") and q:
        rot = _mul(rot, _axis_angle(axis, q))
    elif kind == "prismatic" and q:
        # the translation is along the axis in the joint's own frame
        xyz = [xyz[i] + sum(rot[i][k] * axis[k] * q for k in range(3)) for i in range(3)]
    if origin is None:
        origin = ET.SubElement(joint, "origin")
    r, p, y = _matrix_rpy(rot)
    origin.set("xyz", " ".join(f"{v:.6f}" for v in xyz))
    origin.set("rpy", f"{r:.6f} {p:.6f} {y:.6f}")
    joint.set("type", "fixed")
    for tag in ("limit", "dynamics", "safety_controller", "calibration", "mimic", "axis"):
        for el in joint.findall(tag):
            joint.remove(el)


def build(source: str = SOURCE, pal_dir: str = PAL) -> str:
    """The text of `models/tiago_gz.urdf`."""
    root = ET.parse(source).getroot()
    # what needs PAL's control stack, and PAL's own plugins and sensors
    for el in list(root):
        if el.tag in ("ros2_control", "transmission"):
            root.remove(el)
        elif el.tag == "gazebo" and (el.get("reference") is None
                                     or el.find("sensor") is not None
                                     or el.find("plugin") is not None):
            root.remove(el)
    # the arm, torso, head tilt and gripper, frozen tucked
    for joint in root.findall("joint"):
        if joint.get("name") in (*WHEEL_JOINTS, HEAD_JOINT):
            continue
        if joint.get("type") in ("revolute", "prismatic", "continuous"):
            freeze(joint, TUCKED.get(joint.get("name"), 0.0))
    # visuals and collisions whose mesh PAL's packages do not have
    dropped = []
    for link in root.findall("link"):
        for part in list(link):
            if part.tag not in ("visual", "collision"):
                continue
            mesh = part.find("geometry/mesh")
            if mesh is None:
                continue
            path = mesh.get("filename", "").replace("package://", "")
            if not os.path.isfile(os.path.join(pal_dir, path)):
                link.remove(part)
                dropped.append(f"{link.get('name')} {part.tag}: {path}")
    ET.indent(root, space="  ")
    xml = ET.tostring(root, encoding="unicode")
    xml = xml.replace("</robot>", PLUGINS.format(sep=WHEEL_SEPARATION, radius=WHEEL_RADIUS) + "</robot>")
    xml = re.sub(r'filename="package://', 'filename="model://', xml)
    note = ("<!-- Written by make_tiago.py from models/tiago/tiago.urdf (PAL Robotics, Apache 2.0).\n"
            "     Do not edit by hand: change the script and run it again.\n"
            + "".join(f"     Dropped, its mesh is not in PAL's packages: {d}\n" for d in dropped)
            + "-->\n")
    return '<?xml version="1.0"?>\n' + note + xml + "\n"


def main() -> int:
    text = build()
    with open(OUT, "w", encoding="utf-8") as fh:
        fh.write(text)
    print(f"wrote {OUT} ({len(text)} bytes)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
