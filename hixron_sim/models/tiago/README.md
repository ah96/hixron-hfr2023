# TIAGo, by PAL Robotics

PAL Robotics' description of the TIAGo robot, redistributed unmodified under
the Apache License 2.0 (`LICENSE.<repository>`).

- `tiago.urdf` is `tiago_description/robots/tiago.urdf.xacro` from
  [tiago_robot](https://github.com/pal-robotics/tiago_robot), with
  [pmb2_robot](https://github.com/pal-robotics/pmb2_robot),
  [pal_gripper](https://github.com/pal-robotics/pal_gripper) and
  [pal_urdf_utils](https://github.com/pal-robotics/pal_urdf_utils), branch
  `humble-devel`, expanded with `end_effector:=pal-gripper ft_sensor:=schunk-ft
  arm_type:=tiago-arm base_type:=pmb2 laser_model:=sick-571
  camera_model:=orbbec-astra is_public_sim:=true`. The commits are in
  `VERSION.txt`.
- `<package>/meshes/` holds the meshes that URDF refers to, and only those.

Nothing in this folder is changed. `make_tiago.py` turns it into
`models/tiago_gz.urdf`, the robot that Gazebo drives.
