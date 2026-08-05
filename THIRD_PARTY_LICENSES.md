# Third-Party Licenses

This project is licensed under the Apache License 2.0 (see [LICENSE.txt](LICENSE.txt)).

It also redistributes robot description packages — URDF/xacro definitions and CAD
meshes — authored by third parties. Those files remain the property of their
respective copyright holders and are distributed under their own licenses, which
are **not** superseded by the Apache-2.0 license covering the rest of this
repository.

---

## `src/franka_description/`

Franka Research 3 (FR3) robot description, URDF and meshes.

| | |
|---|---|
| Copyright | Franka Robotics GmbH |
| License | Apache License 2.0 |
| Upstream | https://github.com/frankarobotics/franka_description |

The package retains Franka Robotics GmbH as author and maintainer in its own
`package.xml`.

## `src/franka_moveit_config/`

MoveIt 2 configuration for the FR3. — **BSD 3-Clause**

## `src/ur5_moveit_config/`

MoveIt 2 configuration for the UR5. — **BSD 3-Clause**

---

## `src/ur5_description/`

This package is a **composite**. It combines meshes from several upstream
projects with xacro, configuration and integration work written for this project.

### Third-party meshes (`meshes/visual/`, `meshes/collision/`)

**UR5 arm links** — `base`, `shoulder`, `upperarm`, `forearm`, `wrist1`–`wrist3`

| | |
|---|---|
| Copyright | Universal Robots A/S |
| License | BSD 3-Clause |
| Upstream | https://github.com/ros-industrial/universal_robot (`ur_description`) |

**Robotiq 2F-85 gripper links** — `robotiq_85_*`, knuckle, finger, finger_tip,
inner_knuckle files

| | |
|---|---|
| Copyright | Robotiq Inc. / ROS-Industrial contributors |
| License | BSD 3-Clause |

**`pal_robotiq_coupling.stl`**

| | |
|---|---|
| Copyright | PAL Robotics S.L. |
| License | Apache License 2.0 |
| Upstream | https://github.com/pal-robotics/pal_robotiq_gripper |

### Original to this project (Apache-2.0)

- All `.xacro` files under `urdf/` — `ur5.urdf.xacro`, `control.xacro`,
  `gazebo.xacro`, `coupler.xacro`, `gripper.xacro` and related
- `config/joint_limits.yaml`, `config/initial_positions.yaml` and other configs
- `meshes/visual/ur_to_robotiq_adapter.dae` and
  `meshes/collision/ur_to_robotiq_adapter.stl` — the UR-to-Robotiq mounting adapter

---

## Trademarks

"Universal Robots" and "UR5" are trademarks of Universal Robots A/S.
"Robotiq" is a trademark of Robotiq Inc.
"Franka", "Franka Research 3" and "FR3" are trademarks of Franka Robotics GmbH.
"PAL Robotics" is a trademark of PAL Robotics S.L.

These names identify the hardware this simulation models. This project is not
affiliated with, endorsed by, or sponsored by any of these companies.

---

## Accuracy of attribution

The mesh files listed above were obtained from public ROS 2 robot description
packages and do not carry embedded copyright headers. Upstream projects and
licenses have been identified from filenames and packaging conventions. If you
are a copyright holder and any attribution here is incomplete or incorrect,
please open an issue and it will be corrected promptly.
