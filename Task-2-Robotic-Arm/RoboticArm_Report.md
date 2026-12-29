# 4-DOF Robotic Arm: Pick-and-Place Simulation
**Task 2 | CodeAlpha Robotics & Automation**  
**Name:** Muhammad Jalal  
**Intern ID:** CA/DF1/499236

## 1. Overview
A 4-degree-of-freedom articulated arm with a two-finger gripper was modelled in 3D with CadQuery (Python). The same script computes the kinematics and animates a pick-and-place cycle that moves a 40 mm cube from (250, 0) to (0, 250) mm. The simulation is kinematic: it does not model mass, motor torque, friction or contact forces.

## 2. Degrees of Freedom
| Joint | Motion | Axis | Limits (deg) |
|---|---|---|---|
| J1 base | Rotates the arm (yaw) | Vertical | -170 to 170 |
| J2 shoulder | Raises upper arm | Horizontal | -15 to 165 |
| J3 elbow | Bends forearm | Horizontal | -150 to 0 |
| J4 wrist | Tilts gripper | Horizontal | -150 to 60 |

DOF = 4 (all revolute). The gripper open/close motion is not counted as a positioning DOF. The arm can set the tool position (x, y, z) and its pitch angle.

## 3. Geometry
| Part | Dimensions (mm) |
|---|---|
| Base | Cylinder, diameter 120 × height 40 |
| Turret column | Diameter 80; shoulder axis 150 above table |
| Upper arm | Length 200, section 40 × 36 |
| Forearm | Length 160, section 32 × 28 |
| Wrist to tool centre | 80 |
| Joint hubs (J2, J3, J4) | Diameters 56, 48, 38 |
| Fingers (2) | 18 × 8 × 55; opening 60 open, 40 closed |
| Object | Cube 40 × 40 × 40 |
| Maximum horizontal reach | 440 from base axis |

## 4. Kinematics
Denavit–Hartenberg parameters:

| Joint | θ | d (mm) | a (mm) | α (deg) |
|---|---:|---:|---:|---:|
| 1 | q1 | 150 | 0 | 90 |
| 2 | q2 | 0 | 200 | 0 |
| 3 | q3 | 0 | 160 | 0 |
| 4 | q4 | 0 | 80 | 0 |

Forward kinematics (distance r from base axis, height z):

- r = 200 cos q2 + 160 cos(q2+q3) + 80 cos(q2+q3+q4)
- z = 150 + 200 sin q2 + 160 sin(q2+q3) + 80 sin(q2+q3+q4)
- x = r cos q1, y = r sin q1

Inverse kinematics with the tool pointing down (q2+q3+q4 = -90):

- q1 = atan2(y, x); r = √(x² + y²); h = z + 80 - 150
- cos q3 = (r² + h² - 200² - 160²) / (2 × 200 × 160), taking the negative (elbow-up) root
- q2 = atan2(h, r) - atan2(160 sin q3, 200 + 160 cos q3)
- q4 = -90 - q2 - q3

## 5. Motion Sequence
| Position | Tool (x, y, z) mm | q1 | q2 | q3 | q4 |
|---|---|---:|---:|---:|---:|
| Above pick | 250, 0, 160 | 0.00 | 56.69 | -85.52 | -61.17 |
| Pick | 250, 0, 20 | 0.00 | 27.56 | -90.54 | -27.02 |
| Above place | 0, 250, 160 | 90.00 | 56.69 | -85.52 | -61.17 |
| Place | 0, 250, 20 | 90.00 | 27.56 | -90.54 | -27.02 |

Cycle: home, move above pick, lower, close gripper, lift, rotate, lower, open gripper, retract and return home. The cycle takes 13.9 s. Large moves are interpolated in joint space and vertical moves in straight lines, both with a fifth-order time profile so each segment starts and stops smoothly.

## 6. Simulation Screenshots
The original report contains screenshots labelled Home, At pick position, Gripper closed, Lifted, Rotated to place side, Lowered, Released, Returned home, Top view and Front view. Those images are not embedded in this text transcription.

## 7. Result
In the simulation the cube ends at the target (0, 250, 20) mm. The script checks that forward kinematics reproduces the pick and place targets, that every frame stays within the joint limits and that no joint centre drops below the 20 mm working height. Full link-to-link collision checking was not performed.

## Project limitations
This repository currently includes the report content and technical description. The original CadQuery source script and native CAD files were not present among the supplied project files, so they are not represented as included deliverables.
