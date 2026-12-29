# Task 2 — 4-DOF Robotic Arm Pick-and-Place Simulation

## Overview
This project contains the design, CAD assembly, kinematic calculations and pick-and-place simulation of a four-degree-of-freedom articulated robotic arm with a two-finger gripper.

## Demonstration
The robot transfers a 40 mm cube from **(250, 0, 20) mm** to **(0, 250, 20) mm**. The motion sequence includes home, approach, lower, grip, lift, rotate, place, release, retract and return home.

## Degrees of Freedom
- J1 — base yaw: −170° to 170°
- J2 — shoulder: −15° to 165°
- J3 — elbow: −150° to 0°
- J4 — wrist: −150° to 60°

The gripper opening/closing is an end-effector action and is not counted as an additional positioning degree of freedom.

## Project Files
- [Project report (PDF)](RoboticArm_Report.pdf)
- [CadQuery source code](code/robot_arm.py)
- [STEP assembly](cad/robot_arm_assembly.step)
- [Pick-and-place animation](pick_and_place.gif)
- [Simulation screenshots](screenshots/)
- [Joint-angle plot](screenshots/joint_angles.png)

The supplied submission archive also contains front/top and side views, joint-angle plot, and individual frames for the motion phases.

## Running the Source
Install Python dependencies: `numpy`, `cadquery`, `vtk`, `matplotlib`, and `pillow`.

Run `python code/robot_arm.py` from the Task-2-Robotic-Arm directory. The script generates the STEP assembly, animation, joint trajectory CSV, and screenshots in the project folder.

## Simulation Scope and Limitations
This is a kinematic simulation. It does not model mass properties, motor torque, friction or physical contact forces. The reported checks cover inverse/forward kinematics, joint limits and minimum link-point height; they are not a full link-to-link collision analysis or a physical robot validation.
