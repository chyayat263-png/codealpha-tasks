# Task 2 — 4-DOF Robotic Arm Pick-and-Place Simulation

## Overview
This project documents the design and kinematic simulation of a four-degree-of-freedom articulated robotic arm with a two-finger gripper.

## Demonstration
The reported pick-and-place task moves a 40 mm cube from the starting position (250, 0) mm to the destination (0, 250) mm.

## Degrees of Freedom
The arm has four positioning joints:
- J1 — base yaw: −170° to 170°
- J2 — shoulder: −15° to 165°
- J3 — elbow: −150° to 0°
- J4 — wrist: −150° to 60°

The gripper opening/closing is an end-effector action and is not counted as an additional positioning degree of freedom.

## Simulation Scope and Limitations
The work is a kinematic simulation. It does not model mass properties, motor torque, friction, or physical contact forces. Results should therefore be interpreted as motion/positioning demonstrations rather than a validated dynamic or physical robot test.

## Files
- `RoboticArm_Report.pdf` — project report (to be added).
- Source and CAD files — add the original project files here when available.
