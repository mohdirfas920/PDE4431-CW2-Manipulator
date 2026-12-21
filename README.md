# PDE4431 Coursework 2 – Industrial Manipulator Kinematics Modelling

**Student:** Mohammed Irfas M  **Student No.:** M01143570  **Programme:** MSc Robotics, Middlesex University Dubai

**Video demonstration (YouTube):** https://youtu.be/oSbTK_vTfAA

**GitHub repository:** https://github.com/mohdirfas920/PDE4431-CW2-Manipulator

---

## 1. Overview

This project models and simulates a **5-joint R-R-R-P-R industrial manipulator** in Python. The robot picks three blocks up from the floor and places them on three shelves at different heights (0.30 m, 0.60 m and 0.85 m) in different directions around the base. The whole thing is tested purely in simulation, as a stick-figure model, before any hardware is built.

The program includes:

- **Forward kinematics** using the standard Denavit–Hartenberg (DH) convention
- **Inverse kinematics**: a geometric solution with **redundancy resolution** (the arm has 5 joints for 4 task constraints)
- **A full animated pick-and-place sequence** in 3D (all three blocks, floor → shelves)
- **Front-panel buttons** for Home, Floor and Shelves 1–3, plus sliders for manual forward kinematics
- **Independent study** (beyond the lectures): quintic trajectories, straight-line Cartesian approach moves, a numerical Jacobian with a manipulability index, workspace visualisation, and joint trajectory plots

## 2. Robot design

| Joint | Type | Function | Range |
|---|---|---|---|
| 1 | Revolute | Waist – rotates the arm about the vertical axis | ±180° |
| 2 | Revolute | Shoulder pitch | −10° … 170° |
| 3 | Revolute | Elbow pitch | −40° … 220° |
| 4 | **Prismatic** | **Telescopic forearm** – slides the forearm in and out | 0.20 … 0.60 m |
| 5 | Revolute | Wrist pitch – keeps the tool pointing straight down | −260° … 80° |

**Link lengths:** base column `d1 = 0.40 m`, upper arm `L2 = 0.50 m`, forearm `d4 = 0.20–0.60 m` (telescopic), wrist/tool `Lw = 0.12 m`. The maximum reach is about 1.1 m from the shoulder. That covers the floor in front of the robot and shelves up to roughly 1 m high all around it.

**Why this design?** The telescopic forearm (the prismatic joint) lets the arm reach low floor points close to the base and high, far shelves without needing very long links. The wrist joint keeps the gripper vertical, so blocks are always approached from above, which is how a real pick-and-place gripper works.

**Coordinate system:** the base frame `{0}` sits at the centre of the robot base on the floor. `z0` points vertically up and `x0` points forward towards the floor blocks. All units are metres and radians (degrees on screen).

### DH parameters (standard DH: `T = Rotz(θ)·Transz(d)·Transx(a)·Rotx(α)`)

| Joint i | Type | aᵢ (m) | αᵢ | dᵢ (m) | θᵢ |
|---|---|---|---|---|---|
| 1 | R | 0 | +90° | 0.40 | **q1** |
| 2 | R | 0.50 | 0° | 0 | **q2** |
| 3 | R | 0 | +90° | 0 | **q3** |
| 4 | P | 0 | −90° | **d4** | 0 |
| 5 | R | 0.12 | 0° | 0 | **q5** |

- α1 = +90° tips `z1` horizontal, so the shoulder and elbow move the arm in a vertical plane.
- α3 = +90° turns `z3` so it points **along the forearm**. The prismatic joint slides along `z3`, as DH requires.
- α4 = −90° turns `z4` back parallel to the shoulder and elbow axes, so the wrist also pitches in the same vertical plane.

## 3. Kinematics

**Forward kinematics:** `⁰T₅ = ⁰T₁ · ¹T₂ · ²T₃ · ³T₄ · ⁴T₅`. The tool-tip position is the translation part of `⁰T₅` (`robot.py → fk_all()`).

**Inverse kinematics** (`robot.py → ik()`), for a target `(x, y, z)` with the tool pointing down:

1. Waist: `q1 = atan2(y, x)` (top view).
2. Wrist centre: move back from the tool tip by `Lw` along the tool, so `r_w = √(x²+y²)` and `z_w = z + Lw − d1`.
3. For a chosen forearm length `d4`, the shoulder–elbow pair is a 2-link problem solved with the law of cosines:
   `cos θe = (r_w² + z_w² − L2² − d4²) / (2·L2·d4)`, `q2 = atan2(z_w, r_w) − atan2(d4·sin θe, L2 + d4·cos θe)`, `q3 = θe + 90°`.
4. Wrist: `q5 = −90° − q2 − q3` keeps the tool vertical.
5. **Redundancy:** many `(d4, elbow up/down)` combinations reach the same point. As in the lecture, the program picks the solution that **moves the joints the least** from the current pose, and it rejects any solution that breaks a joint limit.

Every IK result is checked with FK. `test_kinematics.py` shows an error below 0.001 mm at all 12 task points.

## 4. Independent study (not covered in class)

- **Quintic polynomial time scaling** `s(τ) = 10τ³ − 15τ⁴ + 6τ⁵`. Velocity and acceleration are zero at the start and end of every move, so the robot starts and stops smoothly, with no jerky motion.
- **Straight-line Cartesian moves:** the approach down to a block and the lift back up follow a vertical straight line, with IK solved at every time step, as a real robot does when picking.
- **Jacobian and manipulability:** a numerical 3×5 Jacobian and the Yoshikawa index `w = √det(J·Jᵀ)` are shown live. They warn when the arm is close to a singularity.
- **Workspace plot:** 3000 random joint configurations are sampled to show the reachable volume.
- **Joint plots:** the position and velocity of every joint for the last motion.

## 5. How to run

```bash
pip install -r requirements.txt
python test_kinematics.py         # prints the DH table and verifies FK/IK
python simulation.py              # opens the interactive 3D simulation
python simulation.py --record task.mp4   # optional: renders the full task to a video
```

**Front panel:** `Home`, `Floor`, `Shelf 1`, `Shelf 2` and `Shelf 3` move the robot to each required position. `Run Full Task` animates the complete pick-and-place. `Frames` shows or hides the DH frames (red = x, green = y, blue = z). `Workspace`, `Joint Plots` and `Reset` do what their names say. The sliders give manual forward kinematics.

## 6. Files

| File | Content |
|---|---|
| `robot.py` | DH transform, forward kinematics, inverse kinematics, Jacobian |
| `trajectory.py` | Quintic trajectories, Cartesian moves, task planner |
| `scene.py` | Positions of the blocks and shelves |
| `simulation.py` | 3D GUI: animation, buttons, sliders |
| `test_kinematics.py` | Verification of FK and IK |

## 7. Use of AI

AI tools (Claude) were used to support this coursework, mainly in writing and debugging the Python code and drafting this README. I tested the program myself, checked each step, corrected issues found during testing, and I understand the kinematic model, the DH parameters, the forward and inverse kinematics, and the trajectory planning used.
