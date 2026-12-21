# PDE4431 Coursework 2 – Industrial Manipulator Kinematics Modelling

**Student:** Mohammed Irfas M  **Student No.:** M01143570  **Programme:** MSc Robotics, Middlesex University Dubai

**Video demonstration (YouTube):** https://youtu.be/oSbTK_vTfAA

**GitHub repository:** https://github.com/mohdirfas920/PDE4431-CW2-Manipulator

---

## 1. Overview

This project designs and simulates a **5-joint R-R-R-P-R industrial manipulator** in Python. The task is to pick up three blocks from the floor and place them on three shelves at different heights and locations around the robot. In line with the brief, the robot is designed and tested **purely in simulation** as a stick-figure model, so that the kinematic design (the arrangement of links and joints) can be validated before any hardware is built.

The program includes:

- **Forward kinematics** using the standard Denavit–Hartenberg (DH) convention.
- **Inverse kinematics**: a geometric solution with **redundancy resolution**, because the arm has 5 joints but only 4 task constraints.
- **A full animated pick-and-place sequence** in 3D: all three blocks are moved from the floor to the shelves.
- **Front-panel buttons** for Home, Floor and Shelves 1–3, as required by the brief, plus sliders for manual forward kinematics.
- **Independent study** beyond the lectures: quintic (5th-order) trajectories, straight-line Cartesian approach moves, a numerical Jacobian with a manipulability index, a workspace plot and joint trajectory plots.
- **A test script** that proves the kinematics are correct by checking every inverse kinematics answer with forward kinematics.

### How the brief's requirements are met

| Requirement in the brief | How this project meets it |
|---|---|
| Pick 3 objects from the floor and place them on 3 shelves at different heights and locations | 3 blocks on the floor; shelves at 0.30 m, 0.60 m and 0.85 m in three different directions around the base |
| Designed and tested purely in simulation, as a stick figure | Python and Matplotlib 3D, stick-figure links and joints |
| Robot mounted to a fixed surface | The base is fixed at the origin on the floor |
| DH parameters as the "Kinematic Parameters" input | The DH table in `robot.py` defines the whole robot; it is also shown on screen |
| At least 4 joints, one of them prismatic | 5 joints (R-R-R-P-R); joint 4 is prismatic |
| Sensible link lengths, coordinate system and origin | See Section 2 |
| Minimum: 4 buttons showing the robot reaching the floor and each shelf | Floor, Shelf 1, Shelf 2 and Shelf 3 buttons, each solved with inverse kinematics |
| Higher marks: animated trajectories and links and joints moving in 3D | Full animated pick-and-place in 3D, with DH frames, sliders and joint plots |
| Advanced features (inverse kinematics, extra links) | Geometric inverse kinematics with redundancy resolution; a fifth (wrist) joint |
| Independent study not taught in class | Quintic trajectories, Cartesian straight-line moves, Jacobian and manipulability, workspace plot |

---

## 2. Robot design

### 2.1 Joints

| Joint | Type | Name | Function | Range |
|---|---|---|---|---|
| 1 | Revolute | Waist | Rotates the whole arm about the vertical axis | −180° … +180° |
| 2 | Revolute | Shoulder | Tilts the upper arm up and down | −10° … +170° |
| 3 | Revolute | Elbow | Bends the forearm relative to the upper arm | −40° … +220° |
| 4 | **Prismatic** | **Telescopic forearm** | Slides the forearm in and out | 0.20 … 0.60 m |
| 5 | Revolute | Wrist | Pitches the tool so it always points straight down | −260° … +80° |

### 2.2 Link lengths

| Parameter | Value | Meaning |
|---|---|---|
| `d1` | 0.40 m | Height of the base column (floor to shoulder) |
| `L2` | 0.50 m | Length of the upper arm (shoulder to elbow) |
| `d4` | 0.20 – 0.60 m | Length of the telescopic forearm (elbow to wrist), the prismatic joint variable |
| `Lw` | 0.12 m | Wrist-to-tool-tip length |

With the forearm fully extended, the reach from the shoulder is about 1.1 m. This covers the floor in front of the robot and shelves up to about 1 m high all around it.

### 2.3 Why this design

- **Telescopic forearm (prismatic joint):** the same arm can reach floor points close to the base (short forearm) and high, far-away shelves (long forearm) without needing very long links. This is the most useful place for the prismatic joint in this task.
- **Wrist joint (fifth joint):** keeps the gripper pointing vertically down at every pick and place, so the blocks are always approached from above, as a real pick-and-place gripper would do.
- **Waist joint:** lets the arm turn to shelves in any direction, including behind the robot.

### 2.4 Coordinate system and origin

- The base frame {0} is at the centre of the robot base, **on the floor**.
- `z0` points **vertically up**, `x0` points **forward** towards the floor blocks, and `y0` follows the right-hand rule.
- All lengths are in metres. Angles are in radians inside the code and shown in degrees on screen.

---

## 3. Denavit–Hartenberg parameters

The standard DH convention is used, where each link transform is:

`T(i-1 → i) = Rot_z(θi) · Trans_z(di) · Trans_x(ai) · Rot_x(αi)`

which gives the matrix

```
| cosθ   −sinθ·cosα    sinθ·sinα    a·cosθ |
| sinθ    cosθ·cosα   −cosθ·sinα    a·sinθ |
|  0        sinα          cosα         d    |
|  0         0             0           1    |
```

### 3.1 DH table

| Joint i | Type | aᵢ (m) | αᵢ | dᵢ (m) | θᵢ | Joint variable |
|---|---|---|---|---|---|---|
| 1 | R | 0 | +90° | 0.40 | q1 | θ1 = q1 |
| 2 | R | 0.50 | 0° | 0 | q2 | θ2 = q2 |
| 3 | R | 0 | +90° | 0 | q3 | θ3 = q3 |
| 4 | P | 0 | −90° | d4 | 0 | d4 |
| 5 | R | 0.12 | 0° | 0 | q5 | θ5 = q5 |

### 3.2 Explanation of each row

- **Row 1 (waist):** `d1 = 0.40` lifts frame 1 to the top of the base column. `α1 = +90°` tips the z-axis from vertical to horizontal, so the shoulder and elbow rotate the arm in a vertical plane.
- **Row 2 (shoulder):** `a2 = 0.50` is the upper arm. `α2 = 0` because the shoulder and elbow axes are parallel.
- **Row 3 (elbow):** `a3 = 0` and `α3 = +90°`. This twist turns the z-axis so it points **along the forearm**. It is needed because a prismatic joint always slides along its own z-axis.
- **Row 4 (prismatic forearm):** the variable is `d4`, the extension of the forearm. `θ4 = 0` because the joint does not rotate. `α4 = −90°` turns the z-axis back to horizontal, so the wrist pitches in the same plane as the shoulder and elbow.
- **Row 5 (wrist):** `a5 = 0.12` is the tool length, `α5 = 0`, and `θ5 = q5`.

At the **home pose** (q1 = 0°, q2 = 90°, q3 = 0°, d4 = 0.30 m, q5 = −180°) the upper arm points straight up, the forearm points forward horizontally and the tool points down. The tool tip is then at (0.30, 0, 0.78) m, which is checked by hand in `test_kinematics.py`.

---

## 4. Forward kinematics

The position and orientation of the tool are found by multiplying the five DH matrices:

`⁰T₅ = ⁰T₁ · ¹T₂ · ²T₃ · ³T₄ · ⁴T₅`

The last column of `⁰T₅` gives the tool-tip position (x, y, z). The program keeps every intermediate matrix (`⁰T₁`, `⁰T₂`, …) because the drawing needs the position of every joint, and the columns of each rotation part are used to draw the DH coordinate frames (red = x, green = y, blue = z).

---

## 5. Inverse kinematics

Inverse kinematics finds the joint values that place the tool tip at a target point **(x, y, z) with the tool pointing straight down**. The solution is geometric and follows the method from the lecture.

1. **Waist angle:** seen from above, the arm must face the target, so `q1 = atan2(y, x)`.
2. **Horizontal distance:** `r = √(x² + y²)`.
3. **Wrist centre:** the tool is 0.12 m long and points down, so the wrist must be 0.12 m above the target. Relative to the shoulder:
   `r_w = r` and `z_w = z + Lw − d1`.
4. **Two-link problem:** for a chosen forearm length `d4`, the shoulder and elbow form a 2-link arm with lengths `L2` and `d4`. With `D² = r_w² + z_w²`, the law of cosines gives
   `cos θe = (D² − L2² − d4²) / (2 · L2 · d4)`
   `θe = ± acos(cos θe)` (the two signs are elbow-down and elbow-up)
   `q2 = atan2(z_w, r_w) − atan2(d4 · sin θe, L2 + d4 · cos θe)`
   `q3 = θe + 90°` (the +90° comes from α3 = 90° in the DH table)
5. **Wrist angle:** the three pitch joints add up, so `q5 = −90° − q2 − q3` keeps the tool pointing straight down. If q5 is outside its limits, 360° is added or subtracted to bring it inside.

### 5.1 Redundancy resolution

The robot has **5 joints but only 4 task constraints** (x, y, z and the tool pointing down), so it is **redundant**: there are infinitely many valid solutions. The program resolves this the way described in the lecture, by choosing the solution **closest to the current pose**:

- It tries 161 forearm lengths between 0.20 and 0.60 m, and both elbow branches (up and down) for each.
- Any solution that breaks a joint limit is rejected.
- Each valid solution gets a **cost**, the weighted squared joint movement from the current pose. The prismatic joint has a weight of 3, so 1 m of sliding counts like 3 radians of rotation, and a small extra term keeps d4 near the middle of its range.
- The solution with the lowest cost is chosen. This keeps every motion short and smooth and avoids sudden jumps between elbow-up and elbow-down.

### 5.2 Results at the task positions

The table shows the inverse kinematics solution for each required position (tool tip at the top of the block), the error when the answer is checked with forward kinematics, and the manipulability index (Section 7.3).

| Position | Target (x, y, z) m | q1 (°) | q2 (°) | q3 (°) | d4 (m) | q5 (°) | FK error (mm) | Manipulability |
|---|---|---|---|---|---|---|---|---|
| Floor block 1 | (0.60, −0.25, 0.06) | −22.6 | 39.6 | −13.4 | 0.600 | −116.2 | < 0.000001 | 0.645 |
| Floor block 2 | (0.70, 0.00, 0.06) | 0.0 | 36.8 | −6.9 | 0.600 | −120.0 | < 0.000001 | 0.717 |
| Floor block 3 | (0.60, 0.25, 0.06) | 22.6 | 36.1 | −10.5 | 0.570 | −115.5 | < 0.000001 | 0.627 |
| Shelf 1 | (0.05, 0.65, 0.36) | 85.6 | 51.3 | −3.8 | 0.460 | −137.6 | < 0.000001 | 0.520 |
| Shelf 2 | (−0.55, 0.35, 0.66) | 147.5 | 68.9 | 10.7 | 0.480 | −169.6 | < 0.000001 | 0.538 |
| Shelf 3 | (−0.30, −0.60, 0.91) | −116.6 | 79.7 | 23.7 | 0.597 | −193.4 | < 0.000001 | 0.675 |

All positions are reached with every joint inside its limits, and the manipulability stays well above zero, so the robot is never close to a singularity during the task.

---

## 6. Task layout and motion planning

### 6.1 Scene

| Item | x (m) | y (m) | Height (m) |
|---|---|---|---|
| Block 1 (floor) | 0.60 | −0.25 | 0 (top of block at 0.06) |
| Block 2 (floor) | 0.70 | 0.00 | 0 (top of block at 0.06) |
| Block 3 (floor) | 0.60 | 0.25 | 0 (top of block at 0.06) |
| Shelf 1 (low, left) | 0.05 | 0.65 | 0.30 |
| Shelf 2 (middle, behind-left) | −0.55 | 0.35 | 0.60 |
| Shelf 3 (high, behind-right) | −0.30 | −0.60 | 0.85 |

Each block is a 6 cm cube. The pick and place targets are the **top** of the block, because that is where the gripper touches it.

### 6.2 Pick-and-place sequence

For each block (1, 2, 3), the planner creates these moves:

1. Joint-space move to a point 12 cm above the block (2.0 s).
2. Straight-line move down to the block (1.0 s), then grip (0.5 s).
3. Straight-line move up 12 cm (1.0 s).
4. Joint-space move to a point 12 cm above the shelf (2.5 s).
5. Straight-line move down onto the shelf (1.0 s), then release (0.5 s).
6. Straight-line move up 12 cm (1.0 s).

After the third block, the robot returns to its home pose. The whole task takes about 31.5 seconds. The approach point 12 cm above each target means the block is always lowered and lifted vertically, which avoids hitting the shelf edge.

### 6.3 Two kinds of motion

- **Joint-space moves** (for the long transfers): every joint moves from its start value to its end value at the same time.
- **Cartesian straight-line moves** (for approach and retreat): the tool tip moves along a straight line, and inverse kinematics is solved at every time step (every 0.04 s), using the previous answer as the starting point so the motion stays continuous.

Both kinds of motion use **quintic time scaling** (Section 7.1).

---

## 7. Independent study (not covered in class)

### 7.1 Quintic polynomial trajectories

Every move follows the curve `s(τ) = 10τ³ − 15τ⁴ + 6τ⁵`, where τ goes from 0 to 1 over the move. This curve has **zero velocity and zero acceleration at the start and end**, so the robot starts and stops smoothly with no jerk. A simple linear interpolation would start and stop suddenly. The **Joint Plots** button shows the result: the position curves are smooth and the velocity curves start and end at zero.

### 7.2 Straight-line Cartesian moves

The approach down to a block and the lift back up follow a vertical straight line, solved with inverse kinematics at every step. This is how real industrial robots approach a part, and it guarantees that the gripper does not swing sideways into the shelf or the block.

### 7.3 Jacobian and manipulability

The program computes a numerical **3 × 5 Jacobian** by moving each joint by a tiny amount (10⁻⁶) forward and backward and measuring how the tool tip moves (central differences). From it, the **Yoshikawa manipulability index** is computed:

`w = √det(J · Jᵀ)`

A large value means the arm can move easily in every direction. A value near zero means the arm is close to a **singularity**, for example fully stretched out, where it loses a direction of motion. The value is shown live on screen, with a warning if it drops below 0.02.

### 7.4 Workspace plot

The **Workspace** button picks 3000 random joint configurations within the joint limits, runs forward kinematics on each, and plots the tool positions as coloured dots. This shows the whole volume the robot can reach and confirms that the floor points and all three shelves are inside it.

### 7.5 Joint trajectory plots

The **Joint Plots** button opens a graph of the position and velocity of every joint over the last motion, which is useful for checking that the motion is smooth and within limits.

---

## 8. Code explanation

The project has five Python files, each with one job.

| File | Purpose |
|---|---|
| `robot.py` | The kinematic model: DH transform, DH table, forward kinematics, inverse kinematics, Jacobian |
| `scene.py` | Positions of the blocks and shelves |
| `trajectory.py` | Quintic trajectories, joint and Cartesian moves, and the task planner |
| `simulation.py` | The 3D window: drawing, buttons, sliders and animation |
| `test_kinematics.py` | Verification of forward and inverse kinematics |

How they work together: `scene.py` gives the target points, `robot.py` turns each point into joint values with inverse kinematics, `trajectory.py` turns those joint values into a list of animation frames, and `simulation.py` draws each frame using forward kinematics.

### 8.1 `robot.py`

- **`dh_transform(a, alpha, d, theta)`** returns the standard DH matrix from Section 3. It computes cos θ, sin θ, cos α and sin α once, then builds the 4 × 4 matrix: the top-left 3 × 3 part is the rotation, the right column is the translation, and the bottom row `0 0 0 1` makes it homogeneous.
- **`class Manipulator`** holds the robot's data: link lengths (`d1`, `L2`, `Lw`), joint names and types, joint limits and the home pose.
- **`dh_table(q)`** returns the five DH rows (a, α, d, θ) for a given joint vector `q = [q1, q2, q3, d4, q5]`. This table is the "Kinematic Parameters" input of the whole program: changing it changes the robot.
- **`fk_all(q)`** starts with the identity matrix and multiplies by each DH matrix in turn, keeping every intermediate frame. **`fk(q)`** returns only the tool-tip position.
- **`within_limits(q)`** checks that every joint is inside its limits.
- **`ik(target, seed)`** is the inverse kinematics from Section 5. It returns the best joint vector and `True`, or the seed and `False` if the target cannot be reached.
- **`jacobian(q)`** and **`manipulability(q)`** implement Section 7.3.

### 8.2 `scene.py`

Defines the block size (`BLOCK = 0.06`), the approach height (`APPROACH = 0.12`), the floor pick points (`OBJECTS`), the shelf positions and heights (`SHELVES`), the shelf size and the block colours. `SHELF_TARGETS` is the shelf height plus one block height, which is where the top of the block will be once it sits on the shelf.

### 8.3 `trajectory.py`

- **`quintic_s(n)`** returns the quintic curve from Section 7.1, sampled at `n` points.
- **`joint_move(q0, q1, duration)`** creates a smooth joint-space trajectory.
- **`cartesian_move(robot, q_start, p0, p1, duration)`** creates a straight-line tool path, solving inverse kinematics at every step.
- **`hold(q, duration)`** keeps the robot still, for the grip and release pauses.
- **`TaskPlanner.go_to()`** is used by the Floor and Shelf buttons: one inverse kinematics solve and a 2-second joint move.
- **`TaskPlanner.full_task()`** builds the complete sequence from Section 6.2. Each frame stores the joint values, the status text shown on screen, and whether a block is picked up (`attach`) or released (`detach`) on that frame.

### 8.4 `simulation.py`

- **Start-up:** the `--record` option renders the full task to a video file; without it, the interactive window opens.
- **`_build_figure()`** draws everything that does not move: the 3D axes, floor, shelves, pick markers, the DH table, the status box, the 10 buttons and the 5 sliders. Each robot link is a separate line: grey base column, dark blue upper arm, orange forearm sleeve, yellow sliding rod and green tool. The sleeve-and-rod drawing makes the prismatic joint visible as a telescope.
- **`update(q)`** runs every frame. It calls `fk_all(q)`, moves every link and joint marker, draws the DH frames from the columns of each rotation matrix, moves a carried block with the gripper, extends the path trace, and writes the joint values, end-effector position and manipulability into the status box.
- **Animation:** `play()` starts a timer. `_step()` works out which frame should be showing from the real time that has passed, so the animation keeps its planned speed even on a slow computer. It never skips a grip or release event.
- **Buttons:** Home, Floor, Shelf 1–3, Run Full Task, Frames (show or hide the DH frames), Workspace, Joint Plots and Reset (stops any motion, puts the blocks back on the floor and returns the robot home).
- **Sliders:** set each joint directly, which is forward kinematics by hand.

### 8.5 `test_kinematics.py`

1. Prints the DH table for the home pose.
2. **Hand check of forward kinematics:** at home, the tool tip must be at (0.30, 0, 0.78) m.
3. **Inverse kinematics then forward kinematics at all 12 task points** (3 blocks, 3 shelves, and the approach point above each): every error is below 0.001 mm and the tool axis is (0, 0, −1), pointing straight down.
4. **Random round trip:** 500 random joint poses are converted to positions with forward kinematics, then back with inverse kinematics. 478 of 500 are solved to below 0.001 mm; the rest are poses at the very edge of the workspace or almost on the base axis, which do not affect the task.

---

## 9. How to run

Requirements: Python 3 with NumPy and Matplotlib.

```bash
pip install -r requirements.txt
python test_kinematics.py                 # prints the DH table and verifies FK and IK
python simulation.py                      # opens the interactive 3D simulation
python simulation.py --record task.mp4    # optional: renders the full task to a video
```

### Front panel

| Control | What it does |
|---|---|
| Home | Moves the robot to the home pose |
| Floor | Inverse kinematics to the floor pick point of block 1 |
| Shelf 1 / Shelf 2 / Shelf 3 | Inverse kinematics to each shelf |
| Run Full Task | Animates the complete pick-and-place of all three blocks |
| Frames | Shows or hides the DH coordinate frames (red = x, green = y, blue = z) |
| Workspace | Shows or hides the reachable workspace |
| Joint Plots | Opens the joint position and velocity graph of the last motion |
| Reset | Puts the blocks back on the floor and returns the robot home |
| Sliders | Manual forward kinematics of each joint |

In the 3D view, drag with the left mouse button to rotate and with the right mouse button to zoom. The Home icon in the toolbar restores the original view.

---

## 10. Limitations and future work

- The robot is a kinematic stick-figure model: dynamics (masses, torques and motor limits) are not modelled.
- Collisions between the arm and the shelves are avoided by the choice of approach points and were checked for this task, but there is no general collision-checking algorithm.
- Only the tool's pitch is controlled; adding a wrist roll joint would allow full orientation control.
- Next steps would be adding dynamics, automatic collision checking, and exporting the design to a physics simulator or a real robot controller.

---

## 11. Use of AI

AI tools (Claude) were used to support this coursework, mainly in writing and debugging the Python code and drafting this README. I tested the program myself, checked each step, corrected issues found during testing, and I understand the kinematic model, the DH parameters, the forward and inverse kinematics, and the trajectory planning used.
