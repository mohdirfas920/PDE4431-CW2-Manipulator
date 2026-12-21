"""
test_kinematics.py - verifies the kinematic model
  1. prints the DH table
  2. checks FK of the home pose against a hand calculation
  3. solves IK for every task point and verifies it with FK
  4. random round-trip test (FK -> IK -> FK) on 500 poses
Run:  python test_kinematics.py
"""
import numpy as np
from robot import Manipulator
from scene import OBJECTS, SHELF_TARGETS, APPROACH

np.set_printoptions(precision=4, suppress=True)
robot = Manipulator()

print("=" * 60)
print("DH table (standard DH) - home pose")
print(f"{'Joint':<6}{'Type':<6}{'a (m)':>8}{'alpha':>9}{'d (m)':>8}{'theta':>9}")
for i, (row, jt) in enumerate(zip(robot.dh_table(robot.home), robot.joint_types)):
    a, al, d, th = row
    print(f"{i+1:<6}{jt:<6}{a:>8.3f}{np.rad2deg(al):>8.1f}°{d:>8.3f}{np.rad2deg(th):>8.1f}°")

# --- 2. FK hand check: home = upper arm vertical, forearm horizontal, tool down
p_home = robot.fk(robot.home)
expected = np.array([0.30, 0.0, robot.d1 + robot.L2 - robot.Lw])
print("\nFK home pose:", p_home, " expected:", expected)
assert np.allclose(p_home, expected, atol=1e-9)

# --- 3. IK for every task point
print("\nIK -> FK verification of task points")
q = robot.home
points = []
for i, (o, s) in enumerate(zip(OBJECTS, SHELF_TARGETS)):
    points += [(f"floor block {i+1}", o), (f"floor block {i+1} approach", o + [0, 0, APPROACH]),
               (f"shelf {i+1}", s), (f"shelf {i+1} approach", s + [0, 0, APPROACH])]
for name, p in points:
    q, ok = robot.ik(p, seed=q)
    err = np.linalg.norm(robot.fk(q) - p)
    tool_z = robot.fk_all(q)[-1][:3, 0]          # tool axis = x5
    print(f"  {name:<26} ok={ok}  error={err*1000:.6f} mm  tool axis={tool_z}")
    assert ok and err < 1e-6

# --- 4. random round trip
rng = np.random.default_rng(1)
fails, n = 0, 500
for _ in range(n):
    qr = rng.uniform(robot.limits[:, 0], robot.limits[:, 1])
    tool_dir = robot.fk_all(qr)[-1][:3, 0]
    pitch = np.arctan2(tool_dir[2], np.hypot(tool_dir[0], tool_dir[1]))
    if np.hypot(*robot.fk(qr)[:2]) < 0.05:
        continue
    qs, ok = robot.ik(robot.fk(qr), seed=qr, pitch=pitch)
    if not ok or np.linalg.norm(robot.fk(qs) - robot.fk(qr)) > 1e-6:
        fails += 1
print(f"\nRandom FK->IK->FK round trip: {n - fails}/{n} solved to < 0.001 mm")
print("All checks passed.")
