"""
robot.py - Kinematic model of the 5-joint R-R-R-P-R manipulator
PDE4431 Coursework 2 - Industrial Manipulator Kinematics Modelling

Contains:
  * dh_transform()        - standard Denavit-Hartenberg link transform
  * Manipulator.fk_all()  - forward kinematics (all frames)
  * Manipulator.ik()      - geometric inverse kinematics with redundancy resolution
  * Manipulator.jacobian()/manipulability() - numerical Jacobian (independent study)
"""
import numpy as np

deg = np.deg2rad


def dh_transform(a, alpha, d, theta):
    """Standard (classic) DH homogeneous transform:
    T = Rot_z(theta) * Trans_z(d) * Trans_x(a) * Rot_x(alpha)"""
    ct, st = np.cos(theta), np.sin(theta)
    ca, sa = np.cos(alpha), np.sin(alpha)
    return np.array([
        [ct, -st * ca,  st * sa, a * ct],
        [st,  ct * ca, -ct * sa, a * st],
        [0.0,      sa,       ca,      d],
        [0.0,     0.0,      0.0,    1.0],
    ])


class Manipulator:
    """5-joint R-R-R-P-R arm with a telescopic (prismatic) forearm.

    Joint 1 (R): waist / base rotation about the vertical axis
    Joint 2 (R): shoulder pitch
    Joint 3 (R): elbow pitch
    Joint 4 (P): telescopic forearm extension (prismatic)
    Joint 5 (R): wrist pitch - keeps the tool pointing straight down
    """

    # ---- Kinematic parameters (metres) ----
    d1 = 0.40   # base column height
    L2 = 0.50   # upper arm length
    Lw = 0.12   # wrist-to-tool-tip length

    joint_names = ["q1 waist", "q2 shoulder", "q3 elbow", "d4 forearm", "q5 wrist"]
    joint_types = ["R", "R", "R", "P", "R"]

    # Joint limits: revolute in radians, prismatic in metres
    limits = np.array([
        [deg(-180), deg(180)],
        [deg(-10),  deg(170)],
        [deg(-40),  deg(220)],
        [0.20,      0.60],
        [deg(-260), deg(80)],
    ])

    # Home pose: upper arm vertical, forearm horizontal, tool pointing down
    home = np.array([0.0, deg(90), 0.0, 0.30, deg(-180)])

    def dh_table(self, q):
        """Return the DH table rows (a, alpha, d, theta) for joint vector q."""
        q1, q2, q3, d4, q5 = q
        return [
            # a        alpha       d        theta
            (0.0,     deg(90),   self.d1,   q1),   # 1 R  waist
            (self.L2, 0.0,       0.0,       q2),   # 2 R  shoulder
            (0.0,     deg(90),   0.0,       q3),   # 3 R  elbow
            (0.0,     deg(-90),  d4,        0.0),  # 4 P  telescopic forearm
            (self.Lw, 0.0,       0.0,       q5),   # 5 R  wrist pitch
        ]

    # ------------------------------------------------------------------
    # Forward kinematics
    # ------------------------------------------------------------------
    def fk_all(self, q):
        """Return list [T0, T1, ..., T5] of base->frame_i transforms."""
        T = np.eye(4)
        frames = [T.copy()]
        for a, alpha, d, theta in self.dh_table(q):
            T = T @ dh_transform(a, alpha, d, theta)
            frames.append(T.copy())
        return frames

    def fk(self, q):
        """End-effector position (x, y, z)."""
        return self.fk_all(q)[-1][:3, 3]

    # ------------------------------------------------------------------
    # Inverse kinematics (geometric, with redundancy resolution)
    # ------------------------------------------------------------------
    def within_limits(self, q, tol=1e-9):
        return np.all(q >= self.limits[:, 0] - tol) and np.all(q <= self.limits[:, 1] + tol)

    def ik(self, target, seed=None, pitch=deg(-90), n_samples=161):
        """Solve joint values that put the tool tip at `target` with the tool
        at the given pitch angle (default: pointing straight down).

        The arm has 5 joints but only 4 task constraints (x, y, z, pitch), so it
        is REDUNDANT: there are infinitely many solutions.  The redundancy is
        resolved the way it was described in the lecture: pick the solution
        that minimises joint movement from the current pose (seed), searching
        over the prismatic extension d4 and both elbow branches.

        Returns (q, ok).  ok is False if the target is unreachable.
        """
        x, y, z = target
        seed = self.home if seed is None else np.asarray(seed, float)

        # 1) Waist angle from the top view
        q1 = np.arctan2(y, x)
        if np.hypot(x, y) < 1e-6:
            q1 = seed[0]

        # 2) Wrist centre = tool tip moved back along the tool direction
        r = np.hypot(x, y)
        rw = r - self.Lw * np.cos(pitch)
        zw = z - self.Lw * np.sin(pitch) - self.d1      # relative to shoulder
        D2 = rw ** 2 + zw ** 2

        # weights: radians vs metres (1 m of slide ~ 3 rad of rotation)
        w = np.array([1.0, 1.0, 1.0, 3.0, 0.3])
        d_mid = self.limits[3].mean()

        best, best_cost = None, np.inf
        for d4 in np.linspace(self.limits[3, 0], self.limits[3, 1], n_samples):
            # 2-link problem: upper arm L2 + forearm d4 (law of cosines)
            c = (D2 - self.L2 ** 2 - d4 ** 2) / (2 * self.L2 * d4)
            if abs(c) > 1.0:
                continue
            for sign in (+1, -1):                      # elbow up / elbow down
                te = sign * np.arccos(c)              # relative forearm angle
                q2 = np.arctan2(zw, rw) - np.arctan2(d4 * np.sin(te), self.L2 + d4 * np.cos(te))
                q3 = te + np.pi / 2                   # DH offset (alpha3 = 90 deg)
                q5 = pitch - q2 - q3
                # wrap q5 into its limit window if possible
                for k in (-1, 0, 1):
                    q5k = q5 + 2 * np.pi * k
                    if self.limits[4, 0] <= q5k <= self.limits[4, 1]:
                        q5 = q5k
                        break
                q = np.array([q1, q2, q3, d4, q5])
                if not self.within_limits(q):
                    continue
                dq = q - seed
                dq[0] = (dq[0] + np.pi) % (2 * np.pi) - np.pi
                cost = np.sum(w * dq ** 2) + 0.05 * (d4 - d_mid) ** 2
                if cost < best_cost:
                    best, best_cost = q, cost

        if best is None:
            return seed.copy(), False
        return best, True

    # ------------------------------------------------------------------
    # Jacobian & manipulability (independent study - not covered in class)
    # ------------------------------------------------------------------
    def jacobian(self, q, h=1e-6):
        """3x5 positional Jacobian by central finite differences."""
        J = np.zeros((3, 5))
        for i in range(5):
            dq = np.zeros(5)
            dq[i] = h
            J[:, i] = (self.fk(q + dq) - self.fk(q - dq)) / (2 * h)
        return J

    def manipulability(self, q):
        """Yoshikawa manipulability index w = sqrt(det(J J^T)).
        w -> 0 means the arm is close to a singularity."""
        J = self.jacobian(q)
        return float(np.sqrt(max(np.linalg.det(J @ J.T), 0.0)))
