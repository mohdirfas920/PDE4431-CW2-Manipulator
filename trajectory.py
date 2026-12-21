"""
trajectory.py - Motion planning for the pick-and-place task
  * quintic (5th-order) polynomial time scaling -> smooth start/stop
    (zero velocity AND zero acceleration at both ends)
  * joint-space moves for long transfers
  * straight-line Cartesian moves (IK at every step) for approach / retreat
  * TaskPlanner builds the whole 3-object pick-and-place sequence
"""
import numpy as np

DT = 0.04          # animation time step (s)  -> 25 frames per second


def quintic_s(n):
    """Quintic time scaling s(tau) = 10t^3 - 15t^4 + 6t^5, tau in [0,1]."""
    t = np.linspace(0.0, 1.0, n)
    return 10 * t ** 3 - 15 * t ** 4 + 6 * t ** 5


def joint_move(q0, q1, duration, dt=DT):
    """Smooth joint-space trajectory from q0 to q1."""
    n = max(2, int(round(duration / dt)) + 1)
    s = quintic_s(n)[:, None]
    q0, q1 = np.asarray(q0), np.asarray(q1)
    return q0 + s * (q1 - q0)


def cartesian_move(robot, q_start, p0, p1, duration, dt=DT):
    """Straight-line tool path from p0 to p1, solved with IK at every step."""
    n = max(2, int(round(duration / dt)) + 1)
    s = quintic_s(n)
    q = np.asarray(q_start, float)
    out = []
    for si in s:
        p = (1 - si) * np.asarray(p0) + si * np.asarray(p1)
        q, ok = robot.ik(p, seed=q)
        if not ok:
            raise ValueError(f"Cartesian path point {p} is unreachable")
        out.append(q.copy())
    return np.array(out)


def hold(q, duration, dt=DT):
    n = max(1, int(round(duration / dt)))
    return np.repeat(np.asarray(q)[None, :], n, axis=0)


class TaskPlanner:
    """Turns the task description into a list of animation frames.

    Each frame is a dict:
        q       - joint vector
        label   - text shown on screen
        attach  - object index picked up on this frame (or None)
        detach  - object index released on this frame (or None)
    """

    def __init__(self, robot, objects, shelves, approach=0.12):
        self.robot = robot
        self.objects = np.asarray(objects, float)    # pick points (top of each block)
        self.shelves = np.asarray(shelves, float)    # place points (top of block on shelf)
        self.approach = approach

    def _add(self, frames, qs, label):
        for q in qs:
            frames.append(dict(q=q.copy(), label=label, attach=None, detach=None))
        return qs[-1]

    def go_to(self, q_now, target, label, duration=2.0):
        """Single joint-space move to a target point (used by the buttons)."""
        q_goal, ok = self.robot.ik(target, seed=q_now)
        if not ok:
            raise ValueError(f"Target {target} unreachable")
        frames = []
        self._add(frames, joint_move(q_now, q_goal, duration), label)
        return frames

    def full_task(self, q_now):
        r = self.robot
        up = np.array([0, 0, self.approach])
        frames = []
        q = np.asarray(q_now, float)
        for i, (pick, place) in enumerate(zip(self.objects, self.shelves)):
            n = i + 1
            # --- PICK ---
            q_goal, _ = r.ik(pick + up, seed=q)
            q = self._add(frames, joint_move(q, q_goal, 2.0), f"Block {n}: move above floor pick point")
            q = self._add(frames, cartesian_move(r, q, pick + up, pick, 1.0), f"Block {n}: straight-line approach down")
            frames[-1]["attach"] = i
            q = self._add(frames, hold(q, 0.5), f"Block {n}: grip")
            q = self._add(frames, cartesian_move(r, q, pick, pick + up, 1.0), f"Block {n}: lift off the floor")
            # --- PLACE ---
            q_goal, _ = r.ik(place + up, seed=q)
            q = self._add(frames, joint_move(q, q_goal, 2.5), f"Block {n}: transfer to shelf {n}")
            q = self._add(frames, cartesian_move(r, q, place + up, place, 1.0), f"Block {n}: lower onto shelf {n}")
            frames[-1]["detach"] = i
            q = self._add(frames, hold(q, 0.5), f"Block {n}: release")
            q = self._add(frames, cartesian_move(r, q, place, place + up, 1.0), f"Block {n}: retreat")
        self._add(frames, joint_move(q, r.home, 2.5), "Task complete - returning home")
        return frames
