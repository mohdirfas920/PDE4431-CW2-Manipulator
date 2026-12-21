"""
simulation.py - PDE4431 CW2: 3D simulation of a 5-joint R-R-R-P-R manipulator
picking three blocks from the floor and placing them on three shelves.

Run:            python simulation.py
Record video:   python simulation.py --record task.mp4     (needs ffmpeg, else saves a .gif)

Front panel:
  Home / Floor / Shelf 1 / Shelf 2 / Shelf 3  - move to each required position (IK)
  Run Full Task   - animated pick-and-place of all three blocks
  Frames          - show / hide the DH coordinate frames
  Workspace       - show / hide the reachable workspace (Monte-Carlo FK)
  Joint Plots     - plot joint position & velocity of the last motion
  Reset           - put the blocks back on the floor
  Sliders         - manual forward-kinematics control of every joint
"""
import argparse
import sys
import time

import numpy as np

parser = argparse.ArgumentParser()
parser.add_argument("--record", metavar="FILE", help="render the full task to a video file and exit")
args = parser.parse_args()

import matplotlib
if args.record:
    matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.widgets import Button, Slider
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

from robot import Manipulator
from scene import (APPROACH, BLOCK, BLOCK_COLOURS, OBJECTS, SHELF_SIZE,
                   SHELF_TARGETS, SHELVES)
from trajectory import DT, TaskPlanner

FRAME_LEN = 0.08  # length of the drawn coordinate-frame axes


class RobotSim:
    def __init__(self, interactive=True):
        self.robot = Manipulator()
        self.planner = TaskPlanner(self.robot, OBJECTS, SHELF_TARGETS, APPROACH)
        self.q = self.robot.home.copy()
        self.block_pos = OBJECTS - [0, 0, BLOCK / 2]   # block centres
        self.carry = None
        self.frames, self.frame_i = [], 0
        self.last_motion = []
        self.trace = []
        self.show_frames = True
        self.ws_artist = None
        self._lock = False
        self.label = "Ready"
        self.interactive = interactive

        self._build_figure()
        self.update(self.q)

    # ------------------------------------------------------------------
    # Figure
    # ------------------------------------------------------------------
    def _build_figure(self):
        self.fig = plt.figure(figsize=(15, 8.4))
        self.fig.canvas.manager.set_window_title("PDE4431 CW2 - R-R-R-P-R Manipulator") if self.interactive else None
        self.ax = self.fig.add_axes([0.0, 0.0, 0.62, 0.93], projection="3d")
        ax = self.ax
        ax.set_xlim(-0.9, 0.9); ax.set_ylim(-0.9, 0.9); ax.set_zlim(0, 1.35)
        ax.set_box_aspect((1.8, 1.8, 1.35))
        ax.set_xlabel("X (m)"); ax.set_ylabel("Y (m)"); ax.set_zlabel("Z (m)")
        ax.view_init(elev=24, azim=-50)
        self.fig.text(0.31, 0.965, "PDE4431 CW2 - R-R-R-P-R manipulator: floor-to-shelf pick and place",
                      fontsize=13, fontweight="bold", ha="center")

        # floor
        floor = [[(-0.9, -0.9, 0), (0.9, -0.9, 0), (0.9, 0.9, 0), (-0.9, 0.9, 0)]]
        ax.add_collection3d(Poly3DCollection(floor, facecolor="#d9d9d9", alpha=0.25))

        # shelves: plate + post
        h = SHELF_SIZE / 2
        for i, (sx, sy, sz) in enumerate(SHELVES):
            plate = [[(sx - h, sy - h, sz), (sx + h, sy - h, sz), (sx + h, sy + h, sz), (sx - h, sy + h, sz)]]
            ax.add_collection3d(Poly3DCollection(plate, facecolor="#8d6e63", edgecolor="#4e342e", alpha=0.75))
            # post on the far side (away from robot)
            d = np.array([sx, sy]) / np.hypot(sx, sy) * h
            ax.plot([sx + d[0]] * 2, [sy + d[1]] * 2, [0, sz], color="#4e342e", lw=4)
            ax.text(sx, sy, sz + 0.04, f"Shelf {i+1}\nz={sz:.2f} m", fontsize=8, ha="center")

        # floor pick markers
        for i, p in enumerate(OBJECTS):
            ax.plot([p[0]], [p[1]], [0.001], "x", color="k", ms=8)

        # blocks
        self.block_art = [ax.plot([], [], [], "s", ms=13, color=c, mec="k")[0] for c in BLOCK_COLOURS]

        # robot links
        self.l_base, = ax.plot([], [], [], color="#555555", lw=10, solid_capstyle="round")
        self.l_upper, = ax.plot([], [], [], color="#1d3557", lw=7, solid_capstyle="round")
        self.l_sleeve, = ax.plot([], [], [], color="#e76f51", lw=7, solid_capstyle="round")
        self.l_rod, = ax.plot([], [], [], color="#f4d35e", lw=4, solid_capstyle="round")
        self.l_tool, = ax.plot([], [], [], color="#2a9d8f", lw=4)
        self.l_grip, = ax.plot([], [], [], color="#2a9d8f", lw=2)
        self.joints, = ax.plot([], [], [], "o", color="k", ms=8, mfc="white", mew=2)
        self.l_trace, = ax.plot([], [], [], "-", color="#6a4c93", lw=0.8, alpha=0.5)
        self.frame_art = [[ax.plot([], [], [], color=c, lw=1.6)[0] for c in ("r", "g", "b")] for _ in range(6)]

        # ---- info panel ----
        dh = ("DH TABLE (standard DH)\n"
              "Joint Type  a(m)   alpha     d(m)       theta\n"
              f"  1    R    0      +90°   {self.robot.d1:.2f}         q1\n"
              f"  2    R    {self.robot.L2:.2f}    0°    0            q2\n"
              "  3    R    0      +90°   0            q3\n"
              "  4    P    0      -90°   d4 (0.2-0.6) 0\n"
              f"  5    R    {self.robot.Lw:.2f}    0°    0            q5")
        self.fig.text(0.635, 0.955, dh, family="monospace", fontsize=9, va="top",
                      bbox=dict(boxstyle="round", fc="#f1faee", ec="#457b9d"))
        self.status = self.fig.text(0.635, 0.735, "", family="monospace", fontsize=9, va="top",
                                    bbox=dict(boxstyle="round", fc="#fff8e1", ec="#e9c46a"))

        # ---- buttons ----
        names = [("Home", self.on_home), ("Floor", self.on_floor), ("Shelf 1", lambda e: self.on_shelf(0)),
                 ("Shelf 2", lambda e: self.on_shelf(1)), ("Shelf 3", lambda e: self.on_shelf(2)),
                 ("Run Full Task", self.on_task), ("Frames", self.on_frames), ("Workspace", self.on_workspace),
                 ("Joint Plots", self.on_plots), ("Reset", self.on_reset)]
        self.buttons = []
        for k, (n, cb) in enumerate(names):
            r, c = divmod(k, 5)
            bax = self.fig.add_axes([0.635 + c * 0.072, 0.40 - r * 0.06, 0.068, 0.045])
            b = Button(bax, n, color="#a8dadc" if n != "Run Full Task" else "#e9c46a", hovercolor="#ffd166")
            b.label.set_fontsize(9)
            b.on_clicked(cb)
            self.buttons.append(b)

        # ---- sliders (manual forward kinematics) ----
        self.fig.text(0.635, 0.265, "Manual forward kinematics (drag a slider):", fontsize=9, fontweight="bold")
        self.sliders = []
        for i in range(5):
            sax = self.fig.add_axes([0.70, 0.225 - i * 0.042, 0.22, 0.025])
            lo, hi = self.robot.limits[i]
            v = self.q[i]
            if self.robot.joint_types[i] == "R":
                lo, hi, v = np.rad2deg(lo), np.rad2deg(hi), np.rad2deg(v)
            s = Slider(sax, self.robot.joint_names[i], lo, hi, valinit=v)
            s.label.set_fontsize(8); s.valtext.set_fontsize(8)
            s.on_changed(self.on_slider)
            self.sliders.append(s)

        if self.interactive:
            self.timer = self.fig.canvas.new_timer(interval=20)
            self.timer.add_callback(self._step)

    # ------------------------------------------------------------------
    # Drawing
    # ------------------------------------------------------------------
    def update(self, q):
        r = self.robot
        self.q = np.asarray(q, float)
        T = r.fk_all(self.q)
        P = [t[:3, 3] for t in T]
        p0, p1, p2, p4, p5 = P[0], P[1], P[2], P[4], P[5]
        fdir = T[3][:3, 2]                         # forearm (prismatic) axis = z3
        sleeve_end = p2 + fdir * r.limits[3, 0]   # fixed outer sleeve of the telescope

        def seg(line, a, b):
            line.set_data_3d([a[0], b[0]], [a[1], b[1]], [a[2], b[2]])

        seg(self.l_base, p0, p1)
        seg(self.l_upper, p1, p2)
        seg(self.l_sleeve, p2, sleeve_end)
        seg(self.l_rod, sleeve_end, p4)
        seg(self.l_tool, p4, p5)
        # simple two-finger gripper drawing
        side = T[5][:3, 1] * 0.03
        tip = T[5][:3, 0] * 0.03
        g = np.array([p5 + side + tip, p5 + side, p5 - side, p5 - side + tip])
        self.l_grip.set_data_3d(g[:, 0], g[:, 1], g[:, 2])
        J = np.array([p1, p2, p4, p5])
        self.joints.set_data_3d(J[:, 0], J[:, 1], J[:, 2])

        for i, t in enumerate(T):
            for k in range(3):
                o, e = t[:3, 3], t[:3, 3] + t[:3, k] * FRAME_LEN
                self.frame_art[i][k].set_data_3d([o[0], e[0]], [o[1], e[1]], [o[2], e[2]])
                self.frame_art[i][k].set_visible(self.show_frames)

        # carried block follows the gripper
        if self.carry is not None:
            self.block_pos[self.carry] = p5 - [0, 0, BLOCK / 2]
        for art, bp in zip(self.block_art, self.block_pos):
            art.set_data_3d([bp[0]], [bp[1]], [bp[2]])

        self.trace.append(p5.copy())
        self.trace = self.trace[-400:]
        tr = np.array(self.trace)
        self.l_trace.set_data_3d(tr[:, 0], tr[:, 1], tr[:, 2])

        qd = self.q
        w = r.manipulability(qd)
        self.status.set_text(
            f"STATUS: {self.label}\n\n"
            f"q1 waist    = {np.rad2deg(qd[0]):8.2f} °\n"
            f"q2 shoulder = {np.rad2deg(qd[1]):8.2f} °\n"
            f"q3 elbow    = {np.rad2deg(qd[2]):8.2f} °\n"
            f"d4 forearm  = {qd[3]:8.3f} m  (prismatic)\n"
            f"q5 wrist    = {np.rad2deg(qd[4]):8.2f} °\n\n"
            f"End effector (FK):  x={p5[0]:6.3f}  y={p5[1]:6.3f}  z={p5[2]:6.3f} m\n"
            f"Manipulability w = {w:.4f}" + ("   (near singularity!)" if w < 0.02 else ""))
        self.fig.canvas.draw_idle()

    # ------------------------------------------------------------------
    # Animation
    # ------------------------------------------------------------------
    def play(self, frames):
        if not self.interactive:
            return
        self.timer.stop()
        self.frames, self.frame_i = frames, 0
        Q = np.array([f["q"] for f in frames])
        if np.ptp(Q, axis=0).max() > 1e-6:      # keep the last REAL motion for Joint Plots
            self.last_motion = frames
        self.t0 = time.perf_counter()
        self.timer.start()

    def apply_frame(self, f):
        self.label = f["label"]
        if f["attach"] is not None:
            self.carry = f["attach"]
        self.update(f["q"])
        if f["detach"] is not None:
            self.carry = None

    def _step(self):
        # Real-time playback: if the laptop draws slowly, skip frames so the
        # motion still takes its planned time (attach/detach events are never skipped).
        if self.frame_i >= len(self.frames):
            self.timer.stop()
            self._sync_sliders()
            return
        target = int((time.perf_counter() - self.t0) / DT)
        target = min(max(target, self.frame_i), len(self.frames) - 1)
        for f in self.frames[self.frame_i:target]:
            if f["attach"] is not None:
                self.carry = f["attach"]
            if f["detach"] is not None:
                self.update_blocks_only(f["q"])
                self.carry = None
        self.apply_frame(self.frames[target])
        self.frame_i = target + 1

    def update_blocks_only(self, q):
        if self.carry is not None:
            self.block_pos[self.carry] = self.robot.fk(q) - [0, 0, BLOCK / 2]

    def _sync_sliders(self):
        self._lock = True
        for i, s in enumerate(self.sliders):
            v = self.q[i]
            s.set_val(np.rad2deg(v) if self.robot.joint_types[i] == "R" else v)
        self._lock = False

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------
    def _goto(self, target, label):
        try:
            self.play(self.planner.go_to(self.q, target, label))
        except ValueError as e:
            self.label = str(e); self.update(self.q)

    def on_home(self, e):
        from trajectory import joint_move
        fr = [dict(q=q, label="Moving to home pose", attach=None, detach=None)
              for q in joint_move(self.q, self.robot.home, 2.0)]
        self.play(fr)

    def on_floor(self, e):
        self._goto(OBJECTS[0], "IK: reaching floor position (block 1)")

    def on_shelf(self, i):
        self._goto(SHELF_TARGETS[i], f"IK: reaching shelf {i+1} (z = {SHELVES[i, 2]:.2f} m)")

    def on_task(self, e):
        self.on_reset(None, keep_pose=True)
        self.play(self.planner.full_task(self.q))

    def on_frames(self, e):
        self.show_frames = not self.show_frames
        self.update(self.q)

    def on_workspace(self, e):
        if self.ws_artist is not None:
            self.ws_artist.remove(); self.ws_artist = None
        else:
            rng = np.random.default_rng(0)
            Q = rng.uniform(self.robot.limits[:, 0], self.robot.limits[:, 1], size=(3000, 5))
            P = np.array([self.robot.fk(q) for q in Q])
            P = P[P[:, 2] >= 0]
            self.ws_artist = self.ax.scatter(P[:, 0], P[:, 1], P[:, 2], s=1, c=P[:, 2], cmap="viridis", alpha=0.25)
        self.fig.canvas.draw_idle()

    def on_plots(self, e):
        if not self.last_motion:
            return
        Q = np.array([f["q"] for f in self.last_motion])
        t = np.arange(len(Q)) * DT
        V = np.gradient(Q, DT, axis=0)
        fig, axs = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
        for i in range(5):
            scale = 1.0 if self.robot.joint_types[i] == "P" else np.rad2deg(1)
            unit = "m" if self.robot.joint_types[i] == "P" else "deg"
            axs[0].plot(t, Q[:, i] * scale, label=f"{self.robot.joint_names[i]} ({unit})")
            axs[1].plot(t, V[:, i] * scale, label=f"{self.robot.joint_names[i]} ({unit}/s)")
        axs[0].set_ylabel("Joint position"); axs[1].set_ylabel("Joint velocity")
        axs[1].set_xlabel("time (s)")
        axs[0].set_title("Joint trajectories of last motion (quintic time scaling: smooth start/stop)")
        for a in axs:
            a.grid(alpha=0.3); a.legend(fontsize=8, loc="upper right")
        fig.tight_layout()
        fig.show()

    def on_slider(self, val):
        if self._lock:
            return
        q = np.array([np.deg2rad(s.val) if self.robot.joint_types[i] == "R" else s.val
                      for i, s in enumerate(self.sliders)])
        self.label = "Manual FK (sliders)"
        self.update(q)

    def on_reset(self, e, keep_pose=False):
        """Put the blocks back on the floor and clear the path trace.
        From the button: also stop any running motion and return the robot home."""
        if not keep_pose and self.interactive:
            self.timer.stop()
        self.block_pos = OBJECTS - [0, 0, BLOCK / 2]
        self.carry = None
        self.trace = []
        if not keep_pose:
            self.label = "Reset"
            self.update(self.q)
            if not np.allclose(self.q, self.robot.home):
                from trajectory import joint_move
                fr = [dict(q=q, label="Reset - returning home", attach=None, detach=None)
                      for q in joint_move(self.q, self.robot.home, 2.0)]
                self.play(fr)


def record(path):
    from matplotlib import animation
    sim = RobotSim(interactive=False)
    frames = sim.planner.full_task(sim.q)
    frames = [frames[0]] * 25 + frames + [frames[-1]] * 25

    def anim(i):
        sim.apply_frame(frames[i])
        return []

    ani = animation.FuncAnimation(sim.fig, anim, frames=len(frames), interval=DT * 1000)
    fps = int(round(1 / DT))
    if path.lower().endswith(".gif") or not animation.writers.is_available("ffmpeg"):
        path = path.rsplit(".", 1)[0] + ".gif"
        ani.save(path, writer=animation.PillowWriter(fps=fps))
    else:
        ani.save(path, writer=animation.FFMpegWriter(fps=fps, bitrate=4000))
    print("Saved", path)


if __name__ == "__main__":
    if args.record:
        record(args.record)
        sys.exit(0)
    sim = RobotSim()
    plt.show()
