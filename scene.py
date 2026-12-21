"""
scene.py - task layout (all units in metres, robot base at the origin)
"""
import numpy as np

BLOCK = 0.06            # block (cube) size
APPROACH = 0.12         # height of the approach / retreat point above a target

# Three blocks on the floor -> pick point is the TOP of each block
OBJECTS = np.array([
    [0.60, -0.25, BLOCK],
    [0.70,  0.00, BLOCK],
    [0.60,  0.25, BLOCK],
])

# Three shelves at different heights and locations: (x, y, height)
SHELVES = np.array([
    [0.05,  0.65, 0.30],     # shelf 1 - low,    left
    [-0.55, 0.35, 0.60],     # shelf 2 - middle, behind-left
    [-0.30, -0.60, 0.85],    # shelf 3 - high,   behind-right
])
SHELF_SIZE = 0.24

# Place point = top of the block when it is resting on the shelf
SHELF_TARGETS = SHELVES + np.array([0, 0, BLOCK])

BLOCK_COLOURS = ["#e63946", "#2a9d8f", "#f4a261"]
