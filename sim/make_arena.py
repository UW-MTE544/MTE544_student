# Arena generator (instructor tool).
#
# The arena is defined ONCE here as a list of axis-aligned boxes (walls and
# obstacles). This script writes, from that single definition:
#
#   * ../arena.pgm + ../arena.yaml   -> occupancy map used by the particle
#                                       filter and the A* planner
#   * worlds/arena.world             -> Gazebo Classic 11 world (walls + EP robot)
#
# so the map the students localize against is exactly the world the robot
# drives in.  Re-run it after changing the arena or the robot:
#
#     python3 make_arena.py

import os
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)

# ---------------------------------------------------------------------------
# Arena definition (map frame == Gazebo world frame, metres)
# box = (name, x_center, y_center, size_x, size_y)
# ---------------------------------------------------------------------------
X_MIN, X_MAX = -5.0, 5.0
Y_MIN, Y_MAX = -4.0, 4.0
WALL_T = 0.10          # wall thickness
WALL_H = 0.50          # wall height

def rect(name, x0, x1, y0, y1):
    """Box from its edges. Keep every edge on the 0.05 m map grid so that the
    occupancy map represents the world exactly."""
    return (name, round((x0 + x1) / 2, 4), round((y0 + y1) / 2, 4),
            round(x1 - x0, 4), round(y1 - y0, 4))


# The robot is 0.50 m long and 0.25 m wide. The tight spots are 0.45 m wide
# (9 map cells, 0.10 m to spare on each side when the robot is centred):
# the robot only fits with its long side along the passage (sideways it
# needs 0.50 m, and already at 22.5 deg it needs 0.42 m + margins), so it
# has to TURN before entering them. Rotating in place needs a free circle of
# about 0.56 m diameter: inside the tight spots it cannot turn.
#
#   left room            | middle room                | right room
#   spawn (-3.5,-3.0)    |                            |
#   facing +y            |                            |
#   divider_1 (x=-1.5):  slot S1 (0.45 m) near the bottom, wide door at the top
#   divider_2 (x=2.0):   narrow L-corridor (0.45 m) with a turning pocket,
#                        wide door at the bottom
#
# Short routes use the tight spots (turns required); long routes use the wide
# doors (no turns needed). The layout is deliberately NOT symmetric so that
# global localisation can tell where it is.
BOXES = [
    # outer walls
    ("wall_south", 0.0, Y_MIN, X_MAX - X_MIN + WALL_T, WALL_T),
    ("wall_north", 0.0, Y_MAX, X_MAX - X_MIN + WALL_T, WALL_T),
    ("wall_west",  X_MIN, 0.0, WALL_T, Y_MAX - Y_MIN + WALL_T),
    ("wall_east",  X_MAX, 0.0, WALL_T, Y_MAX - Y_MIN + WALL_T),

    # divider 1 (x = -1.5): slot S1 at y in [-2.75, -2.30], wide door y in [2.70, 3.95]
    rect("divider_1a", -1.55, -1.45, -3.95, -2.75),
    rect("divider_1b", -1.55, -1.45, -2.30, 2.70),

    # divider 2 (x = 2.0): wide door y in [-3.95, -2.80], corridor at y in [0.30, 0.75]
    rect("divider_2a", 1.95, 2.05, -2.80, 0.20),
    rect("divider_2b", 1.95, 2.05, 0.85, 3.95),

    # narrow corridor, horizontal leg: y in [0.30, 0.75], from x = 0.80 to the pocket
    rect("corr_h_low",  0.80, 2.70, 0.20, 0.30),
    rect("corr_h_high", 0.80, 2.70, 0.75, 0.85),
    # turning pocket: free square x in [2.70, 3.45], y in [0.15, 0.90]
    rect("pocket_bottom",  2.60, 3.55, 0.05, 0.15),
    rect("pocket_right",   3.45, 3.55, 0.15, 1.00),
    rect("pocket_left_lo", 2.60, 2.70, 0.15, 0.30),
    rect("pocket_left_hi", 2.60, 2.70, 0.75, 1.00),
    rect("pocket_top_l",   2.70, 2.85, 0.90, 1.00),
    rect("pocket_top_r",   3.30, 3.45, 0.90, 1.00),
    # vertical leg: x in [2.85, 3.30], from the pocket up to y = 2.0
    rect("corr_v_left",  2.75, 2.85, 1.00, 2.00),
    rect("corr_v_right", 3.30, 3.40, 1.00, 2.00),

    # obstacles
    ("box_1", -3.4,  2.0, 0.8, 0.5),
    ("box_2",  0.0,  2.6, 0.5, 0.5),
    ("box_3",  0.0, -2.2, 0.6, 0.6),
    ("box_4",  2.6,  2.9, 0.5, 0.5),
    # U-shaped pocket opening towards -x. A goal behind it, e.g. (4.5, -1.8),
    # makes the greedy "drive straight" planner get stuck inside; A* goes around.
    ("u_back",   4.0, -1.8, WALL_T, 1.7),
    ("u_top",    3.5, -1.0, 1.0 + WALL_T, WALL_T),
    ("u_bottom", 3.5, -2.6, 1.0 + WALL_T, WALL_T),
]

# Robot spawn pose (x, y, yaw) -- also the default initial pose of the PF.
# Facing +y: to use slot S1 the robot first has to turn to face +x.
SPAWN = (-3.5, -3.0, 1.5708)

# ---------------------------------------------------------------------------
# Occupancy map
# ---------------------------------------------------------------------------
RES = 0.05
MARGIN = 0.5
ORIGIN = (X_MIN - MARGIN, Y_MIN - MARGIN)  # lower-left corner of the image


def make_map():
    width = int(round((X_MAX - X_MIN + 2 * MARGIN) / RES))
    height = int(round((Y_MAX - Y_MIN + 2 * MARGIN) / RES))
    img = np.full((height, width), 254, dtype=np.uint8)   # free

    # cell centres in world coordinates; row 0 is the TOP of the image
    xs = ORIGIN[0] + (np.arange(width) + 0.5) * RES
    ys = ORIGIN[1] + (height - 1 - np.arange(height) + 0.5) * RES
    X, Y = np.meshgrid(xs, ys)

    for _, cx, cy, sx, sy in BOXES:
        inside = (np.abs(X - cx) <= sx / 2 + 1e-9) & (np.abs(Y - cy) <= sy / 2 + 1e-9)
        img[inside] = 0                                    # occupied

    # outside of the outer walls is unknown/occupied for the planner
    outside = (X < X_MIN - WALL_T / 2) | (X > X_MAX + WALL_T / 2) | \
              (Y < Y_MIN - WALL_T / 2) | (Y > Y_MAX + WALL_T / 2)
    img[outside] = 205

    with open(os.path.join(ROOT, "arena.pgm"), "wb") as f:
        f.write(f"P5\n# MTE544 EP arena\n{width} {height}\n255\n".encode())
        f.write(img.tobytes())

    with open(os.path.join(ROOT, "arena.yaml"), "w") as f:
        f.write("image: arena.pgm\n")
        f.write("mode: trinary\n")
        f.write(f"resolution: {RES}\n")
        f.write(f"origin: [{ORIGIN[0]:.3f}, {ORIGIN[1]:.3f}, 0.0]\n")
        f.write("negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n")

    print(f"map: {width}x{height} cells @ {RES} m, origin {ORIGIN}")


# ---------------------------------------------------------------------------
# Gazebo world
# ---------------------------------------------------------------------------
def box_sdf(name, cx, cy, sx, sy):
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{cx} {cy} {WALL_H / 2} 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><box><size>{sx} {sy} {WALL_H}</size></box></geometry>
        </collision>
        <visual name="visual">
          <geometry><box><size>{sx} {sy} {WALL_H}</size></box></geometry>
          <material>
            <ambient>0.55 0.45 0.35 1</ambient>
            <diffuse>0.55 0.45 0.35 1</diffuse>
          </material>
        </visual>
      </link>
    </model>"""


def make_world():
    with open(os.path.join(HERE, "ep_mecanum.sdf.template")) as f:
        robot = f.read()
    robot = robot.replace("@SPAWN_POSE@", f"{SPAWN[0]} {SPAWN[1]} 0.0 0 0 {SPAWN[2]}")

    walls = "".join(box_sdf(*b) for b in BOXES)

    # Gazebo Classic 11 world. Physics step 4 ms is plenty for a kinematic
    # robot and keeps the simulation real-time on a VM.
    world = f"""<?xml version="1.0" ?>
<!-- GENERATED by sim/make_arena.py. Edit that script, not this file. -->
<sdf version="1.6">
  <world name="arena">
    <physics type="ode">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>250</real_time_update_rate>
    </physics>
    <gravity>0 0 -9.81</gravity>
    <scene>
      <ambient>0.6 0.6 0.6 1</ambient>
      <background>0.75 0.8 0.85 1</background>
      <shadows>false</shadows>
    </scene>
    <gui>
      <camera name="user_camera">
        <pose>0 -9 11 0 0.9 1.5708</pose>
      </camera>
    </gui>

    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
        </collision>
        <visual name="visual">
          <cast_shadows>false</cast_shadows>
          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
          <material>
            <ambient>0.85 0.85 0.85 1</ambient>
            <diffuse>0.85 0.85 0.85 1</diffuse>
          </material>
        </visual>
      </link>
    </model>
{walls}
{robot}
  </world>
</sdf>
"""
    os.makedirs(os.path.join(HERE, "worlds"), exist_ok=True)
    with open(os.path.join(HERE, "worlds", "arena.world"), "w") as f:
        f.write(world)
    print("world: sim/worlds/arena.world")


if __name__ == "__main__":
    make_map()
    make_world()
