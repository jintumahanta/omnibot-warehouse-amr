import numpy as np
import matplotlib.pyplot as plt
from kinematics import wheel_speeds, body_velocity, scale_wheels, L, W

MAX_W = 20.0     # motor limit (rad/s)
dt = 0.01
KP = 1.5         # position gain: bigger = more aggressive
KP_TH = 2.0      # heading gain
TOL = 0.02       # how close counts as "arrived" (m)

waypoints = [(1.0, 0.0), (1.0, 1.0), (0.0, 1.0), (0.0, 0.0)]

x, y, th = 0.0, 0.0, 0.6      # start slightly rotated on purpose
xs, ys = [x], [y]
poses = [(x, y, th)]
step = 0

for wx, wy in waypoints:
    for _ in range(5000):                      # safety limit
        ex, ey = wx - x, wy - y
        if np.hypot(ex, ey) < TOL:
            break
        # 1) desired velocity in the WORLD frame
        vxw, vyw = KP * ex, KP * ey
        # 2) rotate it into the ROBOT frame
        c, s = np.cos(th), np.sin(th)
        vxb =  c * vxw + s * vyw
        vyb = -s * vxw + c * vyw
        # 3) keep the robot facing 0 radians while it travels
        w = KP_TH * (0.0 - th)
        # 4) wheel speeds, scaled if over the limit
        ws = scale_wheels(wheel_speeds(vxb, vyb, w), MAX_W)
        # 5) move the robot (same as before)
        vxm, vym, wm = body_velocity(ws)
        x  += (vxm * c - vym * s) * dt
        y  += (vxm * s + vym * c) * dt
        th += wm * dt
        xs.append(x); ys.append(y)
        step += 1
        if step % 50 == 0:
            poses.append((x, y, th))

def draw_robot(ax, x, y, th, color):
    corners = np.array([[ L,  W], [ L, -W], [-L, -W], [-L,  W], [ L,  W]])
    c, s = np.cos(th), np.sin(th)
    pts = corners @ np.array([[c, -s], [s, c]]).T + [x, y]
    ax.plot(pts[:, 0], pts[:, 1], color=color)
    ax.arrow(x, y, 0.1 * c, 0.1 * s, head_width=0.03, color=color)

fig, ax = plt.subplots()
ax.plot(xs, ys, "k--", linewidth=0.8, label="path")
colors = plt.cm.viridis(np.linspace(0, 1, len(poses)))
for p, col in zip(poses, colors):
    draw_robot(ax, *p, col)
wp = np.array(waypoints)
ax.plot(wp[:, 0], wp[:, 1], "rx", markersize=10, label="waypoints")
ax.set_aspect("equal")
ax.grid(True)
ax.legend()
plt.show()
