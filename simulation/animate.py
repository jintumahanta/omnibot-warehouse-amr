import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from kinematics import wheel_speeds, body_velocity, L, W

# ---- settings ----
K, TAU, V_MAX = 1.667, 0.15, 12.0     # motor
KP_M, KI_M = 2.0, 8.0                 # wheel PID
DRAG = 2.0                            # load on each wheel
MAX_W = 12.0                          # wheel speed limit used by the planner
KP, KP_TH, TOL = 1.5, 2.0, 0.02       # position / heading gains
dt = 0.005
waypoints = [(1.0, 0.0), (1.0, 1.0), (0.0, 1.0), (0.0, 0.0)]

def scale_wheels(ws, max_w):
    m = np.max(np.abs(ws))
    return ws * (max_w / m) if m > max_w else ws

# ---- run the whole simulation first, store the poses ----
w = np.zeros(4); integ = np.zeros(4)
x, y, th = 0.0, 0.0, 0.6
poses = [(x, y, th)]
for wx, wy in waypoints:
    for _ in range(4000):
        ex, ey = wx - x, wy - y
        if np.hypot(ex, ey) < TOL:
            break
        c, s = np.cos(th), np.sin(th)
        vxb =  c * KP * ex + s * KP * ey
        vyb = -s * KP * ex + c * KP * ey
        ref = scale_wheels(wheel_speeds(vxb, vyb, KP_TH * (0.0 - th)), MAX_W)
        err = ref - w
        integ = np.clip(integ + err * dt, -V_MAX / KI_M, V_MAX / KI_M)
        u = np.clip(KP_M * err + KI_M * integ, -V_MAX, V_MAX)
        w = w + (K * u - w - DRAG * np.tanh(w / 0.5)) / TAU * dt
        vxm, vym, wm = body_velocity(w)
        x  += (vxm * c - vym * s) * dt
        y  += (vxm * s + vym * c) * dt
        th += wm * dt
        poses.append((x, y, th))
frames = poses[::20]                   # one frame every 0.1 s

# ---- animate ----
fig, ax = plt.subplots()
wp = np.array(waypoints)
ax.plot(wp[:, 0], wp[:, 1], "rx", markersize=10)
ax.set_xlim(-0.4, 1.4); ax.set_ylim(-0.4, 1.4)
ax.set_aspect("equal"); ax.grid(True)
trail, = ax.plot([], [], "b--", linewidth=0.8)
body,  = ax.plot([], [], "g-", linewidth=2)
nose,  = ax.plot([], [], "g-", linewidth=3)
corners = np.array([[ L,  W], [ L, -W], [-L, -W], [-L,  W], [ L,  W]])

def update(i):
    px, py, pth = frames[i]
    c, s = np.cos(pth), np.sin(pth)
    pts = corners @ np.array([[c, -s], [s, c]]).T + [px, py]
    body.set_data(pts[:, 0], pts[:, 1])
    nose.set_data([px, px + 0.2 * c], [py, py + 0.2 * s])
    trail.set_data([f[0] for f in frames[:i + 1]], [f[1] for f in frames[:i + 1]])
    return body, nose, trail

anim = FuncAnimation(fig, update, frames=len(frames), interval=50, blit=True)
plt.show()
