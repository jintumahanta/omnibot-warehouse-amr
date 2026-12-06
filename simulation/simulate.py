import numpy as np
import matplotlib.pyplot as plt
from kinematics import wheel_speeds, body_velocity, L, W

dt = 0.01  # time step (s)

# Each command: (vx, vy, w, duration in seconds)
commands = [
    (0.5, 0.0, 0.0, 2),      # forward
    (0.0, 0.0, 1.0, 1.57),   # spin about 90 degrees in place
    (0.5, 0.0, 0.0, 2),      # forward again (now heads up the plot)
    (0.5, 0.5, 0.5, 3),      # forward + slide + turn, all at once
]

x, y, th = 0.0, 0.0, 0.0
xs, ys = [x], [y]
poses = [(x, y, th)]
step = 0

for vx, vy, w, T in commands:
    for _ in range(int(T / dt)):
        ws = wheel_speeds(vx, vy, w)
        vxb, vyb, wb = body_velocity(ws)
        x  += (vxb * np.cos(th) - vyb * np.sin(th)) * dt
        y  += (vxb * np.sin(th) + vyb * np.cos(th)) * dt
        th += wb * dt
        xs.append(x); ys.append(y)
        step += 1
        if step % 50 == 0:          # save a pose every 0.5 s
            poses.append((x, y, th))

def draw_robot(ax, x, y, th, color):
    corners = np.array([[ L,  W], [ L, -W], [-L, -W], [-L,  W], [ L,  W]])
    c, s = np.cos(th), np.sin(th)
    rot = np.array([[c, -s], [s, c]])
    pts = corners @ rot.T + [x, y]
    ax.plot(pts[:, 0], pts[:, 1], color=color)
    ax.arrow(x, y, 0.1 * c, 0.1 * s, head_width=0.03, color=color)

fig, ax = plt.subplots()
ax.plot(xs, ys, "k--", linewidth=0.8, label="path")
colors = plt.cm.viridis(np.linspace(0, 1, len(poses)))   # purple = start, yellow = end
for p, c in zip(poses, colors):
    draw_robot(ax, *p, c)
ax.set_aspect("equal")
ax.grid(True)
ax.legend()
plt.show()
