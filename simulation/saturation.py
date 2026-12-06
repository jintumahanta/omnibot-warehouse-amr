import numpy as np
import matplotlib.pyplot as plt
from kinematics import wheel_speeds, body_velocity, clip_wheels, scale_wheels

MAX_W = 12.0           # motor limit (rad/s)
cmd = (1.0, 0.5, 0.0)  # forward 1.0, slide left 0.5, no turn

wanted  = wheel_speeds(*cmd)
clipped = clip_wheels(wanted, MAX_W)
scaled  = scale_wheels(wanted, MAX_W)

def path(ws, T=2, dt=0.01):
    x = y = 0.0
    xs, ys = [0.0], [0.0]
    for _ in range(int(T / dt)):
        vx, vy, _ = body_velocity(ws)
        x += vx * dt
        y += vy * dt
        xs.append(x); ys.append(y)
    return xs, ys

for name, ws in [("wanted", wanted), ("clipped", clipped), ("scaled", scaled)]:
    vx, vy, _ = body_velocity(ws)
    print(f"{name:8s} wheels={np.round(ws, 1)}  heading={np.degrees(np.arctan2(vy, vx)):.1f} deg")

for name, ws, style in [("wanted (no limit)", wanted, "k--"),
                        ("clipped (wrong way)", clipped, "r-"),
                        ("scaled (right way)", scaled, "g-")]:
    xs, ys = path(ws)
    plt.plot(xs, ys, style, label=name)

plt.axis("equal")
plt.grid(True)
plt.legend()
plt.show()
