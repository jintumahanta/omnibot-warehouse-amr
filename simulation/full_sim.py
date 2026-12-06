import numpy as np
import matplotlib.pyplot as plt
from kinematics import wheel_speeds, body_velocity

# Motor model (same as motor.py)
K, TAU, V_MAX = 1.667, 0.15, 12.0
KP, KI = 2.0, 8.0
DRAG = 2.0          # constant load on every wheel (rad/s lost)
dt = 0.001

# Timed square: (vx, vy, w, seconds) -> each side should be 1 m
commands = [
    ( 0.5,  0.0, 0.0, 2),
    ( 0.0,  0.5, 0.0, 2),
    (-0.5,  0.0, 0.0, 2),
    ( 0.0, -0.5, 0.0, 2),
]

def run(use_pid):
    w = np.zeros(4)         # actual wheel speeds
    integ = np.zeros(4)
    x = y = th = 0.0
    xs, ys = [x], [y]
    for vx, vy, wz, T in commands:
        ref = wheel_speeds(vx, vy, wz)
        for _ in range(int(T / dt)):
            err = ref - w
            if use_pid:
                integ = np.clip(integ + err * dt, -V_MAX / KI, V_MAX / KI)
                u = KP * err + KI * integ
            else:
                u = ref / K
            u = np.clip(u, -V_MAX, V_MAX)
            drag = DRAG * np.tanh(w / 0.5)
            w = w + (K * u - w - drag) / TAU * dt
            vxb, vyb, wb = body_velocity(w)
            c, s = np.cos(th), np.sin(th)
            x  += (vxb * c - vyb * s) * dt
            y  += (vxb * s + vyb * c) * dt
            th += wb * dt
            xs.append(x); ys.append(y)
    return xs, ys

plt.plot([0, 1, 1, 0, 0], [0, 0, 1, 1, 0], "k--", label="wanted")
for use_pid, label, style in [(False, "no control", "r-"), (True, "PID", "g-")]:
    xs, ys = run(use_pid)
    print(f"{label:11s} square width reached = {max(xs):.2f} m   (wanted 1.00)")
    plt.plot(xs, ys, style, label=label)
plt.axis("equal")
plt.grid(True)
plt.legend()
plt.show()
