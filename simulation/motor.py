import numpy as np
import matplotlib.pyplot as plt

# Pololu 37D 30:1 gearmotor driving one wheel of the 5.7 kg robot + 3 kg payload
# (omni_cad/analysis/electrical.py). The old values were K = 1.667, TAU = 0.15 s (too optimistic).
K = 2.88         # motor gain: rad/s per volt (330 rpm no-load at 12 V = 34.6 rad/s)
TAU = 0.37       # motor + share of robot inertia, response time (s)
V_MAX = 11.1     # 3S LiPo nominal voltage (V)
REF = 15.0       # wanted wheel speed (rad/s)
KP, KI = 1.7, 4.6   # KI/KP = 1/TAU cancels the motor pole; closed loop ~ TAU / (1 + K*KP) = 0.06 s
dt, T = 0.001, 6.0

def simulate(use_pid):
    w, integ = 0.0, 0.0
    ts, ws = [], []
    for i in range(int(T / dt)):
        t = i * dt
        drag = 4.0 if t >= 3.0 else 0.0           # extra load hits at t = 3 s
        err = REF - w
        if use_pid:
            integ = np.clip(integ + err * dt, -V_MAX / KI, V_MAX / KI)
            u = KP * err + KI * integ
        else:
            u = REF / K                           # fixed voltage, no feedback
        u = np.clip(u, -V_MAX, V_MAX)
        w += (K * u - w - drag) / TAU * dt        # motor model
        ts.append(t); ws.append(w)
    return ts, ws

for use_pid, label, style in [(False, "no control", "r-"), (True, "PID", "g-")]:
    ts, ws = simulate(use_pid)
    print(f"{label:11s} speed at 2.9 s = {ws[2900]:.1f}   at 5.9 s = {ws[5900]:.1f}")
    plt.plot(ts, ws, style, label=label)

plt.axhline(REF, color="k", linestyle="--", label="wanted")
plt.axvline(3.0, color="gray", linestyle=":")
plt.xlabel("time (s)")
plt.ylabel("wheel speed (rad/s)")
plt.grid(True)
plt.legend()
plt.show()
