"""Wiring diagram of the OmniBot (writes wiring_diagram.png and wiring_diagram.svg).

Edit the part boxes / wires below and re-run:  python3 hardware/wiring_diagram.py
"""
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt                       # noqa: E402
from matplotlib.patches import FancyBboxPatch         # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))

C = dict(batt="#c62828", motor="#ef6c00", v5="#6a1b9a", gnd="#212121", sig="#1565c0",
         enc="#2e7d32", usb="#546e7a", i2c="#00838f", estop="#d81b60")
FILL = dict(power="#fdecea", drive="#fff3e0", compute="#e8eaf6", sensor="#e8f5e9", safety="#fce4ec")

fig, ax = plt.subplots(figsize=(19, 12.5))
ax.set_xlim(0, 38)
ax.set_ylim(0, 25)
ax.axis("off")


def box(x, y, w, h, title, sub, kind, pins=()):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.02,rounding_size=0.25",
                                fc=FILL[kind], ec="#37474f", lw=1.4, zorder=3))
    ax.text(x + w / 2, y + h - 0.45, title, ha="center", va="top", fontsize=10.5,
            fontweight="bold", zorder=4)
    if sub:
        ax.text(x + w / 2, y + h - 1.05, sub, ha="center", va="top", fontsize=7.6,
                color="#455a64", zorder=4, linespacing=1.25)
    for px, py, label, side in pins:
        ha = {"l": "left", "r": "right", "c": "center"}[side]
        ax.text(px, py, label, ha=ha, va="center", fontsize=7, color="#263238", zorder=5,
                family="monospace")


def wire(pts, color, lw=2.0, label=None, lx=None, ly=None, style="-"):
    xs, ys = zip(*pts)
    ax.plot(xs, ys, style, color=color, lw=lw, solid_capstyle="round", zorder=2)
    for x, y in pts[1:-1]:
        pass
    if label:
        ax.text(lx, ly, label, fontsize=7.2, color=color, ha="center", va="center", zorder=6,
                bbox=dict(fc="white", ec="none", pad=0.6))


def dot(x, y, color):
    ax.plot([x], [y], "o", color=color, ms=4.5, zorder=4)


# ------------------------------------------------------------------ power section (left)
box(0.6, 19.2, 4.6, 3.6, "3S LiPo", "11.1 V nominal\n12.6 V full, 10.5 V min\n5000 mAh, XT60", "power",
    [(5.0, 21.6, "+", "r"), (5.0, 20.0, "-", "r")])
box(6.6, 20.9, 3.0, 1.9, "Fuse 15 A", "blade, inline", "power")
box(10.5, 20.9, 3.9, 1.9, "Power switch", "main toggle", "power")
wire([(5.2, 21.6), (6.6, 21.6)], C["batt"], 3.2)
wire([(9.6, 21.6), (10.5, 21.6)], C["batt"], 3.2)
# battery minus -> star ground
wire([(5.2, 20.0), (6.0, 20.0), (6.0, 19.4)], C["gnd"], 3.0)
ax.text(6.0, 19.15, "GND star point", fontsize=7.5, ha="center", va="top", color=C["gnd"],
        fontweight="bold")
# +12 V switched rail
wire([(14.4, 21.6), (16.0, 21.6)], C["batt"], 3.2)
ax.text(12.45, 23.25, "+12 V switched, 16 AWG", fontsize=7.2, color=C["batt"], ha="center")
dot(16.0, 21.6, C["batt"])

# ------------------------------------------------------------------ E-stop + relay (top centre)
box(17.3, 22.0, 4.2, 2.6, "E-stop button", "latching mushroom\nNC contact", "safety")
box(17.3, 17.4, 4.2, 3.6, "Motor relay", "12 V coil, 30 A contact\n(automotive, 30/87)", "safety",
    [(17.5, 19.0, "coil+", "l"), (17.5, 17.9, "coil-", "l"), (21.3, 20.0, "30", "r"),
     (21.3, 18.4, "87", "r")])
# coil path: +12 V -> E-stop NC -> relay coil
wire([(16.0, 21.6), (16.0, 23.3), (17.3, 23.3)], C["estop"], 1.8)
wire([(21.5, 23.3), (22.4, 23.3), (22.4, 21.6), (16.6, 21.6), (16.6, 19.0), (17.3, 19.0)],
     C["estop"], 1.8, "coil supply via E-stop", 19.4, 21.6)
# contact: +12 V -> relay 30 ; 87 -> motor power rail
wire([(16.0, 21.6), (16.0, 20.0)], C["batt"], 3.2)
wire([(16.0, 20.0), (15.6, 20.0)], C["batt"], 0.01)
wire([(16.0, 20.0), (16.0, 16.6), (23.0, 16.6), (23.0, 20.0), (21.5, 20.0)], C["batt"], 3.0)
wire([(21.5, 18.4), (24.6, 18.4)], C["motor"], 3.2, "MOTOR POWER (cut by E-stop)", 25.6, 19.0)
dot(24.6, 18.4, C["motor"])

# ------------------------------------------------------------------ motor drivers + motors (right)
for i, (y0, side, m1, m2) in enumerate(((13.4, "left side", "FL", "RL"), (5.4, "right side", "FR", "RR"))):
    box(25.4, y0, 5.4, 5.4, "Cytron MDD10A #%d" % (i + 1), "%s, 10 A x 2" % side, "drive",
        [(25.6, y0 + 3.4, "VB+", "l"), (25.6, y0 + 2.6, "VB-", "l"),
         (25.6, y0 + 1.7, "PWM1 DIR1", "l"), (25.6, y0 + 0.8, "PWM2 DIR2", "l"),
         (30.6, y0 + 3.7, "M1A M1B", "r"), (30.6, y0 + 1.4, "M2A M2B", "r")])
    wire([(24.6, 18.4), (24.6, y0 + 3.4), (25.4, y0 + 3.4)], C["motor"], 2.6)
    for j, (mm, my) in enumerate(((m1, y0 + 3.0), (m2, y0 + 0.7))):
        box(32.3, my - 0.35, 5.2, 2.3, "Motor %s" % mm, "Pololu 37D 30:1 + encoder", "drive",
            [(32.5, my + 0.25, "red/blk  green blue  yel white", "l")])
        wire([(30.8, my + 0.7), (32.3, my + 0.7)], C["motor"], 2.4)
        ax.text(31.55, my + 1.05, "20 AWG", fontsize=6.5, color=C["motor"], ha="center")
        # encoder return to level shifter (bottom)
        wire([(37.5, my + 0.3), (37.8, my + 0.3), (37.8, 2.6 - 0.25 * (2 * i + j)),
              (31.0, 2.6 - 0.25 * (2 * i + j))], C["enc"], 1.4)
ax.text(37.95, 11.8, "encoder A/B (5 V)", rotation=90, fontsize=7.2, color=C["enc"], va="center")

# ------------------------------------------------------------------ 5 V logic supply
box(6.6, 13.8, 5.0, 3.0, "Buck converter", "12 V -> 5.1 V, 5 A\n(Pi 5 needs 5 V / 5 A)", "power",
    [(6.8, 15.0, "IN+", "l"), (11.4, 15.0, "OUT+", "r")])
wire([(16.0, 21.6), (15.2, 21.6)], C["batt"], 0.01)
wire([(14.4, 21.6), (14.4, 18.2), (5.8, 18.2), (5.8, 15.0), (6.6, 15.0)], C["batt"], 2.2,
     "+12 V (not cut by E-stop: computer stays on)", 9.8, 18.2)
wire([(11.6, 15.0), (12.8, 15.0), (12.8, 12.0)], C["v5"], 2.4, "+5.1 V  18 AWG", 14.2, 15.4)
dot(12.8, 12.0, C["v5"])

# ------------------------------------------------------------------ compute
box(0.6, 6.6, 7.6, 5.0, "Raspberry Pi 5", "ROS 2 Jazzy: SLAM, Nav2,\nEKF, kinematics, explore", "compute",
    [(0.8, 9.0, "5V GND (GPIO 2,6)", "l"), (0.8, 8.1, "I2C SDA/SCL (GPIO 2/3)", "l"),
     (8.0, 9.4, "USB", "r"), (8.0, 7.4, "USB", "r")])
wire([(12.8, 12.0), (4.4, 12.0), (4.4, 11.6)], C["v5"], 2.4)
box(10.0, 6.6, 7.4, 5.0, "ESP32 DevKit", "PI loops, encoders, micro-ROS", "compute",
    [(10.2, 9.4, "USB", "l"), (17.2, 9.9, "PWM 25 26 27 14", "r"), (17.2, 9.3, "DIR 33 32 13 4", "r"),
     (17.2, 8.4, "ENC 34 35 36 39", "r"), (17.2, 7.7, "ENC 16 17 18 19", "r"),
     (10.2, 7.6, "E-stop sense 23", "l"), (10.2, 6.95, "LED data 21", "l")])
wire([(8.2, 9.4), (10.0, 9.4)], C["usb"], 2.2, "USB", 9.1, 9.85)
# PWM/DIR to drivers
wire([(17.4, 10.2), (21.8, 10.2), (21.8, 15.1), (25.4, 15.1)], C["sig"], 1.6)
wire([(17.4, 9.8), (22.3, 9.8), (22.3, 14.2), (25.4, 14.2)], C["sig"], 1.6)
wire([(17.4, 9.4), (21.8, 9.4), (21.8, 7.1), (25.4, 7.1)], C["sig"], 1.6)
wire([(17.4, 9.0), (22.3, 9.0), (22.3, 6.2), (25.4, 6.2)], C["sig"], 1.6,
     "PWM + DIR (3.3 V logic)", 23.6, 11.6)
# level shifter
box(23.4, 1.0, 7.6, 2.9, "Level shifter 5 V <-> 3.3 V", "2 x 4-channel BSS138\n(encoders swing 0..Vcc = 5 V)", "sensor")
wire([(23.4, 2.4), (15.0, 2.4), (15.0, 6.6)], C["enc"], 1.6, "encoder A/B (3.3 V) x 8", 18.6, 2.9)
wire([(12.8, 12.0), (12.8, 12.6), (32.0, 12.6), (32.0, 4.6), (27.2, 4.6), (27.2, 3.9)], C["v5"], 1.6,
     "+5 V: encoder Vcc (blue) + shifter HV", 29.0, 12.9)

# ------------------------------------------------------------------ sensors
box(0.6, 1.0, 4.6, 3.2, "RPLIDAR C1", "360 deg, 12 m, 10 Hz\n5 V 230 mA via USB", "sensor")
wire([(8.2, 7.4), (8.8, 7.4), (8.8, 5.0), (2.9, 5.0), (2.9, 4.2)], C["usb"], 2.2, "USB", 6.0, 5.0)
box(6.0, 1.0, 4.0, 3.2, "IMU", "6-axis, 3.3 V\nnear rotation centre", "sensor")
wire([(4.8, 8.1), (5.4, 8.1), (5.4, 4.6), (8.0, 4.6), (8.0, 4.2)], C["i2c"], 1.6, "I2C", 6.7, 4.6)
box(11.0, 1.0, 3.6, 3.2, "Status LED bar", "WS2812, front", "sensor")
wire([(10.0, 6.95), (9.6, 6.95), (9.6, 5.6), (12.8, 5.6), (12.8, 4.2)], C["sig"], 1.4)
# E-stop sense: relay coil voltage through a divider
# tapped on the coil + side: 12 V when released, 0 V when the E-stop is pressed
dot(16.6, 19.0, C["estop"])
wire([(16.6, 19.0), (16.6, 13.0), (9.4, 13.0), (9.4, 7.6), (10.0, 7.6)], C["estop"], 1.4,
     "E-stop sense: coil+ through 100k/33k divider (12.6 V -> 3.1 V)", 12.9, 13.4)
# relay coil minus to ground
wire([(17.3, 17.9), (17.0, 17.9), (17.0, 17.3)], C["gnd"], 2.0)
ax.text(17.0, 17.1, "GND", fontsize=7, ha="center", va="top", color=C["gnd"], fontweight="bold")

# ------------------------------------------------------------------ ground note + legend
ax.text(24.2, 23.15, "GROUND: one star point at the battery minus (16 AWG to drivers, 18 AWG to buck);\n"
        "ESP32, Pi, drivers, level shifter and encoders share it. All signal wires 24-26 AWG.",
        fontsize=8, color=C["gnd"], va="top")
legend = [("battery +12 V", C["batt"]), ("motor power (after E-stop)", C["motor"]), ("+5 V", C["v5"]),
          ("PWM / DIR / LED", C["sig"]), ("encoders", C["enc"]), ("USB", C["usb"]), ("I2C", C["i2c"]),
          ("E-stop circuit", C["estop"])]
for k, (name, col) in enumerate(legend):
    x = 24.2 + (k % 2) * 7.0
    y = 21.75 - (k // 2) * 0.62
    ax.plot([x, x + 0.9], [y, y], color=col, lw=3)
    ax.text(x + 1.1, y, name, fontsize=8, va="center")
ax.text(38, 24.5, "OmniBot wiring", ha="right", fontsize=16, fontweight="bold")
ax.text(38, 23.75, "E-stop cuts motor power only; the Pi and ESP32 stay on and report the stop",
        ha="right", fontsize=8.5, color="#455a64")

for ext in ("png", "svg"):
    fig.savefig(os.path.join(HERE, "wiring_diagram." + ext), dpi=130, bbox_inches="tight")
print("written")
