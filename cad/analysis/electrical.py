"""
Phase 3: electrical sizing for the OmniBot.

Gear-ratio trade study on the Pololu 12 V 37D family, then battery runtime, peak currents,
fuse, wire and buck-converter sizing, and the motor model used by the simulation.
Mass and wheel inertia come from out/mass_props.json (the CAD-verified model).
Every assumption is listed in ASSUMPTIONS and written to the output.
"""
import os, json, math
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out")
mp = json.load(open(os.path.join(OUT, "mass_props.json")))

G = 9.81
KGCM = 0.0980665                          # N*m per kg*cm
R = 0.05                                  # wheel radius
D = 0.15 * math.sqrt(2)                   # centre-to-wheel distance
S45 = math.cos(math.radians(45))

# ---------------------------------------------------------------- inputs
SOURCED = {
    "motor family": "Pololu 12 V 37D metal gearmotors: 5.5 A stall, 0.2 A no-load (all ratios)",
    "ratios": "19:1 530 rpm 8.5 kg.cm | 30:1 330 rpm 14 kg.cm | 50:1 200 rpm 21 kg.cm | 70:1 150 rpm 27 kg.cm",
    "gearbox limits": "continuous load <= 10 kg.cm, instantaneous <= 25 kg.cm; keep continuous current <= 25 % of stall",
    "encoder": "64 CPR on the motor shaft (1920 CPR at the 30:1 output)",
    "driver": "Cytron MDD10A: 10 A continuous / 30 A peak (10 s) per channel, 5-30 V, 3.3 V logic OK, 84.5 x 62 mm",
    "lidar": "RPLIDAR C1: 5 V, 230 mA, 1.15 W",
    "pi5": "Raspberry Pi 5: ~6.5 W everyday load, 11.6 W peak, needs 5 V / 5 A supply",
}
MOTORS = {  # ratio: (no-load rpm @12 V, stall torque kg.cm @12 V)
    19: (530, 8.5), 30: (330, 14.0), 50: (200, 21.0), 70: (150, 27.0)}
I_STALL, I_NL, V_RATED = 5.5, 0.2, 12.0
T_CONT_MAX, T_PEAK_MAX = 10 * KGCM, 25 * KGCM

ASSUMPTIONS = dict(
    payload_kg=3.0,             # small tote / crate
    crr=0.04,                   # rolling resistance, rubber omni rollers on a warehouse floor (conservative)
    accel=1.0,                  # design linear acceleration, m/s^2
    yaw_accel=3.0,              # design yaw acceleration, rad/s^2
    ramp_grade=0.05,            # 5 % dock / threshold ramp, crossed at 0.3 m/s
    mu=0.6,                     # rubber-concrete friction (traction check)
    v_max=0.5, w_max=1.5,       # Nav2 limits from the project report
    speed_headroom=1.2,         # 20 % speed reserve for the wheel PI loops
    rotor_inertia=4.0e-6,       # kg m^2, estimate for a 37 mm can motor armature (not published)
    v_batt_min=10.5,            # 3S LiPo, stop at 3.5 V/cell under load
    v_batt_nom=11.1,
    batt_wh=55.5,               # 3S 5000 mAh
    batt_usable=0.8,
    duty_moving=0.6,            # fraction of time the robot is driving
    buck_eff=0.90,
    p_esp32=0.5, p_led=0.5, p_imu=0.02, p_cooler=0.5, p_drivers_idle=0.4,
    p_pi_avg=6.5, p_pi_peak=11.6, p_lidar=1.15,
)
A = ASSUMPTIONS
m_robot = mp["total_mass_kg"]
m = m_robot + A["payload_kg"]
J_wheel = np.array(mp["links"]["wheel_FL"]["inertia_about_com_world"])
# inertia about the wheel axle (axle along the radial direction at 45 deg)
ax = np.array([S45, S45, 0.0])
J_wheel_axle = float(ax @ J_wheel @ ax)
I_z = mp["inertia_about_cog_kgm2"][2][2] + A["payload_kg"] * (0.30 ** 2 + 0.20 ** 2) / 12  # payload as 0.3 x 0.2 slab


def wheel_loads(direction, ratio):
    """Peak and cruise torque at the busiest wheel for a manoeuvre, N*m (output shaft)."""
    J_eq = J_wheel_axle + A["rotor_inertia"] * ratio ** 2          # reflected to the wheel
    F_rr = A["crr"] * m * G
    if direction == "x":            # all 4 wheels at 45 deg to the motion
        k = 1 / (4 * S45)           # wheel force per unit body force
        alpha = A["accel"] * S45 / R
        F_peak = m * A["accel"] + F_rr
    elif direction == "diagonal":   # 2 wheels drive, 2 roll on their rollers
        k = 1 / 2
        alpha = A["accel"] / R
        F_peak = m * A["accel"] + F_rr
    elif direction == "spin":       # pure rotation
        k = 1 / 4
        alpha = A["yaw_accel"] * D / R
        F_peak = I_z * A["yaw_accel"] / D + F_rr
    elif direction == "ramp":       # constant speed up a 5 % ramp, diagonal (worst)
        th = math.atan(A["ramp_grade"])
        k, alpha = 1 / 2, 0.0
        F_peak = m * G * (math.sin(th) + A["crr"] * math.cos(th))
    T_peak = k * F_peak * R + J_eq * alpha
    T_cruise = k * F_rr * R
    return T_peak, T_cruise


def motor_point(ratio, T, V):
    n_nl, Ts_kgcm = MOTORS[ratio]
    Ts = Ts_kgcm * KGCM
    w_nl = n_nl * 2 * math.pi / 60
    w = w_nl * V / V_RATED - (w_nl / Ts) * T             # DC-motor line, shifted with voltage
    I = I_NL + (I_STALL - I_NL) * T / Ts
    return w, I


w_need = (A["v_max"] + D * A["w_max"]) / R           # busiest wheel, translation + rotation together
w_need_hr = w_need * A["speed_headroom"]

study = {}
for ratio, (n_nl, Ts_kgcm) in MOTORS.items():
    Ts = Ts_kgcm * KGCM
    cases = {d: wheel_loads(d, ratio) for d in ("x", "diagonal", "spin", "ramp")}
    T_peak = max(c[0] for c in cases.values())
    T_cruise = max(c[1] for c in cases.values())
    w_cruise_min, I_cruise = motor_point(ratio, T_cruise, A["v_batt_min"])
    _, I_peak = motor_point(ratio, T_peak, A["v_batt_min"])
    Ts_min = Ts * A["v_batt_min"] / V_RATED
    checks = {
        "speed: reaches %.1f rad/s at 10.5 V" % w_need_hr: w_cruise_min >= w_need_hr,
        "torque safety factor >= 2 at 10.5 V": Ts_min / T_peak >= 2.0,
        "peak torque <= gearbox 25 kg.cm": T_peak <= T_PEAK_MAX,
        "cruise torque <= gearbox 10 kg.cm": T_cruise <= T_CONT_MAX,
        "cruise current <= 25 % of stall": I_cruise <= 0.25 * I_STALL,
    }
    study[ratio] = dict(no_load_rpm=n_nl, stall_Nm=Ts, T_peak_Nm=T_peak, T_cruise_Nm=T_cruise,
                        cases={k: dict(T_peak=v[0], T_cruise=v[1]) for k, v in cases.items()},
                        max_wheel_speed_10V5_rad_s=w_cruise_min, torque_sf_10V5=Ts_min / T_peak,
                        I_peak_A=I_peak, I_cruise_A=I_cruise, checks=checks, passes=all(checks.values()))

passing = [r for r, s in study.items() if s["passes"]]
CHOSEN = max(passing, key=lambda r: study[r]["torque_sf_10V5"]) if passing else None
c = study[CHOSEN]

# ---------------------------------------------------------------- motor model for the simulation
n_nl, Ts_kgcm = MOTORS[CHOSEN]
w_nl12 = n_nl * 2 * math.pi / 60
slope = w_nl12 / (Ts_kgcm * KGCM)                        # rad/s per N*m
J_rot = J_wheel_axle + A["rotor_inertia"] * CHOSEN ** 2
J_body_loaded = m * R ** 2 / 2                           # each wheel "sees" m R^2 / 2 (x or diagonal)
J_body_empty = m_robot * R ** 2 / 2
tau_loaded = (J_rot + J_body_loaded) * slope
tau_empty = (J_rot + J_body_empty) * slope
gain = w_nl12 / V_RATED
cpr_out = 64 * CHOSEN
mm_per_count = 2 * math.pi * R / cpr_out * 1000

# ---------------------------------------------------------------- traction
N_wheel = m * G / 4
a_traction = 2 * A["mu"] * N_wheel / m                   # diagonal: 2 driving wheels

# ---------------------------------------------------------------- power, runtime, currents
p5_avg = A["p_pi_avg"] + A["p_cooler"] + A["p_lidar"] + A["p_esp32"] + A["p_imu"] + A["p_led"]
p5_peak = A["p_pi_peak"] + A["p_cooler"] + A["p_lidar"] + A["p_esp32"] + A["p_imu"] + A["p_led"]
p_logic_batt = p5_avg / A["buck_eff"] + A["p_drivers_idle"]
# cruising along x: all 4 motors carry the rolling resistance
_, I_cruise_x = motor_point(CHOSEN, c["cases"]["x"]["T_cruise"], A["v_batt_nom"])
p_motors_moving = 4 * I_cruise_x * A["v_batt_nom"]
p_avg = p_logic_batt + A["duty_moving"] * p_motors_moving * 1.10          # +10 % for accel/turns
e_usable = A["batt_wh"] * A["batt_usable"]
runtime_h = e_usable / p_avg
idle_h = e_usable / p_logic_batt
I_logic_peak = p5_peak / A["buck_eff"] / A["v_batt_min"]
I_motor_peak_total = 4 * c["I_peak_A"]
I_batt_peak = I_motor_peak_total + I_logic_peak
I_stall_all = 4 * I_STALL + I_logic_peak
I_5v_peak = p5_peak / 5.1

fuse_A = 15                                 # protects the 16 AWG wiring; motor stalls are caught in firmware
awg = {"battery -> fuse -> relay -> drivers": ("16 AWG", 13.2e-3), "driver -> motor": ("20 AWG", 33.3e-3),
       "5 V buck -> Pi 5 (GPIO 5 V pins)": ("18 AWG", 21.0e-3)}
vdrop_main = I_batt_peak * awg["battery -> fuse -> relay -> drivers"][1] * 1.0   # 0.5 m out + 0.5 m back

res = dict(sourced_specs=SOURCED, assumptions=A, mass_robot_kg=m_robot, mass_with_payload_kg=m,
           wheel_inertia_about_axle=J_wheel_axle, yaw_inertia_loaded=I_z,
           required_wheel_speed_rad_s=w_need, required_with_headroom_rad_s=w_need_hr,
           gear_ratio_study={str(k): {kk: vv for kk, vv in v.items()} for k, v in study.items()},
           chosen_ratio=CHOSEN,
           sim_motor_model=dict(gain_rad_s_per_V=gain, time_constant_loaded_s=tau_loaded,
                                time_constant_empty_s=tau_empty, max_wheel_speed_rad_s=round(w_need_hr, 1),
                                previous_report_model="gain 1.667 rad/s/V, tau 0.15 s, limit 12 rad/s"),
           encoder=dict(counts_per_output_rev=cpr_out, mm_per_count=mm_per_count,
                        max_count_rate_kHz=c["max_wheel_speed_10V5_rad_s"] * CHOSEN / (2 * math.pi) * 64 / 1000),
           traction_limited_accel_mps2=a_traction,
           power=dict(logic_5V_avg_W=p5_avg, logic_5V_peak_W=p5_peak, logic_from_batt_W=p_logic_batt,
                      motors_moving_W=p_motors_moving, average_W=p_avg, usable_Wh=e_usable,
                      runtime_h=runtime_h, standby_runtime_h=idle_h),
           currents=dict(motor_peak_each_A=c["I_peak_A"], motor_cruise_each_A=c["I_cruise_A"],
                         battery_peak_A=I_batt_peak, all_motors_stalled_A=I_stall_all,
                         five_volt_peak_A=I_5v_peak, driver_margin_x=10.0 / I_STALL),
           protection=dict(main_fuse_A=fuse_A, wires={k: v[0] for k, v in awg.items()},
                           main_lead_drop_V_at_peak=vdrop_main))
json.dump(res, open(os.path.join(OUT, "electrical.json"), "w"), indent=2, default=float)

# ---------------------------------------------------------------- print
print("robot %.2f kg + payload %.1f kg = %.2f kg | wheel J_axle %.2e | yaw I %.3f" % (m_robot, A["payload_kg"], m, J_wheel_axle, I_z))
print("busiest wheel needs %.2f rad/s (%.0f rpm); with headroom %.2f rad/s (%.0f rpm)" %
      (w_need, w_need * 60 / 2 / math.pi, w_need_hr, w_need_hr * 60 / 2 / math.pi))
print("\nratio | peak T  cruise T | max w @10.5V | SF   | I peak  I cruise | pass")
for r, s in study.items():
    print("%4d:1 | %.3f   %.3f  | %6.1f       | %.2f | %.2f A  %.2f A  | %s %s" % (
        r, s["T_peak_Nm"], s["T_cruise_Nm"], s["max_wheel_speed_10V5_rad_s"], s["torque_sf_10V5"],
        s["I_peak_A"], s["I_cruise_A"], s["passes"], "" if s["passes"] else
        [k for k, v in s["checks"].items() if not v]))
print("\nCHOSEN %d:1. load cases (peak N*m):" % CHOSEN, {k: round(v["T_peak"], 3) for k, v in c["cases"].items()})
print("sim motor model: gain %.2f rad/s/V, tau %.2f s loaded / %.2f s empty" % (gain, tau_loaded, tau_empty))
print("encoder %d counts/rev -> %.3f mm per count, %.1f kHz max" % (cpr_out, mm_per_count, res["encoder"]["max_count_rate_kHz"]))
print("traction-limited accel %.1f m/s2" % a_traction)
print("5 V: avg %.1f W, peak %.1f W (%.2f A) | logic from battery %.1f W | motors moving %.1f W | average %.1f W" %
      (p5_avg, p5_peak, I_5v_peak, p_logic_batt, p_motors_moving, p_avg))
print("runtime %.1f h (driving %.0f %% of the time), standby %.1f h" % (runtime_h, A["duty_moving"] * 100, idle_h))
print("battery peak %.1f A, all 4 stalled %.1f A, main lead drop %.2f V" % (I_batt_peak, I_stall_all, vdrop_main))

# ---------------------------------------------------------------- plot
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
fig, ax = plt.subplots(figsize=(8.5, 5.2))
cols = {19: "#9aa5b1", 30: "#1f6fd1", 50: "#e07b39", 70: "#7a4fb3"}
for r, (n_nl, Ts_kgcm) in MOTORS.items():
    T = np.linspace(0, Ts_kgcm * KGCM * A["v_batt_min"] / V_RATED, 50)
    w = [motor_point(r, t, A["v_batt_min"])[0] for t in T]
    ax.plot(T, w, color=cols[r], lw=2.6 if r == CHOSEN else 1.4, label="%d:1 at 10.5 V%s" % (r, "  (chosen)" if r == CHOSEN else ""))
ax.axhline(w_need_hr, color="k", ls="--", lw=1)
ax.text(0.02, w_need_hr + 0.8, "speed needed incl. 20 %% reserve: %.1f rad/s" % w_need_hr, fontsize=8)
for r in MOTORS:
    ax.plot(study[r]["T_peak_Nm"], 0, marker="^", color=cols[r], ms=8, clip_on=False)
ax.axvline(T_CONT_MAX, color="#c00", ls=":", lw=1); ax.text(T_CONT_MAX + 0.02, 40, "gearbox continuous\nlimit 10 kg.cm", fontsize=8, color="#c00")
ax.set_xlabel("output torque (N·m)"); ax.set_ylabel("wheel speed (rad/s)")
ax.set_ylim(0, 60); ax.set_xlim(0, 2.4)
ax.set_title("Pololu 37D 12 V gearmotors at the lowest battery voltage\n(triangles = peak torque the wheel needs with each ratio)")
ax.legend(fontsize=8); ax.grid(alpha=.3)
fig.savefig(os.path.join(OUT, "motor_selection.png"), dpi=120, bbox_inches="tight")
print("plot written")
