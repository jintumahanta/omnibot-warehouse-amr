"""
omni_spec.py : single source of truth for the OmniBot mechanical design.

Pure Python (math only) so the same file runs inside Fusion 360 (to build the CAD)
and in normal Python (mass properties, URDF, simulation parameters).

World frame: x forward, y left, z up. Origin on the floor under the chassis centre.
Units: metres, kilograms.

Every part has a frame (origin + local x/y/z axes in world coordinates).
Shapes are written in that local frame:
    box : centre c, size d=(dx,dy,dz) along local xd, yd (zd = xd x yd)
    cyl : solid of revolution between points p1 and p2, radius r1 at p1 and r2 at p2
          (r1 == r2 is a cylinder, r1 != r2 a cone frustum)
    oct : regular octagon prism, flat-to-flat f, thickness t, axis = local z,
          flats facing +-x, +-y and the diagonals
A body = union of its "add" shapes minus its "cut" shapes.
Radial parts (motor, bracket, saddle, wheel) use: local z = outward along the
wheel axle, local x = up, local y = tangential.
"""
import math

SQ2 = math.sqrt(2.0)
RHO_AL = 2700.0                      # aluminium 6061, kg/m^3

# ---- key dimensions (from the project report unless marked) -----------------------
FLAT = 0.36                          # octagon chassis, flat to flat (report)
WHEEL_R = 0.05                       # wheel radius (report)
WHEEL_W = 0.045                      # 100 mm double-row omni wheel width (catalogue-typical)
WHEEL_XY = 0.15                      # wheel centres at (+-0.15, +-0.15) (report)
WHEEL_D = WHEEL_XY * SQ2             # centre-to-wheel distance D = 0.2121 m (report)
ZC = WHEEL_R                         # wheel axle height
Z_BOT, T_BOT = 0.020, 0.004          # bottom plate: 20 mm ground clearance, 4 mm aluminium
Z_BT = Z_BOT + T_BOT                 # top surface of bottom plate
Z_TOP, T_TOP = 0.100, 0.003          # top deck: 3 mm aluminium
Z_TT = Z_TOP + T_TOP                 # top surface of top deck
MOTOR_FACE_R = 0.172                 # radius of the gearbox output face (16 mm shaft ends inside the coupler)
CORNERS = (("FL", 45.0), ("FR", -45.0), ("RL", 135.0), ("RR", -135.0))

# roller layout of the omni wheel
N_ROLLERS = 8                        # per row, two rows offset by half a pitch
ROLLER_RC = 0.041                    # radius of roller centres
ROLLER_RMID, ROLLER_REND = 0.009, 0.0078   # = roller_r(0), roller_r(+-11 mm)
ROLLER_HALF = 0.011                  # half length of a roller
ROLLER_ZOFF = 0.0115                 # axial offset of each row
ROLLER_SEGS = 8                      # barrel profile built from 8 frustums


def roller_r(s):
    """Barrel profile: the roller surface follows the wheel's own circle (radius WHEEL_R about the
    wheel axle), so the wheel stays perfectly round whichever roller touches the floor."""
    return math.sqrt(WHEEL_R ** 2 - s ** 2) - ROLLER_RC


ROLLER_S = [-ROLLER_HALF + 2 * ROLLER_HALF * i / ROLLER_SEGS for i in range(ROLLER_SEGS + 1)]
PIN_R, PIN_HALF = 0.0012, 0.015      # 2.4 mm steel roller axle, 30 mm long (sticks 4 mm out of each roller end)
BORE_R = 0.0013                      # clearance hole in roller and lug for the pin
LUG_IN, LUG_OUT = 0.0295, 0.047      # radial extent of the wedge lugs that hold the pins
LUG_T = 0.010                        # lug thickness (axial)
LUG_GAP = 0.0005                     # clearance between a roller end face and its lug

PALETTE = dict(
    aluminium=(196, 200, 205), steel=(150, 152, 158), motor=(55, 57, 62), rubber=(28, 28, 30),
    wheel=(235, 120, 35), battery=(40, 70, 150), pcb_red=(170, 35, 35), pcb_green=(25, 110, 60),
    pcb_black=(30, 30, 34), pcb_blue=(30, 80, 160), pcb_purple=(95, 55, 150),
    heatsink=(115, 120, 128), brass=(200, 165, 80), terminal=(30, 140, 80), black=(22, 22, 24),
    plastic=(70, 72, 78), estop_red=(210, 25, 25), estop_yellow=(245, 200, 20), led=(40, 230, 110),
)


# ---- small vector helpers (no numpy inside Fusion) -------------------------------------
def _norm(v):
    n = math.sqrt(sum(c * c for c in v))
    return tuple(c / n for c in v)


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def radial_axes(deg):
    """local z = outward radial, local x = up, local y = z cross x."""
    a = math.radians(deg)
    z = (math.cos(a), math.sin(a), 0.0)
    y = _norm(_cross(z, (0.0, 0.0, 1.0)))
    x = _cross(y, z)
    return (x, y, z)


WORLD_AXES = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


# ---- shape / body / part constructors ----------------------------------------------------
def box(c, d, xd=(1.0, 0.0, 0.0), yd=(0.0, 1.0, 0.0)):
    return dict(k="box", c=tuple(c), d=tuple(d), xd=tuple(xd), yd=tuple(yd))


def cyl(p1, p2, r1, r2=None):
    return dict(k="cyl", p1=tuple(p1), p2=tuple(p2), r1=r1, r2=r1 if r2 is None else r2)


def isect(*shapes):
    """Intersection of shapes (the first one should be the smallest / bounding shape)."""
    return dict(k="and", parts=list(shapes))


def octp(c, f, t):
    return dict(k="oct", c=tuple(c), f=f, t=t)


def body(name, color, add, cut=()):
    return dict(name=name, color=color, add=list(add), cut=list(cut))


def part(name, group, link, bodies, mass=None, density=None, origin=(0.0, 0.0, 0.0),
         axes=WORLD_AXES, note=""):
    return dict(name=name, group=group, link=link, bodies=bodies, mass=mass, density=density,
                origin=tuple(origin), axes=axes, note=note)


def _zcyl(x, y, z0, z1, r):
    return cyl((x, y, z0), (x, y, z1), r)


def _holes(pts, r, z0, z1):
    return [_zcyl(x, y, z0, z1, r) for x, y in pts]


def _pcb_on_standoffs(cx, cy, sx, sy, inset, z_base, gap, pcb_t, color):
    """PCB of size sx x sy raised on 4 brass standoffs. Returns (bodies, z of PCB top)."""
    bodies = []
    k = 0
    for ix in (-1, 1):
        for iy in (-1, 1):
            k += 1
            x, y = cx + ix * (sx / 2 - inset), cy + iy * (sy / 2 - inset)
            bodies.append(body("standoff_%d" % k, "brass", [_zcyl(x, y, z_base, z_base + gap, 0.0015)]))
    z0 = z_base + gap
    bodies.insert(0, body("pcb", color, [box((cx, cy, z0 + pcb_t / 2), (sx, sy, pcb_t))]))
    return bodies, z0 + pcb_t


# ---- the robot ---------------------------------------------------------------------------
def build_parts():
    P = []

    # ===== chassis =====
    bot_cuts = _holes([(0.06, 0.14), (0.06, -0.14), (-0.06, 0.14), (-0.06, -0.14)], 0.020,
                      Z_BOT - 0.001, Z_BT + 0.001)
    bot_cuts += _holes([(0.11, 0.0)], 0.018, Z_BOT - 0.001, Z_BT + 0.001)
    bot_cuts += _holes([(-0.09, 0.0)], 0.010, Z_BOT - 0.001, Z_BT + 0.001)
    P.append(part("bottom_plate", "structure", "base_link",
                  [body("bottom_plate", "aluminium", [octp((0, 0, Z_BOT + T_BOT / 2), FLAT, T_BOT)], bot_cuts)],
                  density=RHO_AL, note="4 mm aluminium octagon base plate with lightening and cable holes"))

    top_cuts = _holes([(0.05, 0.125), (0.05, -0.125), (-0.05, 0.125), (-0.05, -0.125)], 0.020,
                      Z_TOP - 0.001, Z_TT + 0.001)
    top_cuts += _holes([(0.0, 0.06), (0.0, -0.06)], 0.010, Z_TOP - 0.001, Z_TT + 0.001)
    P.append(part("top_deck", "structure", "base_link",
                  [body("top_deck", "aluminium", [octp((0, 0, Z_TOP + T_TOP / 2), FLAT, T_TOP)], top_cuts)],
                  density=RHO_AL, note="3 mm aluminium octagon top deck with lightening and cable holes"))

    so = []
    for k, ang in enumerate((0, 90, 180, 270)):
        a = math.radians(ang)
        so.append(body("standoff_%d" % (k + 1), "steel",
                       [_zcyl(0.15 * math.cos(a), 0.15 * math.sin(a), Z_BT, Z_TOP, 0.006)]))
    P.append(part("deck_standoffs", "structure", "base_link", so, mass=4 * 0.030,
                  note="4 x M6 hollow aluminium standoffs, 76 mm"))

    # ===== drive corners =====
    zl = Z_BT - ZC          # bottom-plate surface in radial-local x (= -0.026)
    for nm, deg in CORNERS:
        ax = radial_axes(deg)
        a = math.radians(deg)
        u = (math.cos(a), math.sin(a), 0.0)
        face = (MOTOR_FACE_R * u[0], MOTOR_FACE_R * u[1], ZC)

        # motor: origin at gearbox output face, body extends inward (local -z)
        P.append(part("motor_" + nm, "drive", "base_link", [
            body("motor_can", "motor", [cyl((0, 0, -0.068), (0, 0, -0.052), 0.0165),
                                        cyl((0, 0, -0.052), (0, 0, -0.022), 0.0175)]),
            body("gearbox", "steel", [cyl((0, 0, -0.022), (0, 0, 0.0), 0.0185)]),
            body("shaft", "steel", [cyl((0, 0, 0.0), (0, 0, 0.016), 0.003)]),
        ], mass=0.20, origin=face, axes=ax,
            note="Pololu 37D 30:1 12 V gearmotor with 64 CPR encoder (#4752): 330 rpm, 14 kg.cm stall, 200 g"))

        # L-bracket bolted to the gearbox face and to the bottom plate
        br_cut = [cyl((0, 0, -0.001), (0, 0, 0.004), 0.011)]
        for k in range(4):
            t = math.radians(45 + 90 * k)
            br_cut.append(cyl((0.0155 * math.cos(t), 0.0155 * math.sin(t), -0.001),
                              (0.0155 * math.cos(t), 0.0155 * math.sin(t), 0.004), 0.0017))
        P.append(part("bracket_" + nm, "structure", "base_link", [
            body("bracket", "aluminium",
                 [box((zl + 0.026, 0, 0.0015), (0.052, 0.045, 0.003)),
                  box((zl + 0.0015, 0, -0.012), (0.003, 0.045, 0.024))], br_cut),
        ], density=RHO_AL, origin=face, axes=ax, note="3 mm aluminium L-bracket for 37 mm gearmotor"))

        # cradle under the motor can
        P.append(part("saddle_" + nm, "structure", "base_link", [
            body("saddle", "aluminium", [box((zl + 0.009, 0, -0.038), (0.018, 0.040, 0.022))],
                 [cyl((0, 0, -0.050), (0, 0, -0.026), 0.0175)]),
        ], density=RHO_AL, origin=face, axes=ax, note="Aluminium cradle supporting the motor can"))

        # omni wheel: origin at wheel centre, local z = axle (outward)
        zin = MOTOR_FACE_R - WHEEL_D                    # motor face in wheel-local z (-0.0371)
        hw = WHEEL_W / 2
        hub_add = [cyl((0, 0, -hw), (0, 0, -0.0205), 0.032),          # outer flange
                   cyl((0, 0, -0.0205), (0, 0, -0.0015), 0.028),       # hub core, row 2
                   cyl((0, 0, -0.0015), (0, 0, 0.0015), 0.040),        # centre plate between rows
                   cyl((0, 0, 0.0015), (0, 0, 0.0205), 0.028),         # hub core, row 1
                   cyl((0, 0, 0.0205), (0, 0, hw), 0.032)]             # outer flange
        hub_cut = []
        rollers, pins = [], []
        k = 0
        for row, zr in enumerate((ROLLER_ZOFF, -ROLLER_ZOFF)):
            for i in range(N_ROLLERS):
                k += 1
                th = 2 * math.pi * i / N_ROLLERS + row * math.pi / N_ROLLERS
                c = (ROLLER_RC * math.cos(th), ROLLER_RC * math.sin(th), zr)
                t = (-math.sin(th), math.cos(th), 0.0)
                at = lambda s: tuple(c[j] + s * t[j] for j in range(3))
                # roller (barrel of two cones) with a through-bore for its axle pin
                rollers.append(body("roller_%02d" % k, "rubber",
                                    [cyl(at(s0), at(s1), roller_r(s0), roller_r(s1))
                                     for s0, s1 in zip(ROLLER_S[:-1], ROLLER_S[1:])],
                                    [cyl(at(-ROLLER_HALF - 0.0005), at(ROLLER_HALF + 0.0005), BORE_R)]))
                # steel axle pin through the roller; both ends sit in hub lugs
                pins.append(body("pin_%02d" % k, "steel", [cyl(at(-PIN_HALF), at(PIN_HALF), PIN_R)]))
                hub_cut.append(cyl(at(ROLLER_HALF - 0.0005), at(PIN_HALF + 0.001), BORE_R))
                hub_cut.append(cyl(at(-PIN_HALF - 0.001), at(-ROLLER_HALF + 0.0005), BORE_R))
                # wedge lug in the gap after this roller: holds this roller's + pin end and
                # the next roller's - pin end. Wedge = radial slab cut by two planes parallel to
                # the two roller end faces (LUG_GAP clearance), plus a web joining it to the hub.
                ph = th + math.pi / N_ROLLERS
                ur = (math.cos(ph), math.sin(ph), 0.0)
                vr = (-math.sin(ph), math.cos(ph), 0.0)
                rm = (LUG_IN + LUG_OUT) / 2
                slab = box((rm * ur[0], rm * ur[1], zr), (LUG_OUT - LUG_IN, 0.016, LUG_T), ur, vr)
                th2 = th + 2 * math.pi / N_ROLLERS
                c2 = (ROLLER_RC * math.cos(th2), ROLLER_RC * math.sin(th2), zr)
                t2 = (-math.sin(th2), math.cos(th2), 0.0)
                r1 = (math.cos(th), math.sin(th), 0.0)
                r2 = (math.cos(th2), math.sin(th2), 0.0)
                s0 = ROLLER_HALF + LUG_GAP + 0.010
                hs1 = box(tuple(c[j] + s0 * t[j] for j in range(3)), (0.020, 0.060, 0.030), t, r1)
                hs2 = box(tuple(c2[j] - s0 * t2[j] for j in range(3)), (0.020, 0.060, 0.030), t2, r2)
                hub_add.append(isect(slab, hs1, hs2))
                web_in, web_out = 0.0275, 0.033
                rw = (web_in + web_out) / 2
                hub_add.append(box((rw * ur[0], rw * ur[1], zr), (web_out - web_in, 0.003, LUG_T), ur, vr))
        wb = [body("hub", "wheel", hub_add, hub_cut)] + rollers + pins
        wb.append(body("coupler", "steel", [cyl((0, 0, zin), (0, 0, -hw), 0.008)],
                       [cyl((0, 0, zin - 0.001), (0, 0, zin + 0.0165), 0.0031)]))
        P.append(part("wheel_" + nm, "drive", "wheel_" + nm, wb, mass=0.37,
                      origin=(WHEEL_D * u[0], WHEEL_D * u[1], ZC), axes=ax,
                      note="100 mm double-row omni wheel: hub with 16 lugs, 2 x 8 rubber rollers on 2.4 mm "
                           "steel axle pins, 6 mm shaft coupler"))

    # ===== electronics on the bottom plate =====
    P.append(part("battery", "electronics", "base_link",
                  [body("battery", "battery", [box((0, 0, Z_BT + 0.016), (0.138, 0.047, 0.032))])],
                  mass=0.42, note="3S LiPo 11.1 V 5000 mAh, 138 x 47 x 32 mm"))
    for k, y in enumerate((0.10, -0.10)):
        sy = 1 if y > 0 else -1
        bl, ztop = _pcb_on_standoffs(0.0, y, 0.0845, 0.062, 0.004, Z_BT, 0.005, 0.0016, "pcb_red")
        bl.append(body("terminal_block", "terminal", [box((0.0, y + sy * 0.024, ztop + 0.006), (0.060, 0.010, 0.012))]))
        bl.append(body("cap_1", "black", [_zcyl(-0.030, y - sy * 0.012, ztop, ztop + 0.013, 0.005)]))
        bl.append(body("cap_2", "black", [_zcyl(0.030, y - sy * 0.012, ztop, ztop + 0.013, 0.005)]))
        bl.append(body("mosfets", "black", [box((0.0, y - sy * 0.005, ztop + 0.0025), (0.040, 0.012, 0.005))]))
        P.append(part("motor_driver_%d" % (k + 1), "electronics", "base_link", bl, mass=0.05,
                      note="Cytron MDD10A dual 10 A motor driver, 84.5 x 62 mm (one per side, 2 motors each)"))
    P.append(part("estop_relay", "electronics", "base_link", [
        body("relay", "black", [box((-0.11, -0.05, Z_BT + 0.0125), (0.028, 0.026, 0.025))]),
    ], mass=0.03, note="12 V 30 A automotive relay: E-stop opens its coil and cuts motor power"))
    P.append(part("fuse_holder", "electronics", "base_link",
                  [body("fuse_holder", "black", [box((-0.12, 0, Z_BT + 0.0075), (0.030, 0.015, 0.015))])],
                  mass=0.01, note="Inline blade-fuse holder on the battery positive"))

    # ===== electronics + sensors on the top deck =====
    bl, ztop = _pcb_on_standoffs(-0.09, 0.07, 0.085, 0.056, 0.0035, Z_TT, 0.005, 0.0016, "pcb_green")
    bl.append(body("active_cooler", "heatsink", [box((-0.085, 0.07, ztop + 0.006), (0.040, 0.040, 0.012))]))
    bl.append(body("usb_eth_ports", "steel", [box((-0.1225, 0.07, ztop + 0.008), (0.020, 0.050, 0.016))]))
    P.append(part("raspberry_pi_5", "electronics", "base_link", bl, mass=0.075,
                  note="Raspberry Pi 5 with active cooler: ROS 2, SLAM, Nav2"))

    bl, ztop = _pcb_on_standoffs(-0.09, -0.07, 0.052, 0.028, 0.004, Z_TT, 0.005, 0.0016, "pcb_black")
    bl.append(body("rf_shield", "steel", [box((-0.075, -0.07, ztop + 0.0015), (0.018, 0.025, 0.003))]))
    P.append(part("esp32_controller", "electronics", "base_link", bl, mass=0.012,
                  note="ESP32: encoder reading, 4 wheel PI loops, micro-ROS link to the Pi"))

    P.append(part("buck_converter", "electronics", "base_link", [
        body("pcb", "pcb_blue", [box((0.11, -0.04, Z_TT + 0.0008), (0.060, 0.030, 0.0016))]),
        body("inductor", "black", [_zcyl(0.10, -0.04, Z_TT + 0.0016, Z_TT + 0.0096, 0.007)]),
        body("cap_1", "black", [_zcyl(0.125, -0.032, Z_TT + 0.0016, Z_TT + 0.0116, 0.004)]),
        body("cap_2", "black", [_zcyl(0.125, -0.048, Z_TT + 0.0016, Z_TT + 0.0116, 0.004)]),
    ], mass=0.03, note="12 V to 5.1 V / 5 A buck converter for the Raspberry Pi"))

    P.append(part("power_switch", "electronics", "base_link", [
        body("switch_body", "black", [box((0.11, 0.06, Z_TT + 0.006), (0.020, 0.015, 0.012))]),
        body("lever", "steel", [_zcyl(0.11, 0.06, Z_TT + 0.012, Z_TT + 0.024, 0.0015)]),
    ], mass=0.02, note="Main power toggle switch"))

    P.append(part("emergency_stop", "electronics", "base_link", [
        body("estop_base", "estop_yellow", [_zcyl(-0.14, 0.0, Z_TT, Z_TT + 0.020, 0.022)]),
        body("estop_button", "estop_red", [_zcyl(-0.14, 0.0, Z_TT + 0.020, Z_TT + 0.032, 0.020)]),
    ], mass=0.06, note="Latching emergency-stop button that cuts motor power"))

    P.append(part("imu", "sensor", "base_link",
                  [body("imu_pcb", "pcb_purple", [box((0.05, 0.0, Z_TT + 0.0008), (0.025, 0.018, 0.0016))])],
                  mass=0.003, note="6-axis IMU near the rotation centre"))

    P.append(part("lidar_mount", "structure", "base_link",
                  [body("lidar_mount", "plastic", [_zcyl(0, 0, Z_TT, Z_TT + 0.030, 0.025)])],
                  mass=0.03, note="3D-printed riser so the scan plane clears all deck parts"))
    P.append(part("lidar", "sensor", "base_link", [
        body("lidar_base", "black", [box((0, 0, Z_TT + 0.030 + 0.010), (0.0556, 0.0556, 0.020))]),
        body("lidar_turret", "black", [_zcyl(0, 0, Z_TT + 0.050, Z_TT + 0.0713, 0.026)]),
    ], mass=0.11, note="Slamtec RPLIDAR C1: 360 deg, 12 m, 10 Hz, 0.72 deg, 5 V 230 mA, 55.6 x 55.6 x 41.3 mm"))

    P.append(part("status_led", "electronics", "base_link",
                  [body("led_bar", "led", [box((0.165, 0, Z_TT + 0.003), (0.010, 0.080, 0.006))])],
                  mass=0.01, note="Front status LED bar (also marks the front)"))

    # ===== not modelled in CAD =====
    P.append(part("wiring_fasteners", "allowance", "base_link", [], mass=0.30, origin=(0, 0, 0.06),
                  note="Cables, connectors, screws: lumped allowance (analysis only)"))
    return P


LIDAR_SCAN_Z = Z_TT + 0.062          # approximate scan plane height (m), middle of the C1 turret
