import math


class OmniKinematics:
    """X-layout omni robot: 4 wheels at 45 degrees.
    Wheel order: [front-left, front-right, rear-left, rear-right]."""

    def __init__(self, wheel_radius=0.05, half_length=0.15, half_width=0.15):
        self.r = wheel_radius
        self.d = math.hypot(half_length, half_width)   # centre-to-wheel distance
        self.s = 1.0 / math.sqrt(2.0)                  # cos 45 degrees

    def inverse(self, vx, vy, w):
        """robot velocity (m/s, m/s, rad/s) -> wheel speeds (rad/s)"""
        r, d, s = self.r, self.d, self.s
        return [
            ((vx - vy) * s - d * w) / r,
            ((vx + vy) * s + d * w) / r,
            ((vx + vy) * s - d * w) / r,
            ((vx - vy) * s + d * w) / r,
        ]

    def forward(self, ws):
        """wheel speeds (rad/s) -> robot velocity (vx, vy, w)"""
        r, d, s = self.r, self.d, self.s
        v1, v2, v3, v4 = [x * r for x in ws]
        vx = (v1 + v2 + v3 + v4) / (4.0 * s)
        vy = (-v1 + v2 + v3 - v4) / (4.0 * s)
        w = (-v1 + v2 - v3 + v4) / (4.0 * d)
        return vx, vy, w

    @staticmethod
    def scale(ws, max_w):
        """shrink all wheels by the same factor if any exceeds max_w"""
        m = max(abs(x) for x in ws)
        if m > max_w:
            f = max_w / m
            return [x * f for x in ws]
        return list(ws)

class WheelOdometry:
    """Dead reckoning from measured wheel speeds (no ROS imports, so it is unit-testable).

    Integrates the body twist from OmniKinematics.forward() with the midpoint heading,
    which is exact for constant-speed arcs to second order.
    """

    WHEEL_ORDER = ('wheel_fl_joint', 'wheel_fr_joint', 'wheel_rl_joint', 'wheel_rr_joint')

    def __init__(self, kinematics):
        self.kin = kinematics
        self.reset()

    def reset(self):
        self.x = self.y = self.th = 0.0
        self.vx = self.vy = self.w = 0.0
        self.t = None

    def wheel_speeds(self, names, velocities):
        """Pick the four wheel speeds out of a JointState-style (names, velocities) pair."""
        lookup = dict(zip(names, velocities))
        try:
            return [float(lookup[n]) for n in self.WHEEL_ORDER]
        except KeyError:
            return None

    def update(self, t, ws):
        """t: time in seconds, ws: [fl, fr, rl, rr] wheel speeds in rad/s."""
        self.vx, self.vy, self.w = self.kin.forward(ws)
        if self.t is None:
            self.t = t
            return
        dt = t - self.t
        self.t = t
        if dt <= 0.0 or dt > 0.5:          # out-of-order or a long gap: do not integrate
            return
        th_mid = self.th + 0.5 * self.w * dt
        c, s = math.cos(th_mid), math.sin(th_mid)
        self.x += (self.vx * c - self.vy * s) * dt
        self.y += (self.vx * s + self.vy * c) * dt
        self.th = math.atan2(math.sin(self.th + self.w * dt), math.cos(self.th + self.w * dt))
