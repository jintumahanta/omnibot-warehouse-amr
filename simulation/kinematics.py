import numpy as np

# X-layout omni robot (square, like the video)
R = 0.05                # wheel radius (m)
L = 0.15                # half length (m)
W = 0.15                # half width (m)
D = np.hypot(L, W)      # centre-to-wheel distance
S = 1 / np.sqrt(2)      # cos 45 degrees

def wheel_speeds(vx, vy, w):
    """vx forward, vy left (m/s), w counter-clockwise (rad/s)
    returns rad/s: [front-left, front-right, rear-left, rear-right]"""
    return np.array([
        (vx - vy) * S - D * w,   # front-left
        (vx + vy) * S + D * w,   # front-right
        (vx + vy) * S - D * w,   # rear-left
        (vx - vy) * S + D * w,   # rear-right
    ]) / R

def body_velocity(ws):
    """wheel speeds (rad/s) -> (vx, vy, w)"""
    v1, v2, v3, v4 = ws * R
    vx = (v1 + v2 + v3 + v4) / (4 * S)
    vy = (-v1 + v2 + v3 - v4) / (4 * S)
    w  = (-v1 + v2 - v3 + v4) / (4 * D)
    return vx, vy, w

def clip_wheels(ws, max_w):
    return np.clip(ws, -max_w, max_w)

def scale_wheels(ws, max_w):
    m = np.max(np.abs(ws))
    return ws * (max_w / m) if m > max_w else ws

if __name__ == "__main__":
    print("Forward :", wheel_speeds(1, 0, 0))
    print("Sideways:", wheel_speeds(0, 1, 0))
    print("Rotate  :", wheel_speeds(0, 0, 1))
