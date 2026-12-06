"""Plain-Python helpers for the mission runner (no ROS imports, so they are easy to test)."""
import csv
import math
import os


def wrap(angle):
    """Wrap an angle to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


class LegTracker:
    """Adds up how far the robot drove and how much it turned during one trip."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.last = None
        self.path = 0.0       # metres driven
        self.rotation = 0.0   # radians turned (always counted as positive)

    def update(self, x, y, yaw):
        if self.last is not None:
            lx, ly, lyaw = self.last
            self.path += math.hypot(x - lx, y - ly)
            self.rotation += abs(wrap(yaw - lyaw))
        self.last = (x, y, yaw)


CSV_FIELDS = ['wall_time', 'mode', 'leg', 'status', 'time_s', 'path_m',
              'rotation_deg', 'pos_error_cm', 'yaw_error_deg',
              'sim', 'true_pos_error_cm', 'true_yaw_error_deg', 'localisation_error_cm']


def append_row(csv_path, row):
    """Append one trip. Never mixes column layouts: a file with another header is left alone
    and the row goes to <name>_new.csv instead. Returns the path written."""
    os.makedirs(os.path.dirname(csv_path), exist_ok=True)
    if os.path.exists(csv_path):
        with open(csv_path, newline='') as f:
            header = next(csv.reader(f), None)
        if header is not None and header != CSV_FIELDS:
            root, ext = os.path.splitext(csv_path)
            return append_row(root + '_new' + ext, row)
    new_file = not os.path.exists(csv_path)
    with open(csv_path, 'a', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=CSV_FIELDS)
        if new_file:
            writer.writeheader()
        writer.writerow({k: row.get(k, '') for k in CSV_FIELDS})
    return csv_path
