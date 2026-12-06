"""Summarise mission results: one row per (simulation, mode), with spread and 95 % confidence.

  python3 summarize_results.py              # ~/omni_ws/results/missions_v2.csv (or missions.csv)
  python3 summarize_results.py other.csv

Columns: mean +- standard deviation and [95 % confidence interval of the mean] (Student t).
"TRUE error" = distance between where the robot really stopped (Gazebo) and the goal.
"Belief error" = the same distance measured with the robot's own SLAM pose (old files: only this).
A trip that started on its own goal (path < 0.5 m) is ignored: it measures nothing.
"""
import csv
import math
import os
import statistics
import sys

# two-sided 95 % Student-t critical values, df = 1..30
T95 = [12.706, 4.303, 3.182, 2.776, 2.571, 2.447, 2.365, 2.306, 2.262, 2.228, 2.201, 2.179, 2.160,
       2.145, 2.131, 2.120, 2.110, 2.101, 2.093, 2.086, 2.080, 2.074, 2.069, 2.064, 2.060, 2.056,
       2.052, 2.048, 2.045, 2.042]

results = os.path.expanduser('~/omni_ws/results')
default = os.path.join(results, 'missions_v2.csv')
if not os.path.exists(default):
    default = os.path.join(results, 'missions.csv')
path = sys.argv[1] if len(sys.argv) > 1 else default
if not os.path.exists(path):
    sys.exit(f'No results file at {path} - run: ros2 run omni_robot mission deliver')


def num(text):
    try:
        v = float(text)
        return None if math.isnan(v) else v
    except (TypeError, ValueError):
        return None


def stats(vals):
    vals = [v for v in vals if v is not None]
    n = len(vals)
    if n == 0:
        return '-'
    m = statistics.mean(vals)
    if n == 1:
        return f'{m:.1f} (n=1)'
    sd = statistics.stdev(vals)
    h = (T95[n - 2] if n - 1 <= len(T95) else 1.96) * sd / math.sqrt(n)
    return f'{m:.1f} +- {sd:.1f} [{m - h:.1f}, {m + h:.1f}]'


groups = {}
for row in csv.DictReader(open(path)):
    if (num(row.get('path_m')) or 0.0) < 0.5:
        continue
    key = (row.get('sim') or 'velocity', row['mode'])
    groups.setdefault(key, []).append(row)

cols = [('time_s', 'Time (s)'), ('path_m', 'Path (m)'), ('rotation_deg', 'Turning (deg)'),
        ('true_pos_error_cm', 'TRUE position error (cm)'),
        ('true_yaw_error_deg', 'TRUE heading error (deg)'),
        ('pos_error_cm', 'Belief position error (cm)'),
        ('localisation_error_cm', 'Localisation error (cm)')]
header = ['Simulation', 'Mode', 'Succeeded'] + [c[1] for c in cols]
table = [header]
for (sim, mode), rows in sorted(groups.items()):
    ok_rows = [r for r in rows if r['status'] == 'succeeded']
    line = [sim, mode, f'{len(ok_rows)}/{len(rows)}']
    for key, _ in cols:
        line.append(stats([num(r.get(key)) for r in ok_rows]))
    table.append(line)

for r in table:
    print(' | '.join(r))
out = os.path.join(os.path.dirname(path), 'summary_v2.md')
with open(out, 'w') as f:
    f.write('| ' + ' | '.join(header) + ' |\n')
    f.write('|' + '|'.join(['---'] * len(header)) + '|\n')
    for r in table[1:]:
        f.write('| ' + ' | '.join(r) + ' |\n')
    f.write('\nmean +- standard deviation [95 % confidence interval of the mean];'
            ' successful trips only.\n')
print(f'\nSaved {out}')
