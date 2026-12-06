# cad: from one design file to CAD, sizing and the simulated robot

Everything about the physical robot starts from one file, `OmniBot/omni_spec.py`
(dimensions, parts, masses). The same file is read by Fusion 360 and by plain Python, so the
CAD model, the mass properties, the electrical sizing and the Gazebo robot cannot drift apart.

```
omni_spec.py ──► OmniBot.py (Fusion 360)   builds the assembly, checks it, exports STEP / f3d / images
      │
      ├──► analysis/mass_props.py           mass, centre of mass, inertia, overlap check, tip-over
      │          │                          (writes OmniBot/expected.json for the Fusion check)
      │          ▼
      ├──► analysis/electrical.py           gear-ratio study, torque/speed/current, battery, fuse, wires
      │          │
      │          ▼
      └──► analysis/ros_export.py           URDF (urdf/omni_robot.urdf.xacro) + STL meshes (meshes/)
                                            analysis/check_urdf.py checks the result without ROS
```

## The model

33 components, 209 bodies, 5.74 kg: 360 mm octagon chassis (4 mm + 3 mm aluminium),
four 100 mm double-row omni wheels at 45° (16 rubber rollers each, on 2.4 mm steel axle pins
held by wedge lugs in the hub), Pololu 37D 30:1 gearmotors with encoders on L-brackets and
cradles, 3S 5000 mAh LiPo, two Cytron MDD10A drivers, fuse, E-stop relay, Raspberry Pi 5, ESP32,
5 V buck converter, power switch, E-stop button, IMU, RPLIDAR C1 on a riser, front status LED.

Checked in Fusion 360 (the script prints this): all 32 components within 0.32 % volume and
0.35 mm centre of mass of the analysis model, 0 interferences, 4 wheel joints.

![preview](analysis/out/preview_3d.png)
![wheel](analysis/out/wheel_closeup.png)

## Key numbers

| | |
|---|---|
| Mass / centre of gravity | 5.74 kg, 57 mm above the floor, within 4 mm of the centre |
| Tip-over | only above ~25 m/s² (navigation uses ≤ 1.5 m/s²) |
| Motor | Pololu 37D 30:1, 330 rpm, 14 kg·cm stall; peak need 0.38 N·m → safety factor 3.1 at 10.5 V |
| Why 30:1 | 50:1 and 70:1 cannot reach the 19.6 rad/s the busiest wheel needs on a low battery; higher ratios also multiply the rotor inertia by N² |
| Runtime | ~1.9 h driving 60 % of the time, ~4.2 h standing (55.5 Wh, 80 % usable) |
| Currents | 8.2 A battery peak, 15 A main fuse, 16 AWG main wiring |
| Encoder | 1920 counts per wheel turn = 0.16 mm of travel per count |
| Motor model for simulation | 2.88 rad/s per V, time constant 0.37 s with payload (old report: 0.15 s) |

Assumptions (in `electrical.py`): 3 kg payload, 1 m/s² acceleration, rolling resistance 0.04,
rotor inertia 4e-6 kg·m² (not published by Pololu), driving 60 % of the time.

![motor selection](analysis/out/motor_selection.png)

## Re-running after a design change

```bash
# 1. edit OmniBot/omni_spec.py
python3 analysis/mass_props.py      # mass properties + overlap check + expected.json
python3 analysis/electrical.py      # sizing (reads mass_props.json)
python3 analysis/ros_export.py      # URDF + meshes into the ROS package
python3 analysis/check_urdf.py ..   # offline URDF check (both drive modes)
# 2. Fusion 360: Shift+S -> OmniBot -> Run  (rebuilds the CAD and compares it with expected.json)
```

Needs numpy, scipy, matplotlib and lxml. Fusion needs nothing extra.
