"""
Phase 4: generate the ROS robot description from the Fusion-verified CAD spec.

Writes into the omni_robot ROS package (path given as argument):
  meshes/base_<colour>.stl, meshes/wheel_<colour>.stl
  urdf/omni_robot.urdf.xacro

Frames are kept identical to the original package so kinematics.py stays valid:
  base_link at wheel-axle height (0.05 m), x forward; wheel frames: y = axle (outward), x tangential.
Masses / inertias come from out/mass_props.json, motor numbers from out/electrical.json.
"""
import os, sys, json, math
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "OmniBot"))
import omni_spec as S
import meshing as M

# default: the repository this file lives in (cad/analysis/ -> repo root)
PKG = sys.argv[1] if len(sys.argv) > 1 else os.path.normpath(os.path.join(HERE, "..", ".."))
MESH_DIR = os.path.join(PKG, "meshes")
os.makedirs(MESH_DIR, exist_ok=True)
mp = json.load(open(os.path.join(HERE, "out", "mass_props.json")))
el = json.load(open(os.path.join(HERE, "out", "electrical.json")))
src = open(os.path.join(HERE, "mass_props.py")).read().split(
    "# ---------------------------------------------------------------- per-body sampling")[0]
_ns = {"__file__": os.path.join(HERE, "mass_props.py")}
exec(src, _ns)
shape_inside = _ns["shape_inside"]

ZC = S.ZC
parts = S.build_parts()
URDF_WHEELS = {  # URDF name: (CAD name, x, y, yaw, axis sign) - same as the original package
    "fl": ("FL", 0.15, 0.15, -math.pi / 4, 1),
    "fr": ("FR", 0.15, -0.15, -3 * math.pi / 4, -1),
    "rl": ("RL", -0.15, 0.15, math.pi / 4, 1),
    "rr": ("RR", -0.15, -0.15, 3 * math.pi / 4, -1),
}


def R_of(p):
    return np.array(p["axes"]).T


def body_mesh(p, b):
    """Mesh of one body in its part's local frame (plates get real holes, other cuts ignored)."""
    if len(b["add"]) == 1 and b["add"][0]["k"] == "oct" and b["cut"]:
        return M.plate_with_holes(b["add"][0], b["cut"])
    Vs, Fs, off = [], [], 0
    for sh in b["add"]:
        V, F = M.prim_mesh(sh, 32, inside_fn=shape_inside)
        Vs.append(V)
        Fs += [(a + off, c + off, d + off) for a, c, d in F]
        off += len(V)
    return np.vstack(Vs), Fs


def collect(groups, key, V, F):
    g = groups.setdefault(key, [[], [], 0])
    g[0].append(V)
    g[1] += [(a + g[2], b + g[2], c + g[2]) for a, b, c in F]
    g[2] += len(V)


# ---------------------------------------------------------------- base_link meshes (base frame)
base_groups = {}
for p in parts:
    if p["link"] != "base_link" or not p["bodies"]:
        continue
    for b in p["bodies"]:
        V, F = body_mesh(p, b)
        W = V @ R_of(p).T + np.array(p["origin"]) - np.array([0, 0, ZC])
        collect(base_groups, b["color"], W, F)
for col, (Vs, F, _) in base_groups.items():
    M.write_stl(os.path.join(MESH_DIR, "base_%s.stl" % col), np.vstack(Vs), F, "base_" + col)

# ---------------------------------------------------------------- wheel meshes (URDF wheel frame)
P_CAD2URDF = np.array([[0, 1, 0], [0, 0, 1], [1, 0, 0]], float)   # u = P c : (x_u, y_u, z_u) = (y_c, z_c, x_c)
wheel = next(p for p in parts if p["name"] == "wheel_FL")
wheel_groups = {}
for b in wheel["bodies"]:
    V, F = body_mesh(wheel, b)
    collect(wheel_groups, b["color"], V @ P_CAD2URDF.T, F)
for col, (Vs, F, _) in wheel_groups.items():
    M.write_stl(os.path.join(MESH_DIR, "wheel_%s.stl" % col), np.vstack(Vs), F, "wheel_" + col)

# ---------------------------------------------------------------- inertial properties
bl = mp["links"]["base_link"]
base_com = np.array(bl["com_world"]) - np.array([0, 0, ZC])
base_I = np.array(bl["inertia_about_com_world"])
wl = mp["links"]["wheel_FL"]
_, wx, wy, wyaw, _ = URDF_WHEELS["fl"]
Rw = np.array([[math.cos(wyaw), -math.sin(wyaw), 0], [math.sin(wyaw), math.cos(wyaw), 0], [0, 0, 1]])
wheel_com = Rw.T @ (np.array(wl["com_world"]) - np.array([wx, wy, ZC]))
wheel_I = Rw.T @ np.array(wl["inertia_about_com_world"]) @ Rw
rotor_reflected = el["assumptions"]["rotor_inertia"] * el["chosen_ratio"] ** 2
wheel_I_sim = wheel_I.copy()
# motor rotor felt through the gearbox spins with the wheel: add it as a thin disc (J about the axle,
# J/2 about the two cross axes) so the inertia stays physically valid (triangle inequality)
wheel_I_sim[1, 1] += rotor_reflected
wheel_I_sim[0, 0] += rotor_reflected / 2
wheel_I_sim[2, 2] += rotor_reflected / 2


def inertia_xml(m, c, I, indent):
    s = " " * indent
    return ('%s<inertial>\n%s  <origin xyz="%.5f %.5f %.5f" rpy="0 0 0"/>\n%s  <mass value="%.4f"/>\n'
            '%s  <inertia ixx="%.6g" ixy="%.6g" ixz="%.6g" iyy="%.6g" iyz="%.6g" izz="%.6g"/>\n%s</inertial>') % (
        s, s, c[0], c[1], c[2], s, m, s, I[0, 0], I[0, 1], I[0, 2], I[1, 1], I[1, 2], I[2, 2], s)


mot = el["sim_motor_model"]
w_max = mot["max_wheel_speed_rad_s"]
T_max = round(el["gear_ratio_study"][str(el["chosen_ratio"])]["stall_Nm"] * el["assumptions"]["v_batt_min"] / 12.0, 3)
lidar_z = S.LIDAR_SCAN_Z - ZC
imu_xyz = (0.05, 0.0, S.Z_TT + 0.0016 - ZC)

# ---------------------------------------------------------------- URDF (xacro)
mat = "\n".join('  <material name="%s"><color rgba="%.3f %.3f %.3f 1"/></material>' % (k, *(np.array(v) / 255.0))
                for k, v in S.PALETTE.items() if k in base_groups or k in wheel_groups)
base_vis = "\n".join(
    '    <visual name="%s">\n      <geometry><mesh filename="file://${mesh_dir}/base_%s.stl"/></geometry>\n'
    '      <material name="%s"/>\n    </visual>' % (k, k, k) for k in base_groups)
wheel_vis = "\n".join(
    '      <visual name="%s">\n        <geometry><mesh filename="file://${mesh_dir}/wheel_%s.stl"/></geometry>\n'
    '        <material name="%s"/>\n      </visual>' % (k, k, k) for k in wheel_groups)
z_bot, z_top = S.Z_BOT - ZC, S.Z_TT - ZC

xml = f'''<?xml version="1.0"?>
<!--
  omni_robot: GENERATED from the Fusion 360 CAD model (omni_cad/analysis/ros_export.py). Edit the CAD
  spec and regenerate instead of editing this file.

  CAD: 33 components, {mp["total_mass_kg"]:.2f} kg, checked in Fusion (volumes within 0.32 %, COM within 0.35 mm).
  Frames are unchanged from the original package: base_link at wheel-axle height, +x forward,
  wheel frames with y = axle (outward) and x = rolling direction, so kinematics.py is still valid.

  drive_mode:=wheels   (default) the four wheels drive the robot through friction:
                       each wheel slides along its axle (mu, fdir1 = axle) and grips along its
                       rolling direction (mu2), which is what the free rollers do.
                       Each wheel joint has a torque-limited PI speed loop, like the real ESP32 loops.
  drive_mode:=velocity (old behaviour, fallback) the base is moved by VelocityControl and the wheels
                       only spin for show.
-->
<robot name="omni_robot" xmlns:xacro="http://www.ros.org/wiki/xacro">

  <xacro:arg name="drive_mode" default="wheels"/>
  <xacro:property name="drive_mode" value="$(arg drive_mode)"/>
  <xacro:property name="mesh_dir" value="$(find omni_robot)/meshes"/>

  <!-- keep equal to kinematics.py -->
  <xacro:property name="wheel_radius" value="{S.WHEEL_R}"/>

  <!-- motor + gearbox: Pololu 37D 30:1 at the lowest battery voltage (10.5 V) -->
  <xacro:property name="motor_torque_max" value="{T_max}"/>      <!-- N m at the wheel -->
  <xacro:property name="wheel_kp" value="0.30"/>                  <!-- N m per rad/s -->
  <xacro:property name="wheel_ki" value="3.0"/>
  <!-- omni wheel friction: rubber rollers on the floor -->
  <xacro:property name="mu_rolling" value="0.9"/>                 <!-- along the rolling direction -->
  <xacro:property name="mu_axle" value="0.03"/>                   <!-- along the axle: rollers spin freely -->

{mat}

  <!-- ========================= base_link (everything that does not spin) ========================= -->
  <link name="base_link">
{base_vis}
    <collision name="chassis">
      <origin xyz="0 0 {(z_bot + z_top) / 2:.4f}" rpy="0 0 0"/>
      <geometry><cylinder radius="0.18" length="{z_top - z_bot:.4f}"/></geometry>
    </collision>
    <collision name="lidar">
      <origin xyz="0 0 {S.Z_TT + 0.030 + 0.0207 - ZC:.4f}" rpy="0 0 0"/>
      <geometry><box size="0.056 0.056 0.0413"/></geometry>
    </collision>
{inertia_xml(bl["mass"], base_com, base_I, 4)}
  </link>

  <xacro:macro name="omni_wheel" params="name x y yaw sign">
    <link name="wheel_${{name}}_link">
{wheel_vis}
      <!-- Wheel contact: a sphere = one smooth contact point, like the barrel rollers.
           Left unnamed on purpose: the URDF->SDF converter only applies <gazebo reference> friction
           to collisions whose name contains the link name (default: wheel_xx_link_collision).
           v2.0 named it "contact" -> friction silently dropped -> isotropic grip (robot moved 1/2).
           v2.1 wrote it as a raw SDF blob -> the converter dropped the collision -> no contact. -->
      <collision>
        <geometry><sphere radius="${{wheel_radius}}"/></geometry>
      </collision>
{inertia_xml(wl["mass"], wheel_com, wheel_I_sim, 6)}
    </link>
    <joint name="wheel_${{name}}_joint" type="continuous">
      <parent link="base_link"/>
      <child link="wheel_${{name}}_link"/>
      <origin xyz="${{x}} ${{y}} 0" rpy="0 0 ${{yaw}}"/>
      <axis xyz="0 ${{sign}} 0"/>
    </joint>

    <xacro:if value="${{drive_mode == 'wheels'}}">
      <!-- omni wheel friction. fdir1 = the axle (wheel y axis, collision frame; it does not change
           as the wheel turns). Along the axle (mu1): low, the rollers spin freely.
           Rolling direction (mu2): rubber grip. -->
      <gazebo reference="wheel_${{name}}_link">
        <mu1>${{mu_axle}}</mu1>
        <mu2>${{mu_rolling}}</mu2>
        <fdir1>0 1 0</fdir1>
      </gazebo>
      <gazebo>
        <plugin filename="gz-sim-joint-controller-system" name="gz::sim::systems::JointController">
          <joint_name>wheel_${{name}}_joint</joint_name>
          <topic>/model/omni_robot/joint/wheel_${{name}}_joint/cmd_vel</topic>
          <use_force_commands>true</use_force_commands>
          <p_gain>${{wheel_kp}}</p_gain>
          <i_gain>${{wheel_ki}}</i_gain>
          <d_gain>0.0</d_gain>
          <i_max>${{motor_torque_max}}</i_max>
          <i_min>${{-motor_torque_max}}</i_min>
          <cmd_max>${{motor_torque_max}}</cmd_max>
          <cmd_min>${{-motor_torque_max}}</cmd_min>
        </plugin>
      </gazebo>
    </xacro:if>
    <xacro:if value="${{drive_mode == 'velocity'}}">
      <gazebo reference="wheel_${{name}}_link">
        <mu1>0.0</mu1>
        <mu2>0.0</mu2>
      </gazebo>
      <gazebo>
        <plugin filename="gz-sim-joint-controller-system" name="gz::sim::systems::JointController">
          <joint_name>wheel_${{name}}_joint</joint_name>
          <topic>/model/omni_robot/joint/wheel_${{name}}_joint/cmd_vel</topic>
        </plugin>
      </gazebo>
    </xacro:if>
  </xacro:macro>

  <!-- X layout, same frames and signs as the original package -->
'''
for n, (cad, x, y, yaw, sign) in URDF_WHEELS.items():
    xml += '  <xacro:omni_wheel name="%s" x="%.4f" y="%.4f" yaw="%.10f" sign="%d"/>\n' % (n, x, y, yaw, sign)

xml += f'''
  <!-- ========================= sensors ========================= -->
  <!-- RPLIDAR C1: scan plane {lidar_z:.3f} m above base_link ({S.LIDAR_SCAN_Z:.3f} m above the floor) -->
  <link name="lidar_link"/>
  <joint name="lidar_joint" type="fixed">
    <parent link="base_link"/>
    <child link="lidar_link"/>
    <origin xyz="0 0 {lidar_z:.4f}" rpy="0 0 0"/>
  </joint>

  <link name="imu_link"/>
  <joint name="imu_joint" type="fixed">
    <parent link="base_link"/>
    <child link="imu_link"/>
    <origin xyz="{imu_xyz[0]:.4f} {imu_xyz[1]:.4f} {imu_xyz[2]:.4f}" rpy="0 0 0"/>
  </joint>

  <!-- ========================= Gazebo systems ========================= -->
  <gazebo>
    <!-- ground truth (world pose of the robot): used only to score the results, never by the robot -->
    <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
      <odom_frame>odom</odom_frame>
      <robot_base_frame>base_link</robot_base_frame>
      <dimensions>2</dimensions>
      <odom_publish_frequency>50</odom_publish_frequency>
    </plugin>
    <plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher"/>
  </gazebo>
  <xacro:if value="${{drive_mode == 'velocity'}}">
    <gazebo>
      <plugin filename="gz-sim-velocity-control-system" name="gz::sim::systems::VelocityControl"/>
    </gazebo>
  </xacro:if>

  <gazebo reference="lidar_link">
    <sensor name="lidar" type="gpu_lidar">
      <gz_frame_id>lidar_link</gz_frame_id>
      <topic>/scan</topic>
      <update_rate>10</update_rate>
      <always_on>true</always_on>
      <visualize>false</visualize>
      <lidar>
        <scan>
          <horizontal>
            <!-- C1: 0.72 deg resolution at 10 Hz = 500 points per turn -->
            <samples>500</samples>
            <resolution>1</resolution>
            <min_angle>-3.14159</min_angle>
            <max_angle>3.14159</max_angle>
          </horizontal>
        </scan>
        <range>
          <min>0.05</min>
          <max>12.0</max>
          <resolution>0.015</resolution>
        </range>
        <noise>
          <!-- datasheet accuracy +-30 mm, taken as about 2 sigma -->
          <type>gaussian</type>
          <mean>0.0</mean>
          <stddev>0.015</stddev>
        </noise>
      </lidar>
    </sensor>
  </gazebo>

  <gazebo reference="imu_link">
    <sensor name="imu" type="imu">
      <gz_frame_id>imu_link</gz_frame_id>
      <topic>/imu</topic>
      <update_rate>100</update_rate>
      <always_on>true</always_on>
      <imu>
        <angular_velocity>
          <x><noise type="gaussian"><mean>0.0</mean><stddev>0.0005</stddev><bias_mean>0.0002</bias_mean></noise></x>
          <y><noise type="gaussian"><mean>0.0</mean><stddev>0.0005</stddev><bias_mean>0.0002</bias_mean></noise></y>
          <z><noise type="gaussian"><mean>0.0</mean><stddev>0.0005</stddev><bias_mean>0.0002</bias_mean></noise></z>
        </angular_velocity>
        <linear_acceleration>
          <x><noise type="gaussian"><mean>0.0</mean><stddev>0.017</stddev></noise></x>
          <y><noise type="gaussian"><mean>0.0</mean><stddev>0.017</stddev></noise></y>
          <z><noise type="gaussian"><mean>0.0</mean><stddev>0.017</stddev></noise></z>
        </linear_acceleration>
      </imu>
    </sensor>
  </gazebo>

</robot>
'''
open(os.path.join(PKG, "urdf", "omni_robot.urdf.xacro"), "w").write(xml)

info = dict(base_mass=bl["mass"], base_com=base_com.tolist(), wheel_mass=wl["mass"], wheel_com=wheel_com.tolist(),
            wheel_I_axle_cad=float(wheel_I[1, 1]), rotor_reflected=rotor_reflected, wheel_I_axle_sim=float(wheel_I_sim[1, 1]),
            torque_max=T_max, max_wheel_speed=w_max, lidar_z=lidar_z,
            meshes={**{"base_" + k: len(v[1]) for k, v in base_groups.items()},
                    **{"wheel_" + k: len(v[1]) for k, v in wheel_groups.items()}})
json.dump(info, open(os.path.join(HERE, "out", "ros_export.json"), "w"), indent=2)
print(json.dumps(info, indent=1))
