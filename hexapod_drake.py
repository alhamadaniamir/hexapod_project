import time

import numpy as np

from pydrake.all import (
    AddMultibodyPlantSceneGraph,
    Cylinder,
    DiagramBuilder,
    MeshcatVisualizer,
    Parser,
    PdControllerGains,
    Rgba,
    RigidTransform,
    RollPitchYaw,
    RotationMatrix,
    Simulator,
    SpatialVelocity,
    Sphere,
    StartMeshcat,
)

# ---------------------------------------------------------------------------
# Hexapod geometry & gait settings (meters, radians)
# 6-way radial star layout (0, 60, 120, 180, 240, 300 deg) matching the CAD design.
# ---------------------------------------------------------------------------
DEFAULT_BODY_HEIGHT = 0.220
BODY_MOUNT_DROP = 0.008
HIP_RADIUS = 0.125
COXA_LENGTH = 0.056
UPPER_LENGTH = 0.128
LOWER_LENGTH = 0.185
FOOT_RADIUS = 0.014
FOOT_RADIUS_FROM_BODY = 0.295

LEG_ANGLES = np.deg2rad([0.0, 60.0, 120.0, 180.0, 240.0, 300.0])
LEG_NAMES = ["front", "front_left", "rear_left", "rear", "rear_right", "front_right"]

# Joint limits (radians)
YAW_LIM = np.deg2rad(45.0)
HIP_LO, HIP_HI = np.deg2rad(-50.0), np.deg2rad(100.0)
KNEE_LO, KNEE_HI = np.deg2rad(10.0), np.deg2rad(145.0)

# Phase offsets & duty factors (higher duty = more feet overlapping on ground)
GAITS = {
    "tripod": (np.array([0.0, 0.5, 0.0, 0.5, 0.0, 0.5]), 0.58),
    "ripple": (np.array([0.0, 2 / 6, 4 / 6, 1 / 6, 3 / 6, 5 / 6]), 0.70),
    "wave": (np.array([0 / 6, 1 / 6, 2 / 6, 3 / 6, 4 / 6, 5 / 6]), 0.85),
}


def strut_xml(p0, p1, width_x, width_y, material):
    """Return a URDF <visual> box strut connecting 3D points p0 and p1 exactly."""
    p0 = np.asarray(p0, dtype=float)
    p1 = np.asarray(p1, dtype=float)
    diff = p1 - p0
    length = float(np.linalg.norm(diff))
    if length < 1e-6:
        return ""
    mid = 0.5 * (p0 + p1)
    # Build orthonormal frame whose Z axis aligns with diff
    z_axis = diff / length
    ref = np.array([1.0, 0.0, 0.0]) if abs(z_axis[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    y_axis = np.cross(z_axis, ref)
    y_axis /= np.linalg.norm(y_axis)
    x_axis = np.cross(y_axis, z_axis)
    R = np.column_stack([x_axis, y_axis, z_axis])
    rpy = RollPitchYaw(RotationMatrix(R)).vector()
    return (
        f'    <visual><origin xyz="{mid[0]:.4f} {mid[1]:.4f} {mid[2]:.4f}" '
        f'rpy="{rpy[0]:.4f} {rpy[1]:.4f} {rpy[2]:.4f}"/>'
        f'<geometry><box size="{width_x:.4f} {width_y:.4f} {length:.4f}"/></geometry>'
        f'<material name="{material}"/></visual>\n'
    )


def build_chassis_visuals():
    """Open double-deck magenta hexagonal star truss matching the reference CAD."""
    z_top = 0.026
    z_bot = -0.042
    r_in = 0.044
    r_mid = 0.088
    r_out = 0.122
    parts = []

    for z in (z_top, z_bot):
        for i in range(6):
            a0 = LEG_ANGLES[i]
            a1 = LEG_ANGLES[(i + 1) % 6]
            am = 0.5 * (a0 + a1) if i < 5 else 0.5 * (a0 + a1 + 2.0 * np.pi)
            p_in0 = [r_in * np.cos(a0), r_in * np.sin(a0), z]
            p_in1 = [r_in * np.cos(a1), r_in * np.sin(a1), z]
            p_mid0 = [r_mid * np.cos(a0), r_mid * np.sin(a0), z]
            p_mid1 = [r_mid * np.cos(a1), r_mid * np.sin(a1), z]
            p_out0 = [r_out * np.cos(a0), r_out * np.sin(a0), z]
            p_out1 = [r_out * np.cos(a1), r_out * np.sin(a1), z]
            p_notch = [0.095 * np.cos(am), 0.095 * np.sin(am), z]

            # Inner hub ring, radial spokes, and scalloped outer perimeter
            parts.append(strut_xml(p_in0, p_in1, 0.008, 0.006, "frame_pink"))
            parts.append(strut_xml(p_in0, p_out0, 0.012, 0.006, "frame_pink"))
            parts.append(strut_xml(p_mid0, p_notch, 0.008, 0.006, "frame_pink"))
            parts.append(strut_xml(p_notch, p_mid1, 0.008, 0.006, "frame_pink"))
            parts.append(strut_xml(p_out0, p_notch, 0.009, 0.006, "frame_pink"))
            parts.append(strut_xml(p_notch, p_out1, 0.009, 0.006, "frame_pink"))
            # Open lattice cross-ribs between decks
            if i < 3:
                p_opp = [r_in * np.cos(a0 + np.pi), r_in * np.sin(a0 + np.pi), z]
                parts.append(strut_xml(p_in0, p_opp, 0.007, 0.005, "frame_pink"))

    # Vertical standoffs & inner gussets connecting upper and lower decks
    for i in range(6):
        a = LEG_ANGLES[i]
        a_next = LEG_ANGLES[(i + 1) % 6]
        am = 0.5 * (a + a_next) if i < 5 else 0.5 * (a + a_next + 2.0 * np.pi)
        for rad, off in ((0.092, 0.0), (0.068, 0.0)):
            px = rad * np.cos(am + off)
            py = rad * np.sin(am + off)
            parts.append(strut_xml([px, py, z_bot], [px, py, z_top], 0.008, 0.008, "frame_pink"))
        # Flanking side plates around each hip socket
        for sgn in (-1.0, 1.0):
            ang = a + sgn * np.deg2rad(15.0)
            px, py = 0.114 * np.cos(ang), 0.114 * np.sin(ang)
            parts.append(strut_xml([px, py, z_bot], [px, py, z_top], 0.010, 0.006, "frame_pink"))

    # Subtle white nose tab on the front (+X) deck edge so orientation is easy to spot
    parts.append(
        '    <visual><origin xyz="0.112 0 0.032"/>'
        '<geometry><box size="0.016 0.022 0.004"/></geometry>'
        '<material name="screw_silver"/></visual>\n'
    )
    return "".join(parts)


def build_tibia_truss_visuals():
    """Iconic open triangular pink A-frame blade from knee (z=0) to tip (z=LOWER_LENGTH)."""
    L = LOWER_LENGTH
    w_top = 0.033
    w_tip = 0.007
    z_top = 0.018
    z_bar1 = 0.030
    z_y = 0.072
    z_mid = 0.108
    z_lo = 0.148

    def w_at(z):
        t = (z - z_top) / (L - z_top)
        return w_top + t * (w_tip - w_top)

    parts = []
    # Top ear tabs wrapping up beside the knee servo with silver pivot screws
    for sgn in (-1.0, 1.0):
        y = sgn * w_top
        parts.append(
            f'    <visual><origin xyz="0 {y:.4f} 0.004"/>'
            f'<geometry><box size="0.026 0.006 0.034"/></geometry>'
            f'<material name="frame_pink"/></visual>\n'
        )
        parts.append(
            f'    <visual><origin xyz="0 {y:.4f} 0" rpy="1.5708 0 0"/>'
            f'<geometry><cylinder radius="0.013" length="0.006"/></geometry>'
            f'<material name="frame_pink"/></visual>\n'
        )
        parts.append(
            f'    <visual><origin xyz="0 {sgn * (w_top + 0.004):.4f} 0" rpy="1.5708 0 0"/>'
            f'<geometry><cylinder radius="0.006" length="0.004"/></geometry>'
            f'<material name="screw_silver"/></visual>\n'
        )

    # Outer A-frame side rails
    parts.append(strut_xml([0, -w_top, z_top], [0, -w_tip, L], 0.008, 0.007, "frame_pink"))
    parts.append(strut_xml([0, w_top, z_top], [0, w_tip, L], 0.008, 0.007, "frame_pink"))

    # Horizontal crossbars & blunt notched tip
    for z in (z_bar1, z_mid, z_lo):
        w = w_at(z)
        parts.append(strut_xml([0, -w, z], [0, w, z], 0.007, 0.006, "frame_pink"))
    parts.append(strut_xml([0, -w_tip, L], [0, w_tip, L], 0.009, 0.006, "frame_pink"))

    # Iconic inner Y-truss, central spine, and lower V-braces
    parts.append(strut_xml([0, -w_at(z_bar1), z_bar1], [0, 0, z_y], 0.007, 0.006, "frame_pink"))
    parts.append(strut_xml([0, w_at(z_bar1), z_bar1], [0, 0, z_y], 0.007, 0.006, "frame_pink"))
    parts.append(strut_xml([0, 0, z_y], [0, 0, L - 0.004], 0.007, 0.006, "frame_pink"))
    parts.append(strut_xml([0, -w_at(z_mid), z_mid], [0, 0, z_lo], 0.007, 0.005, "frame_pink"))
    parts.append(strut_xml([0, w_at(z_mid), z_mid], [0, 0, z_lo], 0.007, 0.005, "frame_pink"))

    # Compact knee servo sitting horizontally between the top ears
    parts.append(
        '    <visual><origin xyz="0 0 0"/>'
        '<geometry><box size="0.022 0.044 0.040"/></geometry>'
        '<material name="servo_blue"/></visual>\n'
    )
    parts.append(
        '    <visual><origin xyz="0 0.024 0"/>'
        '<geometry><box size="0.024 0.008 0.042"/></geometry>'
        '<material name="servo_dark"/></visual>\n'
    )
    parts.append(
        '    <visual><origin xyz="0 -0.024 0"/>'
        '<geometry><box size="0.024 0.008 0.042"/></geometry>'
        '<material name="servo_dark"/></visual>\n'
    )
    return "".join(parts)


def build_hexapod_urdf():
    materials = """
  <material name="frame_pink"><color rgba="0.96 0.04 0.86 1.0"/></material>
  <material name="servo_blue"><color rgba="0.02 0.10 0.86 1.0"/></material>
  <material name="servo_dark"><color rgba="0.14 0.14 0.17 1.0"/></material>
  <material name="screw_silver"><color rgba="0.78 0.80 0.84 1.0"/></material>
"""
    chassis_vis = build_chassis_visuals()
    body = f"""
  <link name="chassis">
    <inertial>
      <origin xyz="0 0 0"/>
      <mass value="2.2"/>
      <inertia ixx="0.025" iyy="0.030" izz="0.042" ixy="0" ixz="0" iyz="0"/>
    </inertial>
    <collision>
      <origin xyz="0 0 -0.008"/>
      <geometry><box size="0.210 0.210 0.068"/></geometry>
    </collision>
{chassis_vis}  </link>
"""

    tibia_truss = build_tibia_truss_visuals()
    link_blocks = []
    joint_blocks = []
    joint_names = []

    for leg_name, theta in zip(LEG_NAMES, LEG_ANGLES):
        mount_x = HIP_RADIUS * np.cos(theta)
        mount_y = HIP_RADIUS * np.sin(theta)
        yaw_joint = f"{leg_name}_hip_yaw"
        hip_joint = f"{leg_name}_hip_pitch"
        knee_joint = f"{leg_name}_knee"
        joint_names.extend([yaw_joint, hip_joint, knee_joint])

        link_blocks.append(f"""
  <!-- Coxa: vertical blue servo cradled in rounded pink top/bottom brackets -->
  <link name="{leg_name}_coxa">
    <inertial><origin xyz="0.028 0 0"/><mass value="0.10"/><inertia ixx="0.00008" iyy="0.00008" izz="0.00005" ixy="0" ixz="0" iyz="0"/></inertial>
    <visual><origin xyz="0.024 0 0"/><geometry><box size="0.042 0.022 0.040"/></geometry><material name="servo_blue"/></visual>
    <visual><origin xyz="0.024 0 0.022"/><geometry><box size="0.044 0.024 0.008"/></geometry><material name="servo_dark"/></visual>
    <visual><origin xyz="0.024 0 -0.022"/><geometry><box size="0.044 0.024 0.008"/></geometry><material name="servo_dark"/></visual>
    <!-- Top and bottom pink rounded brackets -->
    <visual><origin xyz="0.028 0 0.029"/><geometry><box size="0.062 0.036 0.007"/></geometry><material name="frame_pink"/></visual>
    <visual><origin xyz="0.028 0 -0.029"/><geometry><box size="0.062 0.036 0.007"/></geometry><material name="frame_pink"/></visual>
    <visual><origin xyz="0 0 0.029"/><geometry><cylinder radius="0.018" length="0.007"/></geometry><material name="frame_pink"/></visual>
    <visual><origin xyz="0 0 -0.029"/><geometry><cylinder radius="0.018" length="0.007"/></geometry><material name="frame_pink"/></visual>
    <!-- Silver hip-yaw hub screw -->
    <visual><origin xyz="0 0 0.034"/><geometry><cylinder radius="0.006" length="0.004"/></geometry><material name="screw_silver"/></visual>
    <!-- Side ears stepping out to the hip-pitch pivot -->
    <visual><origin xyz="{COXA_LENGTH:.4f} 0.024 0" rpy="1.5708 0 0"/><geometry><cylinder radius="0.016" length="0.006"/></geometry><material name="frame_pink"/></visual>
    <visual><origin xyz="{COXA_LENGTH:.4f} -0.024 0" rpy="1.5708 0 0"/><geometry><cylinder radius="0.016" length="0.006"/></geometry><material name="frame_pink"/></visual>
  </link>

  <!-- Femur: twin horizontal blue/dark servos inside rounded pink cheek plates -->
  <link name="{leg_name}_femur">
    <inertial><origin xyz="0 0 {UPPER_LENGTH / 2:.4f}"/><mass value="0.13"/><inertia ixx="0.00032" iyy="0.00032" izz="0.00004" ixy="0" ixz="0" iyz="0"/></inertial>
    <visual><origin xyz="0 0 0.036"/><geometry><box size="0.028 0.042 0.042"/></geometry><material name="servo_blue"/></visual>
    <visual><origin xyz="0 0 0.013"/><geometry><box size="0.030 0.044 0.009"/></geometry><material name="servo_dark"/></visual>
    <visual><origin xyz="0 0 {UPPER_LENGTH - 0.036:.4f}"/><geometry><box size="0.028 0.042 0.042"/></geometry><material name="servo_blue"/></visual>
    <visual><origin xyz="0 0 {UPPER_LENGTH - 0.013:.4f}"/><geometry><box size="0.030 0.044 0.009"/></geometry><material name="servo_dark"/></visual>
    <!-- Rounded twin pink cheek plates -->
    <visual><origin xyz="0 0.025 {UPPER_LENGTH / 2:.4f}"/><geometry><box size="0.034 0.006 {UPPER_LENGTH:.4f}"/></geometry><material name="frame_pink"/></visual>
    <visual><origin xyz="0 -0.025 {UPPER_LENGTH / 2:.4f}"/><geometry><box size="0.034 0.006 {UPPER_LENGTH:.4f}"/></geometry><material name="frame_pink"/></visual>
    <visual><origin xyz="0 0.025 0" rpy="1.5708 0 0"/><geometry><cylinder radius="0.017" length="0.006"/></geometry><material name="frame_pink"/></visual>
    <visual><origin xyz="0 -0.025 0" rpy="1.5708 0 0"/><geometry><cylinder radius="0.017" length="0.006"/></geometry><material name="frame_pink"/></visual>
    <visual><origin xyz="0 0.025 {UPPER_LENGTH:.4f}" rpy="1.5708 0 0"/><geometry><cylinder radius="0.017" length="0.006"/></geometry><material name="frame_pink"/></visual>
    <visual><origin xyz="0 -0.025 {UPPER_LENGTH:.4f}" rpy="1.5708 0 0"/><geometry><cylinder radius="0.017" length="0.006"/></geometry><material name="frame_pink"/></visual>
    <!-- Small top/bottom center spacers & silver hip screw -->
    <visual><origin xyz="0.018 0 {UPPER_LENGTH / 2:.4f}"/><geometry><box size="0.006 0.052 0.018"/></geometry><material name="frame_pink"/></visual>
    <visual><origin xyz="-0.018 0 {UPPER_LENGTH / 2:.4f}"/><geometry><box size="0.006 0.052 0.018"/></geometry><material name="frame_pink"/></visual>
    <visual><origin xyz="0 0.029 0" rpy="1.5708 0 0"/><geometry><cylinder radius="0.006" length="0.004"/></geometry><material name="screw_silver"/></visual>
    <visual><origin xyz="0 -0.029 0" rpy="1.5708 0 0"/><geometry><cylinder radius="0.006" length="0.004"/></geometry><material name="screw_silver"/></visual>
  </link>

  <!-- Tibia: open triangular pink A-frame truss -->
  <link name="{leg_name}_tibia">
    <inertial><origin xyz="0 0 {LOWER_LENGTH / 2:.4f}"/><mass value="0.11"/><inertia ixx="0.00042" iyy="0.00042" izz="0.00004" ixy="0" ixz="0" iyz="0"/></inertial>
{tibia_truss}  </link>

  <!-- Foot contact tip (high friction rubber tip matching narrow A-frame point) -->
  <link name="{leg_name}_foot">
    <inertial><mass value="0.025"/><inertia ixx="0.00001" iyy="0.00001" izz="0.00001" ixy="0" ixz="0" iyz="0"/></inertial>
    <visual><geometry><sphere radius="{FOOT_RADIUS:.4f}"/></geometry><material name="frame_pink"/></visual>
    <collision>
      <geometry><sphere radius="{FOOT_RADIUS:.4f}"/></geometry>
      <drake:proximity_properties>
        <drake:mu_static value="1.6"/>
        <drake:mu_dynamic value="1.4"/>
        <drake:hunt_crossley_dissipation value="3.0"/>
      </drake:proximity_properties>
    </collision>
  </link>
""")

        joint_blocks.append(f"""
  <joint name="{yaw_joint}" type="revolute">
    <parent link="chassis"/><child link="{leg_name}_coxa"/>
    <origin xyz="{mount_x:.5f} {mount_y:.5f} {-BODY_MOUNT_DROP:.4f}" rpy="0 0 {theta:.5f}"/>
    <axis xyz="0 0 1"/><limit lower="{-YAW_LIM:.4f}" upper="{YAW_LIM:.4f}" effort="10.0" velocity="8.0"/><dynamics damping="0.15"/>
  </joint>
  <joint name="{hip_joint}" type="revolute">
    <parent link="{leg_name}_coxa"/><child link="{leg_name}_femur"/>
    <origin xyz="{COXA_LENGTH:.4f} 0 0" rpy="0 1.5708 0"/>
    <axis xyz="0 1 0"/><limit lower="{HIP_LO:.4f}" upper="{HIP_HI:.4f}" effort="14.0" velocity="8.0"/><dynamics damping="0.20"/>
  </joint>
  <joint name="{knee_joint}" type="revolute">
    <parent link="{leg_name}_femur"/><child link="{leg_name}_tibia"/>
    <origin xyz="0 0 {UPPER_LENGTH:.4f}"/>
    <axis xyz="0 1 0"/><limit lower="{KNEE_LO:.4f}" upper="{KNEE_HI:.4f}" effort="14.0" velocity="8.0"/><dynamics damping="0.20"/>
  </joint>
  <joint name="{leg_name}_foot_fixed" type="fixed">
    <parent link="{leg_name}_tibia"/><child link="{leg_name}_foot"/>
    <origin xyz="0 0 {LOWER_LENGTH:.4f}"/>
  </joint>
""")

    return f"""<robot name="hexapod" xmlns:drake="drake.mit.edu">
{materials}
{body}
{''.join(link_blocks)}
{''.join(joint_blocks)}
</robot>""", joint_names


GROUND_URDF = """
<robot name="ground" xmlns:drake="drake.mit.edu">
  <link name="floor">
    <visual>
      <origin xyz="0 0 -0.05"/>
      <geometry><box size="10.0 10.0 0.10"/></geometry>
      <material name="floor_light"><color rgba="0.86 0.87 0.90 1"/></material>
    </visual>
    <collision>
      <origin xyz="0 0 -0.05"/>
      <geometry><box size="10.0 10.0 0.10"/></geometry>
      <drake:proximity_properties>
        <drake:mu_static value="1.2"/>
        <drake:mu_dynamic value="1.0"/>
        <drake:hunt_crossley_dissipation value="3.0"/>
      </drake:proximity_properties>
    </collision>
  </link>
</robot>
"""


def solve_leg_ik(leg_index, foot_nominal_xyz, body_height, body_roll=0.0, body_pitch=0.0):
    """Inverse kinematics for one leg, accounting for chassis height, roll, and pitch."""
    theta = LEG_ANGLES[leg_index]
    cos_t, sin_t = np.cos(theta), np.sin(theta)

    T_nominal_body = RigidTransform(
        RotationMatrix(RollPitchYaw(body_roll, body_pitch, 0.0)),
        np.array([0.0, 0.0, body_height]),
    )
    foot_in_body = T_nominal_body.inverse() @ np.asarray(foot_nominal_xyz, dtype=float)

    dx = foot_in_body[0] - HIP_RADIUS * cos_t
    dy = foot_in_body[1] - HIP_RADIUS * sin_t
    dz = foot_in_body[2] + BODY_MOUNT_DROP

    radial = float(dx * cos_t + dy * sin_t - COXA_LENGTH)
    tangent = float(-dx * sin_t + dy * cos_t)
    yaw = float(np.clip(np.arctan2(tangent, radial), -YAW_LIM, YAW_LIM))

    planar_reach = float(np.hypot(radial, tangent))
    vertical_down = float(-dz)

    dist = float(np.hypot(planar_reach, vertical_down))
    min_reach = abs(LOWER_LENGTH - UPPER_LENGTH) + 0.008
    max_reach = UPPER_LENGTH + LOWER_LENGTH - 0.008
    if dist < min_reach or dist > max_reach:
        scale = np.clip(dist, min_reach, max_reach) / max(dist, 1e-6)
        planar_reach *= scale
        vertical_down *= scale
        dist = float(np.hypot(planar_reach, vertical_down))

    cos_knee = (dist ** 2 - UPPER_LENGTH ** 2 - LOWER_LENGTH ** 2) / (
        2.0 * UPPER_LENGTH * LOWER_LENGTH
    )
    knee = float(np.clip(np.arccos(np.clip(cos_knee, -1.0, 1.0)), KNEE_LO, KNEE_HI))
    hip_pitch = float(
        np.arctan2(vertical_down, planar_reach)
        - np.arctan2(
            LOWER_LENGTH * np.sin(knee),
            UPPER_LENGTH + LOWER_LENGTH * np.cos(knee),
        )
    )
    hip_pitch = float(np.clip(hip_pitch, HIP_LO, HIP_HI))
    return np.array([yaw, hip_pitch, knee])


def compute_leg_targets(
    gait_phase,
    gait_name,
    vx_cmd,
    vy_cmd,
    wz_cmd,
    stride_m,
    lift_m,
    body_height,
    body_roll=0.0,
    body_pitch=0.0,
):
    """Compute 18 target joint angles for omnidirectional walking with smooth overlap."""
    offsets, duty = GAITS[gait_name]
    move_mag = max(abs(vx_cmd), abs(vy_cmd), abs(wz_cmd))

    half_deltas = np.zeros((6, 2))
    for i, theta in enumerate(LEG_ANGLES):
        p0 = FOOT_RADIUS_FROM_BODY * np.array([np.cos(theta), np.sin(theta)])
        v_leg = np.array([
            vx_cmd - wz_cmd * (p0[1] / FOOT_RADIUS_FROM_BODY),
            vy_cmd + wz_cmd * (p0[0] / FOOT_RADIUS_FROM_BODY),
        ])
        half_deltas[i] = 0.5 * stride_m * v_leg

    max_half = float(np.max(np.linalg.norm(half_deltas, axis=1)))
    if max_half > 0.055:
        half_deltas *= 0.055 / max_half

    targets = []
    for i, theta in enumerate(LEG_ANGLES):
        p0 = FOOT_RADIUS_FROM_BODY * np.array([np.cos(theta), np.sin(theta)])
        if move_mag < 1e-3:
            offset_xy = np.zeros(2)
            lift = 0.0
        else:
            phase = (gait_phase + offsets[i]) % 1.0
            if phase < duty:
                u = phase / duty
                s = 1.0 - 2.0 * u
                lift = 0.0
            else:
                u = (phase - duty) / (1.0 - duty)
                s = -1.0 + (1.0 - np.cos(np.pi * u))
                lift = lift_m * min(1.0, move_mag) * 0.5 * (1.0 - np.cos(2.0 * np.pi * u))
            offset_xy = s * half_deltas[i]

        foot_xyz = np.array([p0[0] + offset_xy[0], p0[1] + offset_xy[1], FOOT_RADIUS + lift])
        targets.extend(solve_leg_ik(i, foot_xyz, body_height, body_roll, body_pitch))
    return np.asarray(targets)


def wrap_angle(a):
    return float((a + np.pi) % (2.0 * np.pi) - np.pi)


def goto_command(chassis_pose, target_xy):
    """Compute body-frame (vx, vy, wz) to steer toward and stop on target_xy."""
    pos = chassis_pose.translation()[:2]
    yaw = chassis_pose.rotation().ToRollPitchYaw().yaw_angle()
    diff = np.asarray(target_xy, dtype=float) - pos
    dist = float(np.linalg.norm(diff))
    if dist < 0.05:
        return 0.0, 0.0, 0.0, True

    desired_yaw = float(np.arctan2(diff[1], diff[0]))
    yaw_err = wrap_angle(desired_yaw - yaw)
    wz = float(np.clip(1.6 * yaw_err, -0.9, 0.9))

    # Walk mostly forward once roughly aligned; allow gentle turning while approaching
    align = max(0.0, float(np.cos(yaw_err)))
    speed = float(np.clip(dist / 0.35, 0.25, 1.0)) * align
    return speed, 0.0, wz, False


def build_system(meshcat=None):
    robot_urdf, joint_names = build_hexapod_urdf()
    builder = DiagramBuilder()
    plant, scene_graph = AddMultibodyPlantSceneGraph(builder, time_step=0.002)
    parser = Parser(plant)
    robot_model = parser.AddModelsFromString(robot_urdf, "urdf")[0]
    ground_model = parser.AddModelsFromString(GROUND_URDF, "urdf")[0]
    plant.WeldFrames(plant.world_frame(), plant.GetFrameByName("floor", ground_model))

    for joint_name in joint_names:
        actuator = plant.AddJointActuator(
            f"{joint_name}_motor", plant.GetJointByName(joint_name, robot_model)
        )
        if joint_name.endswith("hip_yaw"):
            actuator.set_controller_gains(PdControllerGains(p=80.0, d=5.0))
        elif joint_name.endswith("hip_pitch"):
            actuator.set_controller_gains(PdControllerGains(p=140.0, d=8.0))
        else:
            actuator.set_controller_gains(PdControllerGains(p=120.0, d=7.0))

    plant.Finalize()
    if meshcat is not None:
        MeshcatVisualizer.AddToBuilder(builder, scene_graph, meshcat)
    diagram = builder.Build()
    return diagram, plant, robot_model, joint_names


def reset_robot(plant, plant_context, robot_model, joint_names, body_height, q_stand):
    chassis = plant.GetBodyByName("chassis", robot_model)
    plant.SetFreeBodyPose(plant_context, chassis, RigidTransform([0.0, 0.0, body_height]))
    plant.SetFreeBodySpatialVelocity(plant_context, chassis, SpatialVelocity.Zero())
    for name, angle in zip(joint_names, q_stand):
        joint = plant.GetJointByName(name, robot_model)
        joint.set_angle(plant_context, float(angle))
        joint.set_angular_rate(plant_context, 0.0)


def main():
    meshcat = StartMeshcat()
    meshcat.SetProperty("/Background", "top_color", [0.97, 0.97, 0.98])
    meshcat.SetProperty("/Background", "bottom_color", [0.91, 0.92, 0.94])
    meshcat.SetCameraPose(
        camera_in_world=[0.66, -0.78, 0.62],
        target_in_world=[0.0, 0.0, 0.09],
    )

    diagram, plant, robot_model, joint_names = build_system(meshcat)

    # Target beacon on the floor for Go-To-Target mode
    meshcat.SetObject("/target/ring", Cylinder(0.085, 0.004), Rgba(0.05, 0.72, 0.95, 0.85))
    meshcat.SetObject("/target/dot", Sphere(0.020), Rgba(0.96, 0.04, 0.86, 0.95))
    meshcat.SetProperty("/target", "visible", False)

    # Buttons with browser keyboard shortcuts (focus Brave canvas/controls and tap keys!)
    button_specs = [
        ("Forward (W)", "KeyW"),
        ("Backward (S)", "KeyS"),
        ("Strafe Left (A)", "KeyA"),
        ("Strafe Right (D)", "KeyD"),
        ("Turn Left (Q)", "KeyQ"),
        ("Turn Right (E)", "KeyE"),
        ("Stand / Pause (Space)", "Space"),
        ("Mode: Go To Target", ""),
        ("Mode: Auto Patrol", ""),
        ("Mode: Sliders", ""),
        ("Gait: Tripod", ""),
        ("Gait: Ripple", ""),
        ("Gait: Wave", ""),
        ("Push!", ""),
        ("Reset Pose", ""),
        ("Stop", ""),
    ]
    for label, keycode in button_specs:
        meshcat.AddButton(label, keycode)

    # Go-To-Target sliders (dragging either beacon slider switches to Go To Target mode!)
    meshcat.AddSlider("target_x", min=-1.8, max=1.8, step=0.05, value=0.80)
    meshcat.AddSlider("target_y", min=-1.8, max=1.8, step=0.05, value=0.00)

    # Direct speed & gait/pose sliders
    meshcat.AddSlider("forward_speed", min=-1.0, max=1.0, step=0.1, value=0.0)
    meshcat.AddSlider("strafe_speed", min=-1.0, max=1.0, step=0.1, value=0.0)
    meshcat.AddSlider("turn_rate", min=-1.0, max=1.0, step=0.1, value=0.0)
    meshcat.AddSlider("gait_frequency_hz", min=0.3, max=1.8, step=0.1, value=1.1)
    meshcat.AddSlider("stride_cm", min=2.0, max=10.0, step=0.5, value=7.5)
    meshcat.AddSlider("lift_cm", min=1.5, max=6.5, step=0.5, value=3.5)
    meshcat.AddSlider("body_height_cm", min=14.0, max=26.0, step=0.5, value=22.0)
    meshcat.AddSlider("body_pitch_deg", min=-12.0, max=12.0, step=1.0, value=0.0)
    meshcat.AddSlider("body_roll_deg", min=-12.0, max=12.0, step=1.0, value=0.0)

    simulator = Simulator(diagram)
    context = simulator.get_mutable_context()
    plant_context = plant.GetMyMutableContextFromRoot(context)
    chassis = plant.GetBodyByName("chassis", robot_model)
    desired_port = plant.get_desired_state_input_port(robot_model)

    q_stand = compute_leg_targets(
        0.0, "tripod", 0.0, 0.0, 0.0, 0.0, 0.0, DEFAULT_BODY_HEIGHT
    )
    reset_robot(plant, plant_context, robot_model, joint_names, DEFAULT_BODY_HEIGHT, q_stand)
    desired_port.FixValue(plant_context, np.concatenate([q_stand, np.zeros(len(joint_names))]))

    simulator.set_target_realtime_rate(1.0)
    simulator.Initialize()

    print(f"\nOpen this URL in Brave: {meshcat.web_url()}")
    print("Click 'Open Controls' (top-right in Brave) to move it:")
    print("  - Keys / buttons: W/S (forward/back), A/D (strafe), Q/E (turn), Space (stand)")
    print("  - Mode: Go To Target — drag target_x / target_y to walk to any spot on the floor")
    print("  - Mode: Auto Patrol  — walks a square automatically")
    print("  - Mode: Sliders      — use forward_speed / strafe_speed / turn_rate sliders")
    print("  - Gaits: Tripod, Ripple, Wave  |  Push!  |  Reset Pose  |  Stop\n")

    buttons = [label for label, _ in button_specs]
    prev_clicks = {b: meshcat.GetButtonClicks(b) for b in buttons}
    patrol_corners = [np.array([0.8, 0.0]), np.array([0.8, 0.8]), np.array([0.0, 0.8]), np.array([0.0, 0.0])]
    patrol_idx = 0

    control_mode = "drive"  # "drive", "goto", "patrol", "sliders"
    drive_cmd = (0.0, 0.0, 0.0)
    gait_name = "tripod"
    gait_phase = 0.0
    vx_smooth = vy_smooth = wz_smooth = 0.0
    height_smooth = DEFAULT_BODY_HEIGHT
    pitch_smooth = roll_smooth = 0.0
    last_target_xy = np.array([meshcat.GetSliderValue("target_x"), meshcat.GetSliderValue("target_y")])
    last_vel_sliders = np.array([
        meshcat.GetSliderValue("forward_speed"),
        meshcat.GetSliderValue("strafe_speed"),
        meshcat.GetSliderValue("turn_rate"),
    ])
    sim_time = 0.0
    dt = 0.01

    def set_mode(new_mode):
        nonlocal control_mode
        control_mode = new_mode
        meshcat.SetProperty("/target", "visible", new_mode in ("goto", "patrol"))
        print(f"Control mode: {new_mode}")

    try:
        while True:
            clicks = {b: meshcat.GetButtonClicks(b) for b in buttons}
            if clicks["Stop"] != prev_clicks["Stop"]:
                print("\nStop clicked in Brave — shutting down.")
                break
            if clicks["Forward (W)"] != prev_clicks["Forward (W)"]:
                drive_cmd = (1.0, 0.0, 0.0)
                set_mode("drive")
            if clicks["Backward (S)"] != prev_clicks["Backward (S)"]:
                drive_cmd = (-1.0, 0.0, 0.0)
                set_mode("drive")
            if clicks["Strafe Left (A)"] != prev_clicks["Strafe Left (A)"]:
                drive_cmd = (0.0, 1.0, 0.0)
                set_mode("drive")
            if clicks["Strafe Right (D)"] != prev_clicks["Strafe Right (D)"]:
                drive_cmd = (0.0, -1.0, 0.0)
                set_mode("drive")
            if clicks["Turn Left (Q)"] != prev_clicks["Turn Left (Q)"]:
                drive_cmd = (0.0, 0.0, 1.0)
                set_mode("drive")
            if clicks["Turn Right (E)"] != prev_clicks["Turn Right (E)"]:
                drive_cmd = (0.0, 0.0, -1.0)
                set_mode("drive")
            if clicks["Stand / Pause (Space)"] != prev_clicks["Stand / Pause (Space)"]:
                drive_cmd = (0.0, 0.0, 0.0)
                set_mode("drive")
            if clicks["Mode: Go To Target"] != prev_clicks["Mode: Go To Target"]:
                set_mode("goto")
            if clicks["Mode: Auto Patrol"] != prev_clicks["Mode: Auto Patrol"]:
                patrol_idx = 0
                set_mode("patrol")
            if clicks["Mode: Sliders"] != prev_clicks["Mode: Sliders"]:
                set_mode("sliders")
            if clicks["Gait: Tripod"] != prev_clicks["Gait: Tripod"]:
                gait_name = "tripod"
                print("Gait: tripod")
            if clicks["Gait: Ripple"] != prev_clicks["Gait: Ripple"]:
                gait_name = "ripple"
                print("Gait: ripple")
            if clicks["Gait: Wave"] != prev_clicks["Gait: Wave"]:
                gait_name = "wave"
                print("Gait: wave")
            if clicks["Push!"] != prev_clicks["Push!"]:
                cur_v = plant.EvalBodySpatialVelocityInWorld(plant_context, chassis)
                shoved = SpatialVelocity(
                    cur_v.rotational(), cur_v.translational() + np.array([0.0, 0.55, 0.08])
                )
                plant.SetFreeBodySpatialVelocity(plant_context, chassis, shoved)
                print("Push applied!")
            if clicks["Reset Pose"] != prev_clicks["Reset Pose"]:
                height_target = 0.01 * meshcat.GetSliderValue("body_height_cm")
                q_rst = compute_leg_targets(
                    0.0, gait_name, 0.0, 0.0, 0.0, 0.0, 0.0, height_target
                )
                reset_robot(plant, plant_context, robot_model, joint_names, height_target, q_rst)
                drive_cmd = (0.0, 0.0, 0.0)
                vx_smooth = vy_smooth = wz_smooth = 0.0
                gait_phase = 0.0
                set_mode("drive")
                print("Reset to stand pose.")
            prev_clicks = clicks

            # Auto-switch mode if user drags target or velocity sliders
            target_xy = np.array([meshcat.GetSliderValue("target_x"), meshcat.GetSliderValue("target_y")])
            vel_sliders = np.array([
                meshcat.GetSliderValue("forward_speed"),
                meshcat.GetSliderValue("strafe_speed"),
                meshcat.GetSliderValue("turn_rate"),
            ])
            if np.any(np.abs(target_xy - last_target_xy) > 0.01) and control_mode != "goto":
                set_mode("goto")
            elif np.any(np.abs(vel_sliders - last_vel_sliders) > 0.02) and control_mode != "sliders":
                set_mode("sliders")
            last_target_xy = target_xy
            last_vel_sliders = vel_sliders

            # Decide desired (vx, vy, wz) from active mode
            chassis_pose = plant.EvalBodyPoseInWorld(plant_context, chassis)
            if control_mode == "drive":
                target_vx, target_vy, target_wz = drive_cmd
            elif control_mode == "sliders":
                target_vx, target_vy, target_wz = vel_sliders
            elif control_mode == "goto":
                meshcat.SetTransform("/target/ring", RigidTransform([target_xy[0], target_xy[1], 0.002]))
                meshcat.SetTransform("/target/dot", RigidTransform([target_xy[0], target_xy[1], 0.020]))
                target_vx, target_vy, target_wz, _ = goto_command(chassis_pose, target_xy)
            else:  # patrol
                corner = patrol_corners[patrol_idx]
                meshcat.SetTransform("/target/ring", RigidTransform([corner[0], corner[1], 0.002]))
                meshcat.SetTransform("/target/dot", RigidTransform([corner[0], corner[1], 0.020]))
                target_vx, target_vy, target_wz, arrived = goto_command(chassis_pose, corner)
                if arrived:
                    patrol_idx = (patrol_idx + 1) % len(patrol_corners)

            freq = meshcat.GetSliderValue("gait_frequency_hz")
            stride = 0.01 * meshcat.GetSliderValue("stride_cm")
            lift = 0.01 * meshcat.GetSliderValue("lift_cm")
            target_h = 0.01 * meshcat.GetSliderValue("body_height_cm")
            target_pitch = np.deg2rad(meshcat.GetSliderValue("body_pitch_deg"))
            target_roll = np.deg2rad(meshcat.GetSliderValue("body_roll_deg"))

            ramp = 0.14
            vx_smooth += ramp * (target_vx - vx_smooth)
            vy_smooth += ramp * (target_vy - vy_smooth)
            wz_smooth += ramp * (target_wz - wz_smooth)
            height_smooth += 0.15 * (target_h - height_smooth)
            pitch_smooth += 0.15 * (target_pitch - pitch_smooth)
            roll_smooth += 0.15 * (target_roll - roll_smooth)

            rpy = chassis_pose.rotation().ToRollPitchYaw()
            roll_cmd = np.clip(roll_smooth - 0.30 * (rpy.roll_angle() - roll_smooth), -0.35, 0.35)
            pitch_cmd = np.clip(pitch_smooth - 0.30 * (rpy.pitch_angle() - pitch_smooth), -0.35, 0.35)

            if max(abs(vx_smooth), abs(vy_smooth), abs(wz_smooth)) > 1e-3:
                gait_phase = (gait_phase + freq * dt) % 1.0

            q_des = compute_leg_targets(
                gait_phase,
                gait_name,
                vx_smooth,
                vy_smooth,
                wz_smooth,
                stride,
                lift,
                height_smooth,
                roll_cmd,
                pitch_cmd,
            )
            desired_port.FixValue(plant_context, np.concatenate([q_des, np.zeros(len(joint_names))]))
            sim_time += dt
            simulator.AdvanceTo(sim_time)
            time.sleep(0.001)
    except KeyboardInterrupt:
        print("\nStopped cleanly.")


if __name__ == "__main__":
    main()
