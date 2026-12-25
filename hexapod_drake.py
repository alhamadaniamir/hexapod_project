import time

import numpy as np

from pydrake.all import (
    AddMultibodyPlantSceneGraph,
    DiagramBuilder,
    MeshcatVisualizer,
    Parser,
    PdControllerGains,
    RigidTransform,
    RollPitchYaw,
    RotationMatrix,
    Simulator,
    SpatialVelocity,
    StartMeshcat,
)

# ---------------------------------------------------------------------------
# Hexapod geometry & gait settings (meters, radians)
# Symmetric 3-left / 3-right layout: both tripods have centroid at (0, 0).
# ---------------------------------------------------------------------------
DEFAULT_BODY_HEIGHT = 0.220
BODY_MOUNT_DROP = 0.015
HIP_RADIUS = 0.125
COXA_LENGTH = 0.065
UPPER_LENGTH = 0.140
LOWER_LENGTH = 0.180
FOOT_RADIUS = 0.025
FOOT_RADIUS_FROM_BODY = 0.305

LEG_ANGLES = np.deg2rad([30.0, 90.0, 150.0, 210.0, 270.0, 330.0])
LEG_NAMES = [
    "front_left",
    "mid_left",
    "rear_left",
    "rear_right",
    "mid_right",
    "front_right",
]

# Joint limits (radians)
YAW_LIM = np.deg2rad(45.0)
HIP_LO, HIP_HI = np.deg2rad(-45.0), np.deg2rad(100.0)
KNEE_LO, KNEE_HI = np.deg2rad(10.0), np.deg2rad(145.0)

# Phase offsets & duty factors (higher duty = more feet overlapping on ground)
GAITS = {
    "tripod": (np.array([0.0, 0.5, 0.0, 0.5, 0.0, 0.5]), 0.58),
    "ripple": (np.array([0.0, 2 / 6, 4 / 6, 1 / 6, 3 / 6, 5 / 6]), 0.70),
    "wave": (np.array([0 / 6, 1 / 6, 2 / 6, 3 / 6, 4 / 6, 5 / 6]), 0.85),
}


def build_hexapod_urdf():
    materials = """
  <material name="frame_pink"><color rgba="0.92 0.08 0.76 1"/></material>
  <material name="servo_blue"><color rgba="0.06 0.18 0.88 1"/></material>
  <material name="dark"><color rgba="0.11 0.12 0.15 1"/></material>
  <material name="front_mark"><color rgba="0.96 0.97 0.99 1"/></material>
"""
    body = """
  <link name="chassis">
    <inertial>
      <origin xyz="0 0 0"/>
      <mass value="2.2"/>
      <inertia ixx="0.025" iyy="0.030" izz="0.042" ixy="0" ixz="0" iyz="0"/>
    </inertial>
    <visual>
      <origin xyz="0 0 0"/>
      <geometry><box size="0.240 0.210 0.066"/></geometry>
      <material name="servo_blue"/>
    </visual>
    <collision>
      <origin xyz="0 0 0"/>
      <geometry><box size="0.240 0.210 0.066"/></geometry>
    </collision>
    <!-- Clean top/bottom pink frame plates + white front (+X) indicator bar -->
    <visual><origin xyz="0 0 0.038"/><geometry><box size="0.270 0.240 0.012"/></geometry><material name="frame_pink"/></visual>
    <visual><origin xyz="0 0 -0.038"/><geometry><box size="0.260 0.230 0.010"/></geometry><material name="frame_pink"/></visual>
    <visual><origin xyz="0.126 0 0.008"/><geometry><box size="0.016 0.120 0.022"/></geometry><material name="front_mark"/></visual>
  </link>
"""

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
  <link name="{leg_name}_coxa">
    <inertial><origin xyz="0.032 0 0"/><mass value="0.10"/><inertia ixx="0.00008" iyy="0.00008" izz="0.00005" ixy="0" ixz="0" iyz="0"/></inertial>
    <visual><origin xyz="0.032 0 0"/><geometry><box size="0.072 0.048 0.044"/></geometry><material name="servo_blue"/></visual>
    <visual><origin xyz="0.032 0 0.027"/><geometry><box size="0.078 0.056 0.010"/></geometry><material name="frame_pink"/></visual>
    <visual><origin xyz="0.032 0 -0.027"/><geometry><box size="0.078 0.056 0.010"/></geometry><material name="frame_pink"/></visual>
  </link>
  <link name="{leg_name}_femur">
    <inertial><origin xyz="0 0 {UPPER_LENGTH / 2:.4f}"/><mass value="0.13"/><inertia ixx="0.00032" iyy="0.00032" izz="0.00004" ixy="0" ixz="0" iyz="0"/></inertial>
    <visual><origin xyz="0 0 {UPPER_LENGTH / 2:.4f}"/><geometry><box size="0.044 0.046 {UPPER_LENGTH:.4f}"/></geometry><material name="servo_blue"/></visual>
    <visual><origin xyz="0.027 0 {UPPER_LENGTH / 2:.4f}"/><geometry><box size="0.010 0.028 {UPPER_LENGTH:.4f}"/></geometry><material name="frame_pink"/></visual>
    <visual><origin xyz="-0.027 0 {UPPER_LENGTH / 2:.4f}"/><geometry><box size="0.010 0.028 {UPPER_LENGTH:.4f}"/></geometry><material name="frame_pink"/></visual>
  </link>
  <link name="{leg_name}_tibia">
    <inertial><origin xyz="0 0 {LOWER_LENGTH / 2:.4f}"/><mass value="0.11"/><inertia ixx="0.00042" iyy="0.00042" izz="0.00004" ixy="0" ixz="0" iyz="0"/></inertial>
    <visual><origin xyz="0 0 0.030"/><geometry><box size="0.046 0.046 0.058"/></geometry><material name="servo_blue"/></visual>
    <visual><origin xyz="0 0 {LOWER_LENGTH / 2 + 0.015:.4f}"/><geometry><cylinder radius="0.018" length="{LOWER_LENGTH - 0.030:.4f}"/></geometry><material name="frame_pink"/></visual>
  </link>
  <link name="{leg_name}_foot">
    <inertial><mass value="0.025"/><inertia ixx="0.00001" iyy="0.00001" izz="0.00001" ixy="0" ixz="0" iyz="0"/></inertial>
    <visual><geometry><sphere radius="{FOOT_RADIUS:.4f}"/></geometry><material name="dark"/></visual>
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
      <material name="floor_gray"><color rgba="0.22 0.23 0.25 1"/></material>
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

    # Transform desired foot point into the tilted/raised chassis frame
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

    # Clamp total reach slightly inside workspace so knees never lock or produce NaN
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

    # Build half-stride displacement vector for each leg in the body XY plane
    half_deltas = np.zeros((6, 2))
    for i, theta in enumerate(LEG_ANGLES):
        p0 = FOOT_RADIUS_FROM_BODY * np.array([np.cos(theta), np.sin(theta)])
        # Pure spin scales angular velocity so outer radius matches stride_m
        v_leg = np.array([
            vx_cmd - wz_cmd * (p0[1] / FOOT_RADIUS_FROM_BODY),
            vy_cmd + wz_cmd * (p0[0] / FOOT_RADIUS_FROM_BODY),
        ])
        half_deltas[i] = 0.5 * stride_m * v_leg

    # Uniformly cap max foot excursion so straight/turning ratios stay exact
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
                # Stance: constant ground speed backward (+1 -> -1)
                u = phase / duty
                s = 1.0 - 2.0 * u
                lift = 0.0
            else:
                # Swing: smooth cosine ease-in/out (-1 -> +1) & zero-impact lift
                u = (phase - duty) / (1.0 - duty)
                s = -1.0 + (1.0 - np.cos(np.pi * u))
                lift = lift_m * min(1.0, move_mag) * 0.5 * (1.0 - np.cos(2.0 * np.pi * u))
            offset_xy = s * half_deltas[i]

        foot_xyz = np.array([p0[0] + offset_xy[0], p0[1] + offset_xy[1], FOOT_RADIUS + lift])
        targets.extend(solve_leg_ik(i, foot_xyz, body_height, body_roll, body_pitch))
    return np.asarray(targets)


def build_system(meshcat=None):
    robot_urdf, joint_names = build_hexapod_urdf()
    builder = DiagramBuilder()
    # Implicit PdControllerGains inside Drake's discrete solver eliminates stance chatter & drift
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
    meshcat.SetCameraPose(
        camera_in_world=[0.85, -1.05, 0.68],
        target_in_world=[0.18, 0.0, 0.10],
    )

    diagram, plant, robot_model, joint_names = build_system(meshcat)

    buttons = [
        "Toggle Walk / Stand",
        "Gait: Tripod",
        "Gait: Ripple",
        "Gait: Wave",
        "Push!",
        "Reset Pose",
        "Stop",
    ]
    for label in buttons:
        meshcat.AddButton(label)

    # Omnidirectional walking, gait tuning, and body-pose sliders
    meshcat.AddSlider("forward_speed", min=-1.0, max=1.0, step=0.1, value=0.8)
    meshcat.AddSlider("strafe_speed", min=-1.0, max=1.0, step=0.1, value=0.0)
    meshcat.AddSlider("turn_rate", min=-1.0, max=1.0, step=0.1, value=0.0)
    meshcat.AddSlider("gait_frequency_hz", min=0.3, max=1.8, step=0.1, value=1.0)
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
    print("Click 'Open Controls' (top-right in Brave):")
    print("  - Starts walking automatically in Tripod gait (click 'Toggle Walk / Stand' to pause).")
    print("  - Switch between Tripod, Ripple, and Wave gaits live.")
    print("  - Use forward_speed, strafe_speed, turn_rate, and body height/pitch/roll sliders.")
    print("  - Click 'Push!' to shove the hexapod sideways and watch it recover.")
    print("  - Press Ctrl+C here (or click 'Stop' in Brave) to exit.\n")

    prev_clicks = {b: meshcat.GetButtonClicks(b) for b in buttons}
    walking = True
    gait_name = "tripod"
    gait_phase = 0.0
    vx_smooth = vy_smooth = wz_smooth = 0.0
    height_smooth = DEFAULT_BODY_HEIGHT
    pitch_smooth = roll_smooth = 0.0
    sim_time = 0.0
    dt = 0.01

    try:
        while True:
            clicks = {b: meshcat.GetButtonClicks(b) for b in buttons}
            if clicks["Stop"] != prev_clicks["Stop"]:
                print("\nStop clicked in Brave — shutting down.")
                break
            if clicks["Toggle Walk / Stand"] != prev_clicks["Toggle Walk / Stand"]:
                walking = not walking
                print("Mode:", "walking" if walking else "standing")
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
                vx_smooth = vy_smooth = wz_smooth = 0.0
                gait_phase = 0.0
                print("Reset to stand pose.")
            prev_clicks = clicks

            # Read sliders & smoothly ramp commands so feet never snap
            freq = meshcat.GetSliderValue("gait_frequency_hz")
            stride = 0.01 * meshcat.GetSliderValue("stride_cm")
            lift = 0.01 * meshcat.GetSliderValue("lift_cm")
            target_h = 0.01 * meshcat.GetSliderValue("body_height_cm")
            target_pitch = np.deg2rad(meshcat.GetSliderValue("body_pitch_deg"))
            target_roll = np.deg2rad(meshcat.GetSliderValue("body_roll_deg"))

            # Let it settle for 0.3 s in stand before starting to walk
            active = walking and sim_time > 0.3
            target_vx = meshcat.GetSliderValue("forward_speed") if active else 0.0
            target_vy = meshcat.GetSliderValue("strafe_speed") if active else 0.0
            target_wz = meshcat.GetSliderValue("turn_rate") if active else 0.0

            ramp = 0.12
            vx_smooth += ramp * (target_vx - vx_smooth)
            vy_smooth += ramp * (target_vy - vy_smooth)
            wz_smooth += ramp * (target_wz - wz_smooth)
            height_smooth += 0.15 * (target_h - height_smooth)
            pitch_smooth += 0.15 * (target_pitch - pitch_smooth)
            roll_smooth += 0.15 * (target_roll - roll_smooth)

            # Light attitude stabilization pushes back against external disturbances
            rpy = plant.EvalBodyPoseInWorld(plant_context, chassis).rotation().ToRollPitchYaw()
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
