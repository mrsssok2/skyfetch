"""Spawn the Gurdy hexapod (with arm) into an ALREADY RUNNING Gazebo world, standing, with its controllers.

Adapted from gurdy3 ros2_ws/src/gurdy_gazebo/launch/sim.launch.py (10c0ea8): controllers_params / arm_controllers /
folded_goal_cmd copied verbatim except that the arm controller yaml comes from this package; no gz start, no bridge
except none (sensors stay unbridged = lazy). Args: world (default 'default'), x, y, yaw, arm (true), sensors (false), lidar (false), world_systems (true).
"""
import os
import tempfile

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from gurdy_core.kinematics import leg_ik, nominal_foot
from gurdy_core.robot import load_robot

ARM_CTRL_YAML = os.path.join(get_package_share_directory("skyfetch_bringup"), "config",
                             "gurdy3_arm_ros2_controllers.yaml")


def controllers_params(robot, js_rate: int) -> dict:          # verbatim from gurdy3
    c = robot.control
    return {
        "controller_manager": {"ros__parameters": {
            "update_rate": int(c["pd_rate_hz"]),
            "joint_state_broadcaster": {"type": "joint_state_broadcaster/JointStateBroadcaster"},
            "joint_pd_controller": {"type": "gurdy_control/JointPDController"},
        }},
        "joint_state_broadcaster": {"ros__parameters": {"update_rate": int(js_rate)}},
        "joint_pd_controller": {"ros__parameters": {
            "joints": robot.joint_names,
            "kp": float(c["kp"]),
            "kd": float(c["kd"]),
            "effort_limit": float(robot.joint_common["effort"]),
        }},
    }


def arm_controllers(ctrl: dict, arm_cfg: dict | None = None) -> dict:   # gurdy3, yaml path changed
    with open(ARM_CTRL_YAML) as f:
        extra = yaml.safe_load(f)
    out = dict(ctrl)
    out["controller_manager"] = {"ros__parameters": {**ctrl["controller_manager"]["ros__parameters"],
                                                     **extra["controller_manager"]["ros__parameters"]}}
    for k, v in extra.items():
        if k != "controller_manager":
            out[k] = v
    gc = (arm_cfg or {}).get("gripper_coupling")
    if gc:
        cm = out["controller_manager"]["ros__parameters"]
        cm["gripper_controller"] = {"type": "gurdy_control/CoupledGripperController"}
        joints = out["gripper_controller"]["ros__parameters"]["joints"]
        out["gripper_controller"] = {"ros__parameters": {"joints": list(joints), "coupling_kp": float(gc["kp"]),
                                                         "coupling_kd": float(gc["kd"]),
                                                         "effort_limit": float(gc["effort_limit"])}}
    if (arm_cfg or {}).get("control", "position") == "effort":
        p = dict(out["arm_controller"]["ros__parameters"])
        p["command_interfaces"] = ["effort"]
        p["gains"] = {j: {k: float(v) for k, v in g.items()} for j, g in arm_cfg["pd_gains"].items()}
        out["arm_controller"] = {"ros__parameters": p}
    return out


def folded_goal_cmd(arm_cfg: dict) -> list:                  # verbatim from gurdy3
    names = ["arm_yaw", "arm_shoulder", "arm_elbow", "arm_wrist_pitch", "arm_wrist_roll"]
    q = ", ".join(str(float(v)) for v in arm_cfg["poses"]["folded"])
    goal = "{trajectory: {joint_names: [" + ", ".join(names) + "], points: [{positions: [" + q + "], time_from_start: {sec: 2}}]}}"
    return ["ros2", "action", "send_goal", "/arm_controller/follow_joint_trajectory",
            "control_msgs/action/FollowJointTrajectory", goal]


WORLD_SYSTEM_FILES = ("gz-sim-sensors-system", "gz-sim-imu-system")


def strip_world_systems(urdf: str) -> str:
    """Remove the model's own Sensors / Imu system plugins (the sensors themselves stay). PX4's server.config already
    loads both for the whole world; a second Sensors system starts a second render thread and Ogre aborts on a
    duplicate material (INC-2026-12-18-09)."""
    import xml.etree.ElementTree as ET
    root = ET.fromstring(urdf)
    for gz in root.findall("gazebo"):
        for pl in list(gz.findall("plugin")):
            if pl.get("filename") in WORLD_SYSTEM_FILES:
                gz.remove(pl)
    return ET.tostring(root, encoding="unicode")


def _setup(context):
    arm = LaunchConfiguration("arm").perform(context).lower() == "true"
    sensors = LaunchConfiguration("sensors").perform(context).lower() == "true"
    lidar = LaunchConfiguration("lidar").perform(context).lower() == "true"
    world_systems = LaunchConfiguration("world_systems").perform(context).lower() == "true"
    world = LaunchConfiguration("world").perform(context)
    x, y, yaw = (LaunchConfiguration(k).perform(context) for k in ("x", "y", "yaw"))
    desc_share = get_package_share_directory("gurdy_description")
    robot_yaml = os.path.join(desc_share, "config", "robot.yaml")
    robot = load_robot(robot_yaml)
    arm_yaml = os.path.join(desc_share, "config", "arm.yaml") if arm else ""
    arm_cfg = yaml.safe_load(open(arm_yaml)) if arm else {}
    fd, ctrl_yaml = tempfile.mkstemp(prefix="gurdy_controllers_", suffix=".yaml")
    with os.fdopen(fd, "w") as f:
        ctrl = controllers_params(robot, 100)
        yaml.safe_dump(arm_controllers(ctrl, arm_cfg) if arm else ctrl, f)
    q0 = leg_ik(robot, nominal_foot(robot))
    base_z = robot.stance["body_height"] + 0.005
    urdf = xacro.process_file(
        os.path.join(desc_share, "urdf", "gurdy_with_arm.urdf.xacro" if arm else "gurdy.urdf.xacro"),
        mappings={"sim_gazebo": "true", "controllers_yaml": ctrl_yaml, "robot_yaml": robot_yaml,
                  **({"arm": "true", "arm_yaml": arm_yaml} if arm else {}),
                  "initial_q": " ".join(f"{v:.6f}" for v in q0), "fixed_base": "false", "base_z": str(base_z),
                  "sensors": str(sensors).lower(), "lidar": str(lidar).lower()},
    ).toxml()
    if world_systems:
        urdf = strip_world_systems(urdf)
    rsp = Node(package="robot_state_publisher", executable="robot_state_publisher",
               parameters=[{"robot_description": urdf, "use_sim_time": True}], output="screen")
    spawn = Node(package="ros_gz_sim", executable="create", output="screen",
                 arguments=["-world", world, "-topic", "robot_description", "-name", "gurdy",
                            "-x", x, "-y", y, "-z", str(base_z), "-Y", yaw])
    jsb = Node(package="controller_manager", executable="spawner",
               arguments=["joint_state_broadcaster", "--controller-manager-timeout", "60"])
    pd = Node(package="controller_manager", executable="spawner",
              arguments=["joint_pd_controller", "--controller-manager-timeout", "60"])
    actions = [rsp, spawn, RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
               RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[pd]))]
    if arm:
        arm_sp = Node(package="controller_manager", executable="spawner",
                      arguments=["arm_controller", "gripper_controller", "--controller-manager-timeout", "60"])
        fold = ExecuteProcess(cmd=folded_goal_cmd(arm_cfg), output="screen")
        actions += [RegisterEventHandler(OnProcessExit(target_action=pd, on_exit=[arm_sp])),
                    RegisterEventHandler(OnProcessExit(target_action=arm_sp, on_exit=[fold]))]
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value="default"),
        DeclareLaunchArgument("x", default_value="1.0"),
        DeclareLaunchArgument("y", default_value="3.0"),
        DeclareLaunchArgument("yaw", default_value="0.0"),
        DeclareLaunchArgument("arm", default_value="true"),
        DeclareLaunchArgument("sensors", default_value="false"),
        DeclareLaunchArgument("lidar", default_value="false"),      # 2D lidar on /scan (hexapod live-scan door centre)
        # true = the world (PX4 server.config) already loads the Sensors + Imu systems: do not add the model's own
        DeclareLaunchArgument("world_systems", default_value="true"),
        OpaqueFunction(function=_setup),
    ])
