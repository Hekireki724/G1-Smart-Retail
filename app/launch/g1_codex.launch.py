"""Launch the isolated G1 supermarket stack and Codex G1 execution adapter."""
from __future__ import annotations

import os
import json
from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


INTEGRATION = Path(__file__).resolve().parents[1]
PROJECT = INTEGRATION.parent
SCENE_DIR = Path("@G1_SCENE@")
NAV_DIR = PROJECT / "navigation"
RUNTIME = INTEGRATION / "runtime"


def _bool(value: str) -> bool:
    return value.lower() == "true"


def _setup(context):
    if (os.environ.get("ROS_DOMAIN_ID") != "216" or
            os.environ.get("GZ_PARTITION") != "g1_course_acceptance_216"):
        raise RuntimeError("Use B scripts/start_b.sh to select the isolated runtime")
    if LaunchConfiguration("port").perform(context) != "9280":
        raise ValueError("B execution port is reserved as 9280")
    if LaunchConfiguration("observer_port").perform(context) != "9281":
        raise ValueError("B observer port is reserved as 9281")
    world_profile = LaunchConfiguration("world_profile").perform(context)
    world_by_profile = {
        "normal": RUNTIME / "worlds" / "g1_supermarket_walking.sdf",

    }
    if world_profile not in world_by_profile:
        raise ValueError("unknown world_profile: " + world_profile)
    world = world_by_profile[world_profile]
    district_config=INTEGRATION/'config/district.json'
    crowd = None
    if district_config.exists() and json.loads(district_config.read_text()).get('enabled'):
        world=RUNTIME/'district/scenes/district.sdf'
        catalog = json.loads((world.parent/'catalog.json').read_text())
        crowd = {s['scene_id']: s['npcs'] for s in catalog['scenes']}
    if not world.is_file():
        raise FileNotFoundError(
            "runtime world missing; run scripts/prepare_runtime.py first")
    from codex_g1.render_batches import render_scene
    world = render_scene(world)
    urdf = NAV_DIR / "g1_navigation.urdf"
    profile = LaunchConfiguration("sensor_profile").perform(context)
    spawn_by_profile = {"lite": RUNTIME / "locomotion/models/g1_walking.sdf"}
    if profile not in spawn_by_profile:
        raise ValueError("unknown sensor_profile: " + profile)
    if world_profile == "fast" and profile != "nav_only":
        raise ValueError("world_profile fast requires sensor_profile nav_only")
    from codex_g1.motion_model import select_model
    fast = os.environ.get('G1_FAST_SIM') == '1' and os.environ.get('G1_FAST_PHYSICS', '1') == '1'
    mode = os.environ.get('G1_MOTION_MODE','articulated')
    spawn = select_model(spawn_by_profile[profile], mode, fast=fast)
    from codex_g1.camera_profiles import world_with_head_display
    world = world_with_head_display(world,spawn,crowd=crowd)
    if not urdf.is_file() or not spawn.is_file():
        raise FileNotFoundError("G1 navigation URDF/SDF missing")
    robot_description = urdf.read_text(encoding="utf-8")
    headless = _bool(LaunchConfiguration("headless").perform(context))
    spawn_enabled = _bool(LaunchConfiguration("spawn_robot").perform(context))
    direct_sim_control = _bool(
        LaunchConfiguration("direct_sim_control").perform(context))
    if not direct_sim_control:
        raise ValueError("Physical B requires direct_sim_control=true")
    max_linear = LaunchConfiguration("max_linear").perform(context)
    max_angular = LaunchConfiguration("max_angular").perform(context)
    lookahead = LaunchConfiguration("lookahead").perform(context)
    arrival_radius = LaunchConfiguration("arrival_radius").perform(context)
    turn_in_place_deg = LaunchConfiguration("turn_in_place_deg").perform(context)
    port = LaunchConfiguration("port").perform(context)
    gz_args = f"-r -v 2 {world}"
    if headless:
        gz_args = f"-s --headless-rendering {gz_args}"
    resource_paths = f"{SCENE_DIR}:{RUNTIME / 'worlds'}"
    extra_env = {
        **os.environ,
        "PYTHONPATH": str(INTEGRATION) + (
            (":" + os.environ["PYTHONPATH"]) if os.environ.get("PYTHONPATH") else ""),
        "G1_RUNTIME_DIR": str(RUNTIME),
        "G1_B_API_PORT": str(port),
        "G1_PHYSICS_PACER": "1" if fast and mode == "articulated" and spawn_enabled else "0",
        "G1_CMD_VEL_TOPIC": (
            "/nav/cmd_vel_sim" if direct_sim_control else "/nav/cmd_vel_request"),
        "G1_MAX_LINEAR": str(max_linear),
        "G1_MAX_ANGULAR": str(max_angular),
        "G1_VISION_ENABLED": (
            "false" if profile == "nav_only" or world_profile == "fast" else "true"),
        "G1_FAST_TRACKING": "true",
        "G1_LOOKAHEAD_M": str(lookahead),
        "G1_ARRIVAL_RADIUS_M": str(arrival_radius),
        "G1_TURN_IN_PLACE_DEG": str(turn_in_place_deg),
    }
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(
            Path(get_package_share_directory("ros_gz_sim")) / "launch" / "gz_sim.launch.py")),
        launch_arguments={"gz_args": gz_args}.items(),
    )
    if os.environ.get("G1_FAST_SIM") == "1":
        # Gazebo's conda RPATH otherwise picks up the shared renderer. Scope the
        # private copy to Gazebo so the ROS bridge and web stack keep their ABI.
        renderer = RUNTIME / "cache/render-8.3.0"
        paths = [str(Path(os.environ["CONDA_PREFIX"]) / "lib"), os.environ.get("LD_LIBRARY_PATH")]
        gazebo = GroupAction(scoped=True, actions=[
            SetEnvironmentVariable("LD_LIBRARY_PATH", os.pathsep.join(filter(None, paths))),
            SetEnvironmentVariable("LD_PRELOAD", str(renderer / "lib/libgz-rendering8.so.8")),
            SetEnvironmentVariable("GZ_RENDERING_PLUGIN_PATH", str(renderer / "lib/gz-rendering-8/engine-plugins")),
            SetEnvironmentVariable("GZ_RENDERING_RESOURCE_PATH", str(renderer / "share/gz/gz-rendering8")),
            SetEnvironmentVariable("GZ_RENDERING_OGRE2_WORKER_THREADS", "0"),
            gazebo,
        ])
    actions = [
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", resource_paths),
        gazebo,
        Node(
            package="ros_gz_sim",
            executable="create",
            arguments=[
                "--world", "classroom", "--file", str(spawn), "--name", "g1",
                "--x", LaunchConfiguration("x"),
                "--y", LaunchConfiguration("y"),
                "--z", LaunchConfiguration("z"),
                "--Y", LaunchConfiguration("yaw"),
            ],
            output="screen",
            condition=__import__(
                "launch.conditions", fromlist=["IfCondition"]
            ).IfCondition(LaunchConfiguration("spawn_robot")),
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            parameters=[{"config_file": str(
                INTEGRATION / "config" /
                "walking_bridge.yaml")}],
            output="screen",
        ),
        ExecuteProcess(
            cmd=[
                sys.executable, "-m", "codex_g1.environment_adapter",
                "--port", str(port),
            ],
            cwd=str(INTEGRATION),
            output="screen",
            additional_env=extra_env,
        ),
    ]
    actions.append(ExecuteProcess(
        cmd=[sys.executable, str(INTEGRATION / "drivers/g1_overhead_service.py")],
        cwd=str(INTEGRATION), output="screen", additional_env=extra_env,
    ))
    actions.append(ExecuteProcess(cmd=[sys.executable,str(INTEGRATION / 'drivers/media_agent.py')],
        cwd=str(INTEGRATION),output='screen',additional_env=extra_env))
    if not direct_sim_control:
        actions.insert(
            -2,
            ExecuteProcess(
                cmd=[sys.executable, str(INTEGRATION / "drivers/velocity_watchdog.py")],
                output="screen",
                additional_env=extra_env,
            ),
        )
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="true"),
        DeclareLaunchArgument("spawn_robot", default_value="true"),
        DeclareLaunchArgument("x", default_value="0"),
        DeclareLaunchArgument("y", default_value="-8"),
        DeclareLaunchArgument("z", default_value="0.786"),
        DeclareLaunchArgument("yaw", default_value="1.57079632679"),
        DeclareLaunchArgument("port", default_value="9280"),
        DeclareLaunchArgument("observer_port", default_value="9281"),
        DeclareLaunchArgument("sensor_profile", default_value="lite"),
        DeclareLaunchArgument("world_profile", default_value="normal"),
        DeclareLaunchArgument("direct_sim_control", default_value="true"),
        DeclareLaunchArgument("max_linear", default_value=str(json.loads((INTEGRATION/"config/adaptive_speed.json").read_text())["max_linear"])),
        DeclareLaunchArgument("max_angular", default_value="0.3"),
        DeclareLaunchArgument("lookahead", default_value="0.45"),
        DeclareLaunchArgument("arrival_radius", default_value="0.12"),
        DeclareLaunchArgument("turn_in_place_deg", default_value="100"),
        OpaqueFunction(function=_setup),
    ])
