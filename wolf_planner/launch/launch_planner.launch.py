"""Launch the ROS 2 MPC next to an already configured Wolf controller."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from wolf_planner_launch.configuration import boolean, resolve_robot_files


def _launch(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    def flag(name):
        return boolean(value(name), name)

    share = Path(get_package_share_directory("wolf_planner"))
    model = value("robot_model")
    config_share = Path(get_package_share_directory(value("config_package")))
    parameters = resolve_robot_files(
        config_share, model, value("config_directory"),
        {name: value(name) for name in ("urdf_file", "task_file", "reference_file", "gait_file")},
    )
    parameters.update({
        "planner_type": value("planner_type"),
        "planning_frame": value("planning_frame"),
        "controller_prefix": value("controller_prefix"),
        "controller_node": value("controller_node"),
        "hard_friction_constraint": flag("hard_friction_constraint"),
        "autostart": flag("autostart"),
        "use_sim_time": flag("use_sim_time"),
        "visualize": flag("visualize"),
        "allow_goal_commands": flag("allow_goal_commands"),
    })
    if value("codegen_cache_directory"):
        parameters["codegen_cache_directory"] = value("codegen_cache_directory")
    if value("velocity_gait"):
        parameters["velocity_gait"] = value("velocity_gait")
        parameters["idle_gait"] = value("idle_gait")
        for name in ("gait_linear_start", "gait_linear_stop", "gait_angular_start", "gait_angular_stop"):
            parameters[name] = float(value(name))
    parameter_sources = [str(share / "config" / "planner.yaml"), parameters]
    if value("params_file"):
        if not Path(value("params_file")).is_file():
            raise ValueError("params_file must identify an existing YAML file")
        parameter_sources.append(value("params_file"))
    actions = [Node(package="wolf_planner", executable="wolf_planner_node",
                    name="wolf_planner", namespace=value("robot_name"),
                    parameters=parameter_sources, output="screen")]
    if flag("rviz"):
        actions.append(Node(package="rviz2", executable="rviz2", name="wolf_planner_rviz",
                            namespace=value("robot_name"),
                            arguments=["-d", str(share / "rviz" / "wolf_planner.rviz"),
                                       "-f", value("planning_frame")],
                            parameters=[{"use_sim_time": flag("use_sim_time")}], output="screen"))
    return actions


def generate_launch_description():
    arguments = {
        "robot_name": ("", "Robot namespace; must match the controller namespace"),
        "robot_model": ("spot", "Robot configuration: spot, a1, aliengo, go1 or vision60; Vision60 requires its generated URDF"),
        "config_package": ("wolf_planner", "Package owning robot planner configuration"),
        "config_directory": ("", "Package-relative configuration directory; default config/robots/<model>"),
        "planner_type": ("default", "default or adaptive"),
        "urdf_file": ("", "Override generated robot URDF"),
        "task_file": ("", "Override optimal-control task.info"),
        "reference_file": ("", "Override reference.info"),
        "gait_file": ("", "Override gait.info"),
        "params_file": ("", "Additional ROS 2 parameter YAML, applied last"),
        "codegen_cache_directory": ("", "Writable absolute cache root; default XDG_CACHE_HOME or HOME/.cache"),
        "planning_frame": ("world", "Actual controller inertial frame; no implicit relabeling"),
        "controller_prefix": ("wolf_controller", "Controller topic and service prefix"),
        "controller_node": ("wolf_controller", "Controller node exposing the MPC name parameters"),
        "hard_friction_constraint": ("false", "Use hard friction constraints; default preserves shipped soft tuning"),
        "autostart": ("false", "Request EXT once a valid initial policy and reference stream exist"),
        "allow_goal_commands": ("true", "Allow standalone pose goals; set false with Nav2/controller-selected commands"),
        "velocity_gait": ("", "Optional gait selected for controller velocity commands; requires goal commands disabled"),
        "idle_gait": ("stance", "All-contact gait selected for zero or expired managed velocity commands"),
        "gait_linear_start": ("0.03", "Planar speed in m/s needed to start managed locomotion"),
        "gait_linear_stop": ("0.01", "Planar stop threshold in m/s; lower than start for hysteresis"),
        "gait_angular_start": ("0.04", "Yaw rate magnitude in rad/s needed to start managed locomotion"),
        "gait_angular_stop": ("0.02", "Yaw stop threshold in rad/s; lower than start for hysteresis"),
        "use_sim_time": ("false", "Use ROS simulation time for message timestamps"),
        "visualize": ("true", "Publish predicted path and contact/force markers"),
        "rviz": ("false", "Launch RViz 2"),
    }
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=default, description=description)
          for name, (default, description) in arguments.items()],
        OpaqueFunction(function=_launch),
    ])
