"""Launch the ROS 2 MPC next to an already configured Wolf controller."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch(context):
    value = lambda name: LaunchConfiguration(name).perform(context)
    flag = lambda name: value(name).lower() in ("true", "1", "yes")
    share = Path(get_package_share_directory("wolf_planner"))
    model = value("robot_model")
    config = share / "config" / "robots" / model
    files = {
        "urdf_file": config / f"{model}.urdf",
        "task_file": config / "task.info",
        "reference_file": config / "reference.info",
        "gait_file": config / "gait.info",
    }
    parameters = {name: value(name) or str(default) for name, default in files.items()}
    parameters.update({
        "planner_type": value("planner_type"),
        "planning_frame": value("planning_frame"),
        "controller_prefix": value("controller_prefix"),
        "controller_node": value("controller_node"),
        "hard_friction_constraint": flag("hard_friction_constraint"),
        "autostart": flag("autostart"),
        "use_sim_time": flag("use_sim_time"),
        "visualize": flag("visualize"),
    })
    parameter_sources = [str(share / "config" / "planner.yaml"), parameters]
    if value("params_file"):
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
        "robot_model": ("spot", "Bundled configuration: spot, a1, aliengo or go1"),
        "planner_type": ("default", "default or adaptive"),
        "urdf_file": ("", "Override generated robot URDF"),
        "task_file": ("", "Override optimal-control task.info"),
        "reference_file": ("", "Override reference.info"),
        "gait_file": ("", "Override gait.info"),
        "params_file": ("", "Additional ROS 2 parameter YAML, applied last"),
        "planning_frame": ("world", "Actual controller inertial frame; no implicit relabeling"),
        "controller_prefix": ("wolf_controller", "Controller topic and service prefix"),
        "controller_node": ("wolf_controller", "Controller node exposing the MPC name parameters"),
        "hard_friction_constraint": ("false", "Use hard friction constraints; default preserves shipped soft tuning"),
        "autostart": ("false", "Request EXT once a valid initial policy and reference stream exist"),
        "use_sim_time": ("false", "Use ROS simulation time for message timestamps"),
        "visualize": ("true", "Publish predicted path and contact/force markers"),
        "rviz": ("false", "Launch RViz 2"),
    }
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=default, description=description)
          for name, (default, description) in arguments.items()],
        OpaqueFunction(function=_launch),
    ])
