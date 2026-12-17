from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = Path(get_package_share_directory("uav_mission")) / "config"
    slam = Path(get_package_share_directory("slam_toolbox")) / "launch" / "online_async_launch.py"
    return LaunchDescription([
        DeclareLaunchArgument("label", default_value="run"),
        DeclareLaunchArgument("max_speed", default_value="0.7"),
        DeclareLaunchArgument("results_dir", default_value="results"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(slam)),
            launch_arguments={"slam_params_file": str(config / "slam.yaml"),
                              "use_sim_time": "true"}.items(),
        ),
        Node(package="uav_mission", executable="mission_node", output="screen", on_exit=Shutdown(),
             parameters=[str(config / "mission.yaml"),
                         {"label": LaunchConfiguration("label"),
                          "max_speed": ParameterValue(LaunchConfiguration("max_speed"),
                                                      value_type=float),
                          "results_dir": LaunchConfiguration("results_dir")}]),
    ])
