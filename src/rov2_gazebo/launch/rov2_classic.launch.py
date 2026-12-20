import os
from pathlib import Path
from shlex import quote

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    description_dir = Path(get_package_share_directory('rov2_description'))
    simulation_dir = Path(get_package_share_directory('rov2_gazebo'))
    hydrodynamics_dir = Path(get_package_share_directory('rov2_hydrodynamics'))
    gazebo_dir = Path(get_package_share_directory('gazebo_ros'))

    xacro_file = description_dir / 'urdf' / 'rov2.xacro'
    robot_description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', quote(str(xacro_file))]),
        value_type=str,
    )
    model_paths = [str(description_dir.parent)]
    previous_model_path = os.environ.get('GAZEBO_MODEL_PATH')
    if previous_model_path:
        model_paths.append(previous_model_path)

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Open the Gazebo window.'),
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', os.pathsep.join(model_paths)),
        SetEnvironmentVariable('GAZEBO_MODEL_DATABASE_URI', ''),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gazebo_dir / 'launch' / 'gazebo.launch.py')),
            launch_arguments={
                'world': str(simulation_dir / 'worlds' / 'underwater.world'),
                'gui': LaunchConfiguration('gui'),
            }.items(),
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
            output='screen',
        ),
        Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            name='spawn_rov2',
            arguments=[
                '-entity', 'bluerov2_heavy', '-topic', 'robot_description', '-z', '-2.0',
            ],
            output='screen',
        ),
        Node(
            package='rov2_hydrodynamics',
            executable='hydrodynamics_node',
            name='rov2_hydrodynamics',
            parameters=[
                str(hydrodynamics_dir / 'config' / 'hydrodynamics.yaml'),
                {'use_sim_time': True},
            ],
            output='screen',
        ),
    ])
