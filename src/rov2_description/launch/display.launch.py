import os
from pathlib import Path
from shlex import quote

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import Command, FindExecutable
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    description_dir = Path(get_package_share_directory('rov2_description'))
    xacro_file = description_dir / 'urdf' / 'rov2.xacro'
    robot_description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', quote(str(xacro_file))]),
        value_type=str,
    )
    # A Snap IDE can export GTK/GIO modules built for its bundled libc.
    rviz_environment = os.environ.copy()
    for variable in ('GTK_PATH', 'GIO_MODULE_DIR'):
        if '/snap/' in rviz_environment.get(variable, ''):
            rviz_environment.pop(variable)

    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
        ),
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', str(description_dir / 'rviz' / 'display.rviz')],
            env=rviz_environment,
        ),
    ])
