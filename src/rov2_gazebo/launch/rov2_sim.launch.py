import os
from pathlib import Path
from shlex import quote

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess
from launch.conditions import IfCondition
from launch.events import Shutdown
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return gazebo_launch()


def gazebo_launch(world=None, direct_thrusters=True, partition=None, clock_topic='/clock',
                  extra_environment=None, headless_rendering=False, gui_config=None):
    description_dir = Path(get_package_share_directory('rov2_description'))
    simulation_dir = Path(get_package_share_directory('rov2_gazebo'))
    xacro_file = description_dir / 'urdf' / 'rov2.xacro'
    robot_description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', quote(str(xacro_file))]),
        value_type=str,
    )

    resource_paths = [str(simulation_dir / 'models'), str(description_dir.parent)]
    if previous_resources := os.environ.get('GZ_SIM_RESOURCE_PATH'):
        resource_paths.append(previous_resources)
    environment = os.environ.copy()
    if extra_environment:
        environment.update(extra_environment)
    if partition is not None:
        environment['GZ_PARTITION'] = partition
    environment['GZ_SIM_RESOURCE_PATH'] = os.pathsep.join(resource_paths)
    plugin_paths = [str(simulation_dir.parent.parent / 'lib')]
    if previous_plugins := os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH'):
        plugin_paths.append(previous_plugins)
    environment['GZ_SIM_SYSTEM_PLUGIN_PATH'] = os.pathsep.join(plugin_paths)
    for variable in ('GTK_PATH', 'GIO_MODULE_DIR'):
        if '/snap/' in environment.get(variable, ''):
            environment.pop(variable)

    gazebo = [FindExecutable(name='gz'), 'sim', '-v', '3']
    gui_config = gui_config or str(simulation_dir / 'worlds' / 'rov2_gui.config')
    world = world or str(simulation_dir / 'worlds' / 'underwater.sdf')
    gui = LaunchConfiguration('gui')
    thrust_topics = [
        f'/model/bluerov2_heavy/joint/thruster{motor}_joint/cmd_thrust'
        for motor in (range(1, 9) if direct_thrusters else ())
    ]

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Open Gazebo Harmonic.'),
        ExecuteProcess(
            cmd=[*gazebo, '-g', '--gui-config', gui_config, world],
            env=environment, condition=IfCondition(gui),
            output='screen',
            on_exit=[EmitEvent(event=Shutdown(reason='Gazebo Harmonic exited'))],
        ),
        ExecuteProcess(
            cmd=[*gazebo, '-s', '-r',
                 *(['--headless-rendering'] if headless_rendering else []), world], env=environment,
            output='screen',
            on_exit=[EmitEvent(event=Shutdown(reason='Gazebo Harmonic exited'))],
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='rov2_gazebo_bridge',
            on_exit=[EmitEvent(event=Shutdown(reason='Gazebo ROS bridge exited'))],
            arguments=[
                f'{clock_topic}@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                '/model/bluerov2_heavy/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                '/rov2/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
                *(f'{topic}@std_msgs/msg/Float64]gz.msgs.Double' for topic in thrust_topics),
            ],
            remappings=[
                (clock_topic, '/clock'),
                ('/model/bluerov2_heavy/odometry', '/odom'),
                ('/rov2/joint_states', '/joint_states'),
                *((topic, f'/rov2/thrusters/t{motor}/cmd_thrust')
                  for motor, topic in enumerate(thrust_topics, 1)),
            ],
            output='screen',
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
            output='screen',
        ),
    ])
