import asyncio
from copy import deepcopy
import fcntl
import ipaddress
import json
import math
import os
from pathlib import Path
import socket
import subprocess
from runpy import run_path
from tempfile import TemporaryDirectory
from time import monotonic, sleep
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction,
    LogInfo, RegisterEventHandler, SetEnvironmentVariable,
)
from launch.event_handlers import OnShutdown
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import rclpy
from rclpy.context import Context
from rclpy.signals import SignalHandlerOptions


IMAGE_TOPIC = '/rov2/camera/image_raw'
INFO_TOPIC = '/rov2/camera/camera_info'
TILT_TOPIC = '/rov2/camera/tilt_cmd'
CLEAN_IMAGE_TOPIC = '/rov2/camera/clean_image'
DEPTH_TOPIC_PREFIX = '/rov2/camera/turbidity_depth'
CAMERA_OFFSET = (0.245, 0.0, 0.055)
CAMERA_HFOV = 1.919862177
CAMERA_FAR = 100.0
LIGHTS_TOPIC = '/rov2/camera/lights1'
LUMEN_VISIBILITY = 0x8


def add_camera(model, flight_plugin, width, height, gpu, turbidity):
    sensor = ET.SubElement(model.find('link[@name="base_link"]'), 'sensor', {
        'name': 'rov2_camera_optical', 'type': 'camera',
    })
    ET.SubElement(sensor, 'pose').text = ' '.join(map(str, (*CAMERA_OFFSET, 0, 0, 0)))
    ET.SubElement(sensor, 'always_on').text = 'true'
    ET.SubElement(sensor, 'update_rate').text = '30'
    ET.SubElement(sensor, 'topic').text = CLEAN_IMAGE_TOPIC if turbidity else IMAGE_TOPIC
    ET.SubElement(sensor, 'gz_frame_id').text = 'rov2_camera_optical'
    camera = ET.SubElement(sensor, 'camera')
    ET.SubElement(camera, 'camera_info_topic').text = INFO_TOPIC
    ET.SubElement(camera, 'optical_frame_id').text = 'rov2_camera_optical'
    ET.SubElement(camera, 'horizontal_fov').text = str(CAMERA_HFOV)
    image = ET.SubElement(camera, 'image')
    ET.SubElement(image, 'width').text = str(width)
    ET.SubElement(image, 'height').text = str(height)
    ET.SubElement(image, 'format').text = 'R8G8B8'
    clip = ET.SubElement(camera, 'clip')
    ET.SubElement(clip, 'near').text = '0.05'
    ET.SubElement(clip, 'far').text = str(CAMERA_FAR)
    streamer = ET.SubElement(sensor, 'plugin', {
        'name': 'GstCameraPlugin', 'filename': 'libGstCameraPlugin.so',
    })
    for key, value in {
        'udp_host': '127.0.0.1', 'udp_port': '5600', 'auto_start': 'true',
        'use_basic_pipeline': 'true', 'use_vaapi': 'false',
        'use_cuda': 'true' if gpu else 'false',
        'image_topic': IMAGE_TOPIC, 'enable_topic': f'{IMAGE_TOPIC}/enable_streaming',
        'tilt_topic': TILT_TOPIC,
        'render_sensor_name': 'bluerov2_heavy::base_link::rov2_camera_optical',
    }.items():
        ET.SubElement(streamer, key).text = value
    if turbidity:
        # Only the native depth stream is consumed. RGB remains the original camera.
        depth = deepcopy(sensor)
        depth.attrib.update(name='rov2_turbidity_depth', type='rgbd_camera')
        depth.remove(depth.find('plugin'))
        depth.find('topic').text = DEPTH_TOPIC_PREFIX
        depth.find('camera').remove(depth.find('camera/camera_info_topic'))
        ET.SubElement(depth.find('camera'), 'visibility_mask').text = str(0x3ffffffb)
        model.find('link[@name="base_link"]').append(depth)
        ET.SubElement(streamer, 'render_depth_sensor_name').text = (
            'bluerov2_heavy::base_link::rov2_turbidity_depth')
    # AP_Mount positive pitch (up) is negative rotation about the Gazebo FLU Y axis.
    control = ET.SubElement(flight_plugin, 'control', {'channel': '9'})
    for key, value in {
        'type': 'COMMAND', 'rov2_aux_command': 'true', 'cmd_topic': TILT_TOPIC,
        'servo_min': '1100', 'servo_max': '1900', 'multiplier': '-3.141592653589793',
        'offset': '-0.5',
    }.items():
        ET.SubElement(control, key).text = value



def read_lights(path):
    config = json.loads(path.read_text())
    lamps = config['lamps']
    if len(lamps) != 6 or len({lamp['name'] for lamp in lamps}) != 6:
        raise ValueError('lights_config must define six uniquely named lamps')
    for lamp in lamps:
        values = [*lamp['xyz_m'], lamp['pitch_deg'], lamp['yaw_deg']]
        if len(values) != 5 or not all(math.isfinite(value) for value in values):
            raise ValueError(f"Invalid pose for {lamp['name']}")
    if not 0 <= config['beam_full_intensity_angle_deg'] < config['beam_full_angle_deg'] < 180:
        raise ValueError('Invalid Lumen cone angles')
    for key in ('direct_gain', 'scatter_gain', 'shadow_bias_m'):
        if not math.isfinite(config[key]) or config[key] < 0:
            raise ValueError(f'Invalid Lumen {key}')
    return config


def add_lights(model, plugin, config):
    base = model.find('link[@name="base_link"]')
    for lamp in config['lamps']:
        position = lamp['xyz_m']
        rotation = [0.0, math.radians(lamp['pitch_deg']), math.radians(lamp['yaw_deg'])]
        visual = ET.SubElement(base, 'visual', {'name': f"lumen_{lamp['name']}"})
        ET.SubElement(visual, 'pose').text = ' '.join(map(str, (*position, *rotation)))
        ET.SubElement(visual, 'visibility_flags').text = str(LUMEN_VISIBILITY)
        ET.SubElement(visual, 'cast_shadows').text = 'false'
        mesh = ET.SubElement(ET.SubElement(visual, 'geometry'), 'mesh')
        ET.SubElement(mesh, 'uri').text = 'model://bluerov2_heavy/meshes/lumen_r3.stl'
        material = ET.SubElement(visual, 'material')
        ET.SubElement(material, 'ambient').text = '0.17 0.19 0.20 1'
        ET.SubElement(material, 'diffuse').text = '0.24 0.26 0.27 1'
    control = ET.SubElement(plugin, 'control', {'channel': '8'})
    for key, value in {
        'type': 'COMMAND', 'rov2_aux_command': 'true', 'cmd_topic': LIGHTS_TOPIC,
        'servo_min': '1100', 'servo_max': '1900', 'offset': '0', 'multiplier': '1',
    }.items():
        ET.SubElement(control, key).text = value


def light_parameters(config, shadows):
    poses = [
        float(value)
        for lamp in config['lamps']
        for value in (*lamp['xyz_m'], math.radians(lamp['pitch_deg']), math.radians(lamp['yaw_deg']))
    ]
    return {
        'lamp_poses': poses, 'light_shadows': shadows,
        'lamp_inner_cos': math.cos(math.radians(config['beam_full_intensity_angle_deg'] / 2)),
        'lamp_outer_cos': math.cos(math.radians(config['beam_full_angle_deg'] / 2)),
        **{key: float(config[key]) for key in ('direct_gain', 'scatter_gain', 'shadow_bias_m')},
    }

def add_dvl(world, model):
    ET.SubElement(world, 'plugin', {
        'name': 'gz::sim::systems::DopplerVelocityLogSystem',
        'filename': 'gz-sim-dvl-system',
    })
    sensor = ET.SubElement(model.find('link[@name="base_link"]'), 'sensor', {
        'name': 'rov2_dvl', 'type': 'custom', 'gz:type': 'dvl',
    })
    for tag, value in {
        'pose': '0 0 -0.16 0 0 0', 'always_on': 'true',
        'update_rate': '10', 'topic': '/rov2/dvl/raw',
    }.items():
        ET.SubElement(sensor, tag).text = value
    dvl = ET.SubElement(sensor, 'gz:dvl')
    ET.SubElement(dvl, 'type').text = 'piston'
    beams = ET.SubElement(dvl, 'arrangement', {'degrees': 'true'})
    for angle in (45, 135, -135, -45):
        beam = ET.SubElement(beams, 'beam')
        ET.SubElement(beam, 'aperture').text = '2'
        ET.SubElement(beam, 'rotation').text = str(angle)
        ET.SubElement(beam, 'tilt').text = '25'
    bottom = ET.SubElement(ET.SubElement(dvl, 'tracking'), 'bottom_mode')
    ET.SubElement(bottom, 'when').text = 'always'
    noise = ET.SubElement(bottom, 'noise', {'type': 'gaussian'})
    ET.SubElement(noise, 'stddev').text = '0.003'
    ET.SubElement(dvl, 'resolution').text = '0.01'
    ET.SubElement(dvl, 'maximum_range').text = '50'
    ET.SubElement(dvl, 'minimum_range').text = '0.05'


PING_OFFSET = ('0.250', '0', '-0.015')
PING360_OFFSET = ('0', '0.180', '0.190')
PING_RAYS = '/rov2/altimeter/rays'
PING360_SCAN = '/rov2/ping360/scan'


def add_sonar(model, name, mesh, offset, topic, rate):
    link = model.find('link[@name="base_link"]')
    pose = ' '.join((*offset, '0', '0', '0'))
    visual = ET.SubElement(link, 'visual', {'name': f'{name}_housing'})
    ET.SubElement(visual, 'pose').text = pose
    # Exclude sonar housings from both sonar beams while keeping them visible to cameras.
    ET.SubElement(visual, 'visibility_flags').text = '2'
    geometry = ET.SubElement(ET.SubElement(visual, 'geometry'), 'mesh')
    ET.SubElement(geometry, 'uri').text = f'model://bluerov2_heavy/meshes/{mesh}'
    material = ET.SubElement(visual, 'material')
    ET.SubElement(material, 'ambient').text = '0.16 0.18 0.20 1'
    ET.SubElement(material, 'diffuse').text = '0.24 0.27 0.30 1'

    sensor = ET.SubElement(link, 'sensor', {'name': name, 'type': 'gpu_lidar'})
    ET.SubElement(sensor, 'pose').text = pose
    ET.SubElement(sensor, 'always_on').text = 'true'
    ET.SubElement(sensor, 'update_rate').text = str(rate)
    ET.SubElement(sensor, 'topic').text = topic
    ET.SubElement(sensor, 'gz_frame_id').text = f'{name}_link'
    return sensor


def add_ping(model, maximum):
    sensor = add_sonar(model, 'rov2_ping', 'ping_altimeter.stl', PING_OFFSET, PING_RAYS, 5)
    lidar = ET.SubElement(sensor, 'lidar')
    ET.SubElement(lidar, 'visibility_mask').text = '1'
    scan = ET.SubElement(lidar, 'scan')
    for axis in ('horizontal', 'vertical'):
        section = ET.SubElement(scan, axis)
        for name, value in {
            'samples': 9, 'resolution': 1,
            'min_angle': -math.radians(12.5), 'max_angle': math.radians(12.5),
        }.items():
            ET.SubElement(section, name).text = str(value)
    bounds = ET.SubElement(lidar, 'range')
    for name, value in {'min': 0.05, 'max': maximum, 'resolution': 0.001}.items():
        ET.SubElement(bounds, name).text = str(value)


def add_ping360(model):
    sensor = add_sonar(model, 'rov2_ping360', 'ping360.stl', PING360_OFFSET, PING360_SCAN, 5)
    lidar = ET.SubElement(sensor, 'lidar')
    ET.SubElement(lidar, 'visibility_mask').text = '1'
    scan = ET.SubElement(lidar, 'scan')
    for axis, samples, limit in (
        # Keep the baseline 128-pixel Ogre depth faces and sample elevation.
        ('horizontal', 401, math.pi),
        ('vertical', 13, math.radians(18.75)),
    ):
        section = ET.SubElement(scan, axis)
        for key, value in {'samples': samples, 'resolution': 1,
                           'min_angle': -limit, 'max_angle': limit}.items():
            ET.SubElement(section, key).text = str(value)
    bounds = ET.SubElement(lidar, 'range')
    for key, value in {'min': 0.05, 'max': 50, 'resolution': 0.001}.items():
        ET.SubElement(bounds, key).text = str(value)


def add_ping_test_wall(world):
    wall = ET.SubElement(world, 'model', {'name': 'ping_test_wall'})
    ET.SubElement(wall, 'pose').text = '5 0 -3 0 0 0'
    ET.SubElement(wall, 'static').text = 'true'
    link = ET.SubElement(wall, 'link', {'name': 'wall_link'})
    for element in ('collision', 'visual'):
        shape = ET.SubElement(link, element, {'name': element})
        box = ET.SubElement(ET.SubElement(shape, 'geometry'), 'box')
        ET.SubElement(box, 'size').text = '0.3 2 5'
    material = ET.SubElement(link.find('visual'), 'material')
    ET.SubElement(material, 'ambient').text = '0.38 0.41 0.43 1'
    ET.SubElement(material, 'diffuse').text = '0.38 0.41 0.43 1'


def make_world(share, destination, camera_size=None, camera_gpu=False, dvl=False,
               ping_max=None, ping_test_wall=False, ping360=False, current=False,
               world_name='underwater', bridge_config=None, turbidity=False, lights=None):
    tree = ET.parse(share / 'worlds' / f'{world_name}.sdf')
    world = tree.getroot().find('world')
    if world_name == 'bridge':
        add_bridge = run_path(str(share / 'launch' / 'bridge_world.py'))['add_bridge']
        config = bridge_config or share / 'config' / 'bridge_dimensions.json'
        add_bridge(world, config, destination.parent)
    include = world.find('include[uri="model://bluerov2_heavy"]')
    model = ET.parse(share / 'models' / 'bluerov2_heavy' / 'model.sdf').getroot().find('model')
    model.insert(0, include.find('pose'))
    world.remove(include)
    world.append(model)

    if current:
        hydro = model.find('plugin[@filename="gz-sim-hydrodynamics-system"]')
        ET.SubElement(hydro, 'namespace').text = model.get('name')
        ET.SubElement(hydro, 'default_current').text = '0 0 0'

    ET.SubElement(world, 'plugin', {
        'name': 'gz::sim::systems::Imu', 'filename': 'gz-sim-imu-system',
    })
    sensor = ET.SubElement(model.find('link[@name="base_link"]'), 'sensor', {
        'name': 'ardusub_imu', 'type': 'imu',
    })
    # The upstream plugin forwards vectors in the sensor's own frame.
    ET.SubElement(sensor, 'pose').text = '0 0 0 3.141592653589793 0 0'
    ET.SubElement(sensor, 'always_on').text = 'true'
    ET.SubElement(sensor, 'update_rate').text = '1000'

    plugin = ET.SubElement(model, 'plugin', {
        'name': 'ArduPilotPlugin', 'filename': 'libArduPilotPlugin.so',
    })
    for key, value in {
        'fdm_addr': '127.0.0.1',
        'fdm_port_in': '9012',
        'imuName': 'ardusub_imu',
        'lock_step': 'false',
        'no_time_sync': 'false',
        'rov2_t200': 'true',
        'modelXYZToAirplaneXForwardZDown': '0 0 0 3.141592653589793 0 0',
        'gazeboXYZToNED': '0 0 0 3.141592653589793 0 1.570796326794897',
    }.items():
        ET.SubElement(plugin, key).text = value
    for channel in range(8):
        joint = f'thruster{channel + 1}_joint'
        control = ET.SubElement(plugin, 'control', {'channel': str(channel)})
        for key, value in {
            'jointName': joint, 'type': 'COMMAND',
            'cmd_topic': f'/model/bluerov2_heavy/joint/{joint}/cmd_thrust',
            'multiplier': '-1', 'servo_min': '1100', 'servo_max': '1900',
        }.items():
            ET.SubElement(control, key).text = value
    if camera_size or dvl or ping_max is not None or ping360:
        sensors = ET.SubElement(world, 'plugin', {
            'name': 'gz::sim::systems::Sensors', 'filename': 'gz-sim-sensors-system',
        })
        ET.SubElement(sensors, 'render_engine').text = 'ogre2'
    if dvl:
        add_dvl(world, model)
    if camera_size:
        add_camera(model, plugin, *camera_size, camera_gpu, turbidity)
    if lights:
        add_lights(model, plugin, lights)
        # The housing is visible in Gazebo and excluded from the optical and acoustic sensors.
        for camera in model.findall('link[@name="base_link"]/sensor/camera'):
            mask = camera.find('visibility_mask')
            if mask is None:
                mask = ET.SubElement(camera, 'visibility_mask')
                mask.text = str(0x3fffffff)
            mask.text = str(int(mask.text) & ~LUMEN_VISIBILITY)
    if ping_max is not None or ping360 or turbidity:
        # The translucent surface is only a visual, not a solid forward target.
        surface = world.find("model[@name='water_surface']/link/visual")
        flags = surface.find('visibility_flags')
        if flags is None:
            flags = ET.SubElement(surface, 'visibility_flags')
        # Optics reserves bit 4 for the water surface, so depth sees beyond it.
        flags.text = '4' if turbidity else '2'
    if ping_max is not None:
        add_ping(model, ping_max)
    if ping360:
        add_ping360(model)
    if ping_test_wall:
        add_ping_test_wall(world)
    tree.write(destination, encoding='utf-8', xml_declaration=True)


def check_clock_domain(domain):
    ros_context = Context()
    rclpy.init(args=[], context=ros_context, domain_id=domain,
               signal_handler_options=SignalHandlerOptions.NO)
    try:
        node = rclpy.create_node('rov2_clock_check', context=ros_context,
                                 enable_rosout=False, start_parameter_services=False)
        try:
            deadline = monotonic() + 0.5
            while monotonic() < deadline:
                if node.count_publishers('/clock'):
                    raise RuntimeError(
                        f'ROS domain {domain} already has a /clock publisher. '
                        'Stop that simulation or choose another ros_domain_id.')
                sleep(0.05)
        finally:
            node.destroy_node()
    finally:
        ros_context.shutdown()


def launch_sitl(context):
    share = Path(get_package_share_directory('rov2_gazebo'))
    workspace = Path(LaunchConfiguration('workspace').perform(context)).expanduser().resolve()
    upstream = workspace / 'external' / 'ardupilot'
    firmware = LaunchConfiguration('firmware').perform(context)
    custom = firmware == 'custom'
    folder = {'stock': 'ardupilot', 'fresh': 'stock_fresh',
              'custom': 'bluerov_custommode'}[firmware]
    binary = workspace / 'external' / folder / 'build' / 'sitl' / 'bin' / 'ardusub'
    plugin = share.parent.parent / 'lib' / 'libArduPilotPlugin.so'
    current = LaunchConfiguration('current').perform(context) == 'true'
    dvl = LaunchConfiguration('dvl').perform(context) == 'true'
    ping = LaunchConfiguration('ping').perform(context) == 'true'
    if custom and not (ping and dvl):
        raise ValueError('Custom requires dvl:=true ping:=true')
    ping360 = LaunchConfiguration('ping360').perform(context) == 'true'
    ping_test_wall = LaunchConfiguration('ping_test_wall').perform(context) == 'true'
    ping_address = LaunchConfiguration('ping_address').perform(context)
    if ping or ping360:
        if not ping_address:
            addresses = subprocess.check_output(['hostname', '-I'], text=True, timeout=3).split()
            ping_address = next((address for address in addresses if ':' not in address), '127.0.0.1')
        ping_address = str(ipaddress.IPv4Address(ping_address))
        if ping_address == '0.0.0.0':
            raise ValueError('ping_address must be a specific local IPv4 address')
    ping_max = float(LaunchConfiguration('ping_max_range').perform(context)) if ping else None
    if ping and not 0.30 < ping_max <= 100:
        raise ValueError('ping_max_range must be greater than 0.30 and at most 100 m')
    camera = LaunchConfiguration('camera').perform(context) == 'true'
    turbidity = LaunchConfiguration('turbidity').perform(context) == 'true'
    lights = None
    if LaunchConfiguration('lights').perform(context) == 'true':
        if not turbidity:
            raise ValueError('lights:=true requires turbidity:=true (use 0 NTU for clear water)')
        path = LaunchConfiguration('lights_config').perform(context)
        lights = read_lights(Path(path).expanduser().resolve() if path else share / 'config' / 'lumen_lights.json')
    if turbidity and not camera:
        raise ValueError('turbidity:=true requires camera:=true')
    profile = LaunchConfiguration('camera_profile').perform(context)
    camera_gpu = LaunchConfiguration('camera_gpu').perform(context) == 'true'
    camera_size = (1280, 720) if profile == '720p' else (848, 480)
    required = [binary, plugin]
    if camera:
        required.append(plugin.with_name('libGstCameraPlugin.so'))
    for path in required:
        if not path.is_file():
            raise RuntimeError(f'Missing {path}. See external/README.md.')
    domain = LaunchConfiguration('ros_domain_id').perform(context)
    if not domain.isdecimal() or not 0 <= int(domain) <= 232:
        raise ValueError('ros_domain_id must be an integer from 0 to 232')
    directory = TemporaryDirectory(prefix='rov2-ardusub-')
    world_name = LaunchConfiguration('world').perform(context)
    world = Path(directory.name) / f'{world_name}.sdf'
    if turbidity and world_name != 'bridge':
        raise ValueError('turbidity:=true requires world:=bridge')
    gui_config = None
    bridge_config = None
    if world_name == 'bridge':
        bridge_gui = run_path(str(share / 'launch' / 'bridge_world.py'))['bridge_gui']
        gui_config = bridge_gui(share, world.parent)
        config_path = LaunchConfiguration('bridge_config').perform(context)
        if config_path:
            bridge_config = Path(config_path).expanduser().resolve()
    make_world(share, world, camera_size if camera else None, camera_gpu, dvl,
               ping_max, ping_test_wall, ping360, current, world_name, bridge_config, turbidity, lights)
    runtime = workspace / 'external' / 'sitl-run' / ('gazebo-dvl' if dvl else 'gazebo')
    if firmware != 'stock':
        runtime = runtime.with_name(f'{firmware}-{runtime.name}')
    runtime.mkdir(parents=True, exist_ok=True)
    lock_dir = runtime.parent / 'gazebo'
    lock_dir.mkdir(exist_ok=True)
    session_lock = (lock_dir / 'launch.lock').open('a')
    try:
        fcntl.flock(session_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError as error:
        session_lock.close()
        raise RuntimeError('ArduSub Gazebo is already running in this workspace.') from error

    try:
        # QGC and the keyboard may already listen on 14678/14679.
        # The local DVL bridge, when enabled, owns the listener on 14680.
        ports = [('127.0.0.1', 9012), ('127.0.0.1', 5631)]
        if dvl:
            ports.append(('127.0.0.1', 14680))
        if ping:
            ports.append((ping_address, 9090))
        if ping360:
            ports.append((ping_address, 9092))
        for address, port in ports:
            try:
                with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
                    probe.bind((address, port))
            except OSError as error:
                raise RuntimeError(f'Cannot bind UDP {address}:{port} for ROV2 ({error}). '
                                   'Check the port owner with ss -lunp.') from error
        check_clock_domain(int(domain))
    except Exception:
        directory.cleanup()
        session_lock.close()
        raise

    defaults = [
        upstream / 'Tools' / 'autotest' / 'default_params' / 'sub-6dof.parm',
        share / 'config' / 'ardusub_gazebo.parm',
    ]
    if dvl:
        defaults.append(share / 'config' / 'ardusub_dvl.parm')
    if lights:
        defaults.append(share / 'config' / 'ardusub_lights.parm')
    if firmware != 'stock':
        defaults.append(share / 'config' / 'freshwater.parm')
    if custom:
        defaults.append(share / 'config' / 'custom_distance.parm')
    mavlink_env = {
        'MAVLINK20': '1',
        'PYTHONPATH': os.pathsep.join(filter(None, (
            str(workspace / 'external' / '.sitl-python'), os.environ.get('PYTHONPATH')))),
    }
    dvl_actions = []
    if dvl:
        dvl_actions = [
            Node(package='tf2_ros', executable='static_transform_publisher',
                 name='rov2_dvl_mount_tf', arguments=[
                     '--z', '-0.16', '--frame-id', 'base_link', '--child-frame-id', 'rov2_dvl_link',
                 ]),
            Node(package='tf2_ros', executable='static_transform_publisher',
                 name='rov2_dvl_range_tf', arguments=[
                     '--pitch', '1.570796326794897', '--frame-id', 'rov2_dvl_link',
                     '--child-frame-id', 'rov2_dvl_range',
                 ]),
            Node(package='rov2_gazebo', executable='rov2_dvl_bridge', output='screen',
                 parameters=[{'use_sim_time': True}]),
            Node(package='rov2_gazebo', executable='dvl_mavlink.py', output='screen',
                 parameters=[{'use_sim_time': True, 'forward_ping': custom}],
                 additional_env=mavlink_env),
        ]
    ping_actions = []
    if ping:
        ping_actions = [
            Node(package='tf2_ros', executable='static_transform_publisher',
                 name='rov2_ping_mount_tf', arguments=[
                     '--x', PING_OFFSET[0], '--y', PING_OFFSET[1], '--z', PING_OFFSET[2],
                     '--frame-id', 'base_link', '--child-frame-id', 'rov2_ping_link',
                 ]),
            Node(package='ros_gz_bridge', executable='parameter_bridge',
                 name='rov2_ping_bridge',
                 arguments=[f'{PING_RAYS}/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked']),
            Node(package='rov2_gazebo', executable='ping_altimeter.py', output='screen',
                 parameters=[{'max_range': ping_max}], additional_env=mavlink_env),
        ]
    if ping360:
        ping_actions.extend([
            Node(package='tf2_ros', executable='static_transform_publisher',
                 name='rov2_ping360_mount_tf', arguments=[
                     '--x', PING360_OFFSET[0], '--y', PING360_OFFSET[1], '--z', PING360_OFFSET[2],
                     '--frame-id', 'base_link', '--child-frame-id', 'rov2_ping360_link',
                 ]),
            Node(package='ros_gz_bridge', executable='parameter_bridge',
                 name='rov2_ping360_bridge',
                 arguments=[f'{PING360_SCAN}/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked']),
        ])
    if ping or ping360:
        protocol_parameters = [{'ping1d': ping, 'ping360': ping360,
                                'ping1d_max_range': ping_max or 8.0, 'address': ping_address}]
        if ping360:
            calibration = LaunchConfiguration('ping360_config').perform(context)
            protocol_parameters.append(calibration or str(share / 'config' / 'ping360_acoustics.yaml'))
        ping_actions.append(Node(
            package='rov2_gazebo', executable='ping_protocol.py', output='screen',
            parameters=protocol_parameters,
            on_exit=[EmitEvent(event=Shutdown(reason='Ping Protocol server exited'))],
        ))
    gazebo_launch = run_path(str(share / 'launch' / 'rov2_sim.launch.py'))['gazebo_launch']
    partition = LaunchConfiguration('partition').perform(context)
    if not partition:
        # Gazebo Transport discovery crosses ROS_DOMAIN_ID boundaries.
        partition = Path(directory.name).name
    camera_actions = []
    camera_env = {}
    if camera:
        # ros_gz_bridge accepts YAML; JSON is a YAML subset.
        camera_bridge_config = Path(directory.name) / 'camera-bridge.yaml'
        camera_bridge_config.write_text(json.dumps([
            {
                'ros_topic_name': topic, 'gz_topic_name': topic,
                'ros_type_name': f'sensor_msgs/msg/{ros_type}', 'gz_type_name': gz_type,
                'direction': 'GZ_TO_ROS', 'lazy': True,
                'publisher_queue': 2, 'subscriber_queue': 2,
            }
            for topic, ros_type, gz_type in (
                (IMAGE_TOPIC, 'Image', 'gz.msgs.Image'),
                (INFO_TOPIC, 'CameraInfo', 'gz.msgs.CameraInfo'),
            )
        ]))
        camera_actions.append(Node(
            package='ros_gz_bridge', executable='parameter_bridge', name='rov2_camera_bridge',
            parameters=[{'config_file': str(camera_bridge_config)}], output='screen',
        ))
        if turbidity:
            config_path = LaunchConfiguration('turbidity_config').perform(context)
            calibration = (Path(config_path).expanduser().resolve() if config_path
                           else share / 'config' / 'bridge_turbidity.yaml')
            if not calibration.is_file():
                raise FileNotFoundError(calibration)
            optics = {'horizontal_fov': CAMERA_HFOV, 'camera_offset': list(CAMERA_OFFSET),
                      'far_clip': CAMERA_FAR}
            if lights:
                shadows = LaunchConfiguration('light_shadows').perform(context) == 'true'
                optics.update(light_parameters(lights, shadows))
            camera_actions.append(Node(
                package='rov2_gazebo', executable='rov2_turbidity', output='screen',
                parameters=[str(calibration), optics],
                on_exit=[EmitEvent(event=Shutdown(reason='Turbidity camera processor exited'))],
            ))
        deps_root = workspace / 'external' / '.gazebo-deps'
        deps = deps_root / 'usr' / 'lib' / 'x86_64-linux-gnu'
        camera_env = {
            'GST_PLUGIN_PATH': os.pathsep.join(filter(None, (
                str(deps_root / 'rov2-video'), os.environ.get('GST_PLUGIN_PATH')))),
            'LD_LIBRARY_PATH': os.pathsep.join(filter(None, (
                str(deps), os.environ.get('LD_LIBRARY_PATH')))),
        }
        if camera_gpu:
            camera_env.update({
                '__NV_PRIME_RENDER_OFFLOAD': '1',
                '__GLX_VENDOR_LIBRARY_NAME': 'nvidia',
            })
    current_actions = []
    if current:
        current_actions.append(Node(
            package='rov2_gazebo', executable='rov2_ocean_current', output='screen',
            parameters=[{'gui': LaunchConfiguration('gui').perform(context) == 'true'}],
            on_exit=[EmitEvent(event=Shutdown(reason='Ocean current controller exited'))],
        ))
    actions = [
        *gazebo_launch(
            world=str(world), direct_thrusters=False, partition=partition,
            clock_topic=f'/world/{world_name}/clock', gui_config=gui_config,
            extra_environment=camera_env,
            headless_rendering=(LaunchConfiguration('gui').perform(context) == 'false'
                                and bool(camera or dvl or ping or ping360)),
        ).entities,
        *camera_actions,
        *dvl_actions,
        *ping_actions,
        *current_actions,
        ExecuteProcess(
            cmd=[str(binary), '--model', 'JSON:127.0.0.1',
                 '--home', '-35.363262,149.165237,0,90',
                 '--defaults', ','.join(map(str, defaults)),
                 '--instance', '13', '--sim-port-out', '9012',
                 '--serial0', 'udpclient:127.0.0.1:14678',
                 '--serial1', 'udpclient:127.0.0.1:14679', '--serial2', 'udpclient:127.0.0.1:14680' if dvl else 'none'],
            cwd=str(runtime), output='screen',
            on_exit=[EmitEvent(event=Shutdown(reason='ArduSub SITL exited'))],
        ),
    ]

    def cleanup(*_):
        # OnShutdown runs before processes finish handling their signals.
        async def wait_for_processes():
            pending = [action.get_asyncio_future() for action in actions
                       if isinstance(action, ExecuteProcess)]
            await asyncio.gather(*(future for future in pending if future is not None))
            directory.cleanup()
            session_lock.close()

        context.add_completion_future(asyncio.ensure_future(wait_for_processes()))

    return [
        RegisterEventHandler(OnShutdown(on_shutdown=cleanup)),
        LogInfo(msg=f'GZ_PARTITION={partition} ROS_DOMAIN_ID={domain}'),
        SetEnvironmentVariable('GZ_PARTITION', partition),
        SetEnvironmentVariable('ROS_DOMAIN_ID', domain),
        *actions,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('firmware', default_value='stock',
                              choices=['stock', 'fresh', 'custom']),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('ros_domain_id', default_value='43',
                              description='Dedicated ROS domain for ArduSub Gazebo.'),
        DeclareLaunchArgument('workspace', default_value=os.path.expanduser('~/rov2_ws')),
        DeclareLaunchArgument('partition', default_value='',
                              description='Gazebo Transport partition. Empty isolates each run.'),
        DeclareLaunchArgument('world', default_value='underwater', choices=['underwater', 'bridge']),
        DeclareLaunchArgument('bridge_config', default_value='',
                              description='Bridge dimensions JSON, defaults to the installed config.'),
        DeclareLaunchArgument('lights', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('lights_config', default_value='',
                              description='Lumen positions and beam parameters JSON.'),
        DeclareLaunchArgument('light_shadows', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('turbidity', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('turbidity_config', default_value='',
                              description='Calibration YAML, defaults to the installed Cầu Mới config.'),
        DeclareLaunchArgument('current', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('dvl', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('ping_address', default_value='',
                              description='Local IPv4 for Ping Viewer. Empty selects the host IPv4.'),
        DeclareLaunchArgument('ping360_config', default_value='',
                              description='Ping360 acoustic calibration YAML.'),
        DeclareLaunchArgument('ping360', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('ping', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('ping_test_wall', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('ping_max_range', default_value='8.0'),
        DeclareLaunchArgument('camera', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('camera_profile', default_value='720p', choices=['720p', '480p']),
        DeclareLaunchArgument('camera_gpu', default_value='false', choices=['true', 'false']),
        OpaqueFunction(function=launch_sitl),
    ])
