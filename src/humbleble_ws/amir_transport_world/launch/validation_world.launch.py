"""Independent scene/robot inspection; no cooperative motion command node."""
import json
import os
from pathlib import Path
import shlex
import tempfile
import xml.etree.ElementTree as E
from uuid import uuid4
import yaml
from ament_index_python.packages import get_package_share_directory as share, get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction, SetEnvironmentVariable, LogInfo, RegisterEventHandler, EmitEvent, ExecuteProcess
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def validated_model_file(filename, robot):
    path=Path(filename).expanduser().resolve();root=E.parse(path).getroot()
    namespaces={n.text.strip('/') for n in root.findall('.//plugin/ros/namespace') if n.text}
    if namespaces!={robot}:
        raise ValueError(f'{robot} model must contain only its own controller namespace: {namespaces}')
    names={n.get('name') for n in root.findall('joint')}
    if not {f'Joint_{i}' for i in range(1,6)}.issubset(names):
        raise ValueError('existing five AMIR joint names required')
    return str(path)


def setup(context):
    value = lambda name: LaunchConfiguration(name).perform(context)
    scenario = value('scenario'); headless = value('headless') == 'true'
    robots = value('spawn_robots') == 'true'; server = value('start_simulator') == 'true'
    record = value('record_data') == 'true'
    config = Path(value('parameters_file')).expanduser().resolve()
    settings = yaml.safe_load(config.read_text())
    if scenario not in ('avoid', 'over', 'regrasp'):
        raise ValueError('unknown independent scenario')
    domain = int(value('ros_domain_id'))
    if not 0 <= domain <= 232:
        raise ValueError('ROS domain must be within 0..232 on this host')
    partition = value('ign_partition') or os.environ.get('IGN_PARTITION', '')
    if not partition and not server:
        raise ValueError('external-server spawn requires the same IGN_PARTITION as its server')
    partition = partition or 'amir_validation_' + scenario + '_' + uuid4().hex[:8]
    output = Path(value('output_directory')).expanduser() if value('output_directory') else Path(tempfile.mkdtemp(prefix='amir_validation_'+scenario+'_'))
    output = output.resolve(); output.mkdir(parents=True, exist_ok=True)
    # Generate into the run directory; installed reference SDFs and existing
    # cooperative worlds are never overwritten by a launch.
    import importlib.util
    script = Path(share('amir_transport_world')).parents[1] / 'lib/amir_transport_world/generate_worlds.py'
    spec = importlib.util.spec_from_file_location('validation_generator', script)
    generator = importlib.util.module_from_spec(spec); spec.loader.exec_module(generator)
    settings = generator.load_config(config)
    generator.generate(config, output / 'worlds')
    actions = [SetEnvironmentVariable('IGN_PARTITION', partition),
               SetEnvironmentVariable('ROS_DOMAIN_ID', str(domain)),
               SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '1'),
               SetEnvironmentVariable('OPENBLAS_NUM_THREADS', '1'),
               SetEnvironmentVariable('OMP_NUM_THREADS', '1'),
               LogInfo(msg=f'Independent {scenario}: output={output}; ROS_DOMAIN_ID={domain}; IGN_PARTITION={partition}'),
               LogInfo(msg='Scene/placement validation only: no automatic grasp or transport commands. Support height and 1 kg grasp require commissioning.')]
    if value('gui_nvidia_offload') == 'true':
        actions += [SetEnvironmentVariable('__NV_PRIME_RENDER_OFFLOAD', '1'),
                    SetEnvironmentVariable('__GLX_VENDOR_LIBRARY_NAME', 'nvidia')]
    if server:
        command=['/usr/bin/python3',str(Path(get_package_prefix('amir_transport_world'))/'lib/amir_transport_world/run_gazebo.py'),
            '--world',str(output/'worlds'/(scenario+'.sdf')),'--output',str(output)]
        if headless:command.append('--headless')
        simulator=ExecuteProcess(cmd=command,output='screen',sigterm_timeout='15',sigkill_timeout='3')
        actions += [simulator,RegisterEventHandler(OnProcessExit(target_action=simulator,
            on_exit=[EmitEvent(event=Shutdown(reason='Owned Gazebo process exited'))]))]
        actions.append(Node(package='ros_gz_bridge', executable='parameter_bridge', name='validation_clock_bridge',
                            arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']))
    bridge_arguments = [f'/world/{scenario}/pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V']
    remappings = [(f'/world/{scenario}/pose/info', f'/validation/{scenario}/model_poses')]
    supports = ['start_support','goal_support'] + (['regrasp_support'] if scenario == 'regrasp' else [])
    for name in supports:
        native=f'/world/{scenario}/model/{name}_top/link/link/sensor/support_contact/contact'
        bridge_arguments.append(native+'@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts')
        remappings.append((native,f'/validation/{scenario}/{name}/contacts'))
    if record:
        actions.append(Node(package='ros_gz_bridge', executable='parameter_bridge', name='validation_evaluation_bridge',
                            arguments=bridge_arguments, remappings=remappings))
    if robots:
        for index, robot in enumerate(('leader','follower')):
            base = yaml.safe_load((Path(share('mecanumrover_description'))/'params/controllers.yaml').read_text())
            parameters = base['/**/mecanum_drive_controller']['ros__parameters']
            parameters.update(base_frame_id=robot+'/base_footprint', odom_frame_id=robot+'/odom', enable_odom_tf=True)
            base_file = output/(robot+'_base_controllers.yaml'); base_file.write_text(yaml.safe_dump(base))
            x, y, yaw = settings[scenario]['spawn'][robot]
            overrides = {'namespace':robot, 'x':str(x), 'y':str(y), 'z':str(settings['common']['robot_spawn_z']),
                'yaw':str(yaw), 'world_name':scenario, 'launch_sim':'false', 'headless':'true',
                'event_startup':'true', 'enable_d435':'false', 'enable_lidar':'false', 'enable_wrist_ft':'true',
                'aggregate_contacts':'true', 'contact_input_transport':'gazebo', 'finger_collision_boxes':'9',
                'bridge_ground_truth':'false', 'pose_bridge':'false', 'tf_frame_prefix':robot+'/',
                'base_controllers_file':str(base_file)}
            supplied = value(robot+'_description_file')
            if supplied:
                overrides['robot_description_file'] = validated_model_file(supplied,robot)
            actions.append(TimerAction(period=2.+4.*index, actions=[IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(Path(share('amir_gazebo'))/'launch/robot_bringup.launch.py')),
                launch_arguments=overrides.items())]))
        actions.append(Node(package='cooperative_transport_gazebo', executable='finger_contact_aggregator',
            parameters=[{'use_sim_time':True, 'robot_names':['leader','follower'],
                         'input_transport':'gazebo', 'world_name':scenario, 'payload_token':'cooperative_payload'}]))
    if record:
        observer=Node(package='amir_transport_world', executable='observe_world.py',
            name='validation_observer', parameters=[{'use_sim_time':True, 'scenario':scenario,
                'parameters_file':str(config), 'output_directory':str(output), 'expect_robots':robots}])
        actions += [observer, RegisterEventHandler(OnProcessExit(target_action=observer,
            on_exit=[EmitEvent(event=Shutdown(reason='Validation observer exited; inspect scene log'))]))]
    (output/'run.json').write_text(json.dumps({'scenario':scenario, 'ROS_DOMAIN_ID':domain,
        'IGN_PARTITION':partition, 'spawn_robots':robots, 'start_simulator':server,
        'automatic_transport':False, 'parameters_file':str(config)}, indent=2))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('scenario', default_value='avoid', choices=['avoid','over','regrasp']),
        DeclareLaunchArgument('headless', default_value='false', choices=['true','false']),
        DeclareLaunchArgument('gui_nvidia_offload', default_value='true', choices=['true','false']),
        DeclareLaunchArgument('spawn_robots', default_value='true', choices=['true','false']),
        DeclareLaunchArgument('record_data', default_value='true', choices=['true','false']),
        DeclareLaunchArgument('start_simulator', default_value='true', choices=['true','false']),
        DeclareLaunchArgument('parameters_file', default_value=str(Path(share('amir_transport_world'))/'config/obstacle_parameters.yaml')),
        DeclareLaunchArgument('output_directory', default_value=''),
        DeclareLaunchArgument('ros_domain_id', default_value='230'),
        DeclareLaunchArgument('ign_partition', default_value=''),
        DeclareLaunchArgument('leader_description_file', default_value=''),
        DeclareLaunchArgument('follower_description_file', default_value=''),
        OpaqueFunction(function=setup)])
