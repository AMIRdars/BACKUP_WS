"""Native grasp + ARM_ONLY stroke; optional micro and sealed legacy paths."""
import importlib.util
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PythonExpression


def workspace():
    for root in Path(__file__).resolve().parents:
        if (root/'tools/round_trip_runtime.py').is_file():
            return str(root)
    raise ValueError('Workspace containing tools/round_trip_runtime.py not found')


def setup(context):
    root = Path(context.launch_configurations['workspace_directory']).expanduser().resolve()
    mode = context.launch_configurations['control_mode']
    phase=context.launch_configurations.get('phase','1')
    if context.launch_configurations.get('phase3_extended_travel','false')=='true' and phase!='3':
        raise ValueError('extended travel requires explicit Phase3')
    if context.launch_configurations.get('enable_base_assist', 'false') != ('true' if phase=='3' else 'false'):
        raise ValueError('Phase 1/2 require enable_base_assist=false; Phase 3 requires explicit true')
    if context.launch_configurations.get('wrench_source_mode', 'sensor') != 'sensor':
        raise ValueError('Phase 1 requires the audited Gazebo F/T sensor; proxy/injection modes are not enabled')
    if mode not in ('ARM_ONLY', 'WHOLE_BODY'):
        raise ValueError('control_mode must be ARM_ONLY or WHOLE_BODY')
    if mode == 'WHOLE_BODY':
        # Reject unsupported motion before loading the archived evidence.
        if (float(context.launch_configurations['forward_distance_m']) != 1.
                or float(context.launch_configurations['translation_velocity_m_s']) != .1):
            raise ValueError('legacy WHOLE_BODY supports exactly 1 m out / 1 m back at 0.1 m/s')
        for key in ('rotation_angle_deg', 'world_y_distance_m', 'translation_acceleration_m_s2',
                    'angular_velocity_deg_s', 'angular_acceleration_deg_s2', 'return_distance_m'):
            if key in context.launch_configurations:
                raise ValueError('legacy round-trip route and acceleration are fixed: '+key)
    trial=context.launch_configurations.get('arm_only_trial','micro')
    if phase not in ('1','2','3') or phase in ('2','3') and (trial!='dual_arm_xy' or mode!='ARM_ONLY'):
        raise ValueError('Phase 2 requires arm_only_trial:=dual_arm_xy and follower ARM_ONLY')
    if trial not in ('micro','native_stroke','dual_arm','dual_arm_xy'):raise ValueError('unsupported ARM_ONLY trial')
    if trial=='dual_arm_xy' and mode!='ARM_ONLY':
        raise ValueError('Phase 1 XY requires ARM_ONLY; base/whole-body control is disabled')
    if trial=='dual_arm' and context.launch_configurations.get('arm_only_experiment.enabled','true')=='false':
        trial='native_stroke'
    path = root/'tools'/('dual_arm_xy_runtime.py' if mode=='ARM_ONLY' and trial=='dual_arm_xy'
                        else 'dual_arm_only_runtime.py' if mode=='ARM_ONLY' and trial=='dual_arm'
                        else 'native_arm_stroke_runtime.py' if mode=='ARM_ONLY' and trial=='native_stroke'
                        else 'arm_only_micro_runtime.py' if mode == 'ARM_ONLY' else 'round_trip_runtime.py')
    # Experiment tools stay in the workspace, not the controller import graph.
    import sys
    if str(root/'tools') not in sys.path:sys.path.insert(0,str(root/'tools'))
    spec = importlib.util.spec_from_file_location('cp13_runtime', path)
    runtime = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(runtime)
    return runtime.setup(context)


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('workspace_directory', default_value=workspace()),
        DeclareLaunchArgument('headless', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('gui_nvidia_offload', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('control_mode', default_value='ARM_ONLY', choices=['ARM_ONLY', 'WHOLE_BODY']),
        DeclareLaunchArgument('enable_base_assist', default_value='false', choices=['false', 'true'],
            description='Follower base stopped in Phase 1/2; Phase 3 enables X arm-first / Y base-primary'),
        DeclareLaunchArgument('phase3_extended_travel',default_value='false',choices=['true','false'],
            description='Phase3 only: explicit bounded 1m X / 0.5m Y simulation travel; unchanged local arm and speed limits'),
        DeclareLaunchArgument('phase3_y_damping_ns_m',default_value='2.0',
            description='Phase3 only: explicit simulation Y damping 0.5..34.6 Ns/m (extended-travel experiment >=0.05)'),
        DeclareLaunchArgument('follower_control_rate_hz',default_value='50',choices=['50','100'],
            description='XY follower DLS/command updates in simulation time: default 50 Hz (20 ms); explicit 100 Hz remains available. F/T, admittance integration and safety stay at native sensor rate'),
        DeclareLaunchArgument('kinematics_cache_enabled',default_value=PythonExpression([
            "'true' if '",LaunchConfiguration('arm_only_trial',default='dual_arm'),"' == 'dual_arm_xy' else 'false'"]),choices=['true','false'],
            description='Exact-q FK/J reuse: default true for XY, false for other modes; explicit false available. No approximation or change to IK precision/URDF'),
        DeclareLaunchArgument('wrench_source_mode', default_value='sensor',
            description='Audited Gazebo F/T sensor only; no target proxy or synthetic force'),
        DeclareLaunchArgument('arm_only_trial', default_value='dual_arm',choices=['micro','native_stroke','dual_arm','dual_arm_xy']),
        DeclareLaunchArgument('arm_only_experiment.enabled',default_value='true',choices=['true','false']),
        DeclareLaunchArgument('arm_xy_world_x_m',default_value=PythonExpression([
            "'0.060' if '",LaunchConfiguration('phase',default='1'),"' == '3' else '0.002'"])),
        DeclareLaunchArgument('arm_xy_world_y_m',default_value=PythonExpression([
            "'0.0' if '",LaunchConfiguration('phase',default='1'),"' == '3' else '0.002'"])),
        DeclareLaunchArgument('arm_xy_speed_m_s',default_value=PythonExpression([
            "'0.003' if '",LaunchConfiguration('phase',default='1'),"' == '3' else '0.005'"])),
        DeclareLaunchArgument('phase',default_value='1',choices=['1','2','3'],
            description='1: both bases stopped; 2: leader mobile; 3: follower own-FK base assistance'),
        DeclareLaunchArgument('leader_base_world_x_m',default_value=PythonExpression([
            "'0.030' if '",LaunchConfiguration('phase',default='1'),"' == '3' else '0.01'"])),
        DeclareLaunchArgument('leader_base_world_y_m',default_value=PythonExpression([
            "'",LaunchConfiguration('arm_xy_world_y_m'),"' if '",LaunchConfiguration('phase'),"' == '3' else '0.0'"])),
        DeclareLaunchArgument('dual_arm_distance_m',default_value='0.213'),
        DeclareLaunchArgument('dual_arm_speed_m_s',default_value='0.0536'),
        DeclareLaunchArgument('dual_arm_return',default_value='true',choices=['true','false'],
            description='After pulling and holding, execute the configured reverse arm stroke'),
        DeclareLaunchArgument('dual_arm_push_distance_m',default_value='auto',
            description='Total reverse stroke from the pull endpoint; default passes home to the opposite common URDF limit'),
        DeclareLaunchArgument('dual_arm_push_speed_m_s',default_value='0.03',
            description='Push peak request, capped by the selected pull speed; reversal is qualified separately'),
        DeclareLaunchArgument('dual_arm_joint_speed_rad_s',default_value='0.75',
            description='Explicit simulation joint request cap; must remain within both unchanged URDF velocity limits'),
        DeclareLaunchArgument('dual_arm_joint_acceleration_rad_s2',default_value='0.5'),
        DeclareLaunchArgument('dual_arm_acceleration_m_s2',default_value='0.05'),
        DeclareLaunchArgument('dual_arm_follow_tolerance_m',default_value='0.01',
            description='Position following, arm/base path, endpoint, height and grasp-offset tolerance [m]; default 10 mm. Force, angle, workspace and timing limits are separate'),
        DeclareLaunchArgument('dual_arm_admittance_scale',default_value='0.125',
            description='Simulation impedance comparison: scales virtual M and D together, not actuator or safety limits'),
        DeclareLaunchArgument('dual_arm_virtual_mass_kg',default_value=PythonExpression([
            "'0.5' if '",LaunchConfiguration('phase'),"' in ('2','3') else '2.0'"]),
            description='Virtual admittance inertia only: Phase 2 XY defaults to 0.5 kg; other modes retain 2 kg'),
        DeclareLaunchArgument('dual_arm_virtual_damping_ns_m',default_value='2.0',
            description='Virtual admittance drag only; auto restores the impedance-scale value'),
        DeclareLaunchArgument('dual_arm_contact_cfm',default_value='0.05',
            description='Generated-world DART solver CFM; 0.05 reproduces the unchanged baseline world'),
        DeclareLaunchArgument('leader_base_distance_m',default_value='0.5'),
        DeclareLaunchArgument('calibrate_leader_distance',default_value='true',choices=['true','false'],
            description='Native 0.005m/s only: measured offline leader raw-odom distance correction'),
        DeclareLaunchArgument('native_cpu_policy',default_value='smt',choices=['smt','inherit'],
            description='Native runner/children only: observed SMT cores, or inherited CPU affinity'),
        DeclareLaunchArgument('arm_only_speed_m_s',default_value='0.005'),
        DeclareLaunchArgument('arm_only_direction', default_value='forward', choices=['forward', 'backward']),
        DeclareLaunchArgument('arm_only_distance_m', default_value='0.0093',
            description='ARM_ONLY micro distance; maximum 0.01 m'),
        DeclareLaunchArgument('backward_distance_m', default_value='',
            description='Previous backward test distance; requires arm_only_direction:=backward'),
        DeclareLaunchArgument('keep_gui_open', default_value='true', choices=['true', 'false'],
            description='After verified stop/hold and log export, show GUI for 30 wall seconds then close; false skips review'),
        DeclareLaunchArgument('gui_review_mode',default_value='paused',choices=['paused','live'],
            description='Native only: pause after verified stop for review, or keep live physics/hold monitoring'),
        DeclareLaunchArgument('start_delay_s', default_value='10.0',
            description='Wall seconds of stationary observation before the one leader goal'),
        DeclareLaunchArgument('forward_distance_m', default_value='1.0'),
        DeclareLaunchArgument('translation_velocity_m_s', default_value='0.005'),
        DeclareLaunchArgument('record_data', default_value='true', choices=['true']),
        DeclareLaunchArgument('output_directory', default_value=''),
        DeclareLaunchArgument('ros_domain_id', default_value='93'),
        OpaqueFunction(function=setup)])
