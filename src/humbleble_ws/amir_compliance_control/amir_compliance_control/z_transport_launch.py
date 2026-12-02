"""Explicit new node selection; no writer is added alongside the XY nodes."""
from launch_ros.actions import Node


def nodes(folder,policy,speed,distance,calibration):
    c=policy['z_experiment'];mobile=c.get('base_assist',False)
    common={'use_sim_time':True,'actuator_ack_required':True,'simulation_source_watchdog':True}
    env={'OPENBLAS_NUM_THREADS':'1','OMP_NUM_THREADS':'1','MKL_NUM_THREADS':'1'}
    return [Node(package='amir_compliance_control',executable='leader_xyz',namespace='leader',
        parameters=[{**common,'urdf_file':str(folder/'leader.urdf'),'speed_m_s':speed,
            'max_distance_m':distance,'arm_reverse_distance_limit_m':distance,
            'z_return_ramp_enabled':c.get('return_to_start',False),
            'z_ascent_ramp_enabled':c.get('ascent_ramp_enabled',False),
            'z_first_leg_downward':c.get('motion_order')=='down_up',
            'z_return_speed_m_s':c.get('return_speed_m_s',min(speed,.001)),
            'arm_servo_response_file':policy['leader_servo_response_file'],
            'position_tracking_tolerance_m':policy['position_tracking_tolerance_m']}],additional_env=env,output='screen'),
        Node(package='amir_compliance_control',executable='follower_xyz_mobile' if mobile else 'follower_xyz',namespace='follower',
            parameters=[{**policy['controller_parameters'],**common,'urdf_file':str(folder/'follower.urdf'),
                'control_mode':'ARM_FIRST_BASE' if mobile else 'ARM_ONLY','rotation_tracking_enabled':False,
                'simulation_micro_test':True,'allow_ungrasped_test':False}],additional_env=env,output='screen'),
        Node(package='amir_compliance_control',executable='wrench_preprocessor',namespace='follower',
            parameters=[{'use_sim_time':True,'urdf_file':str(folder/'follower.urdf'),
                'calibration_file':calibration,'cutoff_hz':policy.get('wrench_cutoff_hz',8.),
                'simulation_source_watchdog':True,'process_on_measurement':True}],additional_env=env,output='screen')]
