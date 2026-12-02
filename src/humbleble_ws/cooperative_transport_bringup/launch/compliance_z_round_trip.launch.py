"""Qualified native 250 mm lift/return preset; existing Z trial unchanged."""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    defaults = {
        'speed_m_s': '0.0012',
        'z_return_speed_m_s': LaunchConfiguration('speed_m_s'),
        'z_return_continuous': 'true',
        'z_max_speed_m_s': '0.002',
        'z_mass_kg': '2',
        'z_damping_ns_m': '5',
        'z_acceleration_m_s2': '0.05',
        'z_force_rate_limit_n_s': '0.0',
        'z_force_direction_confirmation': 'false',
        'z_distance_m': '0.250',
        'z_require_base_assist_observed': 'true',
        'headless': 'false',
        'gui_nvidia_offload': 'true',
        'keep_gui_open': 'true',
        'simulation_profile': 'lightweight',
        'ros_domain_id': '229',
        'output_directory': '',
    }
    fixed = {
        'z_phase': '2C',
        'enable_base_assist': 'true',
        'reach_limited_upward_reference': 'true',
        'z_return_to_start': 'true',
        'z_ascent_ramp_enabled': 'true',
        'z_ascent_step_m': '0',
        'z_grip_position_hold_validation': 'true',
        'z_return_step_m': '0.005',
        'z_force_deadband_n': '0.003',
        'z_margin_off_m': '0.020',
    }
    arguments = {**fixed, **{name: LaunchConfiguration(name) for name in defaults}}
    trial = Path(__file__).resolve().with_name('compliance_z_admittance.launch.py')
    return LaunchDescription([
        *(DeclareLaunchArgument(name, default_value=value) for name, value in defaults.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(trial)),
                                 launch_arguments=arguments.items()),
    ])
