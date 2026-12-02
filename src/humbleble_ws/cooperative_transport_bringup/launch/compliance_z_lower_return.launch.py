"""Lower towards the reserved native arm limit, then return while holding."""
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    defaults = {
        'z_distance_m':'auto', 'speed_m_s':'0.0012',
        'z_return_speed_m_s':LaunchConfiguration('speed_m_s'),
        'z_mass_kg':'2', 'z_damping_ns_m':'5', 'z_max_speed_m_s':'0.002',
        'z_acceleration_m_s2':'0.05', 'z_force_rate_limit_n_s':'0.01',
        'z_force_direction_confirmation':'true', 'headless':'false',
        'gui_nvidia_offload':'true', 'keep_gui_open':'true',
        'simulation_profile':'lightweight', 'ros_domain_id':'229', 'output_directory':'',
        'preparation_profile':'fast', 'preparation_cache_directory':'auto',
    }
    fixed = {'z_phase':'2C', 'enable_base_assist':'true', 'z_motion_order':'down_up',
        'reach_limited_upward_reference':'false', 'z_return_to_start':'true',
        'z_return_continuous':'true', 'z_ascent_ramp_enabled':'true',
        'z_grip_position_hold_validation':'true', 'z_require_base_assist_observed':'false',
        'z_force_deadband_n':'0.003', 'z_margin_off_m':'0.020'}
    return LaunchDescription([
        *(DeclareLaunchArgument(name,default_value=value) for name,value in defaults.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(Path(__file__).resolve().with_name('compliance_z_admittance.launch.py'))),
            launch_arguments={**fixed,**{name:LaunchConfiguration(name) for name in defaults}}.items()),
    ])
