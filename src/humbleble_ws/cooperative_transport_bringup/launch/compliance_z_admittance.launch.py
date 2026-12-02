"""Explicit Z/XZ micro trials; existing compliance_round_trip defaults unchanged."""
from pathlib import Path
import importlib.util
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,OpaqueFunction


def workspace():
    for root in Path(__file__).resolve().parents:
        if (root/'tools/z_admittance_runtime.py').exists():return str(root)
    raise ValueError('Z experiment workspace not found')


def setup(context):
    file=Path(context.launch_configurations['workspace_directory'])/'tools/z_admittance_runtime.py'
    spec=importlib.util.spec_from_file_location('z_runtime',file);module=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module);return module.setup(context)


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('workspace_directory',default_value=workspace()),
        DeclareLaunchArgument('simulation_profile',default_value='lightweight',choices=['baseline','lightweight'],
            description='lightweight: no unused rendering sensor system, shadows or duplicate raw contact bridges; physical models unchanged'),
        DeclareLaunchArgument('z_phase',default_value='1C',choices=['1C','2A','2B','2C','3']),
        DeclareLaunchArgument('enable_base_assist',default_value='false',choices=['false','true']),
        DeclareLaunchArgument('reach_limited_upward_reference',default_value='false',choices=['false','true'],
            description='Explicit 2B/2C upward extension <=250mm after micro qualification; local IK bounds replace the initial upper clamp'),
        DeclareLaunchArgument('z_distance_m',default_value='.005'),
        DeclareLaunchArgument('preparation_profile',default_value='full',choices=['full','fast'],
            description='fast: reuse exact model/controller-qualified unloaded calibration after fresh live checks; full on cache mismatch'),
        DeclareLaunchArgument('preparation_cache_directory',default_value='auto'),
        DeclareLaunchArgument('z_motion_order',default_value='up_down',choices=['up_down','down_up'],
            description='down_up: descend within offline native IK reserve, then return to initial height; distance auto selects the reserved limit'),
        DeclareLaunchArgument('z_return_to_start',default_value='false',choices=['false','true'],
            description='After upward arrival and base stop, lower to the initial leader height; keep grasp and follower force reference'),
        DeclareLaunchArgument('z_top_hold_s',default_value='2.0',
            description='Simulation seconds at the top before lowering (2..10)'),
        DeclareLaunchArgument('z_return_speed_m_s',default_value='auto',
            description='auto: min(upward speed, 0.001 m/s); explicit value must not exceed upward speed'),
        DeclareLaunchArgument('z_return_step_m',default_value='0.005',
            description='Lower in 1..5mm segments, settling local follower velocity after each segment'),
        DeclareLaunchArgument('z_return_continuous',default_value='false',choices=['false','true'],
            description='Opt-in pure-Z round trip: one preflighted return with velocity ramps, live guards and endpoint settling'),
        DeclareLaunchArgument('z_ascent_step_m',default_value='0.0',
            description='Opt-in round trip: 1..5mm upward segments with local settling; zero preserves the original ascent'),
        DeclareLaunchArgument('z_ascent_ramp_enabled',default_value='false',choices=['false','true'],
            description='Opt-in pure-Z round trip: continuous ascent with the existing bounded quintic velocity ramps; requires ascent_step=0'),
        DeclareLaunchArgument('z_grip_position_hold_validation',default_value='false',choices=['false','true'],
            description='Pure-Z round-trip diagnostic only: suppress closing corrections after native grasp, keeping all contact/force stops'),
        DeclareLaunchArgument('z_require_base_assist_observed',default_value='true',choices=['false','true'],
            description='Expanded 2C round trip: true exercises actual base assist; false permits arm-only completion only when every upward margin stays above onset'),
        DeclareLaunchArgument('x_distance_m',default_value='0.0'),
        DeclareLaunchArgument('speed_m_s',default_value='.001'),
        DeclareLaunchArgument('x_mass_kg',default_value='2.0',
            description='Retain the existing Phase 1 X admittance inertia'),
        DeclareLaunchArgument('x_damping_ns_m',default_value='2.0',
            description='Retain the existing Phase 1 X admittance drag'),
        DeclareLaunchArgument('z_mass_kg',default_value='2.0'),
        DeclareLaunchArgument('z_damping_ns_m',default_value='10.0',
            description='Supervised Gazebo micro-trial value; not a hardware rating'),
        DeclareLaunchArgument('z_force_deadband_n',default_value='0.003',
            description='Measured micro-trial profile; recheck stationary noise for new setups'),
        DeclareLaunchArgument('z_max_speed_m_s',default_value='.002'),
        DeclareLaunchArgument('z_acceleration_m_s2',default_value='0.05',
            description='Local Z admittance velocity slew limit (0 < value <= 0.05 m/s^2); raw F/T safety monitoring is unchanged'),
        DeclareLaunchArgument('z_force_rate_limit_n_s',default_value='0.0',
            description='Opt-in slew of admittance drive force; zero preserves legacy behavior. Measured F/T and safety limits stay unchanged'),
        DeclareLaunchArgument('z_force_direction_confirmation',default_value='false',choices=['false','true'],
            description='Opt-in local reversal confirmation (5*M/D seconds) and fast restoring response; requires positive force slew, no peer input'),
        DeclareLaunchArgument('z_margin_off_m',default_value='auto',
            description='auto: 30mm initially, 20mm for the explicitly extended upward trial; must exceed 15mm'),
        DeclareLaunchArgument('z_early_assist_validation',default_value='false',choices=['false','true'],
            description='Explicit <=20mm round-trip integration test using a larger measured reach reserve; does not qualify the normal 15mm policy'),
        DeclareLaunchArgument('z_margin_on_m',default_value='0.015'),
        DeclareLaunchArgument('z_reach_probe_step_m',default_value='0.005'),
        DeclareLaunchArgument('z_reach_probe_max_m',default_value='0.060'),
        DeclareLaunchArgument('headless',default_value='false',choices=['false','true']),
        DeclareLaunchArgument('keep_gui_open',default_value='true',choices=['false','true']),
        DeclareLaunchArgument('gui_nvidia_offload',default_value='true',choices=['false','true']),
        DeclareLaunchArgument('ros_domain_id',default_value='210'),
        DeclareLaunchArgument('output_directory',default_value=''),OpaqueFunction(function=setup)])
