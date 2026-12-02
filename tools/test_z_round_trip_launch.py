"""Exercise the preset through the real included launch and runtime mapping."""
import importlib.util
import json
from pathlib import Path

import pytest
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions

ROOT = Path(__file__).resolve().parents[1]
LAUNCH = ROOT / 'src/humbleble_ws/cooperative_transport_bringup/launch/compliance_z_round_trip.launch.py'


def configuration(**overrides):
    spec = importlib.util.spec_from_file_location('z_round_trip_entry', LAUNCH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    context.launch_configurations.update(overrides)
    description = module.generate_launch_description()
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    include = next(a for a in description.entities if isinstance(a, IncludeLaunchDescription))
    mapped = {name: perform_substitutions(context, normalize_to_list_of_substitutions(value))
              for name, value in include.launch_arguments}
    context.launch_configurations.update(mapped)
    # Execute only argument declarations, never the process or OpaqueFunction.
    for action in include.launch_description_source.get_launch_description(context).entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    return context


def test_default_round_trip_preserves_grasp_assist_and_monitoring(tmp_path):
    from z_admittance_runtime import setup
    context = configuration(output_directory=str(tmp_path / 'run'), headless='true')
    actions = setup(context)
    config = json.loads((tmp_path / 'run/z_config.json').read_text())
    assert config['displacement_xyz_m'] == [0., 0., .250]
    assert config['return_to_start'] and config['ascent_ramp_enabled']
    assert config['return_continuous']
    assert config['speed_m_s'] == config['return_speed_m_s'] == .0012
    assert config['controller_parameters']['z_speed_m_s'] == .002
    assert config['grip_position_hold_validation'] and config['require_base_assist_observed']
    assert config['base_assist'] and not config['early_assist_validation']
    assert config['controller_parameters']['z_margin_off_m'] == .020
    assert config['controller_parameters']['z_mass_kg'] == 2.
    assert config['controller_parameters']['z_damping_ns_m'] == 5.
    assert len([a for a in actions if isinstance(a, ExecuteProcess)]) == 1
    process = next(a for a in actions if isinstance(a, ExecuteProcess))
    process.prepare(context)
    cmd = process.process_details['cmd']
    assert cmd[cmd.index('--dual-arm-follow-tolerance') + 1] == '.01'
    assert cmd[cmd.index('--follower-control-rate-hz') + 1] == '50'


def test_original_qualified_speed_can_be_selected_and_down_speed_follows_up(tmp_path):
    from z_admittance_runtime import setup
    context = configuration(output_directory=str(tmp_path / 'run'), speed_m_s='0.0008',
                            z_max_speed_m_s='0.002', z_return_continuous='false')
    setup(context)
    config = json.loads((tmp_path / 'run/z_config.json').read_text())
    assert config['speed_m_s'] == config['return_speed_m_s'] == .0008
    assert config['controller_parameters']['z_speed_m_s'] == .002
    legacy = json.loads((ROOT / 'audits/z_native250_20261127_233115/z_config.json').read_text())
    assert config == {**legacy, 'return_continuous': False}


@pytest.mark.parametrize('speed', ['nan', '0', '0.0051'])
def test_invalid_speed_fails_before_creating_output_or_starting_process(tmp_path, speed):
    from z_admittance_runtime import setup
    context = configuration(output_directory=str(tmp_path / 'run'), speed_m_s=speed)
    with pytest.raises(ValueError):
        setup(context)
    assert not (tmp_path / 'run').exists()


@pytest.mark.parametrize('value', ['nan', 'inf', '0', '-0.001', '0.05001'])
def test_reference_acceleration_rejected_before_any_scene_or_output(tmp_path, value):
    from z_admittance_runtime import setup
    context = configuration(output_directory=str(tmp_path / 'run'), z_acceleration_m_s2=value)
    with pytest.raises(ValueError, match='reference acceleration'):
        setup(context)
    assert not (tmp_path / 'run').exists()


def test_local_reference_slew_override_preserves_force_contact_and_tracking_guards(tmp_path):
    from z_admittance_runtime import setup
    baseline = configuration(output_directory=str(tmp_path / 'old'), headless='true')
    candidate = configuration(output_directory=str(tmp_path / 'new'), headless='true',
                              z_acceleration_m_s2='0.0012')
    setup(baseline)
    setup(candidate)
    old = json.loads((tmp_path / 'old/z_config.json').read_text())
    new = json.loads((tmp_path / 'new/z_config.json').read_text())
    old['controller_parameters']['z_acceleration_m_s2'] = .0012
    assert new == old


@pytest.mark.parametrize('value', ['nan', 'inf', '-0.001'])
def test_force_reference_rate_rejected_before_scene(tmp_path, value):
    from z_admittance_runtime import setup
    with pytest.raises(ValueError, match='force reference slew'):
        setup(configuration(output_directory=str(tmp_path / 'run'), z_force_rate_limit_n_s=value))
    assert not (tmp_path / 'run').exists()


def test_force_reference_shaping_is_explicit_and_keeps_existing_force_limits(tmp_path):
    from z_admittance_runtime import setup
    setup(configuration(output_directory=str(tmp_path / 'old'), headless='true'))
    setup(configuration(output_directory=str(tmp_path / 'new'), headless='true', z_force_rate_limit_n_s='.01'))
    old = json.loads((tmp_path / 'old/z_config.json').read_text())
    new = json.loads((tmp_path / 'new/z_config.json').read_text())
    assert 'z_force_rate_limit_n_s' not in old['controller_parameters']
    old['controller_parameters']['z_force_rate_limit_n_s'] = .01
    assert new == old


def test_confirmation_requires_explicit_shaping_before_creating_output(tmp_path):
    from z_admittance_runtime import setup
    with pytest.raises(ValueError, match='direction confirmation'):
        setup(configuration(output_directory=str(tmp_path / 'run'), z_force_direction_confirmation='true'))
    assert not (tmp_path / 'run').exists()


def test_local_confirmation_policy_is_forwarded_without_peer_state(tmp_path):
    from z_admittance_runtime import setup
    from z_admittance_trial import load
    setup(configuration(output_directory=str(tmp_path / 'run'), z_force_rate_limit_n_s='.01',
                        z_force_direction_confirmation='true', headless='true'))
    c = load(tmp_path/'run/z_config.json')
    assert c['controller_parameters']['z_force_direction_confirmation'] is True
    assert c['controller_parameters']['z_force_rate_limit_n_s'] == .01
