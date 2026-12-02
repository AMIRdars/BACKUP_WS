"""Continuous lowering must preserve reach preflight, quiet hold and references."""
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from z_admittance_trial import load, plan, return_segments, run_lowering

ROOT = Path(__file__).resolve().parents[1]


def config(**overrides):
    return {'phase': '2C', 'base_assist': True, 'reach_limited_upward_reference': True,
            'return_to_start': True, 'return_continuous': True, 'ascent_ramp_enabled': True,
            'displacement_xyz_m': [0., 0., .250], 'speed_m_s': .0015, 'return_speed_m_s': .0015,
            'controller_parameters': {'z_mass_kg': 2., 'z_damping_ns_m': 5.,
                                      'z_speed_m_s': .004}, **overrides}


@pytest.mark.parametrize('overrides', [
    {'return_to_start': False}, {'return_continuous': 'true'},
    {'displacement_xyz_m': [.001, 0., .005]},
    {'displacement_xyz_m': [0., 0., -.005]},
    {'displacement_xyz_m': [0., 0., .251]},
])
def test_invalid_continuous_return_is_rejected_before_motion(tmp_path, overrides):
    path = tmp_path / 'config.json'
    path.write_text(json.dumps(config(**overrides)))
    with pytest.raises(ValueError):
        load(path)


def test_full_return_preflights_both_unchanged_arms_and_reaches_home():
    c = config()
    proof = plan(ROOT, c)
    assert return_segments(.250, c) == [.250]
    assert len(return_segments(.250, {})) == 50  # Original trial remains segmented.
    assert proof['return_segments'] == 1
    assert proof['return_duration_s'] == pytest.approx(proof['duration_s'])
    for arm in proof['arms'].values():
        assert arm['return']['peak_joint_speed_rad_s'] < .03 * .95
        assert arm['return']['peak_joint_acceleration_rad_s2'] < .15 * .95
        assert arm['return']['end_position_error_m'] < 1e-6


@pytest.mark.parametrize('quiet', [True, False])
def test_one_return_goal_keeps_Fz_home_and_requires_measured_local_settling(tmp_path, quiet):
    c = config(base_assist=False)  # Isolate the unchanged local endpoint condition.
    sim = [10.]
    follower = {'Fz_ref_N': -4.6, 'p_home_m': [.45, 0., .65],
                'v_z_adm_m_s': 0., 'z_error_m': 0. if quiet else .0002}
    before = dict(follower)
    state = {'leader': {'accepted_goals': 1, 'completed_goals': 1}}
    sent = []
    def publish(msg):
        sent.append(msg.vector.z)
        state['leader']['accepted_goals'] += 1
        state['leader']['completed_goals'] += 1
    def wait(predicate, *args):
        for _ in range(400):
            if predicate():
                return
            sim[0] += .1
        raise AssertionError('unbounded wait')
    report = {'completed_waypoints': []}
    evidence = SimpleNamespace(count=1, result=lambda: {'passed': True})
    def run():
        run_lowering(rows=[], c=c, tolerance=.01, out=tmp_path, report=report,
            phase=['HOLD'], sim=sim, state=state, goal=SimpleNamespace(publish=publish),
            wait=wait, simwait=lambda s: sim.__setitem__(0, sim[0]+s), adm=follower,
            base={}, latest={}, ascent_evidence=evidence)
    if quiet:
        run()
        assert report['leader_lower_completed'] and report['z_lower_settling_sim_s'] >= .5
    else:
        with pytest.raises(RuntimeError, match='did not settle'):
            run()
        assert not report.get('leader_lower_completed')
    assert sent == [-.250] and follower == before


def test_continuous_flag_is_evaluation_sequencing_only(tmp_path):
    from test_z_round_trip_launch import configuration
    from z_admittance_runtime import setup
    ctx = configuration(output_directory=str(tmp_path / 'run'), speed_m_s='.0015',
                        z_return_continuous='true')
    setup(ctx)
    saved = json.loads((tmp_path / 'run/z_config.json').read_text())
    assert saved['return_continuous'] is True
    assert 'return_continuous' not in saved['controller_parameters']
    assert saved['return_to_start'] and saved['require_base_assist_observed']
