"""Optional force shaping must preserve real force response and legacy mode."""
import importlib.util
from pathlib import Path

import numpy as np
import pytest

from amir_compliance_control.vertical_admittance import VerticalAdmittance


def core(rate, confirm=False):
    return VerticalAdmittance(2., 5., .003, .002, .05, force_rate_limit=rate, confirm_direction=confirm)


def test_disabled_shaper_is_bitwise_equal_to_saved_legacy_mechanics():
    path = Path(__file__).resolve().parents[1]/'audits/z_force_response_20261128/before/src/humbleble_ws/amir_compliance_control/amir_compliance_control/vertical_admittance.py'
    spec = importlib.util.spec_from_file_location('saved_z_mechanics', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    before, current = module.VerticalAdmittance(2., 5., .003, .002, .05), core(0.)
    for index, force in enumerate(np.random.default_rng(42).uniform(-.15, .15, 500)):
        dt = .008 if index%2 else .012
        assert current.step(force, dt) == before.step(force, dt)
        assert current.v == before.v and current.saturated == before.saturated


@pytest.mark.parametrize('sign', [-1., 1.])
def test_saved_opposing_force_pulse_does_not_reverse_the_reference(sign):
    shaped, legacy = core(.01), core(0.)
    for item in (shaped, legacy):
        for _ in range(400):
            item.step(sign*.009, .01)
    before = shaped.x
    for _ in range(100):
        shaped.step(-sign*.075, .01)
        legacy.step(-sign*.075, .01)
        assert shaped.v*sign > 0
    assert (shaped.x-before)*sign > 0 and legacy.v*sign < 0


@pytest.mark.parametrize('sign', [-1., 1.])
def test_sustained_true_force_reverses_and_large_force_does_not_wind_up(sign):
    item = core(.01)
    for _ in range(400):
        item.step(sign*.009, .01)
    for _ in range(500):
        item.step(-sign*10., .01)
        assert abs(item.drive_force) <= .013+1e-12
    assert item.v == pytest.approx(-sign*.002, abs=1e-6)
    for _ in range(150):
        item.step(0., .01)
    assert item.drive_force == 0.
    for _ in range(800):
        item.step(0., .01)
    held = item.x
    for _ in range(100):
        item.step(0., .01)
    assert item.x == pytest.approx(held, abs=1e-10)


@pytest.mark.parametrize('sign', [-1., 1.])
def test_gentle_force_ramp_within_rate_envelope_is_passed_unchanged(sign):
    item = core(.01)
    for force in np.linspace(0., sign*.012, 241):
        item.step(force, .01)
        assert item.drive_force == pytest.approx(force, abs=1e-14)


@pytest.mark.parametrize('force,dt', [(float('nan'), .01), (.1, 0.), (.1, .051)])
def test_invalid_input_does_not_advance_force_filter_either(force, dt):
    item = core(.01)
    item.step(.01, .01)
    before = item.x, item.v, item.drive_force
    with pytest.raises(ValueError):
        item.step(force, dt)
    assert (item.x, item.v, item.drive_force) == before


@pytest.mark.parametrize('sign', [-1., 1.])
def test_two_second_opposing_load_does_not_reverse_confirmed_motion(sign):
    item = core(.01, True)
    for _ in range(400):
        item.step(sign*.009, .01)
    assert item.direction == sign
    before = item.x
    for _ in range(200):
        item.step(-sign*.075, .01)
        assert item.v*sign >= 0
    assert (item.x-before)*sign >= 0
    # Saved failed run had a restoring measured force of -0.018 N while the
    # drive remained in the deadband. Restoring response must not wait now.
    item.step(sign*.018, .01)
    assert item.drive_force == pytest.approx(sign*.013)
    assert item.direction == sign and item.reversal_time == 0


@pytest.mark.parametrize('sign', [-1., 1.])
def test_true_persistent_reversal_is_followed_without_peer_or_goal_input(sign):
    item = core(.01, True)
    for _ in range(400):
        item.step(sign*.009, .01)
    for _ in range(800):
        item.step(-sign*.075, .01)
    assert item.direction == -sign
    assert item.v == pytest.approx(-sign*.002, abs=1e-6)
    item.step(0., .01)
    assert item.drive_force == 0.
    for _ in range(1000):
        item.step(0., .01)
    held = item.x
    for _ in range(100):
        item.step(0., .01)
    assert item.x == pytest.approx(held, abs=1e-10)


def test_confirmation_cannot_silently_enable_without_force_shaping():
    with pytest.raises(ValueError, match='direction confirmation'):
        core(0., True)


@pytest.mark.parametrize('sign', [-1., 1.])
def test_return_from_short_provisional_reversal_does_not_wait_again(sign):
    item=core(.01,True)
    for _ in range(400):item.step(sign*.0105,.01)
    for _ in range(370):item.step(-sign*.075,.01)
    assert item.direction==-sign
    assert item.established_direction==sign
    item.step(sign*.0185,.01)
    assert item.direction==sign and item.reversal_time==0.
    assert item.drive_force==pytest.approx(sign*.013)
    for _ in range(100):item.step(sign*.0185,.01)
    assert item.v*sign>0


@pytest.mark.parametrize('sign', [-1., 1.])
def test_persistent_reversal_establishes_new_history_after_real_reference_travel(sign):
    item=core(.01,True)
    for _ in range(400):item.step(sign*.0105,.01)
    for _ in range(800):item.step(-sign*.075,.01)
    assert item.established_direction==-sign
    item.step(sign*.075,.01)
    assert item.direction==-sign and item.reversal_time==0.
