import numpy as np
import pytest
from amir_compliance_control.force_deadband import StationaryForceDeadband

@pytest.mark.parametrize('both',[False,True])
def test_measured_noise_is_frozen_without_a_moving_target_or_retare(both):
    c=StationaryForceDeadband(both_axes=both)
    for i in range(101):c.record(i*.01,[1e-5*np.sin(i),2e-6*np.cos(i)],True)
    e=c.freeze(1.,.003)
    assert e['effective_force_deadband_xy_N'][0]==pytest.approx(10*e['stationary_noise_peak_xy_N'][0] if both else .003)
    assert e['effective_force_deadband_xy_N'][1]==pytest.approx(2e-5)
    assert e['deadband_scope']==('measured_XY' if both else 'legacy_X_measured_Y')
    assert e['deadband_calibration_samples']==101
    c.record(1.01,[0,0],False)
    with pytest.raises(ValueError):c.freeze(1.01,.003)


def test_planar_noise_calibration_keeps_existing_ceiling_and_rejects_insufficient_data():
    c=StationaryForceDeadband(both_axes=True)
    with pytest.raises(ValueError):c.freeze(0,.003)
    for i in range(101):c.record(i*.01,[.00031,0],True)
    with pytest.raises(ValueError):c.freeze(1.,.003)
    with pytest.raises(ValueError):StationaryForceDeadband(both_axes='true')
