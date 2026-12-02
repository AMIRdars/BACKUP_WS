"""Physical reference invariants for the opt-in slew-limited Z experiment."""
import numpy as np
import pytest

from amir_compliance_control.vertical_admittance import VerticalAdmittance
from amir_compliance_control.vertical_base_assist import VerticalBaseAssist


def core(acceleration, mass=2., damping=5.):
    return VerticalAdmittance(mass=mass, damping=damping, deadband=.003,
                              speed=.002, acceleration=acceleration)


@pytest.mark.parametrize('sign', [-1., 1.])
@pytest.mark.parametrize('mass,damping', [(2., 5.), (2., 10.), (10., 20.)])
def test_brief_opposing_force_cannot_instantaneously_reverse_measured_cruise(sign, mass, damping):
    # The saved lowering run briefly generated an opposite 0.075 N increment.
    # This is only a mechanics test, not a replay qualification of new physics.
    bounded, previous = core(.0012, mass, damping), core(.05, mass, damping)
    for item in (bounded, previous):
        for _ in range(400):
            item.step(sign*(.003+damping*.0012), .01)
    x_before = bounded.x
    for _ in range(70):
        bounded.step(-sign*.075, .01)
        previous.step(-sign*.075, .01)
        assert bounded.v*sign > 0
    assert previous.v*sign < 0
    assert (bounded.x-x_before)*sign > 0


@pytest.mark.parametrize('sign', [-1., 1.])
@pytest.mark.parametrize('mass,damping', [(2., 5.), (2., 10.), (10., 20.)])
def test_persistent_force_still_reverses_and_released_reference_keeps_height(sign, mass, damping):
    item = core(.0012, mass, damping)
    for _ in range(400):
        item.step(sign*(.003+damping*.0012), .01)
    history = []
    for _ in range(400):
        item.step(-sign*(.003+damping*.003), .01)
        history.append(item.v)
    assert item.v == pytest.approx(-sign*.002)
    assert np.max(np.abs(np.diff(history))) <= .0012*.01+1e-12
    for _ in range(1000):
        item.step(0., .01)
    held = item.x
    for _ in range(100):
        item.step(0., .01)
    assert item.v == pytest.approx(0., abs=1e-10)
    assert item.x == pytest.approx(held, abs=1e-10)


def test_real_recovery_dwell_does_not_exhaust_20mm_budget_with_better_candidate():
    # Saved failed trial: adequate reserve at 19.653mm travel, still at 1mm/s.
    # A further 0.3s at full speed plus braking crossed the existing 20mm guard.
    assist = VerticalBaseAssist(off=.020)
    assist.state = 'BASE_ASSIST'
    assist.direction = 1
    assist.velocity = .001
    travel = initial = .019652743622394494
    speeds = []
    for _ in range(30):
        travel += assist.velocity*.02  # one control-cycle actuator delay
        h = .0208-(travel-initial)
        candidates = [{'dx_body_m':dx, 'valid':True, 'h_up_m':margin, 'h_down_m':.055}
                      for dx, margin in [(0., h), (.005, h+.004), (-.005, h-.004)]]
        value = assist.step(candidates, 1, .02, enabled=True, collision_permit=True)
        speeds.append(value['command_m_s'])
        assert travel < .020
        assert not value['stop_reason']
        if value['state']=='BASE_ASSIST':
            assert value['recovery_braking']
    assert speeds[0] < .001
    assert np.max(np.diff(speeds)) <= 1e-12
    assert assist.state == 'ARM_ONLY' and speeds[-1] == 0
    assert assist.recovery_margin > .020


def test_braking_does_not_complete_recovery_if_reserve_falls_below_off():
    assist = VerticalBaseAssist(off=.020)
    assist.state, assist.direction, assist.velocity = 'BASE_ASSIST', 1, .001
    def choices(h):
        return [{'dx_body_m':dx, 'valid':True, 'h_up_m':margin, 'h_down_m':.055}
                for dx, margin in [(0., h), (.005, h+.004), (-.005, h-.004)]]
    for _ in range(5):
        assist.step(choices(.021), 1, .02, enabled=True, collision_permit=True)
    value = assist.step(choices(.019), 1, .02, enabled=True, collision_permit=True)
    assert value['state'] == 'BASE_ASSIST'
    assert not value['recovery_braking']
    assert assist.recovery_margin is None
    assert value['command_m_s'] > .0005


@pytest.mark.parametrize('sign', [-1., 1.])
def test_travel_budget_brakes_before_guard_and_waits_without_creeping(sign):
    assist=VerticalBaseAssist(off=.020)
    assist.state,assist.direction,assist.velocity='BASE_ASSIST',1,sign*.001
    travel=.0195
    for _ in range(100):
        travel+=abs(assist.velocity)*.02  # measured actuator one-cycle lag
        choices=[{'dx_body_m':dx,'valid':True,'h_up_m':h,'h_down_m':.055}
                 for dx,h in [(0.,.018),(sign*.005,.022),(-sign*.005,.014)]]
        value=assist.step(choices,1,.02,enabled=True,collision_permit=True,
            travel_remaining_m=.020-travel,measured_speed_m_s=abs(assist.velocity))
        assert travel<.020
        assert not value['stop_reason']
    assert assist.travel_braking and assist.velocity==0.
    assert assist.state=='BASE_ASSIST' and assist.recovery_margin is None
    stopped=travel
    # Arm tracking continues while the stopped base awaits margin recovery.
    for _ in range(20):
        choices=[{'dx_body_m':dx,'valid':True,'h_up_m':h,'h_down_m':.055}
                 for dx,h in [(0.,.021),(sign*.005,.025),(-sign*.005,.017)]]
        assist.step(choices,1,.02,enabled=True,collision_permit=True,
            travel_remaining_m=.020-travel,measured_speed_m_s=0.)
        travel+=abs(assist.velocity)*.02
    assert assist.state=='ARM_ONLY' and travel==stopped


@pytest.mark.parametrize('remaining,speed', [(float('nan'),0.),(-.001,0.),(.01,-.001),(.01,float('nan'))])
def test_invalid_travel_observation_cannot_advance_assist(remaining,speed):
    assist=VerticalBaseAssist()
    with pytest.raises(ValueError,match='travel budget'):
        assist.step([],1,.02,travel_remaining_m=remaining,measured_speed_m_s=speed)
    assert assist.state=='ARM_ONLY' and assist.velocity==0. and assist.pending==0.
