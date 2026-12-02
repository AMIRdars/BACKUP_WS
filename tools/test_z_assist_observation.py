import math
import pytest
from z_assist_observation import review_assistance


def held(h=.018):
    return {'adm_h_up_m':h,'adm_h_on_m':.015,'adm_h_off_m':.020,
        'adm_predicted_state':'ARM_ONLY',**{'follower_base_cmd_'+str(i):0. for i in range(3)}}


def test_explicit_motion_demo_can_finish_without_unnecessary_base_motion():
    r=review_assistance([held(.055),held(.018)],required=False)
    assert all(r['mandatory_checks'].values())
    assert not r['observed'] and not r['assist_exercise_passed']
    assert not r['qualification_checks']['base_assistance_actually_triggered']


def test_default_assist_exercise_still_requires_actual_motion():
    r=review_assistance([held()],required=True)
    assert not all(r['mandatory_checks'].values()) and not r['assist_exercise_passed']


@pytest.mark.parametrize('h',[.015,.014,math.nan,None])
def test_motion_demo_cannot_hide_low_or_missing_margin(h):
    r=review_assistance([held(h)],required=False)
    assert not all(r['mandatory_checks'].values())


def test_missing_command_record_is_not_zero_motion_evidence():
    row=held();del row['follower_base_cmd_1']
    assert not all(review_assistance([row],required=False)['mandatory_checks'].values())


@pytest.mark.parametrize('required',[False,True])
def test_observed_assist_always_requires_valid_activation_and_recovery(required):
    moving={**held(.014),'follower_base_cmd_0':.001,'adm_predicted_state':'BASE_ASSIST',
        'follower_odom_twist_0':.001,'follower_odom_twist_1':0.,
        'adm_e_arm_m_2':.24,'adm_margin_at_activation_m':.014}
    stopped={**held(.021),'adm_margin_at_recovery_m':.021}
    assert review_assistance([moving,stopped],required=required)['assist_exercise_passed']
    moving['adm_margin_at_activation_m']=.016
    r=review_assistance([moving,stopped],required=required)
    assert not all(r['mandatory_checks'].values()) and not r['assist_exercise_passed']


def test_requested_assist_with_stalled_wheels_never_qualifies():
    moving={**held(.014),'follower_base_cmd_0':.001,'adm_predicted_state':'BASE_ASSIST',
        'follower_odom_twist_0':0.,'follower_odom_twist_1':0.,
        'adm_e_arm_m_2':.24,'adm_margin_at_activation_m':.014}
    stopped={**held(.021),'adm_margin_at_recovery_m':.021}
    r=review_assistance([moving,stopped],required=False)
    assert not r['assist_exercise_passed'] and not all(r['mandatory_checks'].values())


def test_empty_record_does_not_pass_and_flag_is_boolean():
    assert not all(review_assistance([],required=False)['mandatory_checks'].values())
    with pytest.raises(ValueError):review_assistance([held()],required='false')


@pytest.mark.parametrize('change,expected',[
    ({},True),({'adm_h_dir_m':.014},False),({'follower_base_cmd_0':.0011},False),
    ({'follower_base_cmd_0':-.0008},False),({'adm_recovery_braking':False},False),
    ({'adm_h_dir_m':None},False)])
def test_recovery_braking_is_adequate_margin_and_nonaccelerating_same_direction(change,expected):
    from z_assist_observation import valid_recovery_braking
    row={'adm_recovery_braking':'True','adm_h_dir_m':.021,'adm_h_off_m':.020,'follower_base_cmd_0':.0009}
    assert valid_recovery_braking({**row,**change},.001) is expected
