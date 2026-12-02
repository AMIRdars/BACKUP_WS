"""A return leg must be physically measured, signed and ordered."""
import copy
import pytest
from dual_arm_sequence import round_trip_evidence


def measured_path():
    rows=[]
    for phase,times,positions in [('leader_translation',[1.,2.],[0.,.213]),
                                  ('leader_push',[4.,5.],[.213,0.])]:
        for t,x in zip(times,positions):
            row={'phase':phase,'sim_time':t,'payload_model_gt_receipt_sim_time':t}
            for i in range(3):
                row['leader_p_actual_'+str(i)]=x if i==0 else 0.
                row['follower_p_actual_'+str(i)]=-x if i==0 else 0.
                row['payload_model_gt_position_'+str(i)]=x if i==0 else 0.
                for robot in ('leader','follower'):
                    row[robot+'_tcp_world_evaluation_'+str(i)]=x if i==0 else 0.
            rows.append(row)
    return rows


def test_measured_out_and_back_passes_despite_zero_net_displacement():
    evidence=round_trip_evidence(measured_path(),.213)
    assert evidence['passed']
    assert evidence['legs']['pull']['leader_local_x_displacement_m']==.213
    assert evidence['legs']['push']['leader_local_x_displacement_m']==-.213
    assert evidence['legs']['final_position']['follower_net_local_TCP_xyz_m']==[0.,0.,0.]


def test_a_requested_short_push_is_judged_against_its_measured_final_offset():
    rows=measured_path()
    rows[-1].update(leader_p_actual_0=.163,follower_p_actual_0=-.163,payload_model_gt_position_0=.163)
    evidence=round_trip_evidence(rows,.213,.05)
    assert evidence['passed']
    assert evidence['legs']['final_position']['requested_leader_final_offset_m']==pytest.approx(.163)
    assert not round_trip_evidence(rows,.213)['passed']


def test_return_position_uses_post_push_settling_but_not_turnaround_hold():
    rows=measured_path()
    rows[-1]['follower_p_actual_0']=-.0101
    assert not round_trip_evidence(rows,.213)['passed']
    hold=dict(rows[-1],phase='HOLD',sim_time=7.,follower_p_actual_0=-.0099)
    rows.append(hold)
    evidence=round_trip_evidence(rows,.213)
    assert evidence['passed']
    assert evidence['legs']['final_position']['measurement_phase']=='HOLD'
    assert evidence['legs']['final_position']['settling_after_push_s']==2.
    rows[-1]['follower_p_actual_0']=-.0101
    rows.insert(2,dict(hold,sim_time=3.,follower_p_actual_0=0.))
    assert not round_trip_evidence(rows,.213)['passed']


def test_settling_cannot_hide_missing_push_or_a_bad_stopped_position():
    rows=measured_path()
    rows[-1]['follower_p_actual_0']=-.213
    rows.append(dict(rows[-1],phase='HOLD',sim_time=7.,follower_p_actual_0=0.))
    assert not round_trip_evidence(rows,.213)['passed']

    rows=measured_path()
    rows.append(dict(rows[-1],phase='HOLD',sim_time=7.,follower_p_actual_0=-.0101))
    rows.append(dict(rows[-1],phase='stopped',sim_time=8.,follower_p_actual_0=0.))
    assert not round_trip_evidence(rows,.213)['passed']
    rows.append(dict(rows[-1],phase='HOLD',sim_time=9.,admittance_enabled=False))
    assert not round_trip_evidence(rows,.213)['passed']


@pytest.mark.parametrize('error,passed',[(.0099,True),(.01,True),(.0101,False)])
def test_user_10mm_tolerance_applies_to_measured_following_and_follower_return(error,passed):
    rows=measured_path()
    rows[-1].update(follower_p_actual_0=-error,follower_tcp_world_evaluation_0=error)
    evidence=round_trip_evidence(rows,.213,follower_tolerance_m=.01)
    assert evidence['passed'] is passed
    assert evidence['following']['peak_error_m']==pytest.approx(error)
    assert evidence['checks']['leader_final_position_error_within_tolerance']


def test_good_return_cannot_hide_earlier_following_error_over_10mm():
    rows=measured_path()
    middle=dict(rows[1],sim_time=1.9,follower_tcp_world_evaluation_0=.202)
    rows.insert(1,middle)
    evidence=round_trip_evidence(rows,.213,follower_tolerance_m=.01)
    assert not evidence['passed']
    assert evidence['checks']['follower_final_position_error_within_tolerance']


@pytest.mark.parametrize('tolerance',[0.,-.001,.0101,float('nan')])
def test_invalid_tolerance_does_not_silently_disable_acceptance(tolerance):
    with pytest.raises(ValueError,match='follower tolerance'):
        round_trip_evidence(measured_path(),.213,follower_tolerance_m=tolerance)


def test_explicit_new_following_check_requires_world_FK_but_legacy_call_stays_compatible():
    rows=measured_path()
    for row in rows:
        for key in list(row):
            if '_tcp_world_evaluation_' in key:del row[key]
    assert round_trip_evidence(rows,.213)['passed']
    assert not round_trip_evidence(rows,.213,follower_tolerance_m=.01)['passed']


@pytest.mark.parametrize('failure',['missing_push','same_direction','follower_static','payload_static','stale_GT','wrong_order','partial_return'])
def test_commands_or_partial_reverse_motion_do_not_count_as_success(failure):
    rows=copy.deepcopy(measured_path())
    if failure=='missing_push':rows=rows[:2]
    elif failure=='same_direction':rows[-1]['leader_p_actual_0']=.426
    elif failure=='follower_static':rows[-1]['follower_p_actual_0']=-.213
    elif failure=='payload_static':rows[-1]['payload_model_gt_position_0']=.213
    elif failure=='stale_GT':rows[-1]['payload_model_gt_receipt_sim_time']=4.
    elif failure=='wrong_order':rows[2]['sim_time']=1.5
    elif failure=='partial_return':
        for key in ['leader_p_actual_0','payload_model_gt_position_0']:rows[-1][key]=.0101
        rows[-1]['follower_p_actual_0']=-.0101
    assert not round_trip_evidence(rows,.213)['passed']


def test_beyond_home_push_uses_negative_final_target_and_measured_full_stroke():
    rows=measured_path()
    rows[-1].update(leader_p_actual_0=-.213,follower_p_actual_0=.213,
                   payload_model_gt_position_0=-.213,leader_tcp_world_evaluation_0=-.213,
                   follower_tcp_world_evaluation_0=-.213)
    result=round_trip_evidence(rows,.213,.426,.01)
    assert result['passed']
    assert result['legs']['push']['leader_local_x_displacement_m']==-.426
    assert result['legs']['final_position']['requested_leader_final_offset_m']==-.213
    assert not round_trip_evidence(measured_path(),.213,.426,.01)['passed']
