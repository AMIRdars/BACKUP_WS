"""Scientific graph quantities must be independent of distinct grasp origins."""
from copy import deepcopy
import numpy as np
import pytest
from amir_following_plot import compare, PREFIX, GRIP_CHANNELS, grip_samples


def samples():
    rows=[]
    for t,phase,x in [(10.,'leader_translation',0.),(11.,'leader_translation',.213),
                      (12.,'leader_push',-.213),(13.,'HOLD',-.213)]:
        r={'sim_time':str(t),'phase':phase,'admittance_enabled':'True'}
        for name,prefix in PREFIX.items():
            origin={'leader':-.6,'follower':.6,'object':0.}[name]
            for j in range(3):r[prefix+'_'+str(j)]=str(origin+x if j==0 else .65 if j==2 else 0.)
        rows.append(r)
    return rows


def test_world_displacements_match_despite_separated_absolute_grasp_positions():
    rows,t,p,d,v,e=compare(samples())
    assert p['leader'][0,0]!=p['follower'][0,0]
    for name in PREFIX:np.testing.assert_allclose(d[name][:,0],[0,.213,-.213,-.213])
    np.testing.assert_allclose(e,0,atol=1e-14)


def test_each_origin_can_be_translated_independently_without_changing_graph():
    rows=samples();original=compare(rows)
    for i,name in enumerate(PREFIX):
        for r in rows:
            for j in range(3):
                k=PREFIX[name]+'_'+str(j);r[k]=str(float(r[k])+10*(i+1)+j)
    shifted=compare(rows)
    for name in PREFIX:np.testing.assert_allclose(original[3][name],shifted[3][name],atol=1e-14)
    np.testing.assert_allclose(original[5],shifted[5],atol=1e-14)


def test_3D_error_includes_y_and_z_and_does_not_hide_an_earlier_peak():
    rows=samples();r=rows[1]
    for j,offset in enumerate([.001,.002,.002]):
        key=PREFIX['follower']+'_'+str(j);r[key]=str(float(r[key])+offset)
    *_,v,e=compare(rows)
    assert e[1]==pytest.approx(.003)
    np.testing.assert_allclose(v[1],[.001,.002,.002])
    assert e[-1]==pytest.approx(0,abs=1e-14)


def test_preparation_is_ignored_and_final_active_hold_is_included():
    rows=samples();prep=deepcopy(rows[0]);prep.update(phase='BASE_APPROACH',sim_time='1')
    disabled=deepcopy(rows[-1]);disabled.update(admittance_enabled='False',phase='HOLD',sim_time='14')
    selected,t,*_=compare([prep,*rows,disabled])
    assert len(selected)==4 and selected[-1]['phase']=='HOLD'
    assert t[0]==10 and t[-1]==13


@pytest.mark.parametrize('value',['', 'nan'])
def test_missing_or_nonfinite_positions_are_not_fabricated(value):
    rows=samples();rows[1]['follower_tcp_world_evaluation_2']=value
    with pytest.raises(ValueError,match='missing/nonfinite'):compare(rows)


def test_backwards_observer_time_is_rejected():
    rows=samples();rows[1]['sim_time']='9'
    with pytest.raises(ValueError,match='monotonic'):compare(rows)


def test_cached_enabled_values_after_shared_stop_are_not_treated_as_motion():
    rows=samples();after=deepcopy(rows[-1]);after.update(sim_time='14',stop_reason='requested stop')
    selected,*_=compare([*rows,after])
    assert len(selected)==4


def test_recorded_acceptance_endpoint_excludes_later_cleanup_rows():
    rows=samples();after=deepcopy(rows[-1]);after['sim_time']='13.02'
    selected,*_=compare([*rows,after],end_time=13.)
    assert len(selected)==4 and selected[-1]['sim_time']=='13.0'


def test_gripper_channel_order_and_contact_state_are_preserved():
    row = {}
    for i, (robot, side) in enumerate(GRIP_CHANNELS):
        row[robot+'_native_'+side+'_force_N'] = str(10+i)
        row[robot+'_native_'+side+'_contact'] = 'True' if i % 2 == 0 else 'False'
    forces, contacts = grip_samples([row])
    assert forces == [[10., 11., 12., 13.]]
    assert contacts == [[True, False, True, False]]


@pytest.mark.parametrize('value', ['', None, 'nan', 'inf', '-1', 'invalid'])
def test_missing_or_invalid_gripper_force_never_becomes_zero(value):
    forces, contacts = grip_samples([{'leader_native_left_force_N': value}])
    assert forces == [[None, None, None, None]]
    assert contacts == [[None, None, None, None]]


def test_zero_gripper_force_and_no_contact_are_valid_recorded_values():
    forces, contacts = grip_samples([{'leader_native_left_force_N': '0',
                                      'leader_native_left_contact': False}])
    assert forces[0][0] == 0.
    assert contacts[0][0] is False
