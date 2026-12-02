"""Lower/return must use real signed paths and retain all existing guards."""
import json
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import pytest
from z_admittance_trial import load, plan, motion_evidence, ZFollowingGuard, run_lowering
from z_ascent_evidence import ZAscentEvidence
from z_downward_plan import lower_envelope
from amir_compliance_control.xyz_leader import XYZLeader, xyz_ramped_reference

ROOT=Path(__file__).resolve().parents[1]


def config(distance=.005):
    return {'phase':'2C','base_assist':True,'reach_limited_upward_reference':False,
        'reach_limited_downward_reference':True,'motion_order':'down_up',
        'return_to_start':True,'return_continuous':True,'ascent_ramp_enabled':True,
        'require_base_assist_observed':False,'displacement_xyz_m':[0.,0.,-distance],
        'speed_m_s':.0012,'return_speed_m_s':.0012,
        'controller_parameters':{'z_mass_kg':2.,'z_damping_ns_m':5.,'z_speed_m_s':.002,'z_force_deadband_n':.003}}


def samples():
    result=[]
    for phase,offsets in [('leader_translation',[0.,-.002,-.005]),('HOLD',[-.005,-.005]),
                          ('z_raising',[-.005,-.002,0.]),('z_raise_hold',[0.,0.])]:
        for offset in offsets:
            row={'phase':phase,'adm_enabled':True,'adm_wrench_source_mode':'sensor',
                'adm_delta_Fz_N':.02 if phase=='z_raising' else -.02,
                'adm_Fz_ref_N':-4.6,'adm_z_meas_m':.65+offset,'adm_h_up_m':.03,'adm_h_down_m':.03,
                'adm_h_on_m':.015,'adm_h_off_m':.020,'adm_predicted_state':'ARM_ONLY',
                **{'follower_base_cmd_'+str(j):0. for j in range(3)}}
            for name,prefix in ZAscentEvidence.PREFIXES.items():
                for i,value in enumerate([float(len(name)),0.,.65+offset]):row[prefix+'_'+str(i)]=value
            result.append(row)
    return result


def test_native_reserved_limit_and_both_return_paths_are_preflighted():
    proof=lower_envelope(ROOT);depth=proof['selected_depth_m']
    assert .3<depth<.4
    assert all(a['last_valid_depth_m']-depth>=.020-1e-12 for a in proof['arms'].values())
    result=plan(ROOT,config(depth))
    for arm in result['arms'].values():
        assert arm['peak_joint_speed_rad_s']<.0285
        assert arm['return']['end_position_error_m']<1e-6
    with pytest.raises(ValueError,match='reserve'):plan(ROOT,config(.399))


@pytest.mark.parametrize('changes',[{'motion_order':'up_down'}, {'base_assist':False},
    {'return_to_start':False}, {'reach_limited_downward_reference':False},
    {'reach_limited_upward_reference':True}, {'displacement_xyz_m':[0.,0.,.005]}])
def test_downward_round_trip_needs_separate_permission(tmp_path,changes):
    p=tmp_path/'c.json';p.write_text(json.dumps({**config(),**changes}))
    with pytest.raises(ValueError):load(p)


def test_incremental_descent_matches_offline_and_real_return_is_required():
    c=config();rows=samples();evidence=ZAscentEvidence(c,.01)
    for row in rows:evidence.observe(row)
    actual=motion_evidence(rows,c,.01)
    assert actual['passed'] and actual['descent']==evidence.result()
    bad=[dict(r) for r in rows]
    for row in bad:
        if row['phase'].startswith('z_rais'):row['follower_tcp_world_evaluation_2']=.645
    assert not motion_evidence(bad,c,.01)['passed']


def test_same_guard_baseline_covers_upward_return_and_detects_transient_error():
    guard=ZFollowingGuard();rows=samples()
    assert all(guard.observe(r)==0 for r in rows)
    row=dict(rows[-1]);row['follower_tcp_world_evaluation_2']+=.011
    assert guard.observe(row)>.01


def test_speeds_apply_to_downward_first_leg_and_upward_return():
    values={'z_first_leg_downward':True,'z_return_ramp_enabled':True,
        'z_ascent_ramp_enabled':True,'z_return_speed_m_s':.0008,'arm_acceleration_m_s2':.0012}
    leader=SimpleNamespace(p=values.__getitem__,motion_speed=.0012)
    for sign,speed in [(-1,.0012),(1,.0008)]:
        d=np.array([0.,0.,sign*.1])
        for got,want in zip(XYZLeader.path_reference(leader,3.,d),xyz_ramped_reference(3.,d,speed,.0012)):
            np.testing.assert_allclose(got,want,rtol=0,atol=1e-12)


def test_upward_goal_goes_only_to_leader_and_keeps_follower_reference(tmp_path):
    c=config();c['base_assist']=False
    sim=[10.];state={'leader':{'accepted_goals':1,'completed_goals':1}};sent=[]
    follower={'Fz_ref_N':-4.6,'p_home_m':[.45,0,.65],'v_z_adm_m_s':0.,'z_error_m':0.}
    original=dict(follower)
    def wait(predicate,*args):
        for _ in range(50):
            if predicate():return
            sim[0]+=.1
        raise TimeoutError('predicate never completed')
    def publish(msg):
        sent.append(msg.vector.z);state['leader'].update(accepted_goals=2,completed_goals=2)
    report={'completed_waypoints':[]};phase=['HOLD']
    run_lowering(rows=[],c=c,tolerance=.01,out=tmp_path,report=report,phase=phase,sim=sim,state=state,
        goal=SimpleNamespace(publish=publish),wait=wait,simwait=lambda s:sim.__setitem__(0,sim[0]+s),
        adm=follower,base={},latest={},ascent_evidence=SimpleNamespace(count=5,result=lambda:{'passed':True}))
    assert sent==[.005] and phase==['z_raise_hold'] and follower==original
    assert report['leader_raise_completed']


def test_upward_return_is_in_the_same_source_alignment_window():
    from z_observer_coherence import NOMINAL_PHASES
    assert {'z_raising','z_raise_settle','z_raise_hold'}.issubset(NOMINAL_PHASES)


def test_floor_guard_uses_actual_collision_box_and_measured_orientation():
    from z_downward_plan import DownwardFloorGuard
    from amir_native_arm_support import SCENE
    guard=DownwardFloorGuard(ROOT/SCENE/'world.sdf')
    row={**{'payload_model_gt_position_'+str(i):v for i,v in enumerate([0.,0.,.3])},
         **{'payload_model_gt_orientation_xyzw_'+str(i):v for i,v in enumerate([0.,0.,0.,1.])}}
    assert guard.lowest(row)==pytest.approx(.26)
    row.update({'payload_model_gt_orientation_xyzw_0':2**-.5,'payload_model_gt_orientation_xyzw_3':2**-.5})
    assert guard.lowest(row)==pytest.approx(.285)
    row['payload_model_gt_orientation_xyzw_3']=float('nan')
    with pytest.raises(ValueError):guard.lowest(row)
