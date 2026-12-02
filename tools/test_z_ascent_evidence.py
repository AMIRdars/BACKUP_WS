"""Differential acceptance tests against the frozen pre-incremental code."""
import importlib.util
from pathlib import Path
import numpy as np
import pytest
from z_ascent_evidence import ZAscentEvidence
from z_assist_observation import AssistanceEvidence

ROOT=Path(__file__).resolve().parents[1]
BEFORE=ROOT/'audits/z_grip_hold_calibration_20261123/before_incremental/tools'


def reference(name):
    spec=importlib.util.spec_from_file_location('frozen_'+name,BEFORE/(name+'.py'))
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    return module


def assert_equal(actual,expected):
    if isinstance(expected,dict):
        assert actual.keys()==expected.keys()
        for key in expected:assert_equal(actual[key],expected[key])
    elif isinstance(expected,(list,tuple)):
        np.testing.assert_allclose(actual,expected,rtol=0,atol=0,equal_nan=True)
    elif isinstance(expected,float):
        np.testing.assert_allclose(actual,expected,rtol=0,atol=0,equal_nan=True)
    else:assert actual==expected


def samples(moving=True):
    rows=[{'phase':'preparation'}]
    for i in range(11):
        row={'phase':'HOLD' if i>=8 else 'leader_translation',
            'adm_enabled':True,'adm_wrench_source_mode':'sensor',
            'adm_delta_Fz_N':.01,'adm_z_meas_m':1.,
            'adm_h_up_m':.03,'adm_h_on_m':.015,'adm_h_off_m':.020,
            'adm_predicted_state':'ARM_ONLY','adm_margin_at_recovery_m':.021,
            **{'follower_base_cmd_'+str(j):0. for j in range(3)}}
        d=min(i/8,1)*.25
        for robot,prefix in ZAscentEvidence.PREFIXES.items():
            error=0. if robot=='leader' else -.002 if robot=='follower' else -.001
            row.update({prefix+'_'+str(j):v for j,v in enumerate([float(len(robot)),0.,1.+d+error*min(i,1)])})
        if moving and i==7:row.update(follower_base_cmd_0=.001,adm_predicted_state='BASE_ASSIST',
            follower_odom_twist_0=.001,follower_odom_twist_1=0.,adm_e_arm_m_2=.24,adm_margin_at_activation_m=.014)
        rows.append(row)
    return rows


CONFIG={'displacement_xyz_m':[0.,0.,.25],'return_to_start':True,
    'reach_limited_upward_reference':True,'controller_parameters':{'z_force_deadband_n':.003}}


@pytest.mark.parametrize('fault',[None,'endpoint','transient_error','nonfinite','synthetic_force',
    'no_force','unstable_hold','stalled_base','early_assist','no_recovery'])
def test_all_rows_and_failures_match_historical_evidence(fault):
    rows=samples()
    if fault=='endpoint':rows[-1]['follower_tcp_world_evaluation_2']+=.020
    if fault=='transient_error':rows[5]['follower_tcp_world_evaluation_2']+=.020
    if fault=='nonfinite':rows[5]['follower_tcp_world_evaluation_2']=np.nan
    if fault=='synthetic_force':rows[5]['adm_wrench_source_mode']='synthetic'
    if fault=='no_force':
        for row in rows[1:]:row['adm_delta_Fz_N']=0.
    if fault=='unstable_hold':rows[-1]['adm_z_meas_m']+=.002
    if fault=='stalled_base':rows[8]['follower_odom_twist_0']=0.
    if fault=='early_assist':rows[8]['adm_margin_at_activation_m']=.016
    if fault=='no_recovery':rows[-1]['adm_margin_at_recovery_m']=None
    live=ZAscentEvidence(CONFIG,.01)
    for row in rows:live.observe(row)
    expected=reference('z_admittance_trial').motion_evidence(rows,{**CONFIG,'return_to_start':False},.01)
    assert_equal(live.result(),expected)
    assert live.count==11 and live.result()['passed']==(fault is None)


@pytest.mark.parametrize('required',[True,False])
@pytest.mark.parametrize('moving',[True,False])
def test_incremental_assist_matches_independent_old_reference(required,moving):
    rows=samples(moving)[1:];e=AssistanceEvidence(required=required)
    for row in rows:e.observe(row)
    assert_equal(e.result(),reference('z_assist_observation').review_assistance(rows,required=required))


def test_empty_evidence_and_nonfinite_samples_cannot_pass():
    e=ZAscentEvidence(CONFIG,.01)
    with pytest.raises(ValueError,match='missing measured'):e.result()
    row=samples()[1];row['leader_tcp_world_evaluation_0']=np.inf
    with pytest.warns(RuntimeWarning,match='invalid value'):e.observe(row)
    assert not e.result()['passed'] and not e.result()['checks']['finite_measured_paths']


def test_evidence_storage_is_bounded_and_historical_rows_are_not_retained():
    e=ZAscentEvidence(CONFIG,.01);row=samples()[1]
    for _ in range(5000):e.observe(row)
    assert e.count==5000 and all(v.shape==(3,) for v in e.first.values())
    assert all(v.shape==(3,) for v in e.delta.values())
    assert not any(isinstance(v,list) for v in vars(e).values())
    assert e.assist.count==5000


@pytest.mark.parametrize('passed',[True,False])
def test_lowering_uses_incremental_verdict_without_reading_history(tmp_path,monkeypatch,passed):
    from types import SimpleNamespace
    import z_admittance_trial as z
    def forbidden(*args,**kwargs):raise AssertionError('armed historical scan attempted')
    monkeypatch.setattr(z,'review_ascent_while_receiving',forbidden)
    sim=[10.];state={'leader':{'accepted_goals':1,'completed_goals':1}};sent=[]
    def wait(predicate,*args):
        for _ in range(50):
            if predicate():return
            sim[0]+=.1
        raise TimeoutError('predicate never completed')
    def publish(msg):
        sent.append(msg);state['leader'].update(accepted_goals=2,completed_goals=2)
    report={'completed_waypoints':[]}
    def run():
        z.run_lowering(rows=SimpleNamespace(),c={'displacement_xyz_m':[0,0,.005],'speed_m_s':.0008},
            tolerance=.01,out=tmp_path,report=report,phase=['HOLD'],sim=sim,state=state,
            goal=SimpleNamespace(publish=publish),wait=wait,
            simwait=lambda seconds:sim.__setitem__(0,sim[0]+seconds),
            adm={'v_z_adm_m_s':0.,'z_error_m':0.},base={},latest={},
            ascent_evidence=SimpleNamespace(count=11,result=lambda:{'passed':passed,'checks':{'measured':passed}}))
    if passed:
        run();assert len(sent)==1 and report['leader_lower_completed']
    else:
        with pytest.raises(RuntimeError,match='ascent acceptance failed'):run()
        assert not sent
    assert report['z_ascent_review_mode']=='incremental_measured_rows' and report['z_ascent_review_samples']==11
