"""Own-measurement compensation, opt-in boundaries and actual motion criteria."""
import numpy as np
import pytest
from pathlib import Path
from launch.actions import ExecuteProcess
from launch.utilities import perform_substitutions
from amir_compliance_control.xy_base_split import split_target,validate_xy_calibration,ARTIFACTS
from amir_compliance_control.arm_xy import world_to_local_xy
from phase2_xy_plan import plan
from phase2_xy_evidence import motion_evidence
from test_dual_arm_only import public_context
from test_arm_xy import measurements

ROOT=Path(__file__).resolve().parents[1]


def test_unloaded_feedback_drain_freezes_reference_instead_of_catching_up():
    from phase2_xy_preparation import ProbeTimeline
    clock=ProbeTimeline(113.552)
    before=clock.update(113.556,True)
    # Saved failed run: the last command was at 113.556, then callbacks were
    # drained at zero while q/odom and /clock caught up to each other.
    assert clock.update(113.636,False) is None
    assert clock.update(113.808,False) is None
    assert clock.update(113.816,True) is None
    after=clock.update(113.820,True)
    assert after-before==pytest.approx(.004)
    assert clock.paused_sim_s==pytest.approx(.260)
    assert clock.pauses==1
    assert clock.max_motion_dt_s==pytest.approx(.004)


@pytest.mark.parametrize('fault',[.051,-.001,float('nan'),float('inf')])
def test_unloaded_genuine_coherent_timing_fault_still_stops(fault):
    from phase2_xy_preparation import ProbeTimeline
    clock=ProbeTimeline(1.)
    with pytest.raises(RuntimeError,match='Phase 2 unloaded dt'):
        clock.update(1.+fault,True)


def test_unloaded_duplicate_callbacks_do_not_advance_reference():
    from phase2_xy_preparation import ProbeTimeline
    clock=ProbeTimeline(1.)
    assert clock.update(1.,True) is None
    first=clock.update(1.004,True)
    assert clock.update(1.004,True) is None
    assert clock.update(1.008,True)-first==pytest.approx(.004)


@pytest.mark.parametrize('phase,explicit_mass,expected',[('1',None,2.),('2',None,.5),('2','2.0',2.)])
def test_phase2_mass_default_is_scoped_and_explicit_overrides_remain_available(phase,explicit_mass,expected):
    import runpy
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    module=runpy.run_path(str(ROOT/'src/humbleble_ws/cooperative_transport_bringup/launch/compliance_round_trip.launch.py'))
    context=LaunchContext();context.launch_configurations['phase']=phase
    if explicit_mass is not None:context.launch_configurations['dual_arm_virtual_mass_kg']=explicit_mass
    for action in module['generate_launch_description']().entities:
        if isinstance(action,DeclareLaunchArgument):action.execute(context)
    assert float(context.launch_configurations['dual_arm_virtual_mass_kg'])==expected


@pytest.mark.parametrize('yaw',[0.,.001,np.pi/2,np.pi])
def test_one_world_target_subtracts_measured_base_translation_and_velocity(yaw):
    home=np.array([.475,0,.657]);offset=np.array([.02,.002,0]);delta=np.array([.01,.001])
    body_velocity=np.array([.003,.001]);world_velocity=np.array([.005,.002,0])
    target,residual=split_target(home,offset,world_velocity,delta,body_velocity,yaw,0.)
    c,s=np.cos(yaw),np.sin(yaw);r=np.array([[c,-s],[s,c]])
    np.testing.assert_allclose(delta+r@target[:2],home[:2]+offset[:2],atol=1e-15)
    np.testing.assert_allclose(r@(body_velocity+residual[:2]),world_velocity[:2],atol=1e-15)


def test_stationary_world_EE_moves_arm_opposite_actual_base_and_includes_yaw_lever_arm():
    target,residual=split_target([.475,0,.657],[0,0,0],[0,0,0],[.01,0],[.003,0],0,.001)
    np.testing.assert_allclose(target,[.465,0,.657])
    np.testing.assert_allclose(residual,[-.003,-.000465,0.])


@pytest.mark.parametrize('ee,base', [([.02,0],[.01,0]),([0,.002],[0,.001]),([.002,.002],[.001,.001]),([0,.003],[0,-.00075])])
def test_actual_both_arm_reach_and_leader_residual_proof(ee,base):
    proof=plan(ROOT,ee,base)
    assert proof['phase']==2 and proof['follower_base_assist'] is False
    np.testing.assert_allclose(proof['leader_arm_initial_frame_displacement_m'],np.array(ee)-base)


@pytest.mark.parametrize('ee,base,speed',[([.02,0],[.04,0],.005),([0,.03],[0,.01],.005),([.002,0],[.02,0],.005),([.02,0],[.01,0],.01)])
def test_unqualified_distance_orientation_or_speed_is_rejected(ee,base,speed):
    with pytest.raises(ValueError):plan(ROOT,ee,base,speed)


def test_public_phase2_is_explicit_and_follower_base_assistance_stays_disabled(tmp_path):
    mod,ctx=public_context();ctx.launch_configurations.update(phase='2',arm_only_trial='dual_arm_xy',
        arm_xy_world_x_m='.02',arm_xy_world_y_m='0',leader_base_world_x_m='.01',leader_base_world_y_m='0',output_directory=str(tmp_path/'out'))
    process=next(a for a in mod['setup'](ctx) if isinstance(a,ExecuteProcess))
    args=[perform_substitutions(ctx,s) for s in process.cmd]
    assert '--xy-phase2' in args and '--dual-arm-only' in args
    assert '--follower-base-fixture' not in args and '--dual-arm-return' not in args
    ctx.launch_configurations['enable_base_assist']='true'
    with pytest.raises(ValueError):mod['setup'](ctx)


def test_legacy_trial_cannot_enable_phase2(tmp_path):
    mod,ctx=public_context();ctx.launch_configurations.update(phase='2',output_directory=str(tmp_path/'out'))
    with pytest.raises(ValueError,match='Phase 2'):mod['setup'](ctx)


@pytest.mark.parametrize('fault',['none','model_changed','one_sign_missing','wrong_scale','cross_drift','negative_ratio'])
def test_odometry_certificate_revalidates_model_and_actual_two_axis_measurements(tmp_path,fault):
    import hashlib
    for name in ARTIFACTS:(tmp_path/name).write_text(name)
    samples=[]
    for axis in (0,1):
        for sign in (-1,1):
            raw=[0.,0.];actual=[0.,0.];raw[axis]=.01*sign;actual[axis]=.0099*sign
            samples.append({'axis':axis,'sign':sign,'raw_odom_delta_m':raw,'body_gt_delta_m':actual,'yaw_delta_rad':0.,'passed':True})
    cert={'schema':1,'scope':'simulation_ungrasped_xy_own_odom','passed':True,
        'metres_per_raw_odom_metre_xy':[.99,.99],'raw_speed_cap_m_s':.005,'samples':samples,
        'artifact_sha256':{n:hashlib.sha256((tmp_path/n).read_bytes()).hexdigest() for n in ARTIFACTS}}
    if fault=='model_changed':(tmp_path/'leader.urdf').write_text('changed')
    elif fault=='one_sign_missing':cert['samples'].pop()
    elif fault=='wrong_scale':cert['metres_per_raw_odom_metre_xy'][0]=1.
    elif fault=='cross_drift':samples[0]['body_gt_delta_m'][1]=.001
    elif fault=='negative_ratio':samples[0]['body_gt_delta_m'][0]=.0099
    if fault=='none':np.testing.assert_allclose(validate_xy_calibration(cert,tmp_path),[.99,.99])
    else:
        with pytest.raises(ValueError):validate_xy_calibration(cert,tmp_path)


def phase2_measurements():
    rows=measurements([.02,0])
    for i,row in enumerate(rows):
        u=i/2;row['leader_gt_position_0']=.01*u
        row['leader_base_cmd_0']=row['leader_rover_twist_0']=row['leader_base_final_reference_0']=.002 if i==1 else 0.
        for prefix,values in [('base_metric_velocity_body_m_s',[.002,0]),('base_filtered_velocity_body_m_s',[.002,0]),
                ('base_delta_initial_m',[.01*u,0]),('base_reference_initial_m',[.01*u,0]),
                ('p_home_m',[.475,0,.657]),('p_target_m',[.475+.01*u,0,.657]),
                ('ee_reference_velocity_initial_m_s',[.004,0,0]),('arm_residual_velocity_body_m_s',[.002,0,0])]:
            for j,v in enumerate(values):row['leader_comp_'+prefix+'_'+str(j)]=v
        row['leader_comp_base_yaw_delta_rad']=0.
        row['leader_comp_sim_time']=row['leader_comp_odom_source_stamp_s']=row['sim_time']
    return rows


def test_phase2_accepts_measured_leader_base_motion_and_strictly_zero_follower():
    assert motion_evidence(phase2_measurements(),[.02,0],[.01,0])['passed']


@pytest.mark.parametrize('premature_command',[False,True])
def test_preflight_rows_without_compensation_debug_are_preserved_and_checked(premature_command):
    from copy import deepcopy
    rows=phase2_measurements();preflight=deepcopy(rows[0]);preflight['sim_time']=9.9
    for key in ('leader_gt_receipt_sim_time','follower_gt_receipt_sim_time','payload_model_gt_receipt_sim_time'):preflight[key]=9.9
    for key in list(preflight):
        if key.startswith('leader_comp_'):preflight.pop(key)
    if premature_command:preflight['leader_base_cmd_0']=.001
    rows.insert(0,preflight)
    assert motion_evidence(rows,[.02,0],[.01,0])['passed'] is (not premature_command)


@pytest.mark.parametrize('fault',['follower_command','follower_drift','leader_stationary','double_added_EE','no_velocity_subtraction','lost_grasp'])
def test_phase2_measured_acceptance_rejects_false_success(fault):
    rows=phase2_measurements()
    if fault=='follower_command':rows[-1]['follower_base_final_reference_0']=.001
    elif fault=='follower_drift':rows[-1]['follower_gt_position_0']=.002
    elif fault=='leader_stationary':rows[-1]['leader_gt_position_0']=0.
    elif fault=='double_added_EE':rows[-1]['leader_tcp_world_evaluation_0']=.03
    elif fault=='no_velocity_subtraction':rows[-1]['leader_comp_arm_residual_velocity_body_m_s_0']=.004
    else:rows[-1]['follower_native_right_contact']=False
    assert not motion_evidence(rows,[.02,0],[.01,0])['passed']
