"""Phase 3 sign, hysteresis/ramp, fixed-frame compensation and opt-in tests."""
import runpy
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import pytest
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument,ExecuteProcess
from launch.utilities import perform_substitutions
from nav_msgs.msg import Odometry
from amir_compliance_control.arm_first_base import BaseAssist
from amir_compliance_control.arm_first_follower import ArmFirstFollower
from amir_compliance_control.arm_xy import world_to_local_xy
from phase3_xy_plan import plan

ROOT=Path(__file__).resolve().parents[1]


@pytest.mark.parametrize('error',[[.045,0],[-.045,0],[0,.045],[0,-.045],[.032,.032]])
def test_base_moves_towards_actual_hand_and_reduces_deviation_in_opposed_frames(error):
    e=np.array(error);core=BaseAssist()
    for _ in range(19):np.testing.assert_equal(core.step(e,.01),0.)
    cmd=core.step(e,.01);assert e@cmd>0
    for yaw in [0.,np.pi,np.pi/2]:
        world_error=world_to_local_xy(e,-yaw);world_cmd=world_to_local_xy(cmd,-yaw)
        assert np.linalg.norm(world_error-world_cmd*.1)<np.linalg.norm(world_error)


def test_hysteresis_filters_transients_and_stops_by_ramp_without_a_target_jump():
    core=BaseAssist();history=[]
    for _ in range(20):
        for _ in range(10):np.testing.assert_equal(core.step([.05,0],.01),0.)
        np.testing.assert_equal(core.step([.03,0],.01),0.)
    for error,count in [([.05,0],100),([.03,0],20),([.019,0],100)]:
        for _ in range(count):history.append(core.step(error,.01))
    assert core.state=='ARM_PRIORITY';assert core.transitions==2;np.testing.assert_equal(history[-1],0.)
    assert max(np.linalg.norm(v) for v in history)<=.005+1e-12
    assert np.max(np.linalg.norm(np.diff(history,axis=0),axis=1))<=.0001+1e-12


def test_narrow_urdf_lateral_corridor_triggers_assistance_before_radial_threshold():
    core=BaseAssist()
    for _ in range(100):np.testing.assert_equal(core.step([0,.0004],.01),0.)
    for _ in range(20):core.step([0,.0006],.01)
    assert core.state=='BASE_ASSIST' and core.command[1]>0
    for _ in range(50):core.step([0,.0003],.01)
    assert core.state=='BASE_ASSIST'
    for _ in range(100):core.step([0,.00005],.01)
    assert core.state=='ARM_PRIORITY' and np.linalg.norm(core.command)==0.


@pytest.mark.parametrize('fault',['unexpected_priority_drift','travel','yaw','speed','none'])
def test_intentional_base_motion_does_not_bypass_independent_motion_guards(fault):
    odom=Odometry();core=BaseAssist();pose=np.array([.02,0,0]);drift=pose.copy()
    parameters={'base_travel_stop_m':.55,'base_yaw_drift_stop_rad':.002,'base_drift_stop_m':.001}
    core.state='BASE_ASSIST'
    if fault=='unexpected_priority_drift':core.state='ARM_PRIORITY'
    elif fault=='travel':drift[0]=.551
    elif fault=='yaw':drift[2]=.0021
    elif fault=='speed':odom.twist.twist.linear.x=.0061
    rig=SimpleNamespace(assist=core,odom_scale=np.ones(2),p=parameters.__getitem__,stationary_anchor=np.zeros(3),base_pose=lambda:pose)
    if fault=='none':ArmFirstFollower.check_base_motion(rig,drift,odom.twist.twist)
    else:
        with pytest.raises(ValueError):ArmFirstFollower.check_base_motion(rig,drift,odom.twist.twist)


@pytest.mark.parametrize('dt',[0.,-.01,.051,np.nan,np.inf])
def test_real_timing_fault_is_rejected_before_state_changes(dt):
    c=BaseAssist()
    with pytest.raises(ValueError):c.step([.05,0],dt)
    assert c.state=='ARM_PRIORITY' and c.transitions==0


def test_measured_base_velocity_is_subtracted_and_odom_translation_does_not_double_target():
    odom=Odometry();odom.header.stamp.sec=1;odom.twist.twist.linear.x=.002
    rig=SimpleNamespace(reference=np.array([.475,0,.657]),base_home=np.zeros(3),base_pose=lambda:np.array([.01,0,0]),
        odom_scale=np.ones(2),encoder=odom,velocity_stamp=None,velocity_filtered=np.zeros(2),assist=BaseAssist(),
        core=SimpleNamespace(v=np.array([.003,0.])),stationary_anchor=None,p=lambda key:4.)
    target,velocity=ArmFirstFollower.arm_reference_motion(rig,np.array([.485,0,.657]),np.array([.02,0]),.01)
    np.testing.assert_allclose(target,[.485,0]);np.testing.assert_allclose(velocity,[.001,0])
    np.testing.assert_allclose(target+[.01,0],[.495,0]);np.testing.assert_equal(rig.base_request_value,0.)


@pytest.mark.parametrize('phase,assist,allowed',[('1','true',False),('2','true',False),('3','false',False),('3','true',True)])
def test_phase3_is_explicit_and_previous_modes_retain_zero_base(tmp_path,phase,assist,allowed):
    module=runpy.run_path(str(ROOT/'src/humbleble_ws/cooperative_transport_bringup/launch/compliance_round_trip.launch.py'))
    ctx=LaunchContext();ctx.launch_configurations.update(phase=phase,enable_base_assist=assist)
    for action in module['generate_launch_description']().entities:
        if isinstance(action,DeclareLaunchArgument):action.execute(ctx)
    ctx.launch_configurations.update(arm_only_trial='dual_arm_xy',arm_xy_world_x_m='.06',arm_xy_world_y_m='0',leader_base_world_x_m='.03',leader_base_world_y_m='0',arm_xy_speed_m_s='.003',output_directory=str(tmp_path/'run'))
    if not allowed:
        with pytest.raises(ValueError):module['setup'](ctx)
    else:
        proc=next(a for a in module['setup'](ctx) if isinstance(a,ExecuteProcess));cmd=[perform_substitutions(ctx,s) for s in proc.cmd]
        assert '--xy-phase3' in cmd and '--xy-phase2' in cmd
        assert cmd[cmd.index('--virtual-mass-kg')+1]=='0.5'


def test_long_world_motion_keeps_arm_residual_inside_actual_urdf_corridor():
    proof=plan(ROOT,[.3,0],[.27,0],.003)
    assert proof['phase']==3 and proof['duration_s']>100
    np.testing.assert_allclose(proof['leader_arm_initial_frame_displacement_m'],[.03,0])
    for robot in ['leader','follower']:
        assert min(s['joint_margin_rad'] for s in proof['follower_corridor_proof']['arms'][robot]['samples'])>.01


def test_video_like_larger_leader_arm_share_is_verified_against_unchanged_urdf():
    proof=plan(ROOT,[.3,0],[.12,0],.003)
    np.testing.assert_allclose(proof['leader_arm_initial_frame_displacement_m'],[.18,0])
    for arm in proof['arms'].values():
        assert min(s['joint_margin_rad'] for s in arm['samples'])>.01
        assert arm['peak_joint_speed_rad_s']<.03


def phase3_measurements(lateral=False,primary=False):
    from copy import deepcopy
    from test_phase2_xy import phase2_measurements
    from amir_compliance_control.xy_base_split import split_target
    prototype=phase2_measurements()[1];rows=[];home=np.array([.475,0.,.657])
    steps=[(0.,0.,'ARM_PRIORITY'),(.03,0.,'ARM_PRIORITY'),(.045,0.,'BASE_ASSIST'),
           (.055,.025,'BASE_ASSIST'),(.059,.042,'BASE_ASSIST'),(.06,.045,'ARM_PRIORITY')]
    if lateral:
        steps=[(0.,0.,'ARM_PRIORITY'),(.002,0.,'ARM_PRIORITY'),(.0032,0.,'BASE_ASSIST'),
            (.0038,.0016,'BASE_ASSIST'),(.00395,.0038,'BASE_ASSIST'),(.004,.00385,'ARM_PRIORITY')]
    if primary:steps=[(world,max(0.,world-.00001),'ARM_PRIORITY') for world,_,_ in steps]
    axis=1 if lateral else 0;distance=.004 if lateral else .06;base_distance=.001 if lateral else .03
    for i,(world,body,mode) in enumerate(steps):
        r=deepcopy(prototype);t=10.+2*i;u=world/distance;r['sim_time']=t;r['phase']='leader_translation' if i<5 else 'HOLD'
        for name,prefix in [('leader','leader_tcp_world_evaluation'),('follower','follower_tcp_world_evaluation'),('object','payload_model_gt_position')]:
            for j in range(3):r[prefix+'_'+str(j)]=world if j==axis else 0.
        for name,prefix in [('leader','leader_gt'),('follower','follower_gt'),('object','payload_model_gt')]:r[prefix+'_receipt_sim_time']=t
        r['leader_gt_position_'+str(axis)]=u*base_distance;r['follower_gt_position_'+str(axis)]=body
        for key in ['sim_time','odom_source_stamp_s']:r['leader_comp_'+key]=t
        for prefix in ['base_reference_initial_m','base_delta_initial_m']:r['leader_comp_'+prefix+'_'+str(axis)]=u*base_distance
        for suffix in ['base_cmd','rover_twist','base_final_reference']:
            r['leader_'+suffix+'_'+str(axis)]=.002 if 0<i<5 else 0.
            r['follower_'+suffix+'_'+str(axis)]=-.002 if mode=='BASE_ASSIST' else 0.
        r['follower_odom_twist_'+str(axis)]=-.002 if mode=='BASE_ASSIST' else 0.
        if primary:
            for suffix in ['base_cmd','rover_twist','base_final_reference','odom_twist']:
                r['follower_'+suffix+'_'+str(axis)]=-.0008 if 0<i<5 else 0.
        initial=np.zeros(2);initial[axis]=-world;delta=np.zeros(2);delta[axis]=-body
        base_v=np.array([r['follower_odom_twist_'+str(j)] for j in range(2)])
        vel=np.zeros(2);vel[axis]=-.004 if 0<i<5 else 0.
        target,residual=split_target(home,np.r_[initial,0.],np.r_[vel,0.],delta,base_v,0.,0.)
        r.update(adm_assist_state=mode,adm_source_stamp_s=t,adm_r_arm_xy_m=abs(world-body),
            adm_base_yaw_delta_rad=0.,adm_base_measured_yaw_rate_rad_s=0.,
            adm_min_joint_margin_rad=.8,adm_min_task_singular_value_m=.25)
        for prefix,values in [('base_raw_request_m_s',[r['follower_base_cmd_'+str(j)] for j in range(3)]),('base_delta_initial_m',delta),
                ('p_home_m',home),('delta_p_adm_m',initial),('ee_reference_velocity_initial_m_s',vel),
                ('base_filtered_velocity_body_m_s',base_v),('p_ref_xy_m',target[:2]),('p_actual_m',target),
                ('e_arm_m',target-home),('e_track_xy_m',[0.,0.]),('arm_residual_velocity_body_m_s',residual[:2]),
                ('q_actual_rad',[i*.001,0.,0.,0.,0.])]:
            for j,v in enumerate(values):r['adm_'+prefix+'_'+str(j)]=v
        if primary:
            r.update(adm_lateral_base_primary=True,adm_lateral_task_velocity_body_m_s=vel[1],adm_tracking_gain_s_inv=4.)
        for j in range(3):r['leader_comp_p_actual_m_'+str(j)]=r['leader_comp_p_target_m_'+str(j)]
        rows.append(r)
    return rows


def test_phase3_evidence_requires_measured_motion_and_compensation():
    from phase3_xy_evidence import motion_evidence
    result=motion_evidence(phase3_measurements(),[.06,0],[.03,0])
    assert result['passed']
    import json
    json.dumps(result,allow_nan=False)


@pytest.mark.parametrize('fault',['no_actual_base','frozen_arm','early_assist','wrong_velocity_subtraction','mixed_reference_frame','priority_command','lost_grasp','force_band'])
def test_phase3_command_only_or_unsafe_motion_cannot_be_qualified(fault):
    from phase3_xy_evidence import motion_evidence
    rows=phase3_measurements()
    if fault=='no_actual_base':
        for r in rows:r['follower_gt_position_0']=0.
    elif fault=='frozen_arm':
        for r in rows:r['adm_q_actual_rad_0']=0.
    elif fault=='early_assist':rows[2]['adm_r_arm_xy_m']=.03
    elif fault=='wrong_velocity_subtraction':rows[3]['adm_arm_residual_velocity_body_m_s_0']-=.004
    elif fault=='mixed_reference_frame':rows[3]['adm_p_ref_xy_m_0']-=.025
    elif fault=='priority_command':rows[0]['adm_base_raw_request_m_s_0']=.001
    elif fault=='lost_grasp':rows[3]['follower_native_left_contact']=False
    elif fault=='force_band':rows[3]['follower_native_left_force_N']=7.
    assert not motion_evidence(rows,[.06,0],[.03,0])['passed']


def test_unqualified_faster_phase3_motion_is_rejected_before_launch():
    with pytest.raises(ValueError,match='EE speed'):
        plan(ROOT,[.06,0.],[.03,0.],.005)


def test_lateral_assistance_uses_the_verified_narrower_arm_corridor():
    from phase3_xy_evidence import motion_evidence
    import json
    result=motion_evidence(phase3_measurements(lateral=True),[0.,.004],[0.,.001])
    assert result['passed'],[k for k,v in result['checks'].items() if not v]
    json.dumps(result,allow_nan=False)


@pytest.mark.parametrize('stale_input',[True,False])
def test_observer_lag_does_not_hide_a_stale_local_encoder(stale_input):
    from phase3_xy_evidence import motion_evidence
    rows=phase3_measurements();r=rows[-1]
    r['leader_comp_odom_source_stamp_s']-=.08
    if not stale_input:r['leader_comp_sim_time']-=.08
    result=motion_evidence(rows,[.06,0.],[.03,0.])
    assert result['checks']['leader_compensation_uses_fresh_own_encoder']==(not stale_input)
    if not stale_input:assert result['metrics']['leader']['observer_latched_debug_age_peak_s']>.07


def test_pure_lateral_trajectory_does_not_require_an_untraversed_x_corner():
    result=plan(ROOT,[0.,.004],[-.0001,.004],.001)
    assert result['phase']==3


@pytest.mark.parametrize('axis,value',[(0,.0501),(1,.00151)])
def test_measured_local_arm_corridor_cannot_be_bypassed_by_base_assist(axis,value):
    rig=SimpleNamespace(reference=np.array([.475,0.,.657]))
    actual=rig.reference.copy();actual[axis]+=value
    with pytest.raises(ValueError,match='verified local corridor'):
        ArmFirstFollower.arm_reference_motion(rig,actual,np.zeros(2),.01)


def test_fast_lateral_trial_is_rejected_until_native_grip_is_requalified():
    with pytest.raises(ValueError,match='lateral speed'):
        plan(ROOT,[0.,.004],[0.,.0038],.003)


def test_phase3_world_y_extension_is_split_from_the_bounded_local_arm_corridor():
    proof=plan(ROOT,[0.,.01],[-.0001,.01],.001)
    np.testing.assert_allclose(proof['leader_arm_initial_frame_displacement_m'],[.0001,0.])
    np.testing.assert_allclose(proof['local_arm_stop_xy_m'],[.05,.0015])


def test_pure_y_leader_split_preserves_uncontrollable_arm_yaw():
    proof=plan(ROOT,[0.,.004],[-.0001,.004],.001)
    np.testing.assert_allclose(proof['leader_arm_initial_frame_displacement_m'],[.0001,0.])
    assert max(abs(sample['q_rad'][0]) for sample in proof['arms']['leader']['samples'])<1e-8


def test_leader_uncontrollable_yaw_is_rejected_before_native_grasp():
    with pytest.raises(ValueError,match='preserve uncontrollable arm yaw'):
        plan(ROOT,[.06,.002],[.03,.0018],.003)


@pytest.mark.parametrize('phase3',[True,False])
def test_native_fault_cli_reaches_preparation_only_with_explicit_phase3(tmp_path,monkeypatch,phase3):
    import sys
    import amir_native_arm_support
    class AcceptedBeforeAnyProcess(RuntimeError):pass
    def accepted():raise AcceptedBeforeAnyProcess()
    monkeypatch.setattr(amir_native_arm_support,'controller_isolation_evidence',accepted)
    monkeypatch.setenv('IGN_PARTITION','amir_cp9_phase3_policy_unit')
    args=['amir_af_trial.py','--output',str(tmp_path/'never_created'),'--stage','AF-3',
        '--fault','dropout','--fault-during-motion','--native-arm-stroke',
        '--dual-arm-only','--dual-arm-xy','--xy-phase2','--arm-xy-world-x','.06',
        '--arm-xy-world-y','0','--leader-base-world-x','.03','--distance','.06','--speed','.003',
        '--virtual-mass-kg','.5','--virtual-damping-ns-m','2']
    if phase3:args.append('--xy-phase3')
    monkeypatch.setattr(sys,'argv',args)
    main=runpy.run_path(str(ROOT/'tools/amir_af_trial.py'))['main']
    with pytest.raises(AcceptedBeforeAnyProcess if phase3 else ValueError):main()
    assert not (tmp_path/'never_created').exists()


def test_frozen_telemetry_cannot_qualify_even_when_old_encoder_was_fresh():
    from phase3_xy_evidence import motion_evidence
    rows=phase3_measurements();r=rows[-1]
    r['leader_comp_sim_time']-=.2;r['leader_comp_odom_source_stamp_s']-=.2
    result=motion_evidence(rows,[.06,0.],[.03,0.])
    assert not result['checks']['leader_debug_coverage_within_existing_command_window']


@pytest.mark.parametrize('world_error,accepted',[(.005,True),(.0099,True),(.0101,False)])
def test_world_endpoint_uses_same_10mm_budget_as_runtime(world_error,accepted):
    from phase3_xy_evidence import motion_evidence
    rows=phase3_measurements();rows[-1]['leader_tcp_world_evaluation_0']+=world_error
    r=motion_evidence(rows,[.06,0.],[.03,0.])
    assert r['checks']['leader_world_endpoint_within_position_tolerance']==accepted
    assert r['metrics']['leader']['world_endpoint_limit_m']==.01
    assert r['checks']['leader_local_FK_endpoint_within_position_tolerance']


def test_small_world_error_cannot_hide_a_bad_measured_local_FK_endpoint():
    from phase3_xy_evidence import motion_evidence
    rows=phase3_measurements();rows[-1]['leader_comp_p_actual_m_0']+=.0101
    r=motion_evidence(rows,[.06,0.],[.03,0.])
    assert not r['checks']['leader_local_FK_endpoint_within_position_tolerance']
    assert not r['passed']


@pytest.mark.parametrize('sign',[-1.,1.])
def test_y_primary_starts_from_own_task_velocity_without_arm_excursion(sign):
    core=BaseAssist(lateral_primary=True)
    command=core.step([0.,0.],.01,lateral_task_velocity=sign*.0008)
    assert command[0]==0. and 0.<sign*command[1]<=.0001+1e-12
    assert core.state=='ARM_PRIORITY'  # X state, Y is independently active
    for _ in range(30):command=core.step([0.,0.],.01,lateral_task_velocity=sign*.0008)
    np.testing.assert_allclose(command,[0.,sign*.0008])


def test_y_primary_does_not_turn_on_x_recentering_and_still_bounds_combined_ramp():
    core=BaseAssist(lateral_primary=True);history=[]
    for _ in range(100):history.append(core.step([.039,.001],.01,.002))
    assert core.state=='ARM_PRIORITY' and history[-1][0]==0.
    assert history[-1][1]==.001
    for _ in range(100):history.append(core.step([.045,.001],.01,.002))
    assert core.state=='BASE_ASSIST'
    assert max(np.linalg.norm(v) for v in history)<=.005+1e-12
    assert max(abs(v[1]) for v in history)<=.001+1e-12
    assert np.max(np.linalg.norm(np.diff(history,axis=0),axis=1))<=.0001+1e-12
    for _ in range(100):history.append(core.step([.015,0.],.01,0.))
    assert core.state=='ARM_PRIORITY';np.testing.assert_equal(history[-1],0.)


def test_y_primary_allocation_keeps_local_arm_near_home_in_a_slower_base_plant():
    # Kinematic numerical plant only; this is not a physical grasp/FT test.
    core=BaseAssist(lateral_primary=True);arm=0.;base=0.;actual_v=0.;peak=0.
    for k in range(2000):
        desired_v=.0008 if k<1000 else 0.
        reference=.0008*min(k,1000)*.01
        track=reference-base-arm
        task=desired_v+4.*track
        command=core.step([0.,arm],.01,task)[1]
        actual_v+=(command-actual_v)*.2  # odom is delayed, not the command
        arm_v=task-actual_v
        arm+=arm_v*.01;base+=actual_v*.01;peak=max(peak,abs(arm))
    assert peak<.0001 and abs(arm)<.00001
    assert abs(base-.008)<.00002 and abs(core.command[1])<1e-12


@pytest.mark.parametrize('fault',['travel','yaw','speed','x_unexpected'])
def test_y_primary_permission_does_not_disable_motion_guards(fault):
    odom=Odometry();core=BaseAssist(lateral_primary=True);pose=np.array([0.,.004,0.]);drift=pose.copy()
    odom.twist.twist.linear.y=.0008
    parameters={'base_travel_stop_m':.55,'base_yaw_drift_stop_rad':.002,'base_drift_stop_m':.001}
    rig=SimpleNamespace(assist=core,odom_scale=np.ones(2),p=parameters.__getitem__,stationary_anchor=np.zeros(3),base_pose=lambda:pose)
    ArmFirstFollower.check_base_motion(rig,drift,odom.twist.twist)
    if fault=='travel':drift[1]=.551
    elif fault=='yaw':drift[2]=.0021
    elif fault=='speed':odom.twist.twist.linear.y=.0061
    else:pose[0]=.0011
    with pytest.raises(ValueError):ArmFirstFollower.check_base_motion(rig,drift,odom.twist.twist)


@pytest.mark.parametrize('fault',[None,'frozen_Y_base','no_Y_progress','misallocated_task','excessive_Y_arm','excessive_Y_base_speed'])
def test_y_primary_acceptance_requires_actual_base_dominance_and_local_input_allocation(fault):
    from phase3_xy_evidence import motion_evidence
    rows=phase3_measurements(lateral=True,primary=True)
    if fault=='frozen_Y_base':
        for r in rows:r['follower_gt_position_1']=0.
    elif fault=='no_Y_progress':
        for r in rows:r['follower_tcp_world_evaluation_1']=0.
    elif fault=='misallocated_task':rows[2]['adm_lateral_task_velocity_body_m_s']+=.001
    elif fault=='excessive_Y_arm':rows[2]['adm_e_arm_m_1']=.0003
    elif fault=='excessive_Y_base_speed':rows[2]['adm_base_raw_request_m_s_1']=.0011
    result=motion_evidence(rows,[0.,.004],[0.,.001])
    assert result['passed']==(fault is None),[k for k,v in result['checks'].items() if not v]


@pytest.mark.parametrize('phase,value,allowed',[('3','.5',True),('3','.49',False),('3','nan',False),('2','.5',False)])
def test_lateral_damping_comparison_is_explicit_bounded_and_phase3_only(tmp_path,phase,value,allowed):
    module=runpy.run_path(str(ROOT/'src/humbleble_ws/cooperative_transport_bringup/launch/compliance_round_trip.launch.py'))
    ctx=LaunchContext();ctx.launch_configurations.update(phase=phase,enable_base_assist='true' if phase=='3' else 'false')
    for action in module['generate_launch_description']().entities:
        if isinstance(action,DeclareLaunchArgument):action.execute(ctx)
    ctx.launch_configurations.update(arm_only_trial='dual_arm_xy',arm_xy_world_x_m='.03',arm_xy_world_y_m='.002',leader_base_world_x_m='.02',leader_base_world_y_m='.002',arm_xy_speed_m_s='.003',phase3_y_damping_ns_m=value,output_directory=str(tmp_path/'trial'))
    if allowed:
        proc=next(a for a in module['setup'](ctx) if isinstance(a,ExecuteProcess));cmd=[perform_substitutions(ctx,s) for s in proc.cmd]
        assert cmd[cmd.index('--phase3-y-damping-ns-m')+1]=='0.5'
        assert cmd[cmd.index('--virtual-damping-ns-m')+1]=='2.0'
    else:
        with pytest.raises(ValueError):module['setup'](ctx)
        assert not (tmp_path/'trial').exists()


def test_x_speed_saturation_cannot_starve_the_primary_y_request():
    core=BaseAssist(lateral_primary=True)
    for _ in range(100):command=core.step([.045,.00002],.01,.0008)
    np.testing.assert_allclose(command[1],.00084,atol=1e-12)
    assert np.linalg.norm(command)<=.005+1e-12
    assert command[0]>0.


def test_x_recentering_finishes_and_restarts_while_y_following_continues():
    core=BaseAssist(lateral_primary=True);states=[];history=[]
    for error in [[.045,0.],[.019,0.],[.045,0.]]:
        for _ in range(100):history.append(core.step(error,.01,.0008))
        states.append(core.state)
    assert states==['BASE_ASSIST','ARM_PRIORITY','BASE_ASSIST']
    assert core.transitions==3
    np.testing.assert_allclose(history[199],[0.,.0008])
    assert np.max(np.linalg.norm(np.diff(history,axis=0),axis=1))<=.0001+1e-12


@pytest.mark.parametrize('speed,settled',[(.00005,True),(.00011,False)])
def test_active_y_force_hold_settling_is_separate_from_the_later_all_axis_stop(speed,settled):
    from phase3_xy_evidence import motion_evidence
    rows=phase3_measurements(lateral=True,primary=True)
    for name in ['adm_base_raw_request_m_s_1','follower_odom_twist_1']:
        rows[-1][name]=speed
    r=motion_evidence(rows,[0.,.004],[0.,.001])
    assert r['checks']['final_Y_settled_below_existing_home_stationary_speed']==settled


@pytest.mark.parametrize('cap',[.0001,.0005,.001,.005])
def test_reducing_total_speed_cap_also_bounds_the_primary_y_axis(cap):
    core=BaseAssist(speed=cap,lateral_primary=True)
    for _ in range(200):cmd=core.step([.045,.00001],.01,.001)
    assert np.linalg.norm(cmd)<=cap+1e-12
    assert abs(cmd[1])<=cap+1e-12


def test_extended_transport_requires_explicit_opt_in_and_keeps_y_speed_cap():
    with pytest.raises(ValueError):plan(ROOT,[1.,.5],[.8,.5],.002)
    with pytest.raises(ValueError):plan(ROOT,[1.,.5],[.8,.5],.003,extended_travel=True)
    with pytest.raises(ValueError):plan(ROOT,[1.001,.5],[.801,.5],.002,extended_travel=True)
    with pytest.raises(ValueError):plan(ROOT,[1.,.501],[.8,.501],.002,extended_travel=True)


def test_extended_transport_proves_only_local_arm_share_and_preserves_arm_reserve():
    proof=plan(ROOT,[1.,.5],[.8,.5],.002,extended_travel=True)
    np.testing.assert_allclose(proof['leader_arm_initial_frame_displacement_m'],[.2,0.])
    assert proof['duration_s']>1000 and proof['extended_travel'] is True
    assert proof['local_arm_stop_xy_m']==[.05,.0015]
    assert proof['travel_envelope']['base_travel_stop_m']==1.3
    assert proof['follower_Y_base_speed_cap_m_s']==.001
    for arm in proof['arms'].values():
        assert min(s['joint_margin_rad'] for s in arm['samples'])>.01
        assert arm['peak_joint_speed_rad_s']<=.03


def test_generic_extended_envelope_contains_no_motion_goal_and_default_is_unchanged():
    from amir_compliance_control.phase3_envelope import travel_envelope
    short=travel_envelope();long=travel_envelope(True)
    assert short['world_norm_m']==.5 and short['world_y_m']==.01
    assert short['admittance_limit_xy_m']==[.55,.012]
    assert long['admittance_limit_xy_m']==[1.3,.65]
    assert not any('goal' in key or 'target' in key for key in long)
    for value in [1,'true',None]:
        with pytest.raises(ValueError):travel_envelope(value)


@pytest.mark.parametrize('phase',['1','2'])
def test_extended_envelope_never_changes_prior_phases(phase):
    module=runpy.run_path(str(ROOT/'src/humbleble_ws/cooperative_transport_bringup/launch/compliance_round_trip.launch.py'))
    ctx=LaunchContext();ctx.launch_configurations.update(phase=phase,phase3_extended_travel='true')
    for action in module['generate_launch_description']().entities:
        if isinstance(action,DeclareLaunchArgument):action.execute(ctx)
    with pytest.raises(ValueError):module['setup'](ctx)


def test_payload_frame_grasp_guard_does_not_confuse_rigid_rotation_with_slip():
    from amir_compliance_control.grasp_geometry import relative_translation,quaternion_matrix
    q=[0.,0.,np.sin(.004/2),np.cos(.004/2)];origin=np.array([1.,.5,.65]);offset=np.array([0.,.6,0.])
    tcp=origin+quaternion_matrix(q)@offset
    assert np.linalg.norm(tcp-origin-offset)>.002
    np.testing.assert_allclose(relative_translation(tcp,origin,q),offset,atol=1e-12)
    slid=tcp+quaternion_matrix(q)@np.array([.0021,0,0])
    assert np.linalg.norm(relative_translation(slid,origin,q)-offset)>.002
    for invalid in [[0,0,0,0],[0,0,np.nan,1],[0,0,0,2]]:
        with pytest.raises(ValueError):relative_translation(tcp,origin,invalid)
