"""XY signs, real URDF/Jacobian, underactuation, and measured acceptance."""
from pathlib import Path
from copy import deepcopy
import numpy as np
import pytest
from amir_compliance_control.arm_xy import xy_reference,world_to_local_xy,solve_xy_pose,xy_pose_velocity
from amir_compliance_control.admittance import rotation_error,PlanarAdmittance
from amir_compliance_control.wrench import LocalModel
from amir_native_arm_support import SCENE
from dual_arm_xy_plan import plan
from dual_arm_xy_evidence import motion_evidence
from test_dual_arm_only import public_context
from launch.actions import ExecuteProcess
from launch.utilities import perform_substitutions

ROOT=Path(__file__).resolve().parents[1]


@pytest.mark.parametrize('yaw',[0.,np.pi,np.pi/2,-np.pi/2])
def test_world_xy_sign_in_opposed_and_rotated_base_axes(yaw):
    d=np.array([.002,.003]);local=world_to_local_xy(d,yaw)
    c,s=np.cos(yaw),np.sin(yaw)
    np.testing.assert_allclose(np.array([[c,-s],[s,c]])@local,d,atol=1e-16)


@pytest.mark.parametrize('robot',['leader','follower'])
def test_jacobian_and_xy_pose_derivative_match_actual_urdf_finite_difference(robot):
    m=LocalModel((ROOT/SCENE/(robot+'.urdf')).read_text());q=np.array([0.,1.4,-1.6,.2,1.570796])
    j=m.jacobian(q)
    fd=np.column_stack([(m.frames(q+np.eye(5)[i]*1e-6)[0]-m.frames(q-np.eye(5)[i]*1e-6)[0])/2e-6 for i in range(5)])
    np.testing.assert_allclose(j[:3],fd,atol=1e-9)
    qdot=xy_pose_velocity(m,q,[.001,.001,0.])
    np.testing.assert_allclose(j[:3]@qdot,[.001,.001,0.],atol=1e-10)
    np.testing.assert_allclose(j[3:5]@qdot,0,atol=1e-10)
    assert abs((j@qdot)[5])>0  # lateral yaw is real, not silently cancelled


def test_quintic_xy_starts_and_stops_and_respects_vector_speed():
    d=[.002,.002];*_,total=xy_reference(0,d,.005,.0012)
    for t in [-1,0,total,total+1]:
        p,v,_=xy_reference(t,d,.005,.0012)
        np.testing.assert_allclose(v,0,atol=1e-15)
    np.testing.assert_allclose(xy_reference(total,d,.005,.0012)[0],[.002,.002,0])
    assert max(np.linalg.norm(xy_reference(t,d,.005,.0012)[1]) for t in np.linspace(0,total,501))<=.005


@pytest.mark.parametrize('d',[[.03,0],[0,.003],[.002,.002],[-.002,-.002]])
def test_both_arms_reach_bounded_path_without_changing_urdf(d):
    proof=plan(ROOT,d)
    for arm in proof['arms'].values():
        assert max(s['orientation_residual_rad'] for s in arm['samples'])<.009
        assert min(s['joint_margin_rad'] for s in arm['samples'])>.01
    np.testing.assert_allclose(proof['arms']['follower']['local_displacement_m'],-np.array(d),atol=1e-16)


def test_thirty_mm_lateral_is_rejected_instead_of_loosening_pose_guard():
    with pytest.raises(ValueError,match='orientation'):plan(ROOT,[0,.03])


@pytest.mark.parametrize('force',[[.1,0],[-.1,0],[0,.1],[0,-.1]])
def test_local_force_admittance_preserves_both_axis_polarities(force):
    a=PlanarAdmittance([2,2],[2,2],[0,0],[.26,.012],[.01,.01],[.02,.02])
    for _ in range(100):a.step(force,.01)
    assert np.dot(a.x,force)>0
    assert abs(np.cross(a.x,force))<1e-12


def measurements(d):
    rows=[]
    for t,u in [(10.,0),(11.,.5),(12.,1.)]:
        r={'phase':'leader_translation' if u<1 else 'HOLD','admittance_enabled':True,'sim_time':t}
        for name,prefix in [('leader','leader_tcp_world_evaluation'),('follower','follower_tcp_world_evaluation'),('object','payload_model_gt_position')]:
            for i,x in enumerate([d[0]*u,d[1]*u,0]):r[prefix+'_'+str(i)]=x
            r[{'leader':'leader_gt','follower':'follower_gt','object':'payload_model_gt'}[name]+'_receipt_sim_time']=t
        for robot in ('leader','follower'):
            r[robot+'_gt_yaw_rad']=0
            for i in range(3):
                for key in ('gt_position','odom_twist','base_cmd','rover_twist','base_final_reference'):r[robot+'_'+key+'_'+str(i)]=0.
            for side in ('left','right'):
                r[robot+'_native_'+side+'_force_N']=18.
                r[robot+'_native_'+side+'_contact']=True
        for i,x in enumerate([0,0,0,1]):r['payload_model_gt_orientation_xyzw_'+str(i)]=x
        rows.append(r)
    return rows


@pytest.mark.parametrize('d',[[.03,0],[0,.001],[.002,.002]])
def test_measurement_acceptance_accepts_real_same_direction_xy(d):
    assert motion_evidence(measurements(d),d)['passed']


@pytest.mark.parametrize('failure',['stationary_follower','wrong_y_sign','nonzero_base','drift','lost_contact','stale','slip','object_rotation'])
def test_measured_acceptance_cannot_be_passed_by_commands_or_wrong_axes(failure):
    d=[0,.003];rows=measurements(d)
    if failure=='stationary_follower':
        for r in rows:r['follower_tcp_world_evaluation_1']=0.
    elif failure=='wrong_y_sign':rows[-1]['follower_tcp_world_evaluation_1']=-.003
    elif failure=='nonzero_base':rows[-1]['follower_base_final_reference_1']=.001
    elif failure=='drift':rows[-1]['leader_gt_position_0']=.001
    elif failure=='lost_contact':rows[-1]['leader_native_left_contact']=False
    elif failure=='stale':rows[-1]['payload_model_gt_receipt_sim_time']-=.2
    elif failure=='slip':rows[1]['follower_tcp_world_evaluation_0']=.0101
    elif failure=='object_rotation':rows[-1]['payload_model_gt_orientation_xyzw_3']=np.cos(.02/2)
    assert not motion_evidence(rows,d)['passed']


def test_public_opt_in_xy_uses_only_existing_single_writer_controller_path(tmp_path):
    mod,ctx=public_context();ctx.launch_configurations.update(arm_only_trial='dual_arm_xy',output_directory=str(tmp_path/'out'))
    proc=next(a for a in mod['setup'](ctx) if isinstance(a,ExecuteProcess))
    args=[perform_substitutions(ctx,v) for v in proc.cmd]
    assert '--dual-arm-xy' in args and '--dual-arm-only' in args
    assert '--dual-arm-return' not in args and '--follower-base-fixture' not in args
    assert args[args.index('--arm-xy-world-y')+1]=='0.002'


def test_world_goal_is_converted_only_at_leader_and_local_goal_does_not_enter_xy_mode():
    from concurrent.futures import Future
    from types import SimpleNamespace
    from geometry_msgs.msg import Vector3Stamped
    from amir_compliance_control.arm_only_leader import ArmOnlyLeader
    from test_arm_preflight import local_endpoint
    node,q=local_endpoint();node.xy_enabled=True
    params={'max_distance_m':.05,'timeout_s':.15,'arm_world_odom_yaw_offset_rad':np.pi}
    node.p=params.__getitem__;captured=[]
    node.preflight_executor=SimpleNamespace(submit=lambda *args:(captured.append(args) or Future()))
    msg=Vector3Stamped();msg.header.stamp.sec=1;msg.header.frame_id='world';msg.vector.y=.003
    ArmOnlyLeader.goal(node,msg)
    assert node.pending_motion is not None and node.accepted==0
    np.testing.assert_allclose(captured[0][-1],[0,-.003],atol=1e-16)
    node.pending_motion=None;msg.header.frame_id='leader/base_footprint'
    ArmOnlyLeader.goal(node,msg)
    assert node.pending_motion is None and node.rejected==1


def test_xy_preflight_failure_cannot_change_held_arm_or_accept_after_stop():
    from concurrent.futures import Future
    import time
    from amir_compliance_control.arm_only_leader import ArmOnlyLeader
    from test_arm_preflight import local_endpoint
    for stopped in [False,True]:
        node,q=local_endpoint();node.xy_enabled=True
        home,sensor=node.model.frames(q);node.origin=home.copy()
        future=Future();future.set_exception(ValueError('orientation envelope'))
        node.pending_motion=(future,time.monotonic(),np.array([0.,.03]),1.,q.copy(),home,sensor[:3,:3],np.zeros(3))
        node.emergency=stopped
        ArmOnlyLeader.finish_preflight(node)
        assert node.accepted==0 and node.rejected==1 and node.motion is None
        np.testing.assert_array_equal(node.origin,home)


@pytest.mark.parametrize('override',[{'control_mode':'WHOLE_BODY','translation_velocity_m_s':'0.1'},
    {'enable_base_assist':'true'},{'arm_xy_world_y_m':'0.03','arm_xy_world_x_m':'0'},
    {'dual_arm_virtual_mass_kg':'0'},{'arm_xy_speed_m_s':'0.02'}])
def test_xy_invalid_or_mobile_mode_rejected_before_creating_output(tmp_path,override):
    module,ctx=public_context();ctx.launch_configurations.update(arm_only_trial='dual_arm_xy',output_directory=str(tmp_path/'out'),**override)
    with pytest.raises(ValueError):module['setup'](ctx)
    assert not (tmp_path/'out').exists()


def test_stationary_noise_calibration_is_local_bounded_fresh_and_copied():
    from amir_compliance_control.force_deadband import StationaryForceDeadband
    c=StationaryForceDeadband();force=np.array([1e-7,-2e-7])
    for t in np.arange(1.,2.001,.01):c.record(t,force,True)
    force[:]=99  # callback buffer mutation must not alter the observed window
    proof=c.freeze(2.,.003)
    np.testing.assert_allclose(proof['effective_force_deadband_xy_N'],[.003,2e-6])
    assert proof['deadband_calibration_samples']==101
    with pytest.raises(ValueError,match='stale'):c.freeze(2.2,.003)
    c.record(2.01,[0,0],False)
    with pytest.raises(ValueError,match='100 fresh'):c.freeze(2.01,.003)


def test_stationary_noise_does_not_enable_motion_with_noisy_or_missing_samples():
    from amir_compliance_control.force_deadband import StationaryForceDeadband
    c=StationaryForceDeadband()
    for t in np.arange(1.,2.001,.01):c.record(t,[.001,0],True)
    with pytest.raises(ValueError,match='exceeds'):c.freeze(2.,.003)
    c.record(2.2,[0,0],True)  # discontinuity invalidates the window
    with pytest.raises(ValueError,match='100 fresh'):c.freeze(2.2,.003)


@pytest.mark.parametrize('invalid',['missing','nan'])
def test_bad_joint_feedback_cannot_seed_stationary_force_calibration(monkeypatch,invalid):
    from types import SimpleNamespace
    from geometry_msgs.msg import WrenchStamped
    from nav_msgs.msg import Odometry
    from amir_compliance_control.arm_admittance import ArmAdmittance
    from amir_compliance_control.strict_arm_only import StrictArmOnly
    from amir_compliance_control.force_deadband import StationaryForceDeadband
    monkeypatch.setattr(ArmAdmittance,'filtered',lambda self,msg:None)
    history=StationaryForceDeadband();history.record(1.,[0.,0.],True)
    rig=StrictArmOnly.__new__(StrictArmOnly)
    rig.__dict__.update(dict(force=np.zeros(2),force_stamp=1.01,core=None,deadband_calibrator=history,
        wrench_ready=lambda:True,state='READY',model=SimpleNamespace(names=['Joint_1']),
        joints=SimpleNamespace(name=[] if invalid=='missing' else ['Joint_1'],velocity=[float('nan')]),
        encoder=Odometry()))
    StrictArmOnly.filtered(rig,WrenchStamped())
    assert not history.samples
    np.testing.assert_array_equal(rig.last_wrench,np.zeros(6))


@pytest.mark.parametrize('yaw',[0.,np.pi/2,np.pi])
def test_fixed_world_rotation_dls_matches_local_force_control(yaw):
    from types import SimpleNamespace
    from amir_compliance_control.arm_only_dls import xy_velocity_dls
    model=LocalModel((ROOT/SCENE/'follower.urdf').read_text())
    q=np.array([0.,1.4,-1.6,.2,1.570796]);local_velocity=np.array([.001,-.002])
    c,s=np.cos(yaw),np.sin(yaw);r=np.array([[c,-s,0],[s,c,0],[0,0,1]])
    j=model.jacobian(q);world_j=np.vstack((r@j[:3],r@j[3:]))
    world_model=SimpleNamespace(lower=model.lower,upper=model.upper,velocity=model.velocity,jacobian=lambda _:world_j)
    bounds=dict(damping=.001,singular_stop=.001,margin=.01,speed=.03)
    local=xy_velocity_dls(model,q,local_velocity,**bounds)[0]
    world=xy_velocity_dls(world_model,q,(r@np.r_[local_velocity,0])[:2],**bounds)[0]
    np.testing.assert_allclose(local,world,atol=1e-15)


@pytest.mark.parametrize('sign',[-1.,1.])
def test_axis_deadband_keeps_qualified_x_and_enables_small_y_force(monkeypatch,sign):
    from amir_compliance_control.arm_admittance import ArmAdmittance
    from amir_compliance_control.strict_arm_only import StrictArmOnly
    monkeypatch.setattr(ArmAdmittance,'control_force',lambda self:sign*np.array([.001,.0002]))
    rig=StrictArmOnly.__new__(StrictArmOnly)
    rig.effective_deadband=np.array([.003,2e-6]);rig.p=lambda key:.003
    np.testing.assert_allclose(StrictArmOnly.control_force(rig),sign*np.array([0.,.000198]))
