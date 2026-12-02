"""Long IK preflight must not block receive callbacks or accept after a stop."""
from concurrent.futures import Future,ThreadPoolExecutor
from concurrent.futures.process import BrokenProcessPool
import os
from pathlib import Path
from threading import Event
from types import SimpleNamespace
import time
import numpy as np
import pytest
from geometry_msgs.msg import Vector3Stamped
from amir_compliance_control import arm_only_leader as leader
from amir_compliance_control.wrench import LocalModel
from amir_compliance_control.stroke_kinematics import verify_stroke_branch
from amir_native_arm_support import SCENE

ROOT=Path(__file__).resolve().parents[1]


def local_endpoint():
    q=np.array([0.,1.4,-1.6,.2,1.570796])
    model=LocalModel((ROOT/SCENE/'leader.urdf').read_text())
    node=SimpleNamespace(state='READY',motion=None,motion_done=False,pending_motion=None,homed=True,
        origin=None,rotation_home=None,base_home=None,
        local_health=lambda:(True,''),q_actual=lambda:q.copy(),model=model,
        base_pose=lambda:np.zeros(3),sim=1.,last_goal_stamp=0.,accepted=0,rejected=0,
        last_rejection='',latched=False,emergency=False,permit=True,
        p=lambda key:{'max_distance_m':.213,'arm_reverse_distance_limit_m':.426,'timeout_s':.15,'arm_return_speed_m_s':.003,'speed_m_s':.005}[key])
    node.finish_preflight=lambda:leader.ArmOnlyLeader.finish_preflight(node)
    node.preflight_displacement=lambda d:leader.ArmOnlyLeader.preflight_displacement(node,d)
    return node,q


def test_pending_ik_keeps_zero_output_and_can_process_local_state(monkeypatch):
    entered,release=Event(),Event()
    def blocked(*args):
        entered.set();assert release.wait(2.)
    monkeypatch.setattr(leader,'verify_stroke_branch',blocked)
    node,q=local_endpoint()
    with ThreadPoolExecutor(max_workers=1) as executor:
        node.preflight_executor=executor
        try:
            msg=Vector3Stamped();msg.header.frame_id='leader/base_footprint'
            msg.header.stamp.sec=1;msg.vector.x=.213
            leader.ArmOnlyLeader.goal(node,msg)
            assert entered.wait(1.)
            assert not node.pending_motion[0].done()
            # These main-thread receive/timer operations remain available while
            # the branch solver is blocked; no receipt timeout is increased.
            for _ in range(5):
                assert node.local_health()[0]
                np.testing.assert_array_equal(leader.ArmOnlyLeader.base_request(node,0.),np.zeros(3))
            assert node.accepted==0 and node.state=='READY'
            release.set();node.pending_motion[0].result(timeout=1.)
            node.finish_preflight()
            assert node.accepted==1 and node.state=='TRANSPORT'
        finally:release.set()


@pytest.mark.parametrize('changed',['stop','health','arm_position','IK_failure','worker_failure'])
def test_completed_preflight_cannot_bypass_current_local_safety(changed):
    node,q=local_endpoint();future=Future()
    if changed=='worker_failure':future.set_exception(BrokenProcessPool('IK worker exited'))
    elif changed=='IK_failure':future.set_exception(ValueError('unreachable branch'))
    else:future.set_result(None)
    origin,sensor=node.model.frames(q)
    node.pending_motion=(future,time.monotonic(),.213,1.,q.copy(),origin,sensor[:3,:3],np.zeros(3))
    if changed=='stop':node.emergency=True
    if changed=='health':node.local_health=lambda:(False,'stale input')
    if changed=='arm_position':node.q_actual=lambda:q+np.array([0.,.002,0.,0.,0.])
    node.finish_preflight()
    assert node.accepted==0 and node.rejected==1 and node.motion is None


def test_actual_preflight_worker_is_another_process_and_accepts_the_real_local_model():
    node,q=local_endpoint();p,sensor=node.model.frames(q);seed=q.copy()
    with leader.make_preflight_executor() as executor:
        assert executor.submit(os.getpid).result(timeout=5.)!=os.getpid()
        future=executor.submit(verify_stroke_branch,node.model,q.copy(),p,sensor[:3,:3],.213)
        # ROS-side work and state remain independent of the worker's model.
        assert node.local_health()[0]
        np.testing.assert_array_equal(q,seed)
        future.result(timeout=5.)
    np.testing.assert_array_equal(q,seed)


def test_full_preflight_uses_real_branch_without_mutating_latched_seed():
    node,q=local_endpoint();p,s=node.model.frames(q);original=q.copy()
    verify_stroke_branch(node.model,q,p,s[:3,:3],.213)
    np.testing.assert_array_equal(q,original)


def test_reverse_preflight_holds_prior_origin_until_current_health_accepts(monkeypatch):
    node,q=local_endpoint()
    original,sensor=node.model.frames(q)
    node.motion=(0.,.03);node.motion_done=True
    node.origin=original-np.array([.03,0,0]);node.rotation_home=sensor[:3,:3].copy()
    node.base_home=np.array([.0003,0,0]);old_origin=node.origin.copy()
    future=Future()
    node.preflight_executor=SimpleNamespace(submit=lambda *args:future)
    msg=Vector3Stamped();msg.header.frame_id='leader/base_footprint';msg.header.stamp.sec=1;msg.vector.x=-.03
    leader.ArmOnlyLeader.goal(node,msg)
    assert node.pending_motion is not None and node.rejected==0
    np.testing.assert_array_equal(node.origin,old_origin)
    assert node.motion_done  # old trajectory continues holding during preflight
    future.set_result(None);node.finish_preflight()
    assert node.accepted==1 and not node.motion_done and node.motion[1]==-.03
    assert node.motion_speed==.003
    np.testing.assert_array_equal(node.origin,original)
    np.testing.assert_array_equal(node.base_home,[.0003,0,0])


def test_reverse_goal_cannot_interrupt_a_stroke_or_rearm_after_shared_stop():
    node,q=local_endpoint();node.motion=(0.,.03);node.motion_done=False
    msg=Vector3Stamped();msg.header.frame_id='leader/base_footprint';msg.header.stamp.sec=1;msg.vector.x=-.03
    leader.ArmOnlyLeader.goal(node,msg)
    assert node.pending_motion is None and node.rejected==1
    node.motion_done=True;node.state='SAFE_STOP'
    leader.ArmOnlyLeader.goal(node,msg)
    assert node.pending_motion is None and node.rejected==2


def test_reverse_branch_returns_the_real_URDF_pose_without_changing_home():
    from amir_compliance_control.stroke_kinematics import solve_stroke_pose
    node,q=local_endpoint();home,sensor=node.model.frames(q);rotation=sensor[:3,:3]
    far=q.copy()
    for x in np.linspace(0,.213,61):
        far=solve_stroke_pose(node.model,far,home+[x,0,0],rotation)
    actual,_=node.model.frames(far)
    verify_stroke_branch(node.model,far,actual,rotation,-.213)
    returned=far.copy()
    for x in np.linspace(0,-.213,61):
        returned=solve_stroke_pose(node.model,returned,actual+[x,0,0],rotation)
    np.testing.assert_allclose(node.model.frames(returned)[0],home,atol=2e-6)


def test_beyond_home_reverse_preflight_preserves_forward_goal_limit():
    from amir_compliance_control.stroke_kinematics import solve_stroke_pose
    node,q=local_endpoint();home,sensor=node.model.frames(q);rotation=sensor[:3,:3]
    for x in np.linspace(0,.213,61):
        q[:]=solve_stroke_pose(node.model,q,home+[x,0,0],rotation)
    far,_=node.model.frames(q)
    verify_stroke_branch(node.model,q,far,rotation,-.426)
    node.preflight_executor=SimpleNamespace(submit=lambda *args:Future())
    msg=Vector3Stamped();msg.header.frame_id='leader/base_footprint';msg.header.stamp.sec=1;msg.vector.x=-.426
    leader.ArmOnlyLeader.goal(node,msg)
    assert node.pending_motion is not None and node.rejected==0
    node.pending_motion=None;msg.vector.x=.426
    leader.ArmOnlyLeader.goal(node,msg)
    assert node.pending_motion is None and node.rejected==1
