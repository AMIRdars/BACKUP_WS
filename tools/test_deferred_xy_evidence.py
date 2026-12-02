import pytest
from deferred_xy_evidence import DeferredXYEvidence,allow_stopped_review

@pytest.mark.parametrize('missing',['safe_stop_verified','grasp_held_after_stop','gripper_hold_verified'])
def test_no_expensive_analysis_until_stop_and_physical_hold_are_proved(missing):
    proof={k:True for k in ['safe_stop_verified','grasp_held_after_stop','gripper_hold_verified']};proof[missing]=False;called=[]
    with pytest.raises(RuntimeError):DeferredXYEvidence([],[]).evaluate_after_stop(proof,lambda *_:called.append(True))
    assert called==[]


def test_nominal_window_does_not_grow_with_stop_feedback_and_failure_is_kept():
    rows=[{'phase':'HOLD','sim_time':1.}];events=[{'sim_time':1.}];window=DeferredXYEvidence(rows,events)
    rows.append({'phase':'HOLD','sim_time':2.,'stop_reason':'requested stop'});events.append({'sim_time':2.})
    report=dict(passed=True,safe_stop_verified=True,grasp_held_after_stop=True,gripper_hold_verified=True)
    def evaluate(r,e):
        assert len(r)==len(e)==1 and r[-1]['sim_time']==1.
        return {'passed':False,'checks':{'actual_progress':False}}
    result=window.evaluate_after_stop(report,evaluate)
    assert report['xy_motion_evidence'] is result and not report['passed']
    assert 'actual_progress' in report['error'] and report['xy_validation_after_verified_stop']


def test_validation_never_overwrites_an_existing_failure_as_success():
    report=dict(passed=False,error='earlier failure',safe_stop_verified=True,grasp_held_after_stop=True,gripper_hold_verified=True)
    DeferredXYEvidence([],[]).evaluate_after_stop(report,lambda *_:{'passed':True,'checks':{}})
    assert not report['passed'] and report['error']=='earlier failure'


def test_failed_benchmark_can_be_reviewed_only_after_verified_stop_and_hold():
    report=dict(passed=False,error='strict endpoint tolerance',safe_stop_verified=True,
                grasp_held_after_stop=True,gripper_hold_verified=True)
    assert allow_stopped_review(report,True)
    assert not allow_stopped_review(report,False)
    for key in ['safe_stop_verified','grasp_held_after_stop','gripper_hold_verified']:
        assert not allow_stopped_review({**report,key:False},True)
    assert not report['passed'] and report['error']=='strict endpoint tolerance'


def test_existing_passed_review_is_preserved():
    assert allow_stopped_review({'passed':True})
