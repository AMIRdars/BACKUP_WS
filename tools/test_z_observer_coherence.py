import copy
import pytest
from z_observer_coherence import ZObserverCoherence,SOURCE_BOUNDS


def sources(sim):return {key:sim-.008 for key in SOURCE_BOUNDS}


def test_Z_recorder_executor_registers_once_and_removes_once_after_all_spins():
    from z_observer_coherence import ZRecorderPump
    class Executor:
        def __init__(self):self.calls=[]
        def add_node(self,node):self.calls.append(('add',node))
        def spin_once(self,timeout_sec):self.calls.append(('spin',timeout_sec))
        def remove_node(self,node):self.calls.append(('remove',node))
        def shutdown(self,timeout_sec):self.calls.append(('shutdown',timeout_sec))
    executor=Executor();node=object();pump=ZRecorderPump(node,executor)
    for _ in range(100):pump.spin_once(.001)
    pump.close();pump.close()
    assert executor.calls==[('add',node)]+[('spin',.001)]*100+[('remove',node),('shutdown',1.)]
    assert pump.stats['node_additions']==pump.stats['node_removals']==1 and pump.stats['closed']


def test_aligned_measurements_need_no_extra_callback_and_preserve_inputs():
    z=ZObserverCoherence();s=sources(1.);before=copy.deepcopy(s)
    def unexpected(*args):raise AssertionError('unexpected callback')
    z.acquire(lambda:(1.,s),unexpected,unexpected,unexpected)
    assert s==before and z.metrics['valid_samples']==1 and z.metrics['alignment_waits']==0


@pytest.mark.parametrize('age',[-.044,.056])
def test_out_of_order_or_old_sources_are_waited_for_and_all_raw_inputs_retained(age):
    z=ZObserverCoherence();sim=[1.];s=sources(1.);s['leader_joint']=1.-age
    before=copy.deepcopy(s);pending=[];ready=[]
    def spin():sim[0]=1.028 if age<0 else 1.;s.update(sources(sim[0]))
    z.acquire(lambda:(sim[0],s.copy()),spin,pending.append,ready.append)
    assert pending[0]['source_stamps_s']==before
    assert ready and z.metrics['deferred_raw_snapshots']==1 and z.last_valid_sim==sim[0]


@pytest.mark.parametrize('age',[-.02,.05])
def test_exact_float_freshness_fences_wait_inside_bounds_without_relaxing_them(age):
    z=ZObserverCoherence();s=sources(1.);s['leader_joint']=1.-age;pending=[]
    def spin():s['leader_joint']=1.-age-(1e-9 if age<0 else -1e-9)
    z.acquire(lambda:(1.,s.copy()),spin,pending.append,lambda *_:None)
    assert len(pending)==1
    assert -.02<1.-s['leader_joint']<.05


@pytest.mark.parametrize('bad',[None,float('nan'),float('inf')])
def test_missing_or_invalid_source_clock_never_becomes_a_measurement(bad):
    z=ZObserverCoherence();s=sources(1.);t=[0.];pending=[]
    if bad is None:del s['leader_joint']
    else:s['leader_joint']=bad
    def spin():t[0]+=.151
    with pytest.raises(RuntimeError,match='did not align'):
        z.acquire(lambda:(1.,s),spin,pending.append,lambda *_:None,clock=lambda:t[0])
    assert len(pending)==2 and z.metrics['valid_samples']==0


def test_no_coherent_observation_for_52ms_trips_even_when_new_inputs_are_fresh():
    z=ZObserverCoherence();nothing=lambda *_:None
    z.acquire(lambda:(1.,sources(1.)),nothing,nothing,nothing)
    pending=[]
    with pytest.raises(RuntimeError,match='snapshot gap'):
        z.acquire(lambda:(1.052,sources(1.052)),nothing,pending.append,nothing)
    assert pending[0]['valid_snapshot_gap_s']==pytest.approx(.052)
    assert z.metrics['valid_samples']==1


def test_inactive_preparation_and_post_stop_phases_reset_only_gap_epoch():
    z=ZObserverCoherence();nothing=lambda *_:None
    z.acquire(lambda:(1.,sources(1.)),nothing,nothing,nothing);z.inactive()
    z.acquire(lambda:(100.,sources(100.)),nothing,nothing,nothing)
    assert z.metrics['valid_samples']==2 and z.metrics['max_valid_gap_sim_s']==0.


def test_shared_stop_or_cancellation_while_aligning_is_propagated():
    z=ZObserverCoherence();s=sources(1.);s['leader_joint']=.9
    def spin():raise RuntimeError('shared stop')
    with pytest.raises(RuntimeError,match='shared stop'):
        z.acquire(lambda:(1.,s),spin,lambda *_:None,lambda *_:None)
    assert z.metrics['valid_samples']==0


@pytest.mark.parametrize('wall_delay,sim_delay',[(.151,0.),(.01,.052)])
def test_inputs_that_only_become_coherent_after_deadline_still_fail(wall_delay,sim_delay):
    z=ZObserverCoherence();s=sources(1.);s['leader_joint']=.9;t=[0.];sim=[1.]
    def spin():
        t[0]=wall_delay;sim[0]+=sim_delay;s.update(sources(sim[0]))
    with pytest.raises(RuntimeError,match='did not align'):
        z.acquire(lambda:(sim[0],s),spin,lambda *_:None,lambda *_:None,clock=lambda:t[0])
    assert z.metrics['valid_samples']==0
