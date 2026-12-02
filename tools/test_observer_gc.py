import gc,json
from observer_gc import BoundedObserverGC

def test_only_observer_full_collection_is_deferred_and_young_GC_stays_enabled(tmp_path):
    original=gc.get_threshold();enabled=gc.isenabled();policy=BoundedObserverGC(tmp_path)
    try:
        assert gc.get_threshold()[:2]==original[:2] and gc.get_threshold()[2]==1000000
        assert gc.isenabled()==enabled
        cycle=[];cycle.append(cycle);del cycle
        gc.collect(0)
        report=policy.save();assert report['collection_counts']['0']>=1
        assert report['collection_counts']['2']==0 and not report['restored']
    finally:policy.close()
    assert gc.get_threshold()==original and gc.isenabled()==enabled
    assert json.loads((tmp_path/'observer_gc.json').read_text())['restored']
    policy.close()  # idempotent teardown
