"""Bounded large-trace observer only: defer full-heap GC until teardown.

Generation 0/1 collection and reference counting stay enabled. No ROS control
node or subprocess GC policy is changed. Retained trace dictionaries/lists are
acyclic; cyclic ROS objects still receive the normal young collections.
"""
import atexit,gc,json,os,resource,time

class BoundedObserverGC:
    def __init__(self,folder):
        self.folder=folder;self.original=gc.get_threshold();self.started={};self.samples=[];self.closed=False
        t=time.monotonic();gc.collect(2);self.initial_collection_s=time.monotonic()-t
        gc.callbacks.append(self.callback)
        gc.set_threshold(self.original[0],self.original[1],1000000)
        atexit.register(self.close)

    def callback(self,phase,info):
        gen=info['generation']
        if phase=='start':self.started[gen]=time.monotonic()
        elif gen in self.started:
            start=self.started.pop(gen)
            self.samples.append({'generation':gen,'start_wall_s':start,'duration_wall_s':time.monotonic()-start,
                'collected':info.get('collected'),'uncollectable':info.get('uncollectable')})

    def save(self):
        data={'scope':'this bounded trace observer process only; no control/sensor/watchdog modification',
            'pid':os.getpid(),'cyclic_GC_enabled':gc.isenabled(),'original_thresholds':self.original,
            'active_thresholds':gc.get_threshold(),'initial_disarmed_collection_wall_s':self.initial_collection_s,
            'max_RSS_KiB':resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
            'collection_counts':{str(g):sum(x['generation']==g for x in self.samples) for g in range(3)},
            'max_collection_wall_s':{str(g):max((x['duration_wall_s'] for x in self.samples if x['generation']==g),default=0.) for g in range(3)},
            'restored':self.closed,'collections':self.samples}
        (self.folder/'observer_gc.json').write_text(json.dumps(data,indent=2))
        return data

    def close(self):
        if self.closed:return
        gc.callbacks.remove(self.callback);self.closed=True
        gc.set_threshold(*self.original)
        self.save()
