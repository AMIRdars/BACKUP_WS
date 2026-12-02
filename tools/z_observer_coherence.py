"""Z recorder input synchronization; no actuator, ROS, FK or target interface.

The source-age limits stay at -20..50 ms (GT receipt: 100 ms). Wait for
callbacks before assembling a measured row, preserving every deferred raw
input snapshot through the caller. Never alter a timestamp or interpolate q.
"""
import math
import time

NOMINAL_PHASES=frozenset(['leader_translation','HOLD','z_lowering','z_lower_settle','z_lower_hold',
                         'z_raising','z_raise_settle','z_raise_hold'])
SOURCE_BOUNDS={**{r+'_'+k:.05 for r in ['leader','follower'] for k in ['joint','wrench','odom']},
    'filtered_wrench':.05,**{r+'_GT_receipt':.1 for r in ['leader','follower','cooperative_payload']}}


class ZRecorderPump:
    """Keep one recorder node registered throughout the Z experiment.

    rclpy.spin_once(node) otherwise adds/removes it on each invocation. This
    owns only the observer executor; controllers retain their own executors.
    """
    def __init__(self,node,executor=None):
        if executor is None:
            from rclpy.executors import SingleThreadedExecutor
            executor=SingleThreadedExecutor()
        self.node,self.executor=node,executor
        self.stats={'mode':'persistent_single_threaded_Z_recorder','node_additions':1,
            'node_removals':0,'spin_calls':0,'closed':False}
        executor.add_node(node)

    def spin_once(self,timeout):
        self.stats['spin_calls']+=1
        self.executor.spin_once(timeout_sec=timeout)

    def close(self):
        if self.stats['closed']:return
        self.executor.remove_node(self.node);self.stats['node_removals']+=1
        self.executor.shutdown(timeout_sec=1.)
        self.stats['closed']=True


class ZObserverCoherence:
    def __init__(self):
        self.last_valid_sim=None
        self.metrics={'source_past_bounds_s':SOURCE_BOUNDS.copy(),'source_future_bound_s':.02,
            'max_valid_gap_bound_s':.05,'alignment_wall_timeout_s':.15,
            'valid_samples':0,'alignment_waits':0,'deferred_raw_snapshots':0,
            'max_wait_wall_s':0.,'max_wait_sim_s':0.,'max_valid_gap_sim_s':0.}

    def inactive(self):
        self.last_valid_sim=None

    @staticmethod
    def ages(sim,stamps):
        return {k:sim-stamps.get(k,float('nan')) for k in SOURCE_BOUNDS}

    @staticmethod
    def coherent(sim,stamps):
        if not math.isfinite(sim):return False
        for key,bound in SOURCE_BOUNDS.items():
            stamp=stamps.get(key,float('nan'))
            if not math.isfinite(stamp):return False
            age_ns=round(sim*1e9)-round(stamp*1e9)
            # Stay one nanosecond INSIDE the unchanged float review limits;
            # exact 20/50 ms float subtraction can land outside by 1e-14 s.
            if not -20_000_000<age_ns<round(bound*1e9):return False
        return True

    def acquire(self,read,spin,pending,ready,*,clock=time.monotonic):
        started=clock();initial_sim,_=read();waited=False
        while True:
            sim,stamps=read();wall=clock()
            if not math.isfinite(sim) or sim<initial_sim:
                raise RuntimeError('Z observer simulation clock invalid/regressed')
            if waited and (wall-started>=.15 or sim-initial_sim>=.05):
                self.metrics['deferred_raw_snapshots']+=1
                pending({'sim_time_s':sim,'source_stamps_s':stamps,'ages_s':self.ages(sim,stamps)})
                raise RuntimeError('Z observer inputs did not align within existing freshness deadline')
            if self.coherent(sim,stamps):
                gap=0. if self.last_valid_sim is None else sim-self.last_valid_sim
                if gap<0 or round(gap*1e9)>50_000_000:
                    self.metrics['deferred_raw_snapshots']+=1
                    pending({'sim_time_s':sim,'source_stamps_s':stamps,'ages_s':self.ages(sim,stamps),
                        'valid_snapshot_gap_s':gap})
                    raise RuntimeError('Z observer coherent snapshot gap exceeds 50ms')
                self.last_valid_sim=sim
                m=self.metrics;m['valid_samples']+=1
                m['max_valid_gap_sim_s']=max(m['max_valid_gap_sim_s'],gap)
                if waited:
                    delay={'wait_wall_s':wall-started,'wait_sim_s':sim-initial_sim}
                    m['max_wait_wall_s']=max(m['max_wait_wall_s'],delay['wait_wall_s'])
                    m['max_wait_sim_s']=max(m['max_wait_sim_s'],delay['wait_sim_s'])
                    ready(delay)
                return
            if not waited:self.metrics['alignment_waits']+=1;waited=True
            self.metrics['deferred_raw_snapshots']+=1
            pending({'sim_time_s':sim,'source_stamps_s':stamps,'ages_s':self.ages(sim,stamps)})
            if wall-started>=.15 or sim-initial_sim>=.05:
                raise RuntimeError('Z observer inputs did not align within existing freshness deadline')
            spin()
