"""Replay the existing native monitor's 0.3 s hold-loss policy, without filtering.

Extended simulation only. All raw force extrema and the stricter instantaneous
band result remain visible. Contact loss and >26 N are rejected immediately.
The actual native monitor/controller and its thresholds are never modified.
"""
import math


def evaluate(events,start,end,monitor_sha):
    checks={};metrics={}
    for robot in ['leader','follower']:
        samples=[e for e in events if e.get('kind')=='native_grasp_monitor_sample' and e.get('robot')==robot
            and start<=e.get('value',{}).get('sim_time',-1)<=end and e.get('phase') in ['leader_translation','HOLD']]
        unique={float(e['value']['sim_time']):e for e in samples}
        samples=[unique[k] for k in sorted(unique)]
        prefix=robot+'_confirmed_grip_'
        checks[prefix+'observed']=len(samples)>=2
        if len(samples)<2:continue
        stamps=[float(e['value']['sim_time']) for e in samples]
        checks[prefix+'trace_coverage']=stamps[0]<=start+.25 and stamps[-1]>=end-.25 and max(b-a for a,b in zip(stamps,stamps[1:]))<=.25
        checks[prefix+'archived_monitor_source']=all(e['value'].get('source_sha256')==monitor_sha for e in samples)
        checks[prefix+'healthy_holding_maintenance']=all(e['value'].get('state')=='HOLDING' and e['value'].get('healthy') is True and e['value'].get('maintenance_ready') is True and e['value'].get('ever_permitted') is True for e in samples)
        checks[prefix+'fresh_observer_clock']=all(-20000000<=round((e['sim_time']-e['value']['sim_time'])*1e9)<=250000000 for e in samples)
        checks[prefix+'continuous_bilateral_contact']=all(all(e['value']['own_contacts'].get(s) is True for s in ['left','right']) for e in samples)
        low_since=None;max_low=0.;episodes=[];instant=True;valid=True
        extrema={s:[math.inf,-math.inf] for s in ['left','right']}
        for e in samples:
            v=e['value'];t=float(v['sim_time']);forces=[float(v['own_forces_N'][s]) for s in ['left','right']]
            valid=valid and all(math.isfinite(f) and 0<=f<=26 for f in forces)
            instant=instant and all(8<=f<=26 for f in forces)
            for side,f in zip(['left','right'],forces):extrema[side]=[min(extrema[side][0],f),max(extrema[side][1],f)]
            if min(forces)<8:
                if low_since is None:low_since=t
                max_low=max(max_low,t-low_since)
            elif low_since is not None:
                max_low=max(max_low,t-low_since);episodes.append([low_since,t]);low_since=None
        if low_since is not None:
            max_low=max(max_low,end-low_since);episodes.append([low_since,end])
        checks[prefix+'finite_force_no_overforce']=valid
        checks[prefix+'no_0_3s_confirmed_low_force']=max_low<.3
        metrics[robot]={'observer_clock_skew_range_s':[min(e['sim_time']-e['value']['sim_time'] for e in samples),max(e['sim_time']-e['value']['sim_time'] for e in samples)],'monitor_samples':len(samples),'force_ranges_N':extrema,'instantaneous_8_to_26N_all_samples':instant,
            'max_low_force_episode_s':max_low,'low_force_episodes_sim_s':episodes,'existing_loss_confirmation_s':.3}
    return {'passed':bool(checks) and all(checks.values()),'checks':checks,'metrics':metrics,
        'scope':'existing native monitor 8N/0.3sim-s loss policy; immediate26N overforce; stricter continuous contact; no raw sample filtered'}
