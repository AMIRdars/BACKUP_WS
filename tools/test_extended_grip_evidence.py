from copy import deepcopy
import pytest
from extended_grip_evidence import evaluate

def events():
 return [dict(robot=r,kind='native_grasp_monitor_sample',phase='leader_translation',sim_time=i*.02,
   value=dict(sim_time=i*.02,source_sha256='sha',state='HOLDING',healthy=True,maintenance_ready=True,ever_permitted=True,
    own_contacts={'left':True,'right':True},own_forces_N={'left':17.,'right':20.})) for r in ['leader','follower'] for i in range(51)]

def test_short_raw_low_force_remains_visible_but_is_not_confirmed_loss():
 e=events();e[10]['value']['own_forces_N']['left']=.3;r=evaluate(e,0,1,'sha')
 assert r['passed'] and not r['metrics']['leader']['instantaneous_8_to_26N_all_samples']
 assert r['metrics']['leader']['force_ranges_N']['left'][0]==.3
 assert r['metrics']['leader']['max_low_force_episode_s']==pytest.approx(.02)

@pytest.mark.parametrize('fault',['sustained_low','overforce','contact','nan','stale','missing','source','state','maintenance'])
def test_trace_rejects_real_faults_and_missing_evidence(fault):
 e=events()
 if fault=='sustained_low':
  for x in e[:20]:x['value']['own_forces_N']['left']=.3
 elif fault=='overforce':e[10]['value']['own_forces_N']['right']=26.01
 elif fault=='contact':e[10]['value']['own_contacts']['left']=False
 elif fault=='nan':e[10]['value']['own_forces_N']['left']=float('nan')
 elif fault=='stale':e[10]['sim_time']+=.3
 elif fault=='missing':e=e[20:]
 elif fault=='source':e[10]['value']['source_sha256']='other'
 elif fault=='state':e[10]['value']['state']='FAULT'
 elif fault=='maintenance':e[10]['value']['maintenance_ready']=False
 assert not evaluate(e,0,1,'sha')['passed']


def test_interval_uses_actual_monitor_source_time_and_keeps_exact_skew_boundary():
 e=events()
 for x in e:x['sim_time']-=.02
 # Late receipt after blocked analysis carries old cached /clock, but source
 # is outside the already-frozen motion interval and cannot contaminate it.
 late=deepcopy(e[-1]);late['sim_time']=.99;late['value']['sim_time']=2.;late['value']['state']='FAULT';e.append(late)
 assert evaluate(e,0,1,'sha')['passed']
 e[10]['sim_time']=e[10]['value']['sim_time']-.020000001
 assert not evaluate(e,0,1,'sha')['passed']
