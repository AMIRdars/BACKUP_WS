"""Replay recorded Phase 3 HOLD predicates for diagnosis, not acceptance."""
from pathlib import Path
import csv,json,math
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
D=Path(__file__).resolve().parent/'xy_phase3_extended';T=D/'case/trial';rows=[]
with (T/'timeseries.csv').open() as f:
 for r in csv.DictReader(f):
  if r.get('phase')!='HOLD' or r.get('admittance_enabled')!='True' or r.get('stop_reason'):continue
  try:
   t=float(r['sim_time']);arm=float(r['adm_r_arm_xy_m']);cmd=[float(r['follower_base_cmd_'+str(i)]) for i in range(3)];odom=math.hypot(float(r['follower_odom_twist_0']),float(r['follower_odom_twist_1']))
  except (ValueError,KeyError):continue
  tests={'ARM_PRIORITY':r['adm_assist_state']=='ARM_PRIORITY','arm_deviation_below_40mm':arm<.04,'base_cmd_x_zero':cmd[0]==0,'base_cmd_y_below_0.1mm_s':abs(cmd[1])<.0001,'base_cmd_yaw_zero':cmd[2]==0,'odom_speed_below_0.1mm_s':odom<.0001}
  rows.append((t,arm,cmd,odom,tests))
start=None;longest=0.;elapsed=[]
for t,arm,cmd,odom,tests in rows:
 if all(tests.values()):
  if start is None:start=t
  longest=max(longest,t-start);elapsed.append(t-start)
 else:start=None;elapsed.append(0.)
last=rows[-1];out={'scope':'diagnostic replay of saved observer rows; not the native wait loop','hold_sim_range_s':[rows[0][0],last[0]],'samples':len(rows),'predicate_false_sample_counts':{k:sum(not r[4][k] for r in rows) for k in last[4]},'longest_continuous_good_observed_span_s':longest,'required_good_span_s':.2,'last':{'sim_time':last[0],'r_arm_m':last[1],'base_cmd':last[2],'odom_speed_m_s':last[3],'predicates':last[4]},'wait_wall_timeout_s':120,'limits_changed':False}
(D/'hold_diagnostics.json').write_text(json.dumps(out,indent=2))
t=np.array([r[0] for r in rows]);fig,ax=plt.subplots(3,1,figsize=(12,9),sharex=True)
ax[0].plot(t,[abs(r[2][1])*1000 for r in rows],label='|base Y command|');ax[0].plot(t,[r[3]*1000 for r in rows],label='measured odom XY speed');ax[0].axhline(.1,color='red',ls='--',label='settling limit');ax[0].set_ylabel('Speed [mm/s]')
ax[1].plot(t,[r[1]*1000 for r in rows],label='measured arm deviation');ax[1].axhline(40,color='red',ls='--',label='settling limit');ax[1].set_ylabel('Deviation [mm]')
ax[2].plot(t,elapsed,label='consecutive good observer span');ax[2].axhline(.2,color='red',ls='--',label='required span');ax[2].set_ylabel('Time [s]');ax[2].set_xlabel('Observer simulation time [s]')
for a in ax:a.grid(alpha=.3);a.legend()
fig.suptitle('Phase 3 target reached, but HOLD settling timed out');fig.tight_layout();fig.savefig(D/'hold_settling.png',dpi=140)
print(json.dumps(out))
