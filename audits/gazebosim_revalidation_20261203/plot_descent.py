"""Offline evidence of the failed downward reversal."""
from pathlib import Path
import csv
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
D=Path(__file__).resolve().parent/'upper250_gui';T=D/'case/trial';rows=[];home=None
with (T/'timeseries.csv').open() as f:
 for r in csv.DictReader(f):
  if r.get('admittance_enabled')!='True':continue
  if home is None and r.get('phase')=='leader_translation':home={p:float(r[p+'_tcp_world_evaluation_2']) for p in ('leader','follower')}
  if r.get('phase')=='z_lowering' and not r.get('stop_reason'):rows.append(r)
t=np.array([float(r['sim_time']) for r in rows]);v=lambda k:np.array([float(r[k]) for r in rows]);fig,ax=plt.subplots(4,1,figsize=(12,11),sharex=True)
for p in ('leader','follower'):ax[0].plot(t,(v(p+'_tcp_world_evaluation_2')-home[p])*1000,label=p+' measured TCP Z')
ax[0].set_ylabel('World Z displacement [mm]')
for k,label in [('adm_delta_Fz_N','local delta Fz'),('adm_z_admittance_drive_Fz_N','shaped drive Fz')]:ax[1].plot(t,v(k),label=label)
ax[1].set_ylabel('Force increment [N]')
ax[2].plot(t,v('adm_z_reversal_pending_s'),label='reverse confirmation timer');ax[2].plot(t,v('adm_z_reversal_confirmation_s'),ls='--',label='required confirmation');ax[2].set_ylabel('Time [s]')
ax[3].plot(t,v('z_measured_following_difference_m')*1000,label='measured following difference [mm]');ax[3].plot(t,v('adm_e_track_xyz_m_2')*1000,label='local arm tracking error [mm]');ax[3].set_ylabel('Error [mm]');ax[3].set_xlabel('Observer simulation time [s]')
for a in ax:a.grid(alpha=.3);a.legend()
fig.suptitle('Failed descent: upward reference direction remained +1; 10 mm guard stopped motion');fig.tight_layout();fig.savefig(D/'descent_reversal.png',dpi=140)
