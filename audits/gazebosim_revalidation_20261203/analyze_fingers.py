"""Measure raw F/T source-time low-force runs; do not replace native guards."""
from pathlib import Path
import argparse,csv,json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
p=argparse.ArgumentParser();p.add_argument('--case',type=Path,required=True);a=p.parse_args();D=a.case
trial=D/'case/trial';bounds=None
frozen=trial/'xy_motion_evidence.json'
if frozen.exists():
 r=json.loads(frozen.read_text());bounds=(r['t0_sim_s'],r['end_sim_s'])
elif (trial/'interrupted_xy.json').exists():
 r=json.loads((trial/'interrupted_xy.json').read_text());bounds=(r['motion_start_sim_s'],r['motion_end_sim_s'])
else:
 times=[]
 with (trial/'timeseries.csv').open() as f:
  for r in csv.DictReader(f):
   if r.get('phase') in ('leader_translation','HOLD') and r.get('admittance_enabled')=='True':times.append(float(r['sim_time']))
 if times:bounds=(min(times),max(times))
if not bounds:raise SystemExit('No motion range found')
data={ (r,s):[] for r in ('leader','follower') for s in ('left','right')}
with (D/'finger_source.csv').open() as f:
 for r in csv.DictReader(f):
  if not r['receipt_sim_s']:continue
  receipt=float(r['receipt_sim_s'])
  if bounds[0]<=receipt<=bounds[1]:data[(r['robot'],r['side'])].append((float(r['source_stamp_s']),receipt,abs(float(r['fx_N']))))
summary={'scope':'raw sensor header timestamps; selected by clock receipt motion range; independent of native force monitor','receipt_sim_range_s':bounds,'finger':{}}
fig,axes=plt.subplots(4,1,figsize=(13,10),sharex=True)
for ax,(key,raw) in zip(axes,data.items()):
 arr=np.array(raw);times=arr[:,0];forces=arr[:,2];valid=(np.diff(times)>0)
 stats={'samples':len(raw),'nonincreasing_source_stamps':int(np.sum(~valid)),'min_abs_fx_N':float(forces.min()),'max_abs_fx_N':float(forces.max()),'below_8N_samples':int(np.sum(forces<8)),'above_26N_samples':int(np.sum(forces>26)),'max_source_gap_s':float(np.diff(times).max()) if len(times)>1 else None,'low_runs':[]}
 low=forces<8;i=0
 while i<len(low):
  if not low[i]:i+=1;continue
  j=i
  while j+1<len(low) and low[j+1]:j+=1
  stats['low_runs'].append({'first_source_s':float(times[i]),'last_source_s':float(times[j]),'samples':j-i+1,'observed_low_span_s':float(times[j]-times[i]),'neighbor_bounded_span_s':float(times[min(j+1,len(times)-1)]-times[max(i-1,0)]),'touches_window_boundary':i==0 or j==len(low)-1})
  i=j+1
 stats['max_observed_low_span_s']=max((r['observed_low_span_s'] for r in stats['low_runs']),default=0)
 summary['finger']['_'.join(key)]=stats
 ax.plot(times-bounds[0],forces,lw=.7);ax.set_ylabel(' '.join(key)+'\n|Fx| [N]');ax.grid(alpha=.25)
axes[-1].set_xlabel('Sensor source simulation time relative to motion start [s]');fig.suptitle('Independent raw finger F/T: native acceptance criterion unchanged');fig.tight_layout();fig.savefig(D/'finger_source.png',dpi=140);plt.close(fig)
(D/'finger_source_analysis.json').write_text(json.dumps(summary,indent=2));print(json.dumps({k:{x:v[x] for x in ('samples','min_abs_fx_N','below_8N_samples','max_observed_low_span_s')} for k,v in summary['finger'].items()}))
