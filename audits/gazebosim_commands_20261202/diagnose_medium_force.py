"""Preserve instantaneous force failures; do not change acceptance criteria."""
from pathlib import Path
import csv
import json
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT=Path(__file__).resolve().parent
CASE=OUT/'xy_phase3_medium/case/trial'
evidence=json.loads((CASE/'xy_motion_evidence.json').read_text())
data={};contexts=[]
keys=[r+'_native_'+s+'_force_N' for r in ('leader','follower') for s in ('left','right')]
with (CASE/'timeseries.csv').open() as stream:
    rows=[]
    for row in csv.DictReader(stream):
        t=float(row['sim_time'])
        if evidence['t0_sim_s']<=t<=evidence['end_sim_s']:
            rows.append(row)
times=sorted({float(row['sim_time']) for row in rows if any(row.get(k) and float(row[k])<8 for k in keys)})
for key in keys:
    low=[row for row in rows if row.get(key) and float(row[key])<8]
    data[key]={'low_observer_samples':len(low),'minimum_N':min(float(row[key]) for row in rows),
        'low_times_sim_s':[float(row['sim_time']) for row in low]}
fields=['sim_time','phase','adm_assist_state','adm_base_raw_request_m_s_0',*keys,
        *[r+'_native_'+side+'_contact' for r in ('leader','follower') for side in ('left','right')],
        *[r+'_native_monitor_state' for r in ('leader','follower')]]
contexts=[{k:row.get(k) for k in fields} for row in rows if any(abs(float(row['sim_time'])-t)<.15 for t in times)]
with (OUT/'medium_force_context.csv').open('w') as stream:
    writer=csv.DictWriter(stream,fieldnames=fields);writer.writeheader();writer.writerows(contexts)
centers=[]
for t in times:
    if not centers or t-centers[-1]>.5:centers.append(t)
fig,axes=plt.subplots(len(centers),1,figsize=(12,3.7*len(centers)),squeeze=False,constrained_layout=True)
for ax,center in zip(axes[:,0],centers):
    selected=[row for row in contexts if abs(float(row['sim_time'])-center)<.15]
    for key in keys:
        ax.step([float(row['sim_time']) for row in selected],[float(row[key]) for row in selected],where='post',label=key.removesuffix('_force_N').replace('_native_',' '))
    ax.axhline(8,ls=':',color='red',label='existing instantaneous lower bound: 8 N')
    ax.set_xlabel('Observer simulation time [s]');ax.set_ylabel('Finger normal force magnitude [N]')
    ax.grid(alpha=.2);ax.legend(ncol=2,fontsize=8)
fig.savefig(OUT/'medium_force_dips.png',dpi=140);plt.close(fig)
result=json.loads((CASE/'result.json').read_text())
summary={'runtime_passed':False,'following_error_peak_m':evidence['peak_3D_following_error_m'],
    'force_samples':data,'safe_stop_verified':result['safe_stop_verified'],
    'grasp_held_after_stop':result['grasp_held_after_stop'],
    'continuous_contact_checks_passed':all(value for key,value in evidence['checks'].items() if 'contact_continuous' in key),
    'native_monitor_event_stream_available':False,
    'limits':'Finger F/T source stamps and full native monitor event stream were not recorded by this non-extended profile. Observer samples establish the force dips, not their exact source-time duration. Do not turn the failed instantaneous band check into a passed hold-loss replay.',
    'acceptance_criteria_changed':False}
(OUT/'medium_force_diagnostics.json').write_text(json.dumps(summary,indent=2))
print(json.dumps(summary,indent=2))
