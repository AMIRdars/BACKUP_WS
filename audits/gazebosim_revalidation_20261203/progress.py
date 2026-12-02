"""Print bounded, read-only progress from the suite's existing logs."""
from pathlib import Path
import json
import re

root=Path(__file__).resolve().parent
s=json.loads((root/'summary.json').read_text());c=s['cases'][-1]
print('Passed',sum(v['state']=='passed' for v in s['cases']),'Failed',sum(v['state'] in ('failed','analysis_failed') for v in s['cases']))
print(c['name'],c['state'],round(c.get('elapsed_s',0),1),'wall s')
motion=root/c['name']/'case/trial/motion_progress.json'
if motion.exists():
    d=json.loads(motion.read_text())
    print('sim',d.get('sim_time'),'phase',d.get('phase'),'state',d.get('display_state'),'progress',d.get('measured_object_progress_fraction'))
    for robot,values in d.get('measured_displacement_m',{}).items():
        if values is not None:print(robot,'delta mm',*[round(float(v)*1000,3) for v in values])
    print('RTF',d.get('real_time_factor'),'remaining wall min',None if d.get('remaining_motion_wall_s') is None else round(d['remaining_motion_wall_s']/60,1))
p=root/c['name']/'launch.log'
with p.open('rb') as f:
    f.seek(max(0,p.stat().st_size-16000));text=f.read().decode(errors='replace')
for label in ('Z_PROGRESS','XY_PROGRESS'):
    rows=re.findall(label+r' (\{[^\n]+\})',text)
    if rows:
        d=json.loads(rows[-1]);print('sim',d.get('sim_time'),'phase',d.get('phase'),'progress',d.get('progress_fraction'))
        for robot,values in d.get('displacement_xyz_m',{}).items():
            print(robot,'delta mm',*[round(float(v)*1000,3) for v in values])
        print('mode',d.get('mode'),'base x cmd',d.get('follower_base_cmd_x'),'reason',d.get('reason'))
        break

p=root/c['name']/'case/trial/control_samples.jsonl'
if p.exists():
    with p.open('rb') as f:
        f.seek(max(0,p.stat().st_size-20000));lines=f.read().decode(errors='replace').splitlines()
    try:
        d=json.loads(lines[-1]);v=d['value']
        print('local phase',d.get('phase'),'sim',d.get('receipt_sim_time_s'),'assist',v.get('assist_state'))
        if 'h_up_m' in v:print('Z mode',v.get('mode'),'up margin mm',round(v['h_up_m']*1000,3),'base travel mm',round(v.get('base_travel_m',0)*1000,3),'dFz N',v.get('delta_Fz_N'))
        print('measured e_arm mm',[round(x*1000,3) for x in v.get('e_arm_m',[])],'base_delta mm',[round(x*1000,3) for x in v.get('base_delta_initial_m',[])])
    except (ValueError,IndexError,KeyError):pass
