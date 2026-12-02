import json
import statistics
from pathlib import Path

OUT=Path(__file__).resolve().parent
CASE=OUT/'optimized_gui/case/trial'
seen=set();first=None;last=None;cpu=[];dt=[];missing=[]
for line in (CASE/'control_samples.jsonl').open():
    item=json.loads(line);v=item['value'];stamp=v.get('source_stamp_s')
    if item['phase'] not in ['leader_translation','HOLD'] or not v.get('enabled') or v.get('state')!='TRANSPORT' or stamp is None or stamp in seen:continue
    seen.add(stamp)
    if first is None:first=(stamp,v['admittance_update_count'])
    if last is not None and abs(stamp-last[0]-v['dt_control_s'])>1e-7:missing.append([last[0],stamp,v['dt_control_s']])
    last=(stamp,v['admittance_update_count']);dt.append(v['dt_control_s']);cpu.append(v['control_compute_cpu_s'])
span=last[0]-first[0]
result={'received_unique_control_steps':len(seen),'source_span_sim_s':span,
    'measured_control_rate_hz':(len(seen)-1)/span,
    'measured_admittance_rate_hz':(last[1]-first[1])/span,
    'control_source_dt_range_s':[min(dt),max(dt)],'received_source_gaps':missing,
    'control_compute_cpu_median_ms':statistics.median(cpu)*1000,
    'scope':'all received unique enabled nominal control steps; all source gaps shown; detailed trace remains unchanged'}
(OUT/'control_rate_summary.json').write_text(json.dumps(result,indent=2))
print(json.dumps(result,indent=2))
