"""Replay every RECEIVED local control step; fail if steps are missing."""
import json,hashlib,importlib.util
from pathlib import Path
import numpy as np


def evaluate(case):
    case=Path(case)
    name='src/humbleble_ws/amir_compliance_control/amir_compliance_control/arm_first_base.py'
    source=case/'source_snapshot'/name;hashes=json.loads((case/'source_hashes.json').read_text())
    if hashlib.sha256(source.read_bytes()).hexdigest()!=hashes[name]:raise ValueError('frozen numerical control source hash mismatch')
    spec=importlib.util.spec_from_file_location('amir_compliance_control._frozen_base_assist_replay',source)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    frozen=case/'xy_motion_evidence.json'
    end=json.loads(frozen.read_text())['end_sim_s'] if frozen.exists() else float('inf')
    scale=np.array(json.loads((case/'follower_xy_odometry_calibration.json').read_text())['metres_per_raw_odom_metre_xy'])
    replay=module.BaseAssist();previous=None;count=0;max_error=0.;missing=[];mode_errors=[];seen=set();events=[]
    for line in (case/'control_samples.jsonl').open():
        item=json.loads(line);r=item['value'];stamp=r.get('source_stamp_s')
        if r.get('state')!='TRANSPORT' or not r.get('enabled') or stamp is None or stamp in seen:continue
        if stamp>end:continue
        seen.add(stamp);dt=float(r['dt_control_s'])
        if count==0:
            gains=r.get('base_assist_gain_xy_s_inv',[.4,.4]);replay.gain=float(gains[0]);replay.lateral_gain=float(gains[1])
            replay.on=float(r.get('arm_deviation_on_m',.04));replay.off=float(r.get('arm_deviation_off_m',.02))
            replay.lateral_on=float(r.get('lateral_deviation_on_m',.0005));replay.lateral_off=float(r.get('lateral_deviation_off_m',.0001))
            replay.lateral_primary=r.get('lateral_base_primary',False) is True
        if previous is not None and abs(stamp-previous-dt)>1e-7:missing.append([previous,stamp,dt])
        before=replay.state
        expected=(replay.step(r['e_arm_m'][:2],dt,float(r['lateral_task_velocity_body_m_s'])) if replay.lateral_primary else replay.step(r['e_arm_m'][:2],dt))/scale
        if replay.lateral_primary and r.get('base_allocation_version',1)>=2:
            expected[1]=np.clip(expected[1],-.001,.001)
            x_limit=np.sqrt(max(0.,.005**2-expected[1]**2));expected[0]=np.clip(expected[0],-x_limit,x_limit)
        else:
            expected*=min(1.,.005/max(np.linalg.norm(expected),1e-15))
            if replay.lateral_primary:expected[1]=np.clip(expected[1],-.001,.001)
        error=float(np.max(abs(expected-np.array(r['base_raw_request_m_s'])[:2])));max_error=max(max_error,error)
        if replay.state!=r['assist_state'] or replay.stopping!=r['assist_stopping']:mode_errors.append(stamp)
        if before!=replay.state:events.append({'source_stamp_s':stamp,'state':replay.state,'e_arm_m':r['e_arm_m']})
        previous=stamp;count+=1
    result={'passed':count>1 and not missing and not mode_errors and max_error<1e-9,
        'control_source_basis':'per-case frozen numerical helper, SHA256 checked',
        'frozen_control_sha256':hashes[name],
        'end_sim_s':end if np.isfinite(end) else None,'received_unique_control_steps':count,'missing_step_intervals':missing,
        'state_mismatch_stamps':mode_errors,'max_raw_command_replay_error_m_s':max_error,'events':events,
        'scope':'all received local nominal TRANSPORT steps; exact persistence/hysteresis/ramp replay, not a source-delivery guarantee'}
    (case/'phase3_local_replay.json').write_text(json.dumps(result,indent=2));return result

if __name__=='__main__':
    import argparse
    p=argparse.ArgumentParser();p.add_argument('--case',required=True,type=Path);r=evaluate(p.parse_args().case)
    print(json.dumps({k:v for k,v in r.items() if k not in ('missing_step_intervals','state_mismatch_stamps')},indent=2))
    raise SystemExit(0 if r['passed'] else 1)
