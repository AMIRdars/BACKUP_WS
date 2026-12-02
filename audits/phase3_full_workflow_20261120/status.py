import json
from pathlib import Path

OUT=Path(__file__).resolve().parent
CASE=OUT/'optimized_gui/case/trial'
data=json.loads((CASE/'motion_progress.json').read_text())
p=data['measured_displacement_m']
result={key:data.get(key) for key in ['phase','display_state','motion_elapsed_sim_s','real_time_factor','stop_reason','contacts','remaining_motion_wall_s']}
result['actual_object_xyz_m']=p.get('object')
if p.get('follower') is not None and p.get('leader') is not None:
    result['instant_3D_following_mm']=sum((x-y)**2 for x,y in zip(p['follower'],p['leader']))**.5*1000
source=CASE/'control_samples.jsonl'
try:
    with source.open('rb') as stream:
        stream.seek(max(0,source.stat().st_size-32000));value=json.loads(stream.read().splitlines()[-1])['value']
    result.update(follower_state=value.get('state'),follower_reason=value.get('reason'),
        assist_state=value.get('assist_state'),e_arm_m=value.get('e_arm_m'))
except (OSError,ValueError):pass
with (OUT/'checkpoints.jsonl').open('a') as file:file.write(json.dumps(result)+'\n')
print(json.dumps(result))
if (CASE/'result.json').exists():
    proof=json.loads((CASE/'result.json').read_text())
    print(json.dumps({key:proof.get(key) for key in ['passed','error','safe_stop_verified','grasp_held_after_stop','gripper_hold_verified','remaining_owned_pids','rows']}))
