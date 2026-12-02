"""Read-only measured Z progress; no ROS interface or motion publisher."""
import json,time
import numpy as np


class ZMotionProgress:
    def __init__(self,out,goal):
        self.out=out;self.goal=np.array(goal);self.home=None;self.last=-float('inf');self.last_print=-float('inf')

    def update(self,row):
        wall=time.monotonic()
        if row['phase'] not in ['leader_translation','HOLD','z_lowering','z_lower_settle','z_lower_hold'] or wall-self.last<1.:return
        try:
            poses={name:np.array([row[prefix+'_'+str(i)] for i in range(3)]) for name,prefix in [
                ('leader','leader_tcp_world_evaluation'),('follower','follower_tcp_world_evaluation'),('object','payload_model_gt_position')]}
        except KeyError:return
        if self.home is None:self.home=poses
        delta={k:(v-self.home[k]).tolist() for k,v in poses.items()}
        progress=float(np.array(delta['object'])@self.goal/(self.goal@self.goal))
        data={'scope':'read-only evaluation; GT never sent to follower','sim_time':row['sim_time'],
            'phase':row['phase'],'progress_fraction':progress,'displacement_xyz_m':delta,
            'h_up_m':row.get('adm_h_up_m'),'h_down_m':row.get('adm_h_down_m'),
            'mode':row.get('adm_predicted_state','ARM_ONLY'),'follower_base_cmd_x':row.get('follower_base_cmd_0'),
            'reason':row.get('stop_reason') or row.get('adm_reason','')}
        temp=self.out/'z_progress.tmp';temp.write_text(json.dumps(data,indent=2));temp.replace(self.out/'z_progress.json');self.last=wall
        if wall-self.last_print>=10.:
            print('Z_PROGRESS '+json.dumps(data),flush=True);self.last_print=wall

    def status(self,state,**kwargs):
        # Common final GUI review hook. The original measured data stay intact.
        self.out.joinpath('z_progress_status.json').write_text(json.dumps({'state':state,**kwargs},indent=2))
