"""Bounded read-only XY progress, from the evaluator's actual measurements.

No ROS objects or control output. Goals describe the display only. Invalid or
stale measurements are never substituted by a commanded reference position.
"""
from pathlib import Path
import json,math,time


def number(row,key):
    try:
        value=float(row[key])
        return value if math.isfinite(value) else None
    except (KeyError,TypeError,ValueError):return None


class MotionProgress:
    def __init__(self,folder,goal,total,*,emit=print):
        if len(goal)!=2 or not all(math.isfinite(v) for v in goal) or math.hypot(*goal)<=0 or not math.isfinite(total) or total<=0:
            raise ValueError('finite nonzero display goal and positive duration required')
        self.folder=Path(folder);self.goal=list(goal);self.total=float(total);self.emit=emit
        self.last_write=-math.inf;self.last_print=-math.inf;self.phase=None
        self.baseline=None;self.motion_start=None;self.wall_start=None
        self.rate_sample=None;self.rtf=None;self.history=[];self.recent=[];self.last=None
        self.clock_advanced_wall=None

    def _write(self,data):
        path=self.folder/'motion_progress.tmp'
        path.write_text(json.dumps(data,allow_nan=False));path.replace(self.folder/'motion_progress.json')
        self.last=data

    def update(self,row,now=None):
        now=time.monotonic() if now is None else now
        phase=row.get('phase','startup');changed=phase!=self.phase
        if not changed and now-self.last_write<1.:return
        self.phase=phase;self.last_write=now;sim=number(row,'sim_time')
        points={};fresh=sim is not None
        for name,prefix,stamp in [('leader','leader_tcp_world_evaluation','leader_gt_receipt_sim_time'),
                ('follower','follower_tcp_world_evaluation','follower_gt_receipt_sim_time'),
                ('object','payload_model_gt_position','payload_model_gt_receipt_sim_time')]:
            p=[number(row,prefix+'_'+str(i)) for i in range(3)]
            receipt=number(row,stamp)
            valid=all(x is not None for x in p) and receipt is not None and sim is not None and -.02-1e-9<=sim-receipt<=.1+1e-9
            if name!='object':
                joint=number(row,name+'_joint_stamp_s')
                valid=valid and joint is not None and -.02-1e-9<=sim-joint<=.05+1e-9
            fresh=fresh and valid;points[name]=p if valid else None
        enabled=row.get('admittance_enabled') in (True,'True')
        if self.baseline is None and phase=='leader_translation' and enabled and fresh:
            self.baseline=points;self.motion_start=sim;self.wall_start=now
        displacement={name:[p[i]-self.baseline[name][i] for i in range(3)]
            if p is not None and self.baseline is not None else None for name,p in points.items()}
        elapsed=max(0.,sim-self.motion_start) if sim is not None and self.motion_start is not None else None
        if sim is not None:
            if self.rate_sample is None or sim>self.rate_sample[0]:self.clock_advanced_wall=now
            if self.rate_sample is not None:
                ds=sim-self.rate_sample[0];dw=now-self.rate_sample[1]
                if ds>=0 and dw>0:
                    rate=ds/dw;self.rtf=rate if self.rtf is None else .2*rate+.8*self.rtf
            self.rate_sample=(sim,now)
        fraction=None
        if displacement['object'] is not None:
            fraction=sum(x*y for x,y in zip(displacement['object'][:2],self.goal))/sum(x*x for x in self.goal)
        clock_running=self.clock_advanced_wall is not None and now-self.clock_advanced_wall<5.
        speed=None
        if self.baseline is not None and fresh and clock_running:
            if self.recent and sim>self.recent[-1]['t']:
                speed=math.hypot(*[displacement['object'][i]-self.recent[-1]['object'][i] for i in range(2)])/(sim-self.recent[-1]['t'])
            point={'t':sim,**{name:p[:2] for name,p in displacement.items()}}
            if len(self.history)>=600:self.history=self.history[::2]
            self.history.append(point);self.recent=[p for p in self.recent if p['t']>=sim-30.];self.recent.append(point)
        force={robot:{side:number(row,robot+'_native_'+side+'_force_N') for side in ['left','right']} for robot in ['leader','follower']}
        contacts={robot:{side:row[robot+'_native_'+side+'_contact'] in (True,'True') if robot+'_native_'+side+'_contact' in row else None for side in ['left','right']} for robot in ['leader','follower']}
        local_reason=row.get('follower_reason') if row.get('adm_state')=='SAFE_STOP' else ''
        if self.baseline is None and local_reason=='prepare and arm required':local_reason=''
        reason=row.get('stop_reason') or local_reason or ''
        state='STOPPED' if reason else ('TRANSPORT' if phase=='leader_translation' and enabled else 'HOLD' if phase=='HOLD' else 'PREPARATION')
        data={'schema':1,'scope':'read-only display; actual world/FK measurements; no motion publisher',
            'wall_time':now,'sim_time':sim,'phase':phase,'display_state':state,'stop_reason':reason,
            'measurement_fresh':bool(fresh and clock_running),'clock_running':clock_running,
            'measured_object_xy_speed_m_s':speed,'goal_world_xy_m':self.goal,'nominal_duration_sim_s':self.total,
            'motion_elapsed_sim_s':elapsed,'motion_elapsed_wall_s':now-self.wall_start if self.wall_start is not None else None,
            'measured_displacement_m':displacement,'measured_object_progress_fraction':fraction,
            'real_time_factor':self.rtf,'remaining_motion_wall_s':max(0.,self.total-elapsed)/self.rtf
                if elapsed is not None and self.rtf is not None and self.rtf>.001 else None,
            'force_N':force,'contacts':contacts,'history':self.history,'recent':self.recent}
        self._write(data)
        if changed or now-self.last_print>=5.:
            self.last_print=now;p=displacement['object']
            text=f'XY_PROGRESS phase={phase} sim={sim} state={state}'
            if p is not None:text+=f' measured_object_X={p[0]*1000:.3f}mm Y={p[1]*1000:.3f}mm progress={fraction*100:.2f}%'
            if data['remaining_motion_wall_s'] is not None:text+=f" remaining~{data['remaining_motion_wall_s']/60:.1f}wall-min RTF={self.rtf:.2f}"
            if not fresh:text+=' measurement=WAITING_OR_STALE'
            self.emit(text)

    def status(self,state,**metadata):
        if self.last is None:return
        self._write({**self.last,'display_state':state,'wall_time':time.monotonic(),**metadata})
        self.emit('XY_PROGRESS state='+state)
