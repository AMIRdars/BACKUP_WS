"""Incremental measured ascent acceptance; evaluator only, no ROS interface.

Use every selected raw row once. Keep constant-size reductions so the armed
HOLD-to-lowering transition never scans the complete recorder history.
The unchanged historical motion_evidence remains an offline cross-check.
"""
import numpy as np
from z_assist_observation import AssistanceEvidence


class ZAscentEvidence:
    PREFIXES={'leader':'leader_tcp_world_evaluation',
        'follower':'follower_tcp_world_evaluation','object':'payload_model_gt_position'}

    def __init__(self,config,tolerance):
        self.config=config;self.tolerance=tolerance;self.count=0
        self.first={};self.delta={};self.finite=True;self.peak=0.
        self.sensor=True;self.force_peak=None;self.hold_count=0
        self.hold_min=np.inf;self.hold_max=-np.inf;self.hold_finite=True
        downward=config.get('motion_order')=='down_up'
        self.assist=(AssistanceEvidence(required=config.get('require_base_assist_observed',True),direction=-1 if downward else 1)
            if config.get('reach_limited_upward_reference') or downward else None)

    def observe(self,row):
        if row.get('phase') not in ['leader_translation','HOLD'] or 'leader_tcp_world_evaluation_0' not in row:return
        self.count+=1
        for robot,prefix in self.PREFIXES.items():
            p=np.array([row.get(prefix+'_'+str(i),np.nan) for i in range(3)])
            self.finite &= bool(np.all(np.isfinite(p)))
            if robot not in self.first:self.first[robot]=p
            self.delta[robot]=p-self.first[robot]
        diff=float(np.linalg.norm((self.delta['follower']-self.delta['leader'])[None,:],axis=1)[0])
        # np.max propagates even one nonfinite measured path, never skip it.
        self.peak=float(np.maximum(self.peak,diff))
        if row.get('adm_enabled'):self.sensor &= row.get('adm_wrench_source_mode')=='sensor'
        force=abs(row.get('adm_delta_Fz_N',0.))
        self.force_peak=force if self.force_peak is None else max(self.force_peak,force)
        if row['phase']=='HOLD':
            self.hold_count+=1;z=row.get('adm_z_meas_m',np.nan)
            self.hold_finite &= bool(np.isfinite(z))
            self.hold_min=min(self.hold_min,z);self.hold_max=max(self.hold_max,z)
        if self.assist is not None:self.assist.observe(row)

    def result(self):
        if not self.count:raise ValueError('missing measured XYZ motion')
        c=self.config;tol=self.tolerance;goal=np.array(c['displacement_xyz_m'])
        checks={'finite_measured_paths':self.finite,
            'leader_actual_arrival':np.linalg.norm(self.delta['leader']-goal)<min(tol,max(.0005,.15*np.linalg.norm(goal))),
            'follower_actual_arrival':np.linalg.norm(self.delta['follower']-goal)<min(tol,max(.001,.25*np.linalg.norm(goal))),
            'object_actual_arrival':np.linalg.norm(self.delta['object']-goal)<min(tol,max(.001,.25*np.linalg.norm(goal))),
            'following_3D_inside_position_budget':self.peak<=tol,
            'follower_uses_measured_sensor':self.sensor}
        if goal[2]:
            checks['actual_Z_following_not_just_goal']=abs(self.delta['follower'][2])>.7*abs(goal[2]) and self.delta['follower'][2]*goal[2]>0
            checks['measured_Fz_exceeds_configured_deadband']=self.force_peak>c.get('controller_parameters',{}).get('z_force_deadband_n',.5)
        checks['height_retained_during_hold']=bool(self.hold_count) and self.hold_finite and self.hold_max-self.hold_min<.001
        assist=self.assist.result() if self.assist is not None else None
        if assist is not None:checks.update(assist['mandatory_checks'])
        return {'passed':all(checks.values()),'checks':{k:bool(v) for k,v in checks.items()},
            'end_displacements_m':{k:v.tolist() for k,v in self.delta.items()},
            'max_following_error_m':self.peak,
            'assist_validation_profile':'early_reserve' if c.get('early_assist_validation') else 'normal',
            'assist_observation_required':bool(assist and assist['required']),
            'assist_observed':bool(assist and assist['observed']),
            'assist_qualification_checks':assist['qualification_checks'] if assist else {},
            'normal_15mm_assist_policy_qualified':bool(assist and assist['assist_exercise_passed']
                and not c.get('early_assist_validation') and all(checks.values())),
            'scope':'measured Z transport; base-assist qualification requires observed activation, recovery and stop'}
