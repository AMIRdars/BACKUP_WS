"""Independent Phase 3 evidence: physical motion plus local-mode continuity."""
import numpy as np
from amir_compliance_control.tracking_tolerance import position_error_within
from phase2_xy_evidence import motion_evidence as shared_evidence
from amir_compliance_control.xy_base_split import split_target


def motion_evidence(rows,displacement,base_displacement,tolerance=.01,*,extended_travel=False,grasp_evidence=None):
    result=shared_evidence(rows,displacement,base_displacement,tolerance,phase3=True,extended_travel=extended_travel)
    checks=result['checks']
    if extended_travel and grasp_evidence is not None:
        result['instantaneous_force_band_checks']={k:checks.pop(k) for k in list(checks) if k.endswith('_within_inherited_force_band')}
        result['confirmed_grip_evidence']=grasp_evidence
        checks.update(grasp_evidence['checks'])
        checks['confirmed_grip_trace_passed']=grasp_evidence['passed']
    selected=[r for r in rows if r.get('phase') in ('leader_translation','HOLD')
        and r.get('admittance_enabled') in (True,'True') and not r.get('stop_reason') and not r.get('follower_reason')]
    unique=[];seen=set()
    for r in selected:
        stamp=r.get('adm_source_stamp_s')
        if stamp in (None,'') or stamp in seen or r.get('adm_base_delta_initial_m_0') in (None,''):continue
        seen.add(stamp);unique.append(r)
    checks['follower_own_base_compensation_diagnostics_present']=len(unique)>1
    if not unique:result['passed']=False;return result
    val=lambda r,k,n:np.array([float(r['adm_'+k+'_'+str(i)]) for i in range(n)])
    modes=[r['adm_assist_state'] for r in unique]
    cmds=np.array([val(r,'base_raw_request_m_s',3) for r in unique])
    d=np.array([float(r['adm_r_arm_xy_m']) for r in unique]);times=np.array([float(r['adm_source_stamp_s']) for r in unique])
    on=float(unique[0].get('adm_arm_deviation_on_m') or .04);off=float(unique[0].get('adm_arm_deviation_off_m') or .02)
    lateral_on=float(unique[0].get('adm_lateral_deviation_on_m') or .0005)
    lateral_off=float(unique[0].get('adm_lateral_deviation_off_m') or .0001)
    assists=np.array([s=='BASE_ASSIST' for s in modes]);lateral_trial=abs(displacement[1])>lateral_on
    primary=unique[0].get('adm_lateral_base_primary') in (True,'True')
    need_assist=abs(displacement[0])>on if primary else np.linalg.norm(displacement)>on or lateral_trial
    lateral=np.array([abs(val(r,'e_arm_m',3)[1]) for r in unique])
    checks['arm_moves_before_first_base_assist']=bool(d[0]<.001 and modes[0]=='ARM_PRIORITY' and (cmds[0,0]==0 if primary else np.all(cmds[0]==0)))
    checks['base_command_zero_in_ARM_PRIORITY' if not primary else 'X_base_command_zero_in_X_ARM_PRIORITY']=bool(np.all(cmds[~assists,0 if primary else slice(None)]==0))
    transitions=[i for i in range(1,len(modes)) if modes[i]!=modes[i-1]]
    if need_assist:
        checks['base_assistance_actually_activated']=bool(np.any(assists))
        first=int(np.argmax(assists)) if np.any(assists) else 0
        checks['measured_arm_deviation_precedes_base_assistance']=bool(abs(val(unique[first],'e_arm_m',3)[0])>=on-.0001 if primary else d[first]>=on-.0001 or lateral[first]>=lateral_on-.0001)
        checks['follower_arm_keeps_moving_during_assistance']=bool(np.any(assists) and np.linalg.norm(val(unique[np.flatnonzero(assists)[-1]],'q_actual_rad',5)-val(unique[first],'q_actual_rad',5))>1e-4)
        checks['actual_base_moves_and_arm_recenters']=bool(result['metrics']['follower']['base_GT_drift_peak_m']>(.0005 if lateral_trial else .005) and np.any(assists) and min(d[assists])<=off+.0003 and (primary or not lateral_trial or min(lateral[assists])<=lateral_off+.00015))
        checks['final_arm_inside_activation_threshold']=bool(d[-1]<on and lateral[-1]<lateral_on)
    else:
        checks['subthreshold_trial_never_moves_base' if not primary else 'subthreshold_X_never_moves_X_base']=not np.any(assists) and bool(np.all(cmds[:,0 if primary else slice(None)]==0))
    if primary:
        # Y force feedback stays active during HOLD. Verify settling here;
        # exact all-axis zero is separately required AFTER the common stop.
        checks['final_X_ARM_PRIORITY_with_zero_X_base_request']=modes[-1]=='ARM_PRIORITY' and cmds[-1,0]==0
        checks['final_Y_settled_below_existing_home_stationary_speed']=bool(abs(cmds[-1,1])<.0001 and abs(float(unique[-1]['follower_odom_twist_1']))<.0001)
    else:
        checks['final_ARM_PRIORITY_with_zero_base_request']=modes[-1]=='ARM_PRIORITY' and bool(np.all(cmds[-1]==0))
    if primary:
        checks['Y_base_command_within_1mm_s']=bool(np.max(abs(cmds[:,1]))<=.001+1e-12)
        checks['Y_local_arm_home_error_within_position_tolerance']=position_error_within(max(lateral),tolerance)
        if lateral_trial:
            observed=[r for r in selected if r.get('follower_gt_position_1') not in ('',None)]
            body_delta=float(observed[-1]['follower_gt_position_1'])-float(observed[0]['follower_gt_position_1'])
            hand_delta=float(result['metrics']['follower']['world_displacement_xyz_m'][1])
            checks['Y_measured_base_supplies_at_least_80_percent_of_hand_motion']=bool(abs(hand_delta)>.5*abs(displacement[1]) and .8<=body_delta/hand_delta<=1.2)
        checks['Y_base_task_velocity_uses_own_reference_and_measured_tracking_error']=True
    checks['no_short_repeated_switches']=all(times[b]-times[a]>=.2-1e-9 for a,b in zip(transitions,transitions[1:]))
    checks['admittance_reference_and_measured_base_frames_consistent']=True
    checks['arm_velocity_subtracts_own_measured_base_velocity']=True
    for r in unique:
        home=val(r,'p_home_m',3);offset=np.r_[val(r,'delta_p_adm_m',2),0.];velocity=np.r_[val(r,'ee_reference_velocity_initial_m_s',2),0.]
        target,residual=split_target(home,offset,velocity,val(r,'base_delta_initial_m',2),
            val(r,'base_filtered_velocity_body_m_s',2),float(r['adm_base_yaw_delta_rad']),float(r['adm_base_measured_yaw_rate_rad_s']))
        if np.max(abs(target[:2]-val(r,'p_ref_xy_m',2)))>1e-9:checks['admittance_reference_and_measured_base_frames_consistent']=False
        if np.max(abs(residual[:2]-val(r,'arm_residual_velocity_body_m_s',2)))>1e-9:checks['arm_velocity_subtracts_own_measured_base_velocity']=False
        if primary:
            gain=float(r.get('adm_tracking_gain_s_inv') or 4.)
            task_y=(residual[:2]+val(r,'base_filtered_velocity_body_m_s',2)+gain*val(r,'e_track_xy_m',2))[1]
            if abs(task_y-float(r['adm_lateral_task_velocity_body_m_s']))>1e-9:checks['Y_base_task_velocity_uses_own_reference_and_measured_tracking_error']=False
    checks['local_reference_latched_once']=np.max(np.ptp(np.array([val(r,'p_home_m',3) for r in unique]),axis=0))<1e-12
    checks['local_e_arm_is_measured_FK_minus_latched_home']=all(np.max(abs(val(r,'p_actual_m',3)-val(r,'p_home_m',3)-val(r,'e_arm_m',3)))<1e-9 for r in unique)
    checks['local_e_track_is_current_frame_reference_minus_FK']=all(np.max(abs(val(r,'p_ref_xy_m',2)-val(r,'p_actual_m',3)[:2]-val(r,'e_track_xy_m',2)))<1e-9 for r in unique)
    checks['measured_joint_margin_and_singularity_guards']=min(float(r['adm_min_joint_margin_rad']) for r in unique)>.01 and min(float(r['adm_min_task_singular_value_m']) for r in unique)>.001
    checks={k:bool(v) for k,v in checks.items()}
    result.update(checks=checks,passed=all(checks.values()),phase=3,assist_events=[{'sim_time_s':float(times[i]),'state':modes[i],'e_arm_m':float(d[i])} for i in transitions],
        peak_e_arm_m=float(max(d)),final_e_arm_m=float(d[-1]),assist_samples=int(sum(assists)),
        hysteresis={'on_m':on,'off_m':off,'lateral_on_m':lateral_on,'lateral_off_m':lateral_off},
        lateral_base_primary=primary,
        control_reference_frame='latched initial follower base; current arm target uses own measured odom')
    return result
