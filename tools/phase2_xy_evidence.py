"""Shared native XY evidence; Phase 2 keeps a strictly stationary follower."""
import numpy as np
from amir_compliance_control.tracking_tolerance import position_error_within
from amir_compliance_control.phase3_envelope import travel_envelope



def shared_local_grasp_offsets(paths,quaternions):
    """Both measured grasp offsets share one validated object rotation per row."""
    from amir_compliance_control.grasp_geometry import quaternion_matrix
    n=len(paths['object'])
    if quaternions.shape!=(n,4) or any(paths[name].shape!=(n,3) for name in ['leader','follower','object']):
        raise ValueError('matching measured grasp paths and quaternion rows required')
    local={robot:np.empty_like(paths[robot]) for robot in ['leader','follower']}
    for i,(center,q) in enumerate(zip(paths['object'],quaternions)):
        rotation=quaternion_matrix(q).T
        for robot in ['leader','follower']:
            offset=paths[robot][i]-center
            if not np.all(np.isfinite(offset)):
                raise ValueError('finite measured world grasp positions required')
            local[robot][i]=rotation@offset
    return local


def motion_evidence(rows, displacement, base_displacement, tolerance=.01, *, phase3=False,extended_travel=False):
    if extended_travel and not phase3:raise ValueError('extended travel requires Phase3')
    envelope=travel_envelope(extended_travel)
    base_d=np.asarray(base_displacement,dtype=float)
    if base_d.shape!=(2,) or not np.all(np.isfinite(base_d)) or not 0<np.linalg.norm(base_d)<=(envelope['leader_base_norm_m'] if phase3 else .03):
        raise ValueError("finite nonzero Phase 2 leader base stroke required")
    d=np.asarray(displacement,dtype=float)
    if d.shape!=(2,) or not np.all(np.isfinite(d)) or not 0<np.linalg.norm(d)<=(envelope['world_norm_m'] if phase3 else .05):
        raise ValueError('finite nonzero world XY request required')
    if not np.isfinite(tolerance) or not 0<tolerance<=.01:
        raise ValueError('inherited measured following tolerance <=10mm required')
    selected=[r for r in rows if r.get('phase') in ('leader_translation','HOLD')
        and r.get('admittance_enabled') in (True,'True')
        and not r.get('stop_reason') and not r.get('follower_reason')]
    checks={'measured_motion_and_hold':len(selected)>=2}
    if len(selected)<2:return {'passed':False,'checks':checks,'samples':len(selected)}
    def array(key,n):
        a=np.array([[float(r[key+'_'+str(i)]) for i in range(n)] for r in selected])
        if not np.all(np.isfinite(a)):raise ValueError('nonfinite measured evaluation data: '+key)
        return a
    times=np.array([float(r['sim_time']) for r in selected]);length=float(np.linalg.norm(d));direction=d/length
    diagnostics=[r for r in selected if r.get('leader_comp_base_metric_velocity_body_m_s_0') not in (None,'')]
    checks['leader_compensation_diagnostics_present']=bool(diagnostics)
    if not diagnostics:return {'passed':False,'checks':checks,'samples':len(selected)}
    def diag_array(key,n):
        values=np.array([[float(r[key+'_'+str(i)]) for i in range(n)] for r in diagnostics])
        if not np.all(np.isfinite(values)):raise ValueError('nonfinite split diagnostics: '+key)
        return values
    # Goal preflight legitimately precedes the first compensation callback.
    # Keep those rows in every physical-motion/grasp check, and demand zero
    # base command throughout that interval instead of inventing diagnostics.
    first_callback=float(diagnostics[0].get('leader_comp_sim_time',diagnostics[0]['sim_time']))
    before=[r for r in selected if float(r['sim_time'])<first_callback]
    # Independent DDS topics may be observed in a different order. A first
    # observed debug sample is not proof of the first controller callback.
    # Require diagnostics within the existing 50ms source watchdog of every
    # active command, rather than inventing an all-zero unobserved interval.
    checks['leader_diagnostics_cover_base_motion_within_existing_watchdog']=all(
        float(r['sim_time'])>=first_callback-.05 or all(float(r['leader_base_cmd_'+str(i)])==0 for i in range(3))
        for r in before)
    if phase3:
        # This JSON is telemetry, not the leader's encoder input. A delayed
        # observer callback must not be mistaken for stale control feedback.
        # Validate the actual encoder age at the controller source timestamp.
        source_age=np.array([float(r['leader_comp_sim_time'])-float(r['leader_comp_odom_source_stamp_s']) for r in diagnostics])
        checks['leader_compensation_uses_fresh_own_encoder']=bool(np.all(np.isfinite(source_age)) and min(source_age)>=-.02 and max(source_age)<=.05)
        observer_age=np.array([float(r['sim_time'])-float(r['leader_comp_sim_time']) for r in diagnostics])
        # Bound telemetry coverage by the EXISTING 150ms command window;
        # an indefinitely frozen debug stream still cannot qualify.
        checks['leader_debug_coverage_within_existing_command_window']=bool(np.all(np.isfinite(observer_age)) and min(observer_age)>=-.02 and max(observer_age)<=.15)
    else:
        for field in ('sim_time','odom_source_stamp_s'):
            ages=np.array([float(r['sim_time'])-float(r['leader_comp_'+field]) for r in diagnostics])
            checks['leader_diagnostic_'+field+'_fresh']=bool(min(ages)>=-.02 and max(ages)<=.05)
    paths={name:array(key,3) for name,key in [('leader','leader_tcp_world_evaluation'),
        ('follower','follower_tcp_world_evaluation'),('object','payload_model_gt_position')]}
    deltas={k:v-v[0] for k,v in paths.items()}
    errors=np.linalg.norm(deltas['follower']-deltas['leader'],axis=1)
    metrics={}
    for name,delta in deltas.items():
        projection=float(delta[-1,:2]@direction)
        cross=delta[-1,:2]-projection*direction
        metrics[name]={'world_displacement_xyz_m':delta[-1].tolist(),'projected_progress_m':projection,
            'endpoint_error_m':float(np.linalg.norm(delta[-1]-np.r_[d,0.]))}
        checks[name+'_endpoint_within_position_tolerance']=position_error_within(metrics[name]['endpoint_error_m'],tolerance)
        # Direction/progress is separate from the user 10mm tolerance: a
        # stationary follower must never pass a 1..3mm lateral experiment.
        checks[name+'_same_direction_and_substantial_actual_progress']=.8*length<=projection<=1.2*length
        checks[name+'_cross_track_within_position_tolerance']=position_error_within(np.linalg.norm(cross),tolerance)
        for i,axis in enumerate('XY'):
            if abs(d[i])>1e-9:
                checks[name+'_actual_'+axis+'_progress_80_to_120_percent']=.8<=delta[-1,i]/d[i]<=1.2
    for name,prefix in [('leader','leader_gt'),('follower','follower_gt'),('object','payload_model_gt')]:
        age=times-np.array([float(r[prefix+'_receipt_sim_time']) for r in selected])
        checks[name+'_evaluation_receipt_age_valid']=bool(np.all(np.isfinite(age)) and min(age)>=-.02 and max(age)<=.1)
    if phase3:
        # Local FK and world endpoint errors share the runtime position budget.
        local_error=float(np.linalg.norm(diag_array('leader_comp_p_actual_m',3)[-1]-diag_array('leader_comp_p_target_m',3)[-1]))
        checks['leader_local_FK_endpoint_within_position_tolerance']=position_error_within(local_error,tolerance)
        checks['leader_world_endpoint_within_position_tolerance']=position_error_within(metrics['leader']['endpoint_error_m'],tolerance)
        metrics['leader'].update(local_FK_endpoint_error_m=local_error,world_endpoint_limit_m=tolerance)
    else:
        checks['leader_measured_final_error_within_position_tolerance']=position_error_within(metrics['leader']['endpoint_error_m'],tolerance)
    checks['measured_3D_following_within_user_tolerance']=position_error_within(max(errors),tolerance)
    local_grasp=shared_local_grasp_offsets(paths,array('payload_model_gt_orientation_xyzw',4)) if extended_travel else None
    for robot in ('leader','follower'):
        residual=np.linalg.norm(deltas[robot]-deltas['object'],axis=1)
        metrics[robot]['legacy_world_offset_change_peak_m']=float(max(residual))
        if extended_travel:
            local=local_grasp[robot]
            residual=np.linalg.norm(local-local[0],axis=1)
        metrics[robot]['grasp_translation_residual_peak_m']=float(max(residual))
        checks[robot+'_grasp_translation_within_position_tolerance']=position_error_within(max(residual),tolerance)
        body=array(robot+'_gt_position',3)
        drift=float(max(np.linalg.norm(body[:,:2]-body[0,:2],axis=1)))
        yaw=np.array([float(r[robot+'_gt_yaw_rad']) for r in selected]);yd=float(max(abs(np.unwrap(yaw)-yaw[0])))
        metrics[robot].update(base_GT_drift_peak_m=drift,base_GT_yaw_drift_peak_rad=yd)
        checks[robot+'_base_actual_yaw_below_existing_2mrad']=yd<.002
        if robot=='follower' and phase3:
            checks['follower_base_travel_bounded']=drift<envelope['base_travel_stop_m']
            checks['follower_base_measured_speed_bounded']=np.max(np.linalg.norm(array(robot+'_odom_twist',3)[:,:2],axis=1))<.006
            for command in ('base_cmd','rover_twist','base_final_reference'):
                cmd=array(robot+'_'+command,3)
                checks[robot+'_'+command+'_bounded_translation_zero_yaw']=bool(np.max(np.linalg.norm(cmd[:,:2],axis=1))<=.005+1e-12 and np.all(cmd[:,2]==0.))
        elif robot=='follower':
            checks[robot+'_base_actual_drift_below_existing_1mm']=drift<.001
            checks[robot+'_odom_speed_below_existing_guard']=np.max(abs(array(robot+'_odom_twist',3)))<.001
            for command in ('base_cmd','rover_twist','base_final_reference'):
                checks[robot+'_'+command+'_all_zero']=bool(np.all(array(robot+'_'+command,3)==0.))
        else:
            actual=body[-1,:2]-body[0,:2]
            metrics[robot]['base_world_displacement_xy_m']=actual.tolist()
            checks['leader_base_actual_endpoint_within_position_tolerance']=position_error_within(np.linalg.norm(actual-base_d),tolerance)
            checks['leader_base_actual_moves_in_requested_direction']=actual@base_d>0 and np.linalg.norm(actual)>.8*np.linalg.norm(base_d)
            for command in ('base_cmd','rover_twist','base_final_reference'):
                cmd=array(robot+'_'+command,3)
                checks[robot+'_'+command+'_bounded_translation_zero_yaw']=bool(np.max(np.linalg.norm(cmd[:,:2],axis=1))<=.005+1e-12 and np.all(cmd[:,2]==0.))
            checks['leader_measured_metric_speed_below_0_006']=np.max(np.linalg.norm(diag_array('leader_comp_base_metric_velocity_body_m_s',2),axis=1))<.006
            checks['leader_base_path_tracking_within_position_tolerance']=position_error_within(np.max(np.linalg.norm(diag_array('leader_comp_base_delta_initial_m',2)-diag_array('leader_comp_base_reference_initial_m',2),axis=1)),tolerance)
            from amir_compliance_control.xy_base_split import split_target
            expected=[]
            for row in diagnostics:
                val=lambda k,n:np.array([float(row[k+'_'+str(i)]) for i in range(n)])
                velocity=val('leader_comp_ee_reference_velocity_initial_m_s',3)
                yaw=float(row['leader_comp_base_yaw_delta_rad'])
                expected.append(split_target(val('leader_comp_p_home_m',3),np.zeros(3),velocity,np.zeros(2),
                    val('leader_comp_base_filtered_velocity_body_m_s',2),yaw,float(row.get('leader_comp_base_measured_yaw_rate_rad_s',row['leader_odom_twist_2'])))[1])
            # yaw lever arm uses the current target rather than its home value.
            actual_residual=diag_array('leader_comp_arm_residual_velocity_body_m_s',3)
            home=diag_array('leader_comp_p_home_m',3);target=diag_array('leader_comp_p_target_m',3)
            for i,row in enumerate(diagnostics):
                yaw=float(row['leader_comp_base_yaw_delta_rad']);c,s=np.cos(yaw),np.sin(yaw)
                rotated_home=np.array([c*home[i,0]+s*home[i,1],-s*home[i,0]+c*home[i,1],home[i,2]])
                expected[i]-=np.cross([0,0,float(row.get('leader_comp_base_measured_yaw_rate_rad_s',row['leader_odom_twist_2']))],target[i]-rotated_home)
            checks['leader_velocity_residual_matches_measured_compensation']=np.max(abs(actual_residual-np.array(expected)))<1e-7
        for side in ('left','right'):
            channel=robot+'_native_'+side
            forces=np.array([float(r[channel+'_force_N']) for r in selected])
            metrics[robot][side+'_force_range_N']=[float(min(forces)),float(max(forces))]
            checks[channel+'_contact_continuous']=all(r.get(channel+'_contact') in (True,'True') for r in selected)
            checks[channel+'_within_inherited_force_band']=bool(np.all(np.isfinite(forces)) and min(forces)>=8 and max(forces)<=26)
    quat=array('payload_model_gt_orientation_xyzw',4)
    angle=2*np.arccos(np.clip(abs(quat@quat[0]),0,1))
    checks['object_rotation_below_existing_0_01rad']=max(angle)<.01
    metrics['object']['rotation_peak_rad']=float(max(angle))
    if phase3:
        metrics['leader']['observer_latched_debug_age_peak_s']=float(max(observer_age))
        metrics['leader']['encoder_age_at_control_source_peak_s']=float(max(source_age))
    return {'passed':bool(all(checks.values())),'checks':{k:bool(v) for k,v in checks.items()},
        'phase':3 if phase3 else 2,'samples':len(selected),'t0_sim_s':float(times[0]),'end_sim_s':float(times[-1]),
        'requested_world_xy_m':d.tolist(),'metrics':metrics,'peak_3D_following_error_m':float(max(errors)),
        'position_tracking_tolerance_m':tolerance,'follower_tolerance_m':tolerance,'GT_usage':'evaluation only, asynchronous observer rows; receipt ages retained, no invented source timestamps'}
