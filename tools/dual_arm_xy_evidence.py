"""Evaluation-only Phase 1 XY checks: never imported by a robot controller."""
import numpy as np
from amir_compliance_control.tracking_tolerance import position_error_within


def motion_evidence(rows, displacement, tolerance=.01):
    d=np.asarray(displacement,dtype=float)
    if d.shape!=(2,) or not np.all(np.isfinite(d)) or not 0<np.linalg.norm(d)<=.05:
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
    for name,prefix in [('leader','leader_gt'),('follower','follower_gt'),('object','payload_model_gt')]:
        age=times-np.array([float(r[prefix+'_receipt_sim_time']) for r in selected])
        checks[name+'_evaluation_receipt_age_valid']=bool(np.all(np.isfinite(age)) and min(age)>=-.02 and max(age)<=.1)
    checks['leader_measured_final_error_within_position_tolerance']=position_error_within(metrics['leader']['endpoint_error_m'],tolerance)
    checks['measured_3D_following_within_user_tolerance']=position_error_within(max(errors),tolerance)
    for robot in ('leader','follower'):
        residual=np.linalg.norm(deltas[robot]-deltas['object'],axis=1)
        metrics[robot]['grasp_translation_residual_peak_m']=float(max(residual))
        checks[robot+'_grasp_translation_within_position_tolerance']=position_error_within(max(residual),tolerance)
        body=array(robot+'_gt_position',3)
        drift=float(max(np.linalg.norm(body[:,:2]-body[0,:2],axis=1)))
        yaw=np.array([float(r[robot+'_gt_yaw_rad']) for r in selected]);yd=float(max(abs(np.unwrap(yaw)-yaw[0])))
        metrics[robot].update(base_GT_drift_peak_m=drift,base_GT_yaw_drift_peak_rad=yd)
        checks[robot+'_base_actual_drift_below_existing_1mm']=drift<.001
        checks[robot+'_base_actual_yaw_below_existing_2mrad']=yd<.002
        checks[robot+'_odom_speed_below_existing_guard']=np.max(abs(array(robot+'_odom_twist',3)))<.001
        for command in ('base_cmd','rover_twist','base_final_reference'):
            checks[robot+'_'+command+'_all_zero']=bool(np.all(array(robot+'_'+command,3)==0.))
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
    return {'passed':bool(all(checks.values())),'checks':{k:bool(v) for k,v in checks.items()},
        'phase':1,'samples':len(selected),'t0_sim_s':float(times[0]),'end_sim_s':float(times[-1]),
        'requested_world_xy_m':d.tolist(),'metrics':metrics,'peak_3D_following_error_m':float(max(errors)),
        'position_tracking_tolerance_m':tolerance,'follower_tolerance_m':tolerance,'GT_usage':'evaluation only, asynchronous observer rows; receipt ages retained, no invented source timestamps'}
