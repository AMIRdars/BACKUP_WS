"""Measured pull/push acceptance; never imported by either robot controller."""
import numpy as np
from amir_compliance_control.tracking_tolerance import position_error_within


def round_trip_evidence(rows, distance, push_distance=None, follower_tolerance_m=None):
    """Judge signed motion in each leg, separately from zero net displacement."""
    push_distance=distance if push_distance is None else push_distance
    enforce_following=follower_tolerance_m is not None
    follower_tolerance_m=.01 if follower_tolerance_m is None else follower_tolerance_m
    if not np.isfinite(follower_tolerance_m) or not 0<follower_tolerance_m<=.01:
        raise ValueError('follower tolerance must be finite and in (0,0.01] m')
    legs={};checks={}
    for name,phase,sign in [('pull','leader_translation',1.),('push','leader_push',-1.)]:
        selected=[r for r in rows if r.get('phase')==phase and r.get('leader_p_actual_0') not in (None,'')]
        checks[name+'_measured_samples']=len(selected)>=2
        if len(selected)<2:
            legs[name]={'samples':len(selected)}
            continue
        first,last=selected[0],selected[-1]
        requested=distance if name=='pull' else push_distance
        values={}
        for robot,local_sign in [('leader',sign),('follower',-sign)]:
            delta=float(last[robot+'_p_actual_0'])-float(first[robot+'_p_actual_0'])
            values[robot+'_local_x_displacement_m']=delta
            checks[name+'_'+robot+'_signed_arm_travel']=.9*requested<=local_sign*delta<=1.1*requested
        payload=[float(last['payload_model_gt_position_'+str(i)])-float(first['payload_model_gt_position_'+str(i)]) for i in range(3)]
        age=float(last['sim_time'])-float(last['payload_model_gt_receipt_sim_time'])
        values.update(payload_displacement_xyz_m=payload,payload_receipt_age_sim_s=age,
                      first_sim_s=float(first['sim_time']),last_sim_s=float(last['sim_time']),samples=len(selected))
        checks[name+'_signed_payload_travel']=.9*requested<=sign*payload[0]<=1.1*requested
        checks[name+'_payload_endpoint_within_tolerance']=position_error_within(np.linalg.norm(np.array(payload)-[sign*requested,0.,0.]),follower_tolerance_m)
        checks[name+'_fresh_payload_evaluation']=0<=age<=.1
        legs[name]=values
    if all('first_sim_s' in leg for leg in legs.values()):
        checks['pull_completed_before_push']=legs['pull']['last_sim_s']<legs['push']['first_sim_s']
        first=next(r for r in rows if r.get('phase')=='leader_translation' and r.get('leader_p_actual_0') not in (None,''))
        push_last=next(r for r in reversed(rows) if r.get('phase')=='leader_push' and r.get('leader_p_actual_0') not in (None,''))
        # The runner explicitly holds for two seconds after the leader has
        # completed the reverse goal. Judge the settled position at that hold,
        # while retaining the signed travel checks on each motion leg above.
        # Never use the earlier turnaround hold or samples after shared stop.
        settled=[r for r in rows if r.get('phase')=='HOLD'
                 and float(r['sim_time'])>float(push_last['sim_time'])
                 and r.get('admittance_enabled',True) in (True,'True')
                 and all(r.get(robot+'_p_actual_'+str(i)) not in (None,'')
                         for robot in ('leader','follower') for i in range(3))]
        last=settled[-1] if settled else push_last
        returned={}
        for robot in ('leader','follower'):
            delta=np.array([float(last[robot+'_p_actual_'+str(i)])-float(first[robot+'_p_actual_'+str(i)]) for i in range(3)])
            returned[robot+'_net_local_TCP_xyz_m']=delta.tolist()
            expected=np.array([(distance-push_distance)*(1 if robot=='leader' else -1),0.,0.])
            error=float(np.linalg.norm(delta-expected))
            returned[robot+'_final_position_error_m']=error
            if robot=='leader':
                checks['leader_final_position_error_within_tolerance']=position_error_within(error,follower_tolerance_m)
            else:
                checks['follower_final_position_error_within_tolerance']=position_error_within(error,follower_tolerance_m)
        returned['requested_leader_final_offset_m']=distance-push_distance
        returned['measurement_sim_s']=float(last['sim_time'])
        returned['measurement_phase']=last['phase']
        returned['settling_after_push_s']=float(last['sim_time'])-float(push_last['sim_time'])
        legs['final_position']=returned
    # Evaluation only: compare measured world TCP displacement, including the
    # measured base pose. Neither this reference nor GT enters the follower.
    columns=[robot+'_tcp_world_evaluation_'+str(i) for robot in ('leader','follower') for i in range(3)]
    motion=[r for r in rows if r.get('phase') in ('leader_translation','pull_hold','leader_push','HOLD')
            and r.get('admittance_enabled',True) in (True,'True')
            and all(r.get(k) not in (None,'') for k in columns)]
    following={'samples':len(motion),'tolerance_m':follower_tolerance_m,'enforced':enforce_following}
    if enforce_following:checks['follower_measured_displacement_error_within_tolerance']=False
    if len(motion)>=2:
        xyz=np.array([[float(r[k]) for k in columns] for r in motion])
        displacement=xyz-xyz[0]
        errors=np.linalg.norm(displacement[:,:3]-displacement[:,3:],axis=1)
        peak=int(np.argmax(errors))
        following.update(peak_error_m=float(errors[peak]),peak_sim_s=float(motion[peak]['sim_time']))
        if enforce_following:
            checks['follower_measured_displacement_error_within_tolerance']=bool(np.all(np.isfinite(errors))
                and position_error_within(np.max(errors),follower_tolerance_m))
    return {'passed':all(checks.values()),'checks':{k:bool(v) for k,v in checks.items()},'legs':legs,
            'follower_tolerance_m':follower_tolerance_m,'following':following}
