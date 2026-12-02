"""Opt-in Z experiment helpers; no import from the established XY path."""
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from amir_compliance_control.wrench import LocalModel
from amir_compliance_control.xyz_leader import verify_xyz_branch,xyz_reference,xyz_pose_velocity,xyz_ramped_reference
from amir_compliance_control.stroke_kinematics import solve_stroke_pose
from amir_compliance_control.arm_translation import duration
from amir_compliance_control.vertical_admittance import VerticalAdmittance
from amir_compliance_control.vertical_base_assist import VerticalBaseAssist
from amir_native_arm_support import SCENE
from z_downward_plan import is_downward, return_phases, MOTION_PHASES


class ZFollowingGuard:
    """Evaluation-only common stop; never publishes state to the follower."""
    def __init__(self):self.home=None

    def observe(self,row):
        if row['phase'] not in MOTION_PHASES:return None
        try:
            p=np.array([[row[name+'_tcp_world_evaluation_'+str(i)] for i in range(3)] for name in ['leader','follower']])
        except KeyError:return None
        if not np.all(np.isfinite(p)):raise ValueError('nonfinite measured Z following guard input')
        if self.home is None:self.home=p.copy()
        delta=p-self.home
        return float(np.linalg.norm(delta[1]-delta[0]))


def verify_grip_position_hold_ready(maintenance):
    """Fail before motion if the requested diagnostic keeper was not selected."""
    for robot in ('leader','follower'):
        value=maintenance.get(robot,{})
        held=value.get('initial_held_position_rad')
        if (value.get('state')!='READY' or value.get('enabled') is not True
                or value.get('position_hold_only') is not True
                or value.get('sent_goals')!=0 or value.get('accepted_goals')!=0
                or not isinstance(held,(int,float)) or not np.isfinite(held)
                or value.get('last_command_rad')!=held):
            raise ValueError(robot+' position-hold grip diagnostic not ready before motion')


def load(path):
    c=json.loads(Path(path).read_text());d=np.array(c['displacement_xyz_m'],dtype=float)
    down=is_downward(c)
    if c.get('preparation_profile','full') not in ('full','fast'):raise ValueError('unknown preparation profile')
    if c.get('preparation_profile')=='fast' and not (c.get('phase')=='2C' and c.get('base_assist') is True
            and c.get('return_to_start') is True and d.shape==(3,) and d[0]==0
            and isinstance(c.get('preparation_cache_directory'),str) and c['preparation_cache_directory']):
        raise ValueError('fast preparation requires an explicit native 2C pure-Z round-trip cache')
    if c.get('motion_order','up_down') not in ('up_down','down_up'):raise ValueError('unknown Z motion order')
    if down and not (c.get('reach_limited_downward_reference') is True and c.get('phase')=='2C'
            and c.get('base_assist') is True and c.get('return_to_start') is True
            and not c.get('reach_limited_upward_reference') and d.shape==(3,) and d[0]==0 and d[2]<0):
        raise ValueError('down/up requires explicit reach-guarded pure-Z mobile 2C round trip')
    if c.get('reach_limited_downward_reference') and not down:raise ValueError('downward permission requires down/up mode')
    expanded=(c.get('phase') in ['2B','2C'] and c.get('base_assist') is True and c.get('reach_limited_upward_reference') is True)
    cap=.4 if down else .25 if expanded and d.shape==(3,) and d[0]==0 and d[2]>0 else .01
    if d.shape!=(3,) or not np.all(np.isfinite(d)) or abs(d[1])>1e-12 or not 0<np.linalg.norm(d)<=cap:
        raise ValueError('initial Z/XZ simulation goal must be finite, Y=0 and <=10mm')
    if not 0<c['speed_m_s']<=.005:raise ValueError('Z micro speed <=5mm/s required')
    return_speed=c.get('return_speed_m_s',min(c['speed_m_s'],.001))
    if not np.isfinite(return_speed) or not 0<return_speed<=c['speed_m_s']:raise ValueError('Z return speed must be positive and <= upward speed')
    step=c.get('return_step_m',.005)
    if not np.isfinite(step) or not .001<=step<=.005:raise ValueError('Z return segment must be 1..5mm')
    if type(c.get('base_assist',False)) is not bool:raise ValueError('explicit base assistance boolean required')
    if type(c.get('return_to_start',False)) is not bool:raise ValueError('explicit Z return boolean required')
    if c.get('return_to_start') and (d[0]!=0 or (d[2]>=0 if down else d[2]<=0)):raise ValueError('Z return requires pure downward first leg' if down else 'Z return requires pure upward first leg')
    continuous_return=c.get('return_continuous',False)
    if type(continuous_return) is not bool:raise ValueError('explicit continuous Z return boolean required')
    if continuous_return and (not c.get('return_to_start') or d[0]!=0 or (d[2]>=0 if down else d[2]<=0)):
        raise ValueError('continuous Z return requires a pure upward round trip')
    grip_hold=c.get('grip_position_hold_validation',False)
    if type(grip_hold) is not bool:raise ValueError('explicit grip position hold validation boolean required')
    if grip_hold and (not c.get('return_to_start') or d[0]!=0 or (d[2]>=0 if down else d[2]<=0)):
        raise ValueError('position-hold grip validation requires a pure upward Z round trip')
    ascent_step=c.get('ascent_step_m',0.)
    if not np.isfinite(ascent_step) or (ascent_step!=0 and not .001<=ascent_step<=.005):
        raise ValueError('Z ascent segment must be zero or 1..5mm')
    if ascent_step and not c.get('return_to_start'):raise ValueError('segmented Z ascent requires explicit round trip')
    ascent_ramp=c.get('ascent_ramp_enabled',False)
    if type(ascent_ramp) is not bool:raise ValueError('explicit ascent ramp boolean required')
    if down and ascent_step:raise ValueError('down/up uses continuous first-leg ramps')
    if ascent_ramp and (not c.get('return_to_start') or d[0]!=0 or (d[2]>=0 if down else d[2]<=0) or ascent_step):
        raise ValueError('ramped Z ascent requires a pure upward round trip and zero ascent step')
    hold=c.get('top_hold_s',2.)
    if not np.isfinite(hold) or not 2.<=hold<=10.:raise ValueError('Z top hold must be 2..10 simulation seconds')
    p=c.get('controller_parameters',{})
    allowed={'z_mass_kg','z_damping_ns_m','z_force_deadband_n','z_speed_m_s',
        'z_acceleration_m_s2','z_offset_limit_m','z_position_gain_s_inv','z_base_travel_m',
        'z_margin_on_m','z_margin_off_m','z_reach_probe_step_m','z_reach_probe_max_m','z_force_rate_limit_n_s',
        'z_force_direction_confirmation'}
    if set(p)-allowed:raise ValueError('Z config cannot override unrelated controller/safety parameters')
    early=c.get('early_assist_validation',False)
    if type(early) is not bool:raise ValueError('explicit early validation boolean required')
    require_assist=c.get('require_base_assist_observed',True)
    if type(require_assist) is not bool:raise ValueError('explicit assist observation boolean required')
    if not require_assist and not ((expanded or down) and c.get('phase')=='2C' and c.get('return_to_start')
            and d[0]==0 and d[2]!=0 and not early):
        raise ValueError('optional assist observation requires a normal mobile 2C pure-Z round trip')
    on=p.get('z_margin_on_m',.015);off=p.get('z_margin_off_m',.020 if expanded or down else .030)
    step=p.get('z_reach_probe_step_m',.005);maximum=p.get('z_reach_probe_max_m',.060)
    if early:
        if not (expanded and c.get('phase')=='2C' and c.get('return_to_start') and d[2]<=.020):
            raise ValueError('early assist validation requires <=20mm mobile 2C round trip')
        if (not all(np.isfinite(v) for v in [on,off,step,maximum]) or not .015<=on<off<=maximum-step
                or off-on<.002-1e-12 or not .005<=step<=.020 or not .060<=maximum<=.280):
            raise ValueError('bounded conservative early-assist reach profile required')
    elif (on,step,maximum)!=(.015,.005,.060):
        raise ValueError('nondefault reach reserve requires explicit early assist validation')
    core=VerticalAdmittance(*(p.get(k,v) for k,v in [('z_mass_kg',2.),('z_damping_ns_m',50.),
        ('z_force_deadband_n',.5),('z_speed_m_s',.002),('z_acceleration_m_s2',.05),('z_offset_limit_m',.03)]),
        force_rate_limit=p.get('z_force_rate_limit_n_s',0.),
        confirm_direction=p.get('z_force_direction_confirmation',False))
    if core.vmax>.02 or core.amax>.05 or core.limit>.03:raise ValueError('initial Z reference envelope exceeded')
    if ascent_ramp and abs(d[2])>.010 and not c['speed_m_s']<core.vmax:
        raise ValueError('long ramped Z ascent requires follower Z recovery speed above leader cruise speed')
    VerticalBaseAssist(on=p.get('z_margin_on_m',.015),off=p.get('z_margin_off_m',.030))
    return c


def plan(root,c):
    d=np.array(c['displacement_xyz_m'])
    down=is_downward(c)
    if down:
        from z_downward_plan import lower_envelope
        proof=lower_envelope(root)
        if abs(d[2])>proof['selected_depth_m']+1e-12:raise ValueError('downward goal exceeds native IK reserve')
    up_profile=xyz_ramped_reference if c.get('ascent_ramp_enabled',False) else xyz_reference
    total=up_profile(0.,d,c['speed_m_s'],.0012)[2]
    if c.get('ascent_step_m'):
        total=sum(duration(leg,c['speed_m_s'],.0012) for leg in ascent_segments(c))
    return_speed=c.get('return_speed_m_s',min(c['speed_m_s'],.001))
    result={'scope':'unchanged native URDF, numeric fixed-orientation XYZ preflight; not physical force qualification',
            'displacement_xyz_m':d.tolist(),'duration_s':total,'arms':{}}
    for robot in ['leader','follower']:
        p=Path(root)/SCENE/(robot+'.urdf');m=LocalModel(p.read_text());m.enable_cache(True);tree=ET.parse(p)
        q=np.array([float(tree.find(f"ros2_control/joint[@name='{n}']/state_interface[@name='position']/param").text) for n in m.names])
        home,frame=m.frames(q);local=d.copy()
        if robot=='follower':local[0]*=-1.
        verify_xyz_branch(m,q,home,frame[:3,:3],local)
        peak=acceleration=0.;travel_up=np.zeros(3)
        up_legs=[np.array([0.,0.,leg]) for leg in ascent_segments(c)] if c.get('ascent_step_m') else [local]
        for up_leg in up_legs:
            segment_time=up_profile(0.,up_leg,c['speed_m_s'],.0012)[2];velocity=[]
            times=np.linspace(0,segment_time,41)
            if c.get('ascent_ramp_enabled',False):
                # A long cruise must not leave the acceleration ramps covered
                # by only one coarse interval in the joint preflight.
                ramp=1.875*min(c['speed_m_s'],np.sqrt(np.linalg.norm(up_leg)*.0012/1.875))/.0012
                times=np.unique(np.r_[times,np.linspace(0,ramp,41),np.linspace(segment_time-ramp,segment_time,41)])
            for t in times:
                offset,v,_=up_profile(t,up_leg,c['speed_m_s'],.0012)
                q=solve_stroke_pose(m,q,home+travel_up+offset,frame[:3,:3]);qd=xyz_pose_velocity(m,q,v)
                peak=max(peak,float(np.max(abs(qd))));velocity.append(qd)
            acceleration=max(acceleration,float(np.max(abs(np.diff(velocity,axis=0)/np.diff(times)[:,None]))))
            travel_up+=up_leg
        if peak>.03*.95 or acceleration>.15*.95:raise ValueError('XYZ preflight exceeds established joint experiment envelope')
        result['arms'][robot]={'peak_joint_speed_rad_s':peak,'peak_joint_acceleration_rad_s2':acceleration,'end_q':q.tolist()}
        if c.get('ascent_step_m'):result['arms'][robot]['ascent_segments']=len(up_legs)
        if c.get('return_to_start'):
            verify_xyz_branch(m,q,home+local,frame[:3,:3],-local)
            return_total=0.;speed_peak=acceleration_peak=0.;travel=0.
            sign=float(np.sign(local[2]))
            for leg in return_segments(abs(float(local[2])),c):
                segment=np.array([0.,0.,-sign*leg]);segment_time=xyz_ramped_reference(0.,segment,return_speed,.0012)[2]
                velocities=[]
                times=np.linspace(0,segment_time,41)
                if c.get('return_continuous',False):
                    ramp=1.875*min(return_speed,np.sqrt(leg*.0012/1.875))/.0012
                    times=np.unique(np.r_[times,np.linspace(0,ramp,41),np.linspace(segment_time-ramp,segment_time,41)])
                for t in times:
                    offset,v,_=xyz_ramped_reference(t,segment,return_speed,.0012)
                    q=solve_stroke_pose(m,q,home+local+[0.,0.,-sign*travel]+offset,frame[:3,:3]);velocities.append(xyz_pose_velocity(m,q,v))
                speed_peak=max(speed_peak,float(np.max(abs(np.asarray(velocities)))))
                acceleration_peak=max(acceleration_peak,float(np.max(abs(np.diff(velocities,axis=0)/np.diff(times)[:,None]))))
                return_total+=segment_time;travel+=leg
            if speed_peak>.03*.95 or acceleration_peak>.15*.95:raise ValueError('Z return preflight exceeds joint envelope')
            result['arms'][robot]['return']={'peak_joint_speed_rad_s':speed_peak,
                'peak_joint_acceleration_rad_s2':acceleration_peak,'end_q':q.tolist(),
                'end_position_error_m':float(np.linalg.norm(m.frames(q)[0]-home))}
    if c.get('return_to_start'):
        result['return_duration_s']=return_total
        count=len(return_segments(abs(float(d[2])),c))
        result['return_profile']=('continuous quintic velocity ramps and cruise, local follower settling at endpoint'
            if c.get('return_continuous',False) else 'bounded segments, quintic velocity ramps and local follower settling between goals')
        result['return_segments']=count
        result['return_local_settling_max_s']=30.*count
        result['round_trip_nominal_s_excluding_follower_settling']=total+return_total+count*2.+c.get('top_hold_s',2.)+2.
        if c.get('ascent_step_m'):
            up_count=len(ascent_segments(c))
            result['ascent_segments']=up_count
            result['ascent_local_settling_max_s']=30.*up_count
            result['round_trip_nominal_s_excluding_follower_settling']+=2.*up_count
    result['ascent_profile']='quintic velocity ramps and cruise' if c.get('ascent_ramp_enabled',False) else 'quintic position'
    if down:result.update(motion_order='down_up',downward_preflight=proof)
    result['speed_policy']={'joint_speed_rad_s':.03,'joint_acceleration_rad_s2':.15,
        'tcp_acceleration_m_s2':.0012,'selected_speed_m_s':c['speed_m_s'],
        'return_speed_m_s':return_speed,'reverse_distance_limit_m':float(np.linalg.norm(d)),
        'trajectory_start_delay_s':0.,'follower_acceleration_limit_m_s2':[.02,.02]}
    return result


def return_segments(distance,c):
    step=c.get('return_step_m',.005)
    if not np.isfinite(distance) or distance<=0 or not np.isfinite(step) or not .001<=step<=.005:
        raise ValueError('positive Z return length and 1..5mm segment required')
    if c.get('return_continuous',False):
        if (c.get('return_to_start') is not True or c.get('displacement_xyz_m')!=[0.,0.,-distance if is_downward(c) else distance]
                or distance>(.4 if is_downward(c) else .25)):
            raise ValueError('continuous Z return requires the bounded pure upward round-trip length')
        return [distance]
    count=int(np.ceil(distance/step-1e-12))
    return [min(step,distance-i*step) for i in range(count)]


def ascent_segments(c):
    """Pure positive-Z leader goals; the follower receives no waypoints."""
    distance=float(c['displacement_xyz_m'][2]);step=c.get('ascent_step_m',0.)
    if not step:return [distance]
    if not c.get('return_to_start') or c['displacement_xyz_m'][:2]!=[0.,0.] or distance<=0:
        raise ValueError('segmented Z ascent requires pure upward round trip')
    return return_segments(distance,{'return_step_m':step})


def wait_local_settle(wait,sim,adm,*,label):
    """Bounded local F/T/FK settling; no peer or object state is an input."""
    started=sim[0];quiet_since=[None]
    def settled():
        if sim[0]-started>30.:raise RuntimeError(label+' follower did not settle within 30 simulation seconds')
        quiet=lowering_local_settled(adm)
        if not quiet:quiet_since[0]=None
        elif quiet_since[0] is None:quiet_since[0]=sim[0]
        return quiet and sim[0]-quiet_since[0]>=.5
    wait(settled,180.,True)
    return sim[0]-started


def wait_goal_clock(wait,sim):
    """Service live feedback after offline review, before stamping a Z goal.

    The measured-path review can outlast the leader's 150 ms freshness
    window while this recorder's last /clock remains unchanged. Require
    clock callbacks to advance; never future-date a goal or relax that gate.
    The caller's wait also continues the existing shared-stop checks.
    """
    before=float(sim[0])
    wait(lambda:sim[0]-before>=.02,2.,True)
    return {'before_sim_s':before,'after_sim_s':float(sim[0])}


def review_ascent_while_receiving(rows,c,tolerance,wait):
    """Read a shallow frozen history in a worker; keep ROS callbacks live.

    CompactHistory records are append-only and immutable after append. Slice
    its record references, never copy a live ROS node/model into the worker.
    No timestamp, sensor sample or failed check is removed from the history.
    """
    from concurrent.futures import ThreadPoolExecutor
    snapshot=rows[:]
    worker=ThreadPoolExecutor(max_workers=1,thread_name_prefix='z_ascent_review')
    future=worker.submit(motion_evidence,snapshot,{**c,'return_to_start':False},tolerance)
    try:
        wait(future.done,10.,True)
        return future.result()
    finally:
        worker.shutdown(wait=False,cancel_futures=True)


def stop_z_before_historical_review(*,report,phase,sim,state,output,call,wait):
    """Close the completed motion window and stop before historical scans.

    Keep all subsequent housekeeping samples in the raw CSV under their own
    phase. Final teardown still independently verifies physical grasp/hold.
    """
    report['z_motion_window_end_sim_s']=float(sim[0])
    phase[0]='z_post_motion_stop'
    call('/transport/safety/stop')
    wait(lambda:all(state.get(r,{}).get('state')=='SAFE_STOP'
        and max(abs(v) for v in output.get(r,[1.]))<1e-12
        for r in ['leader','follower']),5.,False)
    report['z_stop_before_historical_review']={'sim_time_s':float(sim[0]),
        'both_endpoints_safe_stop':True,'both_base_commands_zero':True}


def run_segmented_ascent(*,c,out,report,phase,sim,state,goal,wait,adm,checkpoint):
    """Supervised leader sequencing; existing follower mechanics stay active."""
    from geometry_msgs.msg import Vector3Stamped
    from rclpy.time import Time
    from dual_arm_workspace import wait_for_arm_completion
    travel=0.;report['z_ascent_settling_sim_s']=0.
    segments=ascent_segments(c)
    for index,leg in enumerate(segments,1):
        accepted=state['leader']['accepted_goals'];completed=state['leader']['completed_goals']
        phase[0]='leader_translation'
        wait_goal_clock(wait,sim)
        msg=Vector3Stamped();msg.header.stamp=Time(seconds=sim[0]).to_msg();msg.header.frame_id='leader/base_footprint'
        msg.vector.z=leg;goal.publish(msg)
        wait(lambda:state['leader'].get('accepted_goals')==accepted+1,5.,True)
        wait_for_arm_completion(wait,sim,lambda:state['leader'].get('completed_goals')==completed+1,
            leg,c['speed_m_s'],.0012)
        # Keep this phase in the original measured ascent window, including
        # the held intervals; neither the evaluator baseline nor Fz is reset.
        report['z_ascent_settling_sim_s']+=wait_local_settle(wait,sim,adm,label='Z ascent')
        travel+=leg
        evidence={**checkpoint(travel),'motion':'segmented_ascent','segment':index,'segments':len(segments),
            'leader_signed_Z_stroke_m':leg,'leader_cumulative_Z_ascent_m':travel,'sim_time_s':sim[0]}
        report['completed_waypoints'].append(evidence)
        (out/'waypoints.json').write_text(json.dumps(report['completed_waypoints'],indent=2))
        print('Z_ASCENT_WAYPOINT '+json.dumps(evidence),flush=True)


def configure_policy(policy,c,out):
    policy['z_experiment']=c
    p=policy['controller_parameters']
    p.update(c.get('controller_parameters',{}))
    p.update(z_base_assist_enabled=c.get('base_assist',False),
             z_reach_limited_upward_reference=c.get('reach_limited_upward_reference',False),
             z_shared_collision_monitor=c.get('base_assist',False),
             enable_base_assist=c.get('base_assist',False),
             z_x_follow_enabled=bool(c['displacement_xyz_m'][0]),
             z_reach_dry_run=c.get('reach_dry_run',False))
    if is_downward(c):p['z_reach_limited_downward_reference']=True
    if c.get('base_assist'):
        p['follower_xy_odometry_calibration_file']=str(out/'follower_xy_odometry_calibration.json')


def motion_evidence(rows,c,tolerance):
    if c.get('return_to_start'):return round_trip_evidence(rows,c,tolerance)
    selected=[r for r in rows if r['phase'] in ['leader_translation','HOLD'] and 'leader_tcp_world_evaluation_0' in r]
    if not selected:raise ValueError('missing measured XYZ motion')
    a=lambda k,n:np.array([[r.get(k+'_'+str(i),float('nan')) for i in range(n)] for r in selected])
    paths={name:a(prefix,3) for name,prefix in [('leader','leader_tcp_world_evaluation'),
        ('follower','follower_tcp_world_evaluation'),('object','payload_model_gt_position')]}
    delta={k:v-v[0] for k,v in paths.items()};goal=np.array(c['displacement_xyz_m'])
    difference=np.linalg.norm(delta['follower']-delta['leader'],axis=1)
    checks={'finite_measured_paths':all(np.all(np.isfinite(v)) for v in paths.values()),
        'leader_actual_arrival':np.linalg.norm(delta['leader'][-1]-goal)<min(tolerance,max(.0005,.15*np.linalg.norm(goal))),
        'follower_actual_arrival':np.linalg.norm(delta['follower'][-1]-goal)<min(tolerance,max(.001,.25*np.linalg.norm(goal))),
        'object_actual_arrival':np.linalg.norm(delta['object'][-1]-goal)<min(tolerance,max(.001,.25*np.linalg.norm(goal))),
        'following_3D_inside_position_budget':float(np.max(difference))<=tolerance,
        'follower_uses_measured_sensor':all(r.get('adm_wrench_source_mode')=='sensor' for r in selected if r.get('adm_enabled'))}
    if goal[2]:
        checks['actual_Z_following_not_just_goal']=abs(delta['follower'][-1,2])>.7*abs(goal[2]) and delta['follower'][-1,2]*goal[2]>0
        forces=[abs(r.get('adm_delta_Fz_N',0.)) for r in selected]
        checks['measured_Fz_exceeds_configured_deadband']=max(forces)>c.get('controller_parameters',{}).get('z_force_deadband_n',.5)
    hold=[r for r in selected if r['phase']=='HOLD']
    checks['height_retained_during_hold']=bool(hold) and np.ptp([r.get('adm_z_meas_m',float('nan')) for r in hold])<.001
    assist=None
    if c.get('reach_limited_upward_reference') or is_downward(c):
        from z_assist_observation import review_assistance
        assist=review_assistance(selected,required=c.get('require_base_assist_observed',True),direction=-1 if is_downward(c) else 1)
        checks.update(assist['mandatory_checks'])
    return {'passed':all(checks.values()),'checks':{k:bool(v) for k,v in checks.items()},
        'end_displacements_m':{k:v[-1].tolist() for k,v in delta.items()},
        'max_following_error_m':float(np.max(difference)),
        'assist_validation_profile':'early_reserve' if c.get('early_assist_validation') else 'normal',
        'assist_observation_required':bool(assist and assist['required']),
        'assist_observed':bool(assist and assist['observed']),
        'assist_qualification_checks':assist['qualification_checks'] if assist else {},
        'normal_15mm_assist_policy_qualified':bool(assist and assist['assist_exercise_passed']
            and not c.get('early_assist_validation') and all(checks.values())),
        'scope':'measured Z transport; base-assist qualification requires observed activation, recovery and stop'}


def run_lowering(*,rows,c,tolerance,out,report,phase,sim,state,goal,wait,simwait,adm,base,latest,ascent_evidence=None):
    """Bounded leader goals; never re-enable/tare/rehome the follower."""
    import time
    review_started=time.monotonic()
    report['z_ascent_review_started_sim_s']=float(sim[0])
    report['z_ascent_review_started_wall_s']=review_started
    if ascent_evidence is None:
        up=review_ascent_while_receiving(rows,c,tolerance,wait)
        report['z_ascent_review_mode']='historical_worker'
    else:
        up=ascent_evidence.result()
        report['z_ascent_review_mode']='incremental_measured_rows'
        report['z_ascent_review_samples']=ascent_evidence.count
    report['z_ascent_review_wall_s']=time.monotonic()-review_started
    report['z_ascent_review_finished_sim_s']=float(sim[0])
    report['z_ascent_evidence']=up
    (out/'z_ascent_evidence.json').write_text(json.dumps(up,indent=2))
    if not up['passed']:raise RuntimeError(('Z descent acceptance failed before return: ' if is_downward(c) else 'Z ascent acceptance failed before lowering: ')+str(up['checks']))
    from geometry_msgs.msg import Vector3Stamped
    from rclpy.time import Time
    from dual_arm_workspace import wait_for_arm_completion
    started=sim[0];travel=0.;report['z_lower_settling_sim_s']=0.
    down=is_downward(c);signed=-float(np.sign(c['displacement_xyz_m'][2]));moving,settling,holding=return_phases(c)
    segments=return_segments(abs(float(c['displacement_xyz_m'][2])),c)
    for index,leg in enumerate(segments,1):
        accepted=state['leader']['accepted_goals'];completed=state['leader']['completed_goals']
        phase[0]=moving
        refreshed=wait_goal_clock(wait,sim)
        report.setdefault('z_lower_goal_clock_refreshes',[]).append(refreshed)
        msg=Vector3Stamped();msg.header.stamp=Time(seconds=sim[0]).to_msg();msg.header.frame_id='leader/base_footprint'
        msg.vector.z=signed*leg;goal.publish(msg)
        wait(lambda:state['leader'].get('accepted_goals')==accepted+1,5.,True)
        wait_for_arm_completion(wait,sim,lambda:state['leader'].get('completed_goals')==completed+1,
            leg,c.get('return_speed_m_s',min(c['speed_m_s'],.001)),.0012)
        # Keep local force control active while the leader holds. The follower
        # receives neither segment targets nor resets; only its local velocity
        # and FK tracking status decide when another leader goal is allowed.
        phase[0]=settling;settle_start=sim[0];quiet_since=[None]
        def settled():
            if sim[0]-settle_start>30.:raise RuntimeError('Z lowering follower did not settle within 30 simulation seconds')
            quiet=lowering_local_settled(adm)
            if not quiet:quiet_since[0]=None
            elif quiet_since[0] is None:quiet_since[0]=sim[0]
            return quiet and sim[0]-quiet_since[0]>=.5
        wait(settled,180.,True)
        report['z_lower_settling_sim_s']+=sim[0]-settle_start;travel+=leg
        report['completed_waypoints'].append({'motion':'raise_to_start' if down else 'lower_to_start','segment':index,'segments':len(segments),
            'leader_signed_Z_stroke_m':msg.vector.z,'leader_cumulative_Z_return_m':signed*travel,
            'sim_time_s':sim[0],'follower_arm_actual_m':adm.get('e_arm_m')})
        (out/'waypoints.json').write_text(json.dumps(report['completed_waypoints'],indent=2))
        print('Z_LOWERING_WAYPOINT '+json.dumps(report['completed_waypoints'][-1]),flush=True)
    phase[0]=holding;simwait(2.)
    if c.get('base_assist'):
        since=[None]
        def stopped():
            twist=latest['follower','odom'].twist.twist
            good=(adm.get('predicted_state')=='ARM_ONLY' and
                max(abs(v) for v in base.get('follower',[1.,1.,1.]))<1e-6 and
                np.hypot(twist.linear.x,twist.linear.y)<.0001)
            if not good:since[0]=None
            elif since[0] is None:since[0]=sim[0]
            return good and sim[0]-since[0]>=.2
        wait(stopped,120.,True)
    report['leader_lower_completed']=True
    if down:report['leader_raise_completed']=True
    report['z_lowering_window_sim_s']=[started,sim[0]]
    print('Z_LOWERING_COMPLETED '+json.dumps(report['completed_waypoints'][-1]),flush=True)


def lowering_local_settled(adm):
    velocity=adm.get('v_z_adm_m_s',float('nan'));error=adm.get('z_error_m',float('nan'))
    return bool(np.isfinite(velocity) and np.isfinite(error) and abs(velocity)<.00005 and abs(error)<.0001)


def round_trip_evidence(rows,c,tolerance):
    if is_downward(c):return down_up_evidence(rows,c,tolerance)
    up=motion_evidence(rows,{**c,'return_to_start':False},tolerance)
    selected=[r for r in rows if r['phase'] in ['leader_translation','HOLD','z_lowering','z_lower_settle','z_lower_hold']
        and 'leader_tcp_world_evaluation_0' in r]
    down=[r for r in selected if r['phase'] in ['z_lowering','z_lower_settle','z_lower_hold']]
    if not down:raise ValueError('missing measured Z lowering leg')
    prefixes={'leader':'leader_tcp_world_evaluation','follower':'follower_tcp_world_evaluation','object':'payload_model_gt_position'}
    paths={name:np.array([[r.get(prefix+'_'+str(i),float('nan')) for i in range(3)] for r in selected])
        for name,prefix in prefixes.items()}
    delta={name:v-v[0] for name,v in paths.items()}
    drop={name:np.array([down[-1].get(prefix+'_'+str(i),float('nan'))-down[0].get(prefix+'_'+str(i),float('nan'))
        for i in range(3)]) for name,prefix in prefixes.items()}
    difference=np.linalg.norm(delta['follower']-delta['leader'],axis=1)
    distance=c['displacement_xyz_m'][2];terminal=min(tolerance,max(.001,.25*distance))
    checks={'ascent_measured_passed':up['passed'],
        'finite_complete_measured_paths':all(np.all(np.isfinite(v)) for v in paths.values()),
        'leader_returned_to_initial_height':np.linalg.norm(delta['leader'][-1])<min(tolerance,max(.0005,.15*distance)),
        'follower_returned_to_initial_height':np.linalg.norm(delta['follower'][-1])<terminal,
        'object_returned_to_initial_height':np.linalg.norm(delta['object'][-1])<terminal,
        'leader_actual_lowering':drop['leader'][2]<-.7*distance,
        'follower_actual_lowering':drop['follower'][2]<-.7*abs(up['end_displacements_m']['follower'][2]),
        'following_3D_inside_budget_entire_round_trip':np.max(difference)<=tolerance,
        'negative_measured_force_during_lowering':min(r.get('adm_delta_Fz_N',0.) for r in down)<-c.get('controller_parameters',{}).get('z_force_deadband_n',.5)}
    refs=[r.get('adm_Fz_ref_N',float('nan')) for r in selected if r.get('adm_enabled')]
    checks['same_Fz_reference_through_reversal']=bool(refs) and np.all(np.isfinite(refs)) and np.ptp(refs)==0.
    holds=[r.get('adm_z_meas_m',float('nan')) for r in down if r['phase']=='z_lower_hold']
    checks['height_retained_after_lowering']=bool(holds) and np.all(np.isfinite(holds)) and np.ptp(holds)<.001
    return {'passed':all(checks.values()),'checks':{k:bool(v) for k,v in checks.items()},'ascent':up,
        'assist_validation_profile':up['assist_validation_profile'],
        'normal_15mm_assist_policy_qualified':bool(up['normal_15mm_assist_policy_qualified'] and all(checks.values())),
        'lowering_displacements_m':{k:v.tolist() for k,v in drop.items()},
        'end_displacements_m':{k:v[-1].tolist() for k,v in delta.items()},
        'max_following_error_m':float(np.max(difference)),
        'scope':'measured ascent and return to original height; not a descent below the initial grasp height'}


def down_up_evidence(rows,c,tolerance):
    """Acceptance from measured TCP/object paths, including the full return."""
    first=motion_evidence(rows,{**c,'return_to_start':False},tolerance)
    selected=[r for r in rows if r['phase'] in MOTION_PHASES and 'leader_tcp_world_evaluation_0' in r]
    moving,settling,holding=return_phases(c)
    returned=[r for r in selected if r['phase'] in (moving,settling,holding)]
    if not returned:raise ValueError('missing measured upward return after descent')
    prefixes={'leader':'leader_tcp_world_evaluation','follower':'follower_tcp_world_evaluation','object':'payload_model_gt_position'}
    paths={name:np.array([[r.get(prefix+'_'+str(i),float('nan')) for i in range(3)] for r in selected])
           for name,prefix in prefixes.items()}
    delta={name:v-v[0] for name,v in paths.items()}
    rises={name:[returned[-1].get(prefix+'_'+str(i),float('nan'))-returned[0].get(prefix+'_'+str(i),float('nan'))
                 for i in range(3)] for name,prefix in prefixes.items()}
    difference=np.linalg.norm(delta['follower']-delta['leader'],axis=1)
    distance=abs(c['displacement_xyz_m'][2]);terminal=min(tolerance,max(.001,.25*distance))
    checks={'descent_measured_passed':first['passed'],
        'finite_complete_measured_paths':all(np.all(np.isfinite(v)) for v in paths.values()),
        'following_3D_inside_budget_entire_round_trip':np.max(difference)<=tolerance,
        'positive_measured_force_during_upward_return':max(r.get('adm_delta_Fz_N',0.) for r in returned)>c.get('controller_parameters',{}).get('z_force_deadband_n',.5)}
    for name in paths:
        checks[name+'_returned_to_initial_height']=np.linalg.norm(delta[name][-1])<terminal
        checks[name+'_actual_upward_return']=rises[name][2]>.7*abs(first['end_displacements_m'][name][2])
    refs=[r.get('adm_Fz_ref_N',float('nan')) for r in selected if r.get('adm_enabled')]
    checks['same_Fz_reference_through_reversal']=bool(refs) and np.all(np.isfinite(refs)) and np.ptp(refs)==0.
    holds=[r.get('adm_z_meas_m',float('nan')) for r in returned if r['phase']==holding]
    checks['height_retained_after_return']=bool(holds) and np.all(np.isfinite(holds)) and np.ptp(holds)<.001
    return {'passed':all(checks.values()),'checks':{k:bool(v) for k,v in checks.items()},
        'ascent':first, 'descent':first, 'motion_order':'down_up',
        'assist_validation_profile':first['assist_validation_profile'],
        'normal_15mm_assist_policy_qualified':bool(first['normal_15mm_assist_policy_qualified'] and all(checks.values())),
        'upward_return_displacements_m':rises,'end_displacements_m':{k:v[-1].tolist() for k,v in delta.items()},
        'max_following_error_m':float(np.max(difference)),
        'scope':'measured descent below initial grasp height and upward return; reserved local IK limit, not hard-stop contact'}
