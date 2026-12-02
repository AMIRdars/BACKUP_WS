"""Unloaded, isolated XY metrology and safe compensation comparisons.

GT is read for offline evaluation/calibration only. Every live command uses
own wheel odometry and q/FK. All probe publishers retire before handoff.
"""
import csv,hashlib,json,time,math
import numpy as np
from geometry_msgs.msg import Twist
from trajectory_msgs.msg import JointTrajectory,JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from rclpy.time import Time
from amir_compliance_control.wrench import LocalModel
from amir_compliance_control.arm_xy import xy_reference,solve_xy_pose,xy_pose_velocity,world_to_local_xy
from amir_compliance_control.xy_base_split import ARTIFACTS,split_target,validate_xy_calibration
from amir_compliance_control.arm_translation import duration


class ProbeTimeline:
    """Freeze the unloaded reference while own-state streams are incoherent.

    The recorder pumps independent DDS callbacks one at a time. A period spent
    draining feedback at zero base command is not a motion integration step.
    Never catch up that period with a jump of the Cartesian reference. Genuine
    gaps between consecutive coherent updates retain the 50 ms watchdog.
    """
    def __init__(self,now):
        self.last=float(now)
        self.elapsed=-.1
        self.coherent=True
        self.pauses=0
        self.paused_sim_s=0.
        self.max_motion_dt_s=0.

    def update(self,now,coherent):
        now=float(now);dt=now-self.last
        if not math.isfinite(now) or dt<0:
            raise RuntimeError('Phase 2 unloaded dt: nonfinite or backwards clock')
        if not coherent:
            if self.coherent:self.pauses+=1
            self.coherent=False;self.last=now;self.paused_sim_s+=dt
            return None
        if not self.coherent:
            self.coherent=True;self.last=now;self.paused_sim_s+=dt
            return None
        if dt==0:return None
        if dt>.05:
            raise RuntimeError(f'Phase 2 unloaded dt: coherent step {dt:.6f}s exceeds 0.05s')
        self.last=now;self.elapsed+=dt;self.max_motion_dt_s=max(self.max_motion_dt_s,dt)
        return self.elapsed


def qualify(*,node,folder,out,latest,sim,wait,phase,poses,pose_receipt_sim):
    topic='/leader/rover_twist';arm_topic='/leader/arm_controller/joint_trajectory'
    if node.get_publishers_info_by_topic(topic) or node.get_publishers_info_by_topic(arm_topic):
        raise RuntimeError('Phase 2 unloaded probe writer conflict')
    base_pub=node.create_publisher(Twist,topic,1)
    arm_pub=node.create_publisher(JointTrajectory,arm_topic,1)
    model=LocalModel((folder/'leader.urdf').read_text());samples=[];measurements=[];comparisons=[];intervals=[]
    complete=False;stop_verified=False
    def q_actual():
        msg=latest['leader','q'];m=dict(zip(msg.name,msg.position));return np.array([m[n] for n in model.names])
    def odom():
        m=latest['leader','odom'];p=m.pose.pose
        return np.array([p.position.x,p.position.y,2*np.arctan2(p.orientation.z,p.orientation.w)])
    def gt():
        if not -.02<=sim[0]-pose_receipt_sim.get('leader',-np.inf)<=.1:
            raise RuntimeError('Phase 2 unloaded metrology GT receipt stale')
        p=poses['leader'];return np.array([p.translation.x,p.translation.y,2*np.arctan2(p.rotation.z,p.rotation.w)])
    def zero():base_pub.publish(Twist())
    last_coherent=[time.monotonic()]
    def health():
        for key in ('q','odom'):
            m=latest['leader',key];age=sim[0]-m.header.stamp.sec-m.header.stamp.nanosec*1e-9
            if not -.02<=age<=.05:
                # Drain transient DDS backlog at zero base command. Never
                # issue motion from stale state; match the existing unloaded
                # arm probe's 150ms receipt watchdog.
                zero()
                if time.monotonic()-last_coherent[0]>.15:
                    raise RuntimeError('Phase 2 unloaded own feedback stale: '+key)
                return False
        last_coherent[0]=time.monotonic()
        msg=latest['leader','q'];v=dict(zip(msg.name,msg.velocity))
        if max(abs(v[n]) for n in model.names)>.03+1e-6:raise RuntimeError('Phase 2 unloaded actual arm speed')
        q=q_actual()
        if np.min(np.minimum(q-model.lower,model.upper-q))<=.01:raise RuntimeError('Phase 2 unloaded joint margin')
        return True
    def interval(d,scale,case,ee=None,compensate=True):
        phase[0]='phase2_unloaded_'+case
        initial_odom=odom();initial_gt=gt();initial_q=q_actual();home,sensor=model.frames(initial_q)
        peer=np.array([poses['follower'].translation.x,poses['follower'].translation.y])
        # The same world EE path is used in all three comparison variants.
        path=ee if ee is not None else d
        total=duration(float(np.linalg.norm(path)),.003,.0012)
        timeline=ProbeTimeline(sim[0]);seed=[initial_q];rows=[]
        def done():
            t=timeline.update(sim[0],health())
            if t is None:return False
            off,vel,_=xy_reference(t,path,.003,.0012)
            fraction=float(off[:2]@path/np.dot(path,path));rate=float(vel[:2]@path/np.dot(path,path))
            base_ref=d*fraction;base_refv=d*rate
            pose=odom();delta=world_to_local_xy((pose[:2]-initial_odom[:2])*scale,initial_odom[2])
            yaw=float(np.arctan2(np.sin(pose[2]-initial_odom[2]),np.cos(pose[2]-initial_odom[2])))
            m=latest['leader','odom'];vbody=np.array([m.twist.twist.linear.x,m.twist.twist.linear.y])*scale
            if abs(yaw)>.002 or np.linalg.norm(delta-base_ref)>.001:
                raise RuntimeError('Phase 2 unloaded base yaw/path error')
            command=world_to_local_xy(base_refv+base_ref-delta,yaw)/scale
            command*=min(1.,.005/max(np.linalg.norm(command),1e-15))
            if t>=total and np.linalg.norm(delta-d)<.00002:command[:]=0.
            msg=Twist();msg.linear.x,msg.linear.y=map(float,command);base_pub.publish(msg)
            actual,actual_sensor=model.frames(q_actual())
            if ee is not None:
                target,residual=split_target(home,off,vel,delta,vbody,yaw,m.twist.twist.angular.z) if compensate else (home+off,vel)
                seed[0]=solve_xy_pose(model,seed[0],target,sensor[:3,:3])
                qdot=xy_pose_velocity(model,seed[0],residual)
                if np.max(abs(qdot))>.03:raise RuntimeError('Phase 2 unloaded planned arm velocity')
                # Measured servo response from this same unloaded model.
                cert=json.loads((out/'leader_servo_response.json').read_text()) if not hasattr(interval,'tau') else None
                if cert is not None:
                    from amir_compliance_control.arm_servo_response import validate_response
                    interval.tau=validate_response(cert,(folder/'leader.urdf').read_text(),folder)
                jt=JointTrajectory(joint_names=list(model.names));jt.header.stamp=Time(seconds=sim[0]).to_msg()
                for seconds in (.004,.084):
                    knot=seed[0]+(interval.tau+seconds-.004)*qdot
                    jt.points.append(JointTrajectoryPoint(positions=knot.tolist(),time_from_start=Duration(nanosec=round(seconds*1e9))))
                arm_pub.publish(jt)
            eval_gt=gt();body_delta=world_to_local_xy(eval_gt[:2]-initial_gt[:2],initial_gt[2])
            c,s=np.cos(eval_gt[2]),np.sin(eval_gt[2]);tcp=np.r_[eval_gt[:2]+np.array([[c,-s],[s,c]])@actual[:2],actual[2]]
            c0,s0=np.cos(initial_gt[2]),np.sin(initial_gt[2]);tcp0=np.r_[initial_gt[:2]+np.array([[c0,-s0],[s0,c0]])@home[:2],home[2]]
            expected=np.r_[np.array([[c0,-s0],[s0,c0]])@off[:2],0.]
            err=float(np.linalg.norm(tcp-tcp0-expected))
            row={'case':case,'sim_time':sim[0],'elapsed_s':t,'ee_error_m':err}
            for key,field in [('q','joint_source_stamp_s'),('odom','odom_source_stamp_s')]:
                stamp=latest['leader',key].header.stamp;row[field]=stamp.sec+stamp.nanosec*1e-9
            row['base_GT_receipt_age_s']=sim[0]-pose_receipt_sim['leader']
            for prefix,v in [('base_raw_command',command),('raw_odom_delta',pose[:2]-initial_odom[:2]),
                    ('base_gt_delta',body_delta),('base_metric_velocity_body',vbody),('ee_target_delta',off),
                    ('tcp_world_delta',tcp-tcp0),('q_actual',q_actual()),('p_actual',actual)]:
                row.update({prefix+'_'+str(i):float(x) for i,x in enumerate(v)})
            samples.append(row);rows.append(row)
            drift=np.linalg.norm(np.array([poses['follower'].translation.x,poses['follower'].translation.y])-peer)
            if drift>.001:raise RuntimeError('Phase 2 unloaded peer drift')
            return t>=total+.8 and np.linalg.norm(delta-d)<.00005 and (ee is None or np.linalg.norm(actual-target)<.0001)
        wait(done,max(80.,total*15),False)
        zero()
        delta_odom=odom()-initial_odom;delta_gt=gt()-initial_gt
        gt_body=world_to_local_xy(delta_gt[:2],initial_gt[2])
        measured={'case':case,'raw_odom_delta_m':delta_odom[:2].tolist(),'body_gt_delta_m':gt_body.tolist(),
            'base_target_m':d.tolist(),'ee_target_m':None if ee is None else ee.tolist(),
            'peak_EE_error_m':max(r['ee_error_m'] for r in rows),'final_EE_error_m':rows[-1]['ee_error_m'],
            'max_GT_receipt_age_s':max(r['base_GT_receipt_age_s'] for r in rows),
            'yaw_delta_rad':float(delta_gt[2]),'passed':True,
            'feedback_pauses':timeline.pauses,'paused_reference_sim_s':timeline.paused_sim_s,
            'max_coherent_motion_dt_s':timeline.max_motion_dt_s}
        intervals.append(measured)
        return measured
    try:
        wait(lambda:base_pub.get_subscription_count()>0 and arm_pub.get_subscription_count()>0,10.)
        for axis in range(2):
            for sign in (1,-1):
                d=np.zeros(2);d[axis]=sign*.01
                m=interval(d,np.ones(2),f'base_{axis}_{sign}')
                raw=np.array(m['raw_odom_delta_m']);actual=np.array(m['body_gt_delta_m'])
                m.update(axis=axis,sign=sign)
                m['passed']=bool(sign*actual[axis]>.008 and sign*raw[axis]>.009
                    and abs(actual[1-axis])<.0002 and abs(m['yaw_delta_rad'])<.002)
                measurements.append(m)
                if not m['passed']:raise RuntimeError('Phase 2 unloaded base sign/metrology failed')
        scale=[float(np.mean([s['body_gt_delta_m'][a]/s['raw_odom_delta_m'][a] for s in measurements if s['axis']==a])) for a in range(2)]
        cert={'schema':1,'scope':'simulation_ungrasped_xy_own_odom','passed':True,'samples':measurements,
            'metres_per_raw_odom_metre_xy':scale,'raw_speed_cap_m_s':.005,
            'artifact_sha256':{n:hashlib.sha256((folder/n).read_bytes()).hexdigest() for n in ARTIFACTS},
            'GT_usage':'offline ungrasped metrology; no live GT motion target or velocity input'}
        scale=validate_xy_calibration(cert,folder)
        (out/'leader_xy_odometry_calibration.json').write_text(json.dumps(cert,indent=2))
        for axis,length in ((0,.01),(1,.001)):
            ee=np.zeros(2);ee[axis]=length
            for variant in ('arm_only','compensated','uncompensated'):
                d=np.zeros(2) if variant=='arm_only' else ee*.5
                m=interval(d,scale,f'{axis}_{variant}',ee=ee,compensate=variant!='uncompensated')
                m['axis']=axis;m['variant']=variant
                m['passed']=bool(m['final_EE_error_m']<(.0001 if variant!='uncompensated' else length*.6)
                    and m['peak_EE_error_m']<(.001 if variant!='uncompensated' else length*.65))
                comparisons.append(m)
                if not m['passed']:raise RuntimeError('Phase 2 unloaded EE comparison failed: '+m['case'])
                # Return by the same own-state compensation. No set_pose.
                interval(-d,scale,f'{axis}_{variant}_return',ee=-ee,compensate=variant!='uncompensated')
        for axis in (0,1):
            c=next(m for m in comparisons if m['axis']==axis and m['variant']=='compensated')
            n=next(m for m in comparisons if m['axis']==axis and m['variant']=='uncompensated')
            if c['final_EE_error_m']>=n['final_EE_error_m']*.2:
                raise RuntimeError('Phase 2 measured compensation did not reduce unloaded endpoint error')
        complete=True
        return cert
    finally:
        zero()
        # A final own measured stop, including failure paths, before publishers retire.
        try:
            start=sim[0]
            def stopped():
                zero();m=latest['leader','odom']
                return sim[0]-start>=.2 and max(abs(m.twist.twist.linear.x),abs(m.twist.twist.linear.y),abs(m.twist.twist.angular.z))<.0001
            wait(stopped,8.,False)
            stop_verified=True
        finally:
            node.destroy_publisher(arm_pub);node.destroy_publisher(base_pub)
            (out/'phase2_unloaded.json').write_text(json.dumps({'passed':complete and stop_verified and len(intervals)==16 and all(m['passed'] for m in measurements+comparisons),
                'base_measurements':measurements,'EE_comparisons':comparisons,'unloaded_only':True,
                'completed_intervals':intervals,'expected_interval_count':16,
                'qualification_complete':complete,'final_stop_verified':stop_verified,
                'uncompensated_comparison_never_runs_with_payload':True},indent=2))
            if samples:
                with (out/'phase2_unloaded.csv').open('w') as f:
                    writer=csv.DictWriter(f,fieldnames=sorted(set().union(*(r.keys() for r in samples))));writer.writeheader();writer.writerows(samples)
