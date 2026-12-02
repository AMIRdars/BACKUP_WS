"""Unloaded follower +/-X/Y calibration, before any grasp or motion writer."""
import csv,hashlib,json,time
import numpy as np
from geometry_msgs.msg import Twist
from amir_compliance_control.arm_translation import duration
from amir_compliance_control.arm_xy import xy_reference,world_to_local_xy
from amir_compliance_control.xy_base_split import ARTIFACTS,validate_xy_calibration
from phase2_xy_preparation import ProbeTimeline


def qualify(*,node,folder,out,latest,sim,wait,phase,poses,pose_receipt_sim):
    robot='follower';topic='/follower/rover_twist'
    if node.get_publishers_info_by_topic(topic):raise RuntimeError('Phase 3 unloaded follower writer conflict')
    pub=node.create_publisher(Twist,topic,1);measurements=[];rows=[];complete=False
    def pose():
        p=latest[robot,'odom'].pose.pose
        return np.array([p.position.x,p.position.y,2*np.arctan2(p.orientation.z,p.orientation.w)])
    def gt():
        if not -.02<=sim[0]-pose_receipt_sim.get(robot,-np.inf)<=.1:raise RuntimeError('Phase 3 unloaded follower GT stale')
        p=poses[robot];return np.array([p.translation.x,p.translation.y,2*np.arctan2(p.rotation.z,p.rotation.w)])
    zero_epoch=[None]
    def zero():
        if zero_epoch[0]!=sim[0]:pub.publish(Twist());zero_epoch[0]=sim[0]
    def fresh():
        ages=[sim[0]-latest[robot,k].header.stamp.sec-latest[robot,k].header.stamp.nanosec*1e-9 for k in ['q','odom']]
        return min(ages)>=-.02 and max(ages)<=.05 and -.02<=sim[0]-pose_receipt_sim.get(robot,-np.inf)<=.1
    try:
        wait(lambda:pub.get_subscription_count()>0,10.)
        for axis in (0,1):
            for sign in (1,-1):
                phase[0]=f'phase3_follower_base_{axis}_{sign}'
                wait(fresh,5.,False)
                timeline=ProbeTimeline(sim[0]);origin=pose();initial=gt();last_good=[time.monotonic()]
                d=np.zeros(2);d[axis]=sign*.01;total=duration(.01,.003,.0012)
                peer=np.array([poses['leader'].translation.x,poses['leader'].translation.y])
                def done():
                    coherent=fresh();elapsed=timeline.update(sim[0],coherent)
                    if not coherent:
                        zero()
                        if time.monotonic()-last_good[0]>.15:raise RuntimeError('Phase 3 unloaded follower own state stale')
                        return False
                    last_good[0]=time.monotonic();now=pose();delta=world_to_local_xy(now[:2]-origin[:2],origin[2]);yaw=now[2]-origin[2]
                    if elapsed is None:return False
                    offset,velocity,_=xy_reference(elapsed,d,.003,.0012)
                    command=world_to_local_xy(velocity[:2]+offset[:2]-delta,yaw)
                    if np.linalg.norm(delta-offset[:2])>.001 or abs(yaw)>.002:raise RuntimeError('Phase 3 unloaded follower path/yaw')
                    if np.linalg.norm(command)>.005:raise RuntimeError('Phase 3 unloaded follower speed')
                    if elapsed>=total and np.linalg.norm(delta-d)<.00002:command[:]=0.
                    m=Twist();m.linear.x,m.linear.y=map(float,command);pub.publish(m);zero_epoch[0]=None
                    actual=world_to_local_xy(gt()[:2]-initial[:2],initial[2])
                    rows.append({'axis':axis,'sign':sign,'sim_time':sim[0],'command_x':command[0],'command_y':command[1],
                        'odom_x':delta[0],'odom_y':delta[1],'GT_x':actual[0],'GT_y':actual[1]})
                    if np.linalg.norm(np.array([poses['leader'].translation.x,poses['leader'].translation.y])-peer)>.001:
                        raise RuntimeError('Phase 3 unloaded leader drift')
                    return elapsed>=total+.5 and np.linalg.norm(delta-d)<.00005
                wait(done,max(80.,total*15),False);zero()
                raw=world_to_local_xy(pose()[:2]-origin[:2],origin[2]);actual=world_to_local_xy(gt()[:2]-initial[:2],initial[2])
                measurements.append({'axis':axis,'sign':sign,'raw_odom_delta_m':raw.tolist(),
                    'body_gt_delta_m':actual.tolist(),'yaw_delta_rad':float(gt()[2]-initial[2]),
                    'passed':bool(sign*raw[axis]>.009 and sign*actual[axis]>.008 and abs(actual[1-axis])<.0002)})
        scale=[float(np.mean([m['body_gt_delta_m'][a]/m['raw_odom_delta_m'][a] for m in measurements if m['axis']==a])) for a in [0,1]]
        cert={'schema':1,'robot':'follower','scope':'simulation_ungrasped_xy_own_odom','passed':all(m['passed'] for m in measurements),
            'samples':measurements,'metres_per_raw_odom_metre_xy':scale,'raw_speed_cap_m_s':.005,
            'artifact_sha256':{n.replace('leader','follower'):hashlib.sha256((folder/n.replace('leader','follower')).read_bytes()).hexdigest() for n in ARTIFACTS},
            'GT_usage':'unloaded calibration/evaluation only; not a live follower target or velocity input'}
        validate_xy_calibration(cert,folder,robot='follower')
        (out/'follower_xy_odometry_calibration.json').write_text(json.dumps(cert,indent=2));complete=True
    finally:
        zero();began=sim[0]
        def stopped():
            zero();v=latest[robot,'odom'].twist.twist
            return sim[0]-began>=.2 and max(abs(v.linear.x),abs(v.linear.y),abs(v.angular.z))<.0001
        try:wait(stopped,8.,False)
        finally:
            node.destroy_publisher(pub)
            (out/'phase3_follower_unloaded.json').write_text(json.dumps({'passed':complete,'samples':measurements,'unloaded_only':True},indent=2))
            if rows:
                with (out/'phase3_follower_unloaded.csv').open('w') as f:
                    writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
