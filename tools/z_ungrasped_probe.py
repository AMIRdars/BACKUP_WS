"""Before grasp: both original controllers execute +3mm/-3mm Z and return."""
import csv,json
import numpy as np
from builtin_interfaces.msg import Duration
from rclpy.time import Time
from trajectory_msgs.msg import JointTrajectory,JointTrajectoryPoint
from amir_compliance_control.wrench import LocalModel
from amir_compliance_control.stroke_kinematics import solve_stroke_pose
from amir_compliance_control.arm_translation import reference,duration
from amir_compliance_control.admittance import rotation_error


def qualify(*,node,folder,out,latest,sim,wait,phase):
    evidence={}
    for robot in ['leader','follower']:
        model=LocalModel((folder/(robot+'.urdf')).read_text());model.enable_cache(True)
        message=latest[robot,'q'];state=dict(zip(message.name,message.position))
        q=np.array([state[n] for n in model.names]);home,frame=model.frames(q)
        topic='/'+robot+'/arm_controller/joint_trajectory'
        if node.get_publishers_info_by_topic(topic):raise RuntimeError('Z unloaded probe writer conflict')
        pub=node.create_publisher(JointTrajectory,topic,1);period=duration(.003,.0015,.0012)
        trajectory=JointTrajectory(joint_names=list(model.names));samples=[];elapsed=0.
        for offset,delta in [(0.,.003),(.003,-.003),(0.,-.003),(-.003,.003)]:
            for t in np.linspace(0,period,61):
                z=offset+reference(float(t),delta,.0015,.0012)[0]
                q=solve_stroke_pose(model,q,home+[0.,0.,z],frame[:3,:3])
                total=elapsed+float(t)+.004
                # Avoid duplicate timestamps between consecutive legs.
                if trajectory.points and total<=last_total+1e-9:continue
                last_total=total
                sec,ns=divmod(round(total*1e9),1000000000)
                trajectory.points.append(JointTrajectoryPoint(positions=q.tolist(),time_from_start=Duration(sec=sec,nanosec=ns)))
            elapsed+=period+.5
        phase[0]=robot+'_ungrasped_Z_up_down'
        odom_home=latest[robot,'odom'].pose.pose.position
        odom_home=np.array([odom_home.x,odom_home.y])
        try:
            wait(lambda:pub.get_subscription_count()>0 and -.02<=sim[0]-latest[robot,'q'].header.stamp.sec-latest[robot,'q'].header.stamp.nanosec*1e-9<=.02,5.)
            start=sim[0];trajectory.header.stamp=Time(seconds=start+.1).to_msg();pub.publish(trajectory)
            def done():
                msg=latest[robot,'q'];stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
                if not -.02<=sim[0]-stamp<=.05:return False
                if samples and stamp==samples[-1]['joint_stamp_s']:return False
                state=dict(zip(msg.name,msg.position));velocity=dict(zip(msg.name,msg.velocity))
                q=np.array([state[n] for n in model.names]);actual,sensor=model.frames(q)
                if max(abs(velocity[n]) for n in model.names)>.03+1e-6:raise RuntimeError('Z unloaded measured joint speed')
                odom=latest[robot,'odom'];point=odom.pose.pose.position;twist=odom.twist.twist
                drift=float(np.linalg.norm(np.array([point.x,point.y])-odom_home))
                base_speed=max(abs(twist.linear.x),abs(twist.linear.y),abs(twist.angular.z))
                if drift>=.001 or base_speed>=.001:raise RuntimeError('Z unloaded measured base drift/speed')
                error=float(np.linalg.norm(rotation_error(sensor[:3,:3],frame[:3,:3])))
                if error>=.01 or np.linalg.norm(actual[:2]-home[:2])>.001:raise RuntimeError('Z unloaded XY/orientation guard')
                samples.append({'sim_time':sim[0],'joint_stamp_s':stamp,'dx_m':actual[0]-home[0],
                    'dy_m':actual[1]-home[1],'dz_m':actual[2]-home[2],'orientation_rad':error,
                    'base_drift_odom_m':drift,'base_speed_raw_odom':base_speed})
                return sim[0]-start>elapsed+.5 and np.linalg.norm(actual-home)<.0001
            wait(done,max(80.,elapsed*5))
            checks={'up_measured':bool(max(r['dz_m'] for r in samples)>.0028),
                    'down_measured':bool(min(r['dz_m'] for r in samples)<-.0028),'returned_home':True}
            evidence[robot]={'passed':all(checks.values()),'checks':checks,'scope':'ungrasped actual JointState/FK; position test, not force following'}
            if not evidence[robot]['passed']:raise RuntimeError('Z unloaded up/down displacement failed')
        except Exception as exc:
            evidence[robot]={'passed':False,'error':str(exc)}
            raise
        finally:
            if samples:
                with (out/(robot+'_ungrasped_z.csv')).open('w') as f:
                    writer=csv.DictWriter(f,fieldnames=list(samples[0]));writer.writeheader();writer.writerows(samples)
            (out/'z_ungrasped_evidence.json').write_text(json.dumps(evidence,indent=2))
            node.destroy_publisher(pub)
    (out/'z_ungrasped_evidence.json').write_text(json.dumps(evidence,indent=2))
