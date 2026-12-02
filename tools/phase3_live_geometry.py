"""Independent read-only evaluation stream, including primary analysis/stop.

No motion/stop publisher, no data forwarded to any controller. Logs absolute
object-frame grasp offsets so the primary's initial baseline can be applied
later, even when this observer starts during a trial.
"""
import argparse,csv,hashlib,json,os,time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.clock import Clock,ClockType
from rclpy.qos import qos_profile_sensor_data
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from amir_compliance_control.wrench import LocalModel
from amir_compliance_control.grasp_geometry import quaternion_matrix

class Observer(Node):
    def __init__(self,case):
        super().__init__('extended_transport_geometry_observer',parameter_overrides=[Parameter('use_sim_time',value=True)],enable_rosout=False)
        self.case=case;self.models={r:LocalModel((case/'generated'/(r+'.urdf')).read_text()) for r in ['leader','follower']}
        self.q={};self.poses={};self.pose_receipt={};self.mon={};self.completed=0
        self.previous_clock=None;self.clock_wall=time.monotonic();self.previous_sample=-float('inf');self.count=0;self.last_json=-float('inf');self.last=None
        self.file=(case/'independent_geometry.csv').open('w',buffering=1);self.writer=None
        self.create_subscription(TFMessage,'/world/cooperative_transport/pose/info',self.pose,qos_profile_sensor_data)
        for robot in ['leader','follower']:
            self.create_subscription(JointState,'/'+robot+'/joint_states',lambda m,r=robot:self.q.__setitem__(r,m),qos_profile_sensor_data)
            self.create_subscription(String,'/'+robot+'/grasp/monitor_debug',lambda m,r=robot:self.mon.__setitem__(r,json.loads(m.data)),10)
        self.create_subscription(String,'/leader/transport/state',self.state,10)
        self.create_timer(.01,self.sample,clock=Clock(clock_type=ClockType.STEADY_TIME))
        (case/'independent_geometry_source.json').write_text(json.dumps({'pid':os.getpid(),'source_sha256':hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
            'scope':'evaluation only; starts during motion; absolute world and object-frame offsets, no inferred initial baseline',
            'motion_publishers':[],'normal_period_sim_s':.1,'post_goal_period_sim_s':.02,
            'subscriptions':[s.topic_name for s in self.subscriptions],'CPU_affinity':sorted(os.sched_getaffinity(0))},indent=2))

    def state(self,msg):self.completed=json.loads(msg.data).get('completed_goals',0)

    def pose(self,msg):
        now=self.get_clock().now().nanoseconds*1e-9
        for t in msg.transforms:
            if t.child_frame_id in ['leader','follower','cooperative_payload']:
                self.poses[t.child_frame_id]=t.transform;self.pose_receipt[t.child_frame_id]=now

    def sample(self):
        now=self.get_clock().now().nanoseconds*1e-9;wall=time.monotonic()
        if self.previous_clock is None or now>self.previous_clock:self.clock_wall=wall
        self.previous_clock=now
        if self.count and wall-self.clock_wall>5.:
            rclpy.try_shutdown();return
        if now-self.previous_sample<(.02 if self.completed else .1):return
        if len(self.q)<2 or len(self.poses)<3 or len(self.mon)<2:return
        self.previous_sample=now
        payload=self.poses['cooperative_payload'];q_obj=[getattr(payload.rotation,k) for k in ['x','y','z','w']]
        p_obj=np.array([getattr(payload.translation,k) for k in ['x','y','z']]);R_obj=quaternion_matrix(q_obj)
        row={'sim_time':now,'wall_time':wall,'leader_completed_goals':self.completed};valid=True
        def put(key,v):
            for i,x in enumerate(v):row[key+'_'+str(i)]=float(x)
        put('payload_world',p_obj);put('payload_quat_xyzw',q_obj)
        for robot in ['leader','follower']:
            msg=self.q[robot];mapping=dict(zip(msg.name,msg.position));q=[mapping[k] for k in self.models[robot].names]
            tcp,_=self.models[robot].frames(q);body=self.poses[robot];R=quaternion_matrix([getattr(body.rotation,k) for k in ['x','y','z','w']]);p=np.array([getattr(body.translation,k) for k in ['x','y','z']]);tcp=p+R@tcp
            put(robot+'_tcp_world',tcp);put(robot+'_grasp_payload',R_obj.T@(tcp-p_obj));put(robot+'_base_world',p)
            age=now-msg.header.stamp.sec-msg.header.stamp.nanosec*1e-9;row[robot+'_joint_age_s']=age
            gt_age=now-self.pose_receipt[robot];row[robot+'_GT_receipt_age_s']=gt_age
            m=self.mon[robot];row[robot+'_monitor_state']=m.get('state');row[robot+'_monitor_source_age_s']=now-m['sim_time']
            for side in ['left','right']:
                row[robot+'_'+side+'_force_N']=m.get('own_forces_N',{}).get(side);row[robot+'_'+side+'_contact']=m.get('own_contacts',{}).get(side)
            valid=valid and -.02<=age<=.05 and -.02<=gt_age<=.1 and -.02<=now-m['sim_time']<=.25
        row['payload_GT_receipt_age_s']=now-self.pose_receipt['cooperative_payload'];row['measurement_fresh']=valid and -.02<=row['payload_GT_receipt_age_s']<=.1
        if self.writer is None:self.writer=csv.DictWriter(self.file,fieldnames=list(row));self.writer.writeheader()
        self.writer.writerow(row);self.count+=1;self.last=row
        if now-self.last_json>=.5:
            temp=self.case/'independent_geometry_latest.tmp';temp.write_text(json.dumps(row,indent=2));temp.replace(self.case/'independent_geometry_latest.json');self.last_json=now

    def close(self):
        self.file.close();(self.case/'independent_geometry_result.json').write_text(json.dumps({'samples':self.count,'last':self.last,'scope':'read-only evaluation; source-time freshness retained; not a control input'},indent=2))

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--case',type=Path,required=True);a=p.parse_args()
    # Keep this light observer outside the primary trial's preferred cores.
    policy=json.loads((a.case/'cpu_affinity.json').read_text());other=set(os.sched_getaffinity(0))-set(policy.get('after',[]))
    if other:os.sched_setaffinity(0,other)
    rclpy.init();n=Observer(a.case)
    try:rclpy.spin(n)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:n.close();n.destroy_node();rclpy.try_shutdown()
