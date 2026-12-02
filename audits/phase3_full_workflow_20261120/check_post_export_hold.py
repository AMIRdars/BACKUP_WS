"""Independent read-only physical hold check after the main CSV is closed."""
import json
import math
import os
from pathlib import Path
import time

OUT = Path(__file__).resolve().parent / 'optimized_gui'
CASE = OUT / 'case/trial'


def main():
    available = os.sched_getaffinity(0)
    if available.intersection({20, 21}): os.sched_setaffinity(0, available.intersection({20, 21}))
    while not (CASE/'control_samples.csv').exists():
        if (OUT/'completion.json').exists():
            (OUT/'post_export_physical_check.json').write_text(json.dumps({'passed':False,'error':'trial ended before CSV export'}))
            return
        time.sleep(2)
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import JointState
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from geometry_msgs.msg import Twist
    from tf2_msgs.msg import TFMessage
    from controller_manager_msgs.srv import ListControllers
    rclpy.init()
    node=rclpy.create_node('post_export_hold_observer');executor=SingleThreadedExecutor(context=node.context);executor.add_node(node)
    latest={};receipt={};sim=[0.];gt={};gt_receipt={}
    def receive(robot,key,msg):
        latest[robot,key]=msg;receipt[robot,key]=time.monotonic()
    def poses(msg):
        for item in msg.transforms:
            gt[item.child_frame_id]=item.transform
            gt_receipt[item.child_frame_id]=sim[0]
    node.create_subscription(Clock,'/clock',lambda m:sim.__setitem__(0,m.clock.sec+m.clock.nanosec*1e-9),qos_profile_sensor_data)
    node.create_subscription(TFMessage,'/world/cooperative_transport/pose/info',poses,qos_profile_sensor_data)
    clients={};futures={}
    for robot in ['leader','follower']:
        for key,suffix,typ,qos in [('q','joint_states',JointState,qos_profile_sensor_data),
                ('odom','mecanum_drive_controller/odometry',Odometry,qos_profile_sensor_data),
                ('monitor','grasp/monitor_debug',String,10),('endpoint','transport/state',String,10),
                ('output','rover_twist',Twist,10)]:
            node.create_subscription(typ,'/'+robot+'/'+suffix,lambda msg,r=robot,k=key:receive(r,k,msg),qos)
        clients[robot]=node.create_client(ListControllers,'/'+robot+'/controller_manager/list_controllers')
    start=time.monotonic();records=[];startup_samples=[];sample_wall=-math.inf;ready=False
    while time.monotonic()-start<8.:
        executor.spin_once(timeout_sec=.001)
        now=time.monotonic()
        for robot,client in clients.items():
            if robot not in futures and client.service_is_ready():futures[robot]=client.call_async(ListControllers.Request())
        if now-start<1. or now-sample_wall<.05:continue
        sample_wall=now;sample={'wall_time':now,'sim_time':sim[0],'robots':{}}
        for robot in ['leader','follower']:
            try:
                q=latest[robot,'q'];odom=latest.get((robot,'odom'));output=latest[robot,'output'];pose=gt[robot]
                qmap=dict(zip(q.name,q.position));vmap=dict(zip(q.name,q.velocity));monitor=json.loads(latest[robot,'monitor'].data)
                sample['robots'][robot]={'arm_q':[qmap['Joint_'+str(i)] for i in range(1,6)],
                    'joint_age_sim_s':sim[0]-q.header.stamp.sec-q.header.stamp.nanosec*1e-9,
                    'wheel_velocity_peak_rad_s':max(abs(vmap[name]) for name in ['front_left_joint','front_right_joint','back_left_joint','back_right_joint']),
                    'odom_age_sim_s':sim[0]-odom.header.stamp.sec-odom.header.stamp.nanosec*1e-9 if odom else None,
                    'odom_twist':[odom.twist.twist.linear.x,odom.twist.twist.linear.y,odom.twist.twist.angular.z] if odom else None,
                    'output':[output.linear.x,output.linear.y,output.angular.z],
                    'position':[pose.translation.x,pose.translation.y,pose.translation.z],
                    'GT_receipt_age_sim_s':sim[0]-gt_receipt[robot],
                    'monitor_age_wall_s':now-receipt[robot,'monitor'],
                    'force_N':monitor['own_forces_N'],'contacts':monitor['own_contacts'],
                    'state':json.loads(latest[robot,'endpoint'].data)['state']}
            except (KeyError,ValueError):pass
        if len(sample['robots'])==2:ready=True
        if ready:records.append(sample)
        else:startup_samples.append(sample)
    controllers={r:{c.name:c.state for c in future.result().controller} for r,future in futures.items() if future.done() and future.result() is not None}
    checks={'post_timeseries_export_observed':(CASE/'timeseries.csv').exists(),'samples_present':len(records)>=2}
    for robot in ['leader','follower']:
        samples=[row['robots'][robot] for row in records if robot in row['robots']]
        checks[robot+'_all_samples_complete']=len(samples)==len(records) and len(samples)>=2
        checks[robot+'_gripper_controller_active']=controllers.get(robot,{}).get('gripper_controller')=='active'
        if not samples:continue
        checks[robot+'_held_fresh_bilateral_grip']=all(s['monitor_age_wall_s']<.25 and all(s['contacts'][side] is True and 8<=s['force_N'][side]<=26 for side in ['left','right']) for s in samples)
        checks[robot+'_SAFE_STOP_zero_final_command']=all(s['state']=='SAFE_STOP' and max(map(abs,s['output']))==0 for s in samples)
        checks[robot+'_joint_feedback_fresh_wheels_stopped']=all(-.02<=s['joint_age_sim_s']<=.05 and s['wheel_velocity_peak_rad_s']<1e-4 for s in samples)
        checks[robot+'_actual_arm_held']=all(max(s['arm_q'][i] for s in samples)-min(s['arm_q'][i] for s in samples)<1e-5 for i in range(5))
        checks[robot+'_actual_base_held']=all(-.02<=s['GT_receipt_age_sim_s']<=.1 for s in samples) and math.sqrt(sum((max(s['position'][i] for s in samples)-min(s['position'][i] for s in samples))**2 for i in range(3)))<.001
        inactive=controllers.get(robot,{}).get('mecanum_drive_controller')=='inactive'
        checks[robot+'_odom_stopped_or_controller_inactive']=all(max(map(abs,s['odom_twist']))<1e-6 if s['odom_age_sim_s'] is not None and -.02<=s['odom_age_sim_s']<=.05 else inactive for s in samples)
    result={'passed':all(checks.values()),'checks':checks,'controllers':controllers,'samples':records,'startup_samples':startup_samples,
        'scope':'independent read-only observer after timeseries.csv closed; inherited stop/grip bounds; no command publishers or controller changes',
        'timeseries_bytes_at_observer_start':(CASE/'timeseries.csv').stat().st_size}
    (OUT/'post_export_physical_check.json').write_text(json.dumps(result,indent=2))
    executor.shutdown();node.destroy_node();rclpy.shutdown()
    print(json.dumps({'passed':result['passed'],'failed':[k for k,v in checks.items() if not v]}))


if __name__=='__main__':main()
