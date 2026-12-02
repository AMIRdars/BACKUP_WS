#!/usr/bin/env python3
"""Read-only scene/placement recorder. Never publishes arm/base/grasp commands."""
import csv
import json
import math
from pathlib import Path
import time
import numpy as np
import yaml
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data
from tf2_msgs.msg import TFMessage
from sensor_msgs.msg import JointState
from geometry_msgs.msg import WrenchStamped
from std_msgs.msg import Bool
from controller_manager_msgs.srv import ListControllers
from ros_gz_interfaces.msg import Contacts


def rotation(q):
    v=np.array([q.x,q.y,q.z,q.w],dtype=float)
    if not np.all(np.isfinite(v)) or abs(float(v@v)-1)>1e-3:
        raise ValueError('invalid measured payload quaternion')
    x,y,z,w=v
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                     [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                     [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])


def payload_lowest_z(position, quaternion, size):
    return float(position.z-np.abs(rotation(quaternion)[2])@(np.asarray(size)/2))


class Observer(Node):
    def __init__(self):
        super().__init__('validation_observer')
        for name,default in [('scenario','avoid'),('parameters_file',''),('output_directory',''),('expect_robots',True)]:
            self.declare_parameter(name,default)
        self.scenario=self.get_parameter('scenario').value
        self.c=yaml.safe_load(Path(self.get_parameter('parameters_file').value).read_text())
        self.out=Path(self.get_parameter('output_directory').value);self.out.mkdir(parents=True,exist_ok=True)
        self.expect_robots=self.get_parameter('expect_robots').value
        self.poses={};self.pose_stamp=0.;self.pose_receipt_sim=0.;self.joints={};self.wrenches={};self.contacts={};self.supports={}
        self.controllers={};self.futures={};self.samples=0;self.started=time.monotonic();self.graph={};self.graph_time=-math.inf
        self.create_subscription(TFMessage,f'/validation/{self.scenario}/model_poses',self.pose,qos_profile_sensor_data)
        for robot in ('leader','follower'):
            self.create_subscription(JointState,f'/{robot}/joint_states',lambda m,r=robot:self.joints.__setitem__(r,m),qos_profile_sensor_data)
            for name in ('ft_sensor','finger_left_wrench','finger_right_wrench'):
                self.create_subscription(WrenchStamped,f'/{robot}/{name}',lambda m,k=robot+'/'+name:self.wrenches.__setitem__(k,m),qos_profile_sensor_data)
            for side in ('left','right'):
                self.create_subscription(Bool,f'/{robot}/finger_{side}_contact_detected',lambda m,k=robot+'/'+side:self.contacts.__setitem__(k,m.data),10)
        self.controller_clients={r:self.create_client(ListControllers,f'/{r}/controller_manager/list_controllers') for r in ('leader','follower')}
        for name in ['start_support','goal_support']+(['regrasp_support'] if self.scenario=='regrasp' else []):
            self.create_subscription(Contacts,f'/validation/{self.scenario}/{name}/contacts',lambda m,n=name:self.support(n,m),qos_profile_sensor_data)
        self.stream=(self.out/'scene_timeseries.csv').open('w',newline='',buffering=1)
        fields=['sim_time_s','wall_elapsed_s','payload_x_m','payload_y_m','payload_z_m','payload_lowest_z_m',
                'over_required_lowest_z_m','payload_pose_age_s','start_support_payload_contact',
                'support_wrenches_present','leader_joints_present','follower_joints_present',
                'leader_ft_present','follower_ft_present','leader_finger_left_N','leader_finger_right_N',
                'follower_finger_left_N','follower_finger_right_N','all_robot_controllers_active']
        self.writer=csv.DictWriter(self.stream,fieldnames=fields);self.writer.writeheader()
        self.create_timer(.1,self.tick,clock=Clock(clock_type=ClockType.STEADY_TIME))

    def pose(self,msg):
        for transform in msg.transforms:
            if transform.child_frame_id in ('cooperative_payload','leader','follower'):
                self.poses[transform.child_frame_id]=transform.transform
                self.pose_stamp=transform.header.stamp.sec+transform.header.stamp.nanosec*1e-9
                self.pose_receipt_sim=self.get_clock().now().nanoseconds*1e-9

    def support(self,name,msg):
        touching=False;raw=[]
        for contact in msg.contacts:
            if not any('cooperative_payload' in collision.name for collision in (contact.collision1,contact.collision2)):
                continue
            touching=True
            # Preserve actual reported wrenches without guessing their frame
            # or treating sensor absence as zero support reaction.
            for wrench in contact.wrenches:
                raw.append(str(wrench))
        self.supports[name]={'payload_contact':touching,'reported_wrenches':raw,
            'receipt_sim_time_s':self.get_clock().now().nanoseconds*1e-9,
            'force_frame_verified':False}

    def update_graph(self):
        for robot,client in self.controller_clients.items():
            future=self.futures.get(robot)
            if future is not None and future.done():
                try:self.controllers[robot]={v.name:v.state for v in future.result().controller}
                except Exception:self.controllers[robot]={}
                del self.futures[robot]
            if robot not in self.futures and client.service_is_ready():
                self.futures[robot]=client.call_async(ListControllers.Request())
        topics=[]
        for robot in ('leader','follower'):
            for suffix in ('rover_twist','arm_controller/joint_trajectory','mecanum_drive_controller/reference_unstamped','joint_states','ft_sensor'):
                topic='/'+robot+'/'+suffix
                topics.append((topic,[v.node_namespace.rstrip('/')+'/'+v.node_name for v in self.get_publishers_info_by_topic(topic)]))
        self.graph=dict(topics)

    def tick(self):
        now=self.get_clock().now().nanoseconds*1e-9;wall=time.monotonic()
        if wall-self.graph_time>2.:
            self.update_graph();self.graph_time=wall
        payload=self.poses.get('cooperative_payload');low=None
        if payload is not None:
            try:low=payload_lowest_z(payload.translation,payload.rotation,self.c['common']['payload_size'])
            except ValueError:pass
        required={'joint_state_broadcaster','arm_controller','gripper_controller','mecanum_drive_controller'}
        active=all(required.issubset(self.controllers.get(r,{})) and all(self.controllers[r][n]=='active' for n in required) for r in ('leader','follower'))
        current_support=self.supports.get('start_support',{})
        row={'sim_time_s':now,'wall_elapsed_s':wall-self.started,
             'payload_x_m':None if payload is None else payload.translation.x,
             'payload_y_m':None if payload is None else payload.translation.y,
             'payload_z_m':None if payload is None else payload.translation.z,
             'payload_lowest_z_m':low,'payload_pose_age_s':None if payload is None else now-(self.pose_stamp if self.pose_stamp>0 else self.pose_receipt_sim),
             'over_required_lowest_z_m':self.c['over']['obstacle_size'][2]+self.c['common']['clearance'],
             'start_support_payload_contact':current_support.get('payload_contact'),
             'support_wrenches_present':bool(current_support.get('reported_wrenches')),
             'all_robot_controllers_active':active}
        for robot in ('leader','follower'):
            row[robot+'_joints_present']=robot in self.joints
            row[robot+'_ft_present']=robot+'/ft_sensor' in self.wrenches
            for side in ('left','right'):
                msg=self.wrenches.get(robot+'/finger_'+side+'_wrench')
                f=None if msg is None else abs(msg.wrench.force.x)
                row[robot+'_finger_'+side+'_N']=f if f is None or math.isfinite(f) else None
        self.writer.writerow(row);self.samples+=1
        summary={'scenario':self.scenario,'stage':'scene_and_stationary_robots_only',
            'automatic_transport':False,'grasp_verified':False,'transport_success':None,
            'samples':self.samples,'latest':row,'controllers':self.controllers,
            'command_and_sensor_publishers':self.graph,'support_contacts':self.supports,
            'finger_contacts':self.contacts,'model_poses':{k:{'position':[v.translation.x,v.translation.y,v.translation.z],
                'quaternion':[v.rotation.x,v.rotation.y,v.rotation.z,v.rotation.w]} for k,v in self.poses.items()},
            'GT_scope':'read-only evaluation; no arm, base or grasp command publishers',
            'GT_pose_age_basis':'source stamp' if self.pose_stamp>0 else 'receipt in evaluator sim clock; unstamped bridge input',
            'unverified':['grasp_in_this_world','lifting','collision_free_swept_transport','placing','regrasp','support_force_frame']}
        temp=self.out/'scene_status.tmp';temp.write_text(json.dumps(summary,ensure_ascii=False,indent=2,allow_nan=False));temp.replace(self.out/'scene_status.json')


def main():
    rclpy.init();node=Observer()
    try:rclpy.spin(node)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
    except RuntimeError:
        # Humble can race a subscription take with SIGINT context teardown.
        # Only suppress it after shutdown; runtime recorder failures must fail.
        if rclpy.ok():raise
    finally:
        node.stream.close();node.destroy_node();rclpy.try_shutdown()


if __name__=='__main__':main()
