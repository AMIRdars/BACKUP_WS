"""Phase 2 sole leader writer: one world EE path, measured base compensation."""
import json
from pathlib import Path
import numpy as np
from .tracking_tolerance import position_error_exceeded, position_error_within
import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import TwistStamped
from rclpy.time import Time
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from .arm_only_leader import ArmOnlyLeader
from .transport import TransportEndpoint
from .phase3_envelope import travel_envelope
from .arm_xy import xy_reference,solve_xy_pose,xy_pose_velocity,world_to_local_xy
from .admittance import rotation_error
from .arm_trajectory_bounds import trajectory_times
from .xy_base_split import split_target,validate_xy_calibration


class LeaderXYSplit(ArmOnlyLeader):
    def __init__(self,**kwargs):
        super().__init__(**kwargs)
        self.declare_parameter('phase3_enabled',False)
        self.declare_parameter('phase3_extended_travel',False)
        envelope=travel_envelope(self.p('phase3_extended_travel'))
        if self.p('phase3_extended_travel') and not self.p('phase3_enabled'):raise ValueError('extended travel requires Phase3')
        for name,value in {'leader_base_world_xy_m':[.01,0.],
                'leader_xy_odometry_calibration_file':'','leader_base_speed_m_s':.005}.items():
            self.declare_parameter(name,value)
        if not self.xy_enabled:raise ValueError('Phase 2 requires explicit world XY mode')
        self.base_displacement=np.asarray(self.p('leader_base_world_xy_m'),dtype=float)
        limit=envelope['leader_base_norm_m'] if self.p('phase3_enabled') is True else .03
        if self.base_displacement.shape!=(2,) or not np.all(np.isfinite(self.base_displacement)) or not 0<np.linalg.norm(self.base_displacement)<=limit:
            raise ValueError('finite nonzero leader base stroke within selected phase envelope required')
        if self.p('phase3_enabled') and self.p('max_distance_m')>envelope['world_norm_m']:
            raise ValueError('leader world distance exceeds explicit travel envelope')
        if not 0<self.p('leader_base_speed_m_s')<=.005:raise ValueError('Phase 2 base speed <=0.005m/s')
        self.odom_scale=validate_xy_calibration(json.loads(Path(self.p('leader_xy_odometry_calibration_file')).read_text()),Path(self.p('urdf_file')).parent)
        self.base_velocity_filtered=np.zeros(2);self.base_velocity_stamp=None
        self.last_base_request=np.zeros(3)

    def preflight_displacement(self, displacement):
        if not self.p('phase3_enabled'):return displacement
        heading=self.base_pose()[2]+self.p('arm_world_odom_yaw_offset_rad')
        return displacement-world_to_local_xy(self.base_displacement,heading)

    def local_health(self):
        good,reason=TransportEndpoint.local_health(self)
        if good and self.p('actuator_ack_required') and (
                self.gate.get('base_zero_only') is not False or self.actuator.get('base_zero_only') is not False
                or self.actuator.get('request_writer_name')!=self.get_name()):
            return False,'Phase 2 leader permission and sole writer audit required'
        return good,reason

    def goal(self,msg):
        if self.accepted or self.pending_motion is not None:
            self.rejected+=1;self.last_rejection='Phase 2 accepts one relative world EE goal per prepared trial';return
        super().goal(msg)

    def base_request(self,command):
        self.finish_preflight()
        if self.motion is None or self.latched:return np.zeros(3)
        try:
            start,distance=self.motion;length=float(np.linalg.norm(distance))
            offset,velocity,total=xy_reference(self.sim-start,distance,self.motion_speed,self.p('arm_acceleration_m_s2'))
            ahead,_,_=xy_reference(self.sim-start+.08,distance,self.motion_speed,self.p('arm_acceleration_m_s2'))
            pose=self.base_pose();dyaw=float(np.arctan2(np.sin(pose[2]-self.base_home[2]),np.cos(pose[2]-self.base_home[2])))
            delta=world_to_local_xy((pose[:2]-self.base_home[:2])*self.odom_scale,self.base_home[2])
            twist=self.encoder.twist.twist
            measured_v=np.array([twist.linear.x,twist.linear.y])*self.odom_scale
            odom_stamp=self.encoder.header.stamp.sec+self.encoder.header.stamp.nanosec*1e-9
            if self.base_velocity_stamp is None:self.base_velocity_filtered=measured_v.copy()
            elif odom_stamp>self.base_velocity_stamp:
                dt_sensor=odom_stamp-self.base_velocity_stamp
                self.base_velocity_filtered+=(1-np.exp(-2*np.pi*8*dt_sensor))*(measured_v-self.base_velocity_filtered)
            self.base_velocity_stamp=odom_stamp
            if abs(dyaw)>=.002 or abs(twist.angular.z)>=.002 or np.linalg.norm(measured_v)>.006:
                raise ValueError('Phase 2 measured base yaw/speed envelope')
            planned=world_to_local_xy(self.base_displacement,self.base_home[2]+self.p('arm_world_odom_yaw_offset_rad'))
            progress=float(offset[:2]@distance/length**2);rate=float(velocity[:2]@distance/length**2)
            base_ref=planned*progress;base_ref_v=planned*rate
            if position_error_exceeded(np.linalg.norm(delta-base_ref),self.p('position_tracking_tolerance_m')):raise ValueError('Phase 2 measured base path error exceeds position tolerance')
            c,s=np.cos(dyaw),np.sin(dyaw);r=np.array([[c,s,0.],[-s,c,0.],[0.,0.,1.]])
            rotation=r@self.rotation_home
            target,residual=split_target(self.origin,offset,velocity,delta,self.base_velocity_filtered,dyaw,twist.angular.z)
            future_target,_=split_target(self.origin,ahead,velocity,delta+(r[:2,:2].T@self.base_velocity_filtered)*.08,
                self.base_velocity_filtered,dyaw+twist.angular.z*.08,twist.angular.z)
            q=self.q_actual();actual,sensor=self.model.frames(q)
            track=float(np.linalg.norm(actual-target));orientation=float(np.linalg.norm(rotation_error(rotation,sensor[:3,:3])))
            if position_error_exceeded(track,self.p('position_tracking_tolerance_m')) or orientation>.01:raise ValueError('Phase 2 measured EE tracking/orientation envelope')
            desired=solve_xy_pose(self.model,q,target,rotation)
            future=solve_xy_pose(self.model,desired,future_target,rotation)
            qdot=xy_pose_velocity(self.model,desired,residual)
            knots=np.vstack((desired+self.tau*qdot,future+self.tau*qdot));cap=self.p('arm_joint_speed_rad_s')
            if np.max(abs(qdot))>cap or np.any(knots<=self.model.lower+.01) or np.any(knots>=self.model.upper-.01):
                raise ValueError('Phase 2 arm velocity/position envelope')
            dt=.004 if self.previous_stamp is None else self.sim-self.previous_stamp
            if dt==0:return self.last_base_request.copy()
            if not 0<dt<=.05:raise ValueError('Phase 2 dt abnormal')
            if self.previous_stamp is not None:
                if np.max(abs(knots-self.previous_knots))/dt>cap+1e-6:raise ValueError('Phase 2 trajectory knot rate')
                if np.max(abs(qdot-self.previous_qdot))/dt>self.p('arm_joint_acceleration_rad_s2')+1e-6:
                    raise ValueError('Phase 2 arm acceleration envelope')
            msg=JointTrajectory(joint_names=list(self.model.names))
            header,first,end=trajectory_times(self.sim,.004,.08,self.p('arm_trajectory_start_delay_s'))
            msg.header.stamp=Time(seconds=header).to_msg();msg.header.frame_id='leader/base_footprint'
            for knot,seconds in zip(knots,(first,end)):
                msg.points.append(JointTrajectoryPoint(positions=knot.tolist(),time_from_start=Duration(nanosec=round(seconds*1e9))))
            self.publish_command(self.arm_pub,msg)
            self.previous_stamp,self.previous_knots,self.previous_qdot=self.sim,knots,qdot.copy()
            metric=world_to_local_xy(base_ref_v+self.p('position_gain_s_inv')*(base_ref-delta),dyaw)
            metric*=min(1.,self.p('leader_base_speed_m_s')/max(np.linalg.norm(metric),1e-15))
            previous_metric=self.last_base_request[:2]*self.odom_scale
            change=metric-previous_metric
            metric=previous_metric+change*min(1.,self.p('acceleration_m_s2')*dt/max(np.linalg.norm(change),1e-15))
            raw=metric/self.odom_scale
            raw*=min(1.,.005/max(np.linalg.norm(raw),1e-15))
            base_command=np.r_[raw,0.]
            if self.sim-start>=total and position_error_within(np.linalg.norm(delta-planned),self.p('position_tracking_tolerance_m')):base_command[:]=0.
            if not self.motion_done and self.sim-start>=total+self.p('arm_hold_after_s') and position_error_within(track,self.p('position_tracking_tolerance_m')) and position_error_within(np.linalg.norm(delta-planned),self.p('position_tracking_tolerance_m')):
                self.completed+=1;self.state='READY';self.motion_done=True
            if not self.motion_done and self.sim-start>total+self.p('arm_hold_after_s')+3:
                raise ValueError('Phase 2 measured base/EE arrival timeout')
            self.last_base_request=base_command.copy()
            self.arm_debug.publish(String(data=json.dumps({'mode':'LEADER_BASE_ARM_XY','phase':2,
                'p_target_m':target.tolist(),'p_actual_m':actual.tolist(),'p_home_m':self.origin.tolist(),
                'q_actual_rad':q.tolist(),'q_cmd_rad':knots[-1].tolist(),'qdot_rad_s':qdot.tolist(),
                'base_delta_initial_m':delta.tolist(),'base_reference_initial_m':base_ref.tolist(),
                'base_raw_command_xy_m_s':base_command[:2].tolist(),'base_metric_velocity_body_m_s':measured_v.tolist(),
                'base_filtered_velocity_body_m_s':self.base_velocity_filtered.tolist(),
                'ee_reference_velocity_initial_m_s':velocity.tolist(),'arm_residual_velocity_body_m_s':residual.tolist(),
                'base_yaw_delta_rad':dyaw,'base_measured_yaw_rate_rad_s':float(twist.angular.z),
                'ee_tracking_error_m':track,'orientation_error_rad':orientation,
                'position_tracking_tolerance_m':self.p('position_tracking_tolerance_m'),
                'preflight_wall_s':self.preflight_wall_s,'odom_source_stamp_s':odom_stamp,'sim_time':self.sim})))
            return base_command
        except (ValueError,np.linalg.LinAlgError) as exc:
            self.trip(str(exc));return np.zeros(3)

    def publish_command(self,publisher,message):
        # Bypass only the Phase 1 permanent leader zero override. All existing
        # transport, safety gate and actuator interlock checks remain in use.
        TransportEndpoint.publish_command(self,publisher,message)

    def tick(self):
        if self.latched:self.finish_preflight()
        TransportEndpoint.tick(self)
        if not self.was_enabled or self.latched or not self.permit:
            msg=TwistStamped();msg.header.stamp=Time(seconds=self.sim).to_msg()
            msg.header.frame_id='leader/base_footprint';self.publish_command(self.base_pub,msg)


def main(args=None):
    rclpy.init(args=args);node=LeaderXYSplit()
    try:rclpy.spin(node)
    finally:
        node.preflight_executor.shutdown(wait=False,cancel_futures=True)
        node.destroy_node();rclpy.try_shutdown()
