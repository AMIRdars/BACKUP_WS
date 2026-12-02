"""Phase 3 sole follower writer; own F/T + joints + measured wheel odometry."""
import json
from pathlib import Path
import numpy as np
import rclpy
from .strict_arm_only import StrictArmOnly
from .transport import TransportEndpoint
from .phase3_envelope import travel_envelope
from .arm_first_base import BaseAssist
from .force_deadband import StationaryForceDeadband
from .arm_xy import world_to_local_xy
from .xy_base_split import validate_xy_calibration,split_target


class ArmFirstFollower(StrictArmOnly):
    base_assist_capable=True

    def __init__(self,**kwargs):
        super().__init__(defer_policy_lock=True,**kwargs)
        self.declare_parameter('phase3_extended_travel',False)
        envelope=travel_envelope(self.p('phase3_extended_travel'))
        if self.p('phase3_extended_travel') and self.deadband_calibrator is not None:
            self.deadband_calibrator=StationaryForceDeadband(both_axes=True)
        for key,value in {'arm_deviation_on_m':.04,'arm_deviation_off_m':.02,
                'base_condition_persistence_s':.2,'base_assist_gain_s_inv':.4,
                'base_assist_speed_m_s':.005,'base_assist_acceleration_m_s2':.01,
                'base_assist_lateral_gain_s_inv':2.,
                'base_travel_stop_m':.55,'follower_xy_odometry_calibration_file':''}.items():
            self.declare_parameter(key,value)
        self.assist=BaseAssist(*(self.p(k) for k in ('arm_deviation_on_m','arm_deviation_off_m',
            'base_condition_persistence_s','base_assist_gain_s_inv','base_assist_speed_m_s','base_assist_acceleration_m_s2')),
            lateral_gain=self.p('base_assist_lateral_gain_s_inv'),lateral_primary=True)
        if not .05<=self.p('base_travel_stop_m')<=envelope['base_travel_stop_m']:raise ValueError('bounded own base travel policy required')
        cert=json.loads(Path(self.p('follower_xy_odometry_calibration_file')).read_text())
        self.odom_scale=validate_xy_calibration(cert,Path(self.p('urdf_file')).parent,robot='follower')
        self.role='ARM_FIRST_BASE';self.base_request_value=np.zeros(3)
        self.velocity_filtered=np.zeros(2);self.velocity_stamp=None;self.stationary_anchor=None
        self.lock_policy()

    def local_health(self):
        good,reason=TransportEndpoint.local_health(self)
        if good and self.p('actuator_ack_required') and (
                self.gate.get('base_zero_only') is not False or self.actuator.get('base_zero_only') is not False
                or self.actuator.get('request_writer_name')!=self.get_name()):
            return False,'Phase 3 sole writer / mobile-base permission required'
        return good,reason

    def publish_command(self,publisher,message):
        if publisher is self.base_pub:self.zero_sent=True
        TransportEndpoint.publish_command(self,publisher,message)

    def base_request(self,command):
        if self.core is None or self.latched or self.state!='TRANSPORT':return np.zeros(3)
        return self.base_request_value.copy()

    def enable(self,request,response):
        response=super().enable(request,response)
        if response.success:
            self.assist.reset();self.base_request_value[:]=0.;self.stationary_anchor=self.base_pose().copy()
            self.velocity_stamp=None;self.velocity_filtered[:]=0.
            response.message='ARM_FIRST_BASE home latched; X arm first, Y local-force base primary'
        return response

    def control_force(self):
        value=super().control_force()
        if self.base_home is None:return value
        yaw=self.base_pose()[2]-self.base_home[2]
        return world_to_local_xy(value,-yaw)  # current body -> latched initial body

    def check_base_motion(self,drift,twist):
        velocity=np.array([twist.linear.x,twist.linear.y])*self.odom_scale
        if (np.linalg.norm(drift[:2]*self.odom_scale)>=self.p('base_travel_stop_m')
                or abs(drift[2])>=self.p('base_yaw_drift_stop_rad') or abs(twist.angular.z)>=.002
                or np.linalg.norm(velocity)>=.006):
            raise ValueError('Phase 3 own base travel/yaw/speed envelope')
        if self.assist.state=='ARM_PRIORITY':
            if self.stationary_anchor is None:self.stationary_anchor=self.base_pose().copy()
            local_drift=world_to_local_xy((self.base_pose()[:2]-self.stationary_anchor[:2])*self.odom_scale, self.stationary_anchor[2])
            # In the revised allocation ARM_PRIORITY refers to X. Y is
            # intentionally mobile from local F/T, even before X assistance.
            drift_value=abs(local_drift[0]) if self.assist.lateral_primary else np.linalg.norm(local_drift)
            speed_value=abs(velocity[0]) if self.assist.lateral_primary else np.linalg.norm(velocity)
            if drift_value>=self.p('base_drift_stop_m') or speed_value>=.001:
                raise ValueError('Phase 3 ARM_PRIORITY measured base drift/speed')

    def test_guard_inputs(self,q,drift):
        fault=self.test_fault_pending
        drift=super().test_guard_inputs(q,drift)
        if fault=='base_drift':
            drift=drift.copy();drift[0]=1.01*self.p('base_travel_stop_m')/self.odom_scale[0]
        return drift

    def check_arm_corridor(self,actual):
        if abs(actual[0]-self.reference[0])>=.05 or abs(actual[1]-self.reference[1])>=.0015:
            raise ValueError('Phase 3 measured arm outside verified local corridor')

    def arm_reference_motion(self,actual,displacement,dt):
        ArmFirstFollower.check_arm_corridor(self,actual)
        pose=self.base_pose();yaw=float(np.arctan2(np.sin(pose[2]-self.base_home[2]),np.cos(pose[2]-self.base_home[2])))
        delta=world_to_local_xy((pose[:2]-self.base_home[:2])*self.odom_scale,self.base_home[2])
        twist=self.encoder.twist.twist;measured=np.array([twist.linear.x,twist.linear.y])*self.odom_scale
        s=self.encoder.header.stamp;stamp=s.sec+s.nanosec*1e-9
        if self.velocity_stamp is None:self.velocity_filtered=measured.copy()
        elif stamp>self.velocity_stamp:self.velocity_filtered+=(1-np.exp(-2*np.pi*8*(stamp-self.velocity_stamp)))*(measured-self.velocity_filtered)
        self.velocity_stamp=stamp
        reference_velocity=getattr(self,'control_reference_velocity',self.core.v)
        target,residual=split_target(self.reference,np.r_[displacement,0.],np.r_[reference_velocity,0.],
            delta,self.velocity_filtered,yaw,twist.angular.z)
        # split_target's residual already subtracts measured base motion.
        # Add it back ONLY for allocating the desired EE Y velocity to the
        # base; arm DLS below continues to subtract MEASURED base velocity.
        task_velocity=residual[:2]+self.velocity_filtered+self.p('tracking_gain_s_inv')*(target[:2]-actual[:2])
        before=self.assist.state
        metric=self.assist.step(actual[:2]-self.reference[:2],dt,lateral_task_velocity=float(task_velocity[1]))
        raw=metric/self.odom_scale
        if self.assist.lateral_primary:
            raw[1]=np.clip(raw[1],-.001,.001)
            raw[0]=np.clip(raw[0],-np.sqrt(max(0.,.005**2-raw[1]**2)),np.sqrt(max(0.,.005**2-raw[1]**2)))
        else:raw*=min(1.,.005/max(np.linalg.norm(raw),1e-15))
        self.base_request_value=np.r_[raw,0.]
        if before!='ARM_PRIORITY' and self.assist.state=='ARM_PRIORITY':self.stationary_anchor=pose.copy()
        self.motion_debug={'assist_state':self.assist.state,'assist_stopping':self.assist.stopping,
            'lateral_base_primary':True,'lateral_task_velocity_body_m_s':float(task_velocity[1]),
            'base_allocation_version':2,
            'lateral_base_speed_cap_m_s':self.assist.lateral_speed,
            'tracking_gain_s_inv':self.p('tracking_gain_s_inv'),
            'allocation':'X arm-first with own-FK hysteresis; Y base-primary from own F/T task velocity',
            'assist_pending_s':self.assist.pending,'assist_transitions':self.assist.transitions,
            'arm_deviation_on_m':self.assist.on,'arm_deviation_off_m':self.assist.off,
            'lateral_deviation_on_m':self.assist.lateral_on,'lateral_deviation_off_m':self.assist.lateral_off,
            'base_assist_gain_xy_s_inv':[self.assist.gain,self.assist.lateral_gain],
            'base_delta_initial_m':delta.tolist(),'base_yaw_delta_rad':yaw,
            'base_metric_velocity_body_m_s':measured.tolist(),'base_filtered_velocity_body_m_s':self.velocity_filtered.tolist(),
            'base_measured_yaw_rate_rad_s':float(twist.angular.z),'base_raw_request_m_s':self.base_request_value.tolist(),
            'ee_reference_velocity_initial_m_s':reference_velocity.tolist(),
            'arm_residual_velocity_body_m_s':residual[:2].tolist(),'odom_source_stamp_s':stamp,
            'reference_frame':'latched initial follower base; transformed to current base using own odom'}
        return target[:2],residual[:2]

    def trip(self,reason):
        if hasattr(self,'assist'):self.assist.reset();self.base_request_value[:]=0.
        super().trip(reason)

    def controller_debug(self):
        return {'mode':'ARM_FIRST_BASE','enable_base_assist':True,
            'phase_mode':'SAFE_STOP' if self.latched or self.state=='SAFE_STOP' else
                         self.assist.state if self.core is not None else 'INIT',
            'base_cmd':self.base_request_value.tolist() if self.core is not None else [0.,0.,0.]}


def main(args=None):
    rclpy.init(args=args);node=ArmFirstFollower()
    try:rclpy.spin(node)
    finally:node.destroy_node();rclpy.try_shutdown()
