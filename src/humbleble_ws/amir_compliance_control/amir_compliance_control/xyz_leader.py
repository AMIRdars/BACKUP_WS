"""Opt-in leader X/Z trajectory; inherited sole base writer stays zero."""
import json
import time
from concurrent.futures import ProcessPoolExecutor
from concurrent.futures.process import BrokenProcessPool
from multiprocessing import get_context
from pathlib import Path
import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import TwistStamped
from rclpy.time import Time
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from .transport import TransportEndpoint
from .tracking_tolerance import (POSITION_TRACKING_TOLERANCE_M, position_tolerance,
                                 position_error_exceeded, position_error_within)
from .safety import stamp
from .wrench import finite
from .admittance import rotation_error
from .arm_translation import reference
from .arm_xy import xy_reference, solve_xy_pose, xy_pose_velocity, verify_xy_branch, world_to_local_xy
from .stroke_kinematics import solve_stroke_pose,stroke_pose_velocity,verify_stroke_branch
from .arm_servo_response import validate_response
from .arm_trajectory_bounds import trajectory_times


from .arm_only_leader import ArmOnlyLeader


def xyz_reference(t,displacement,speed,acceleration):
    displacement=finite(displacement,(3,));length=float(np.linalg.norm(displacement))
    x,v,total=reference(t,length,speed,acceleration)
    return displacement*x/length,displacement*v/length,total


def xyz_ramped_reference(t,displacement,speed,acceleration):
    """Quintic velocity ramps and cruise, within the existing v/a envelope."""
    d=finite(displacement,(3,));length=float(np.linalg.norm(d))
    if length<=0 or not all(np.isfinite(x) and x>0 for x in [speed,acceleration]) or not np.isfinite(t):
        raise ValueError('finite positive ramped XYZ profile required')
    v=min(speed,float(np.sqrt(length*acceleration/1.875)))
    ramp=1.875*v/acceleration;cruise=max(0.,length/v-ramp);total=2*ramp+cruise
    s=lambda u:10*u**3-15*u**4+6*u**5
    integral=lambda u:2.5*u**4-3*u**5+u**6
    if t<=0:x=velocity=0.
    elif t>=total:x=length;velocity=0.
    elif t<ramp:
        u=t/ramp;x=v*ramp*integral(u);velocity=v*s(u)
    elif t<ramp+cruise:x=.5*v*ramp+v*(t-ramp);velocity=v
    else:
        u=(t-ramp-cruise)/ramp;x=.5*v*ramp+v*cruise+v*ramp*(u-integral(u));velocity=v*(1-s(u))
    return d*x/length,d*velocity/length,total


def xyz_pose_velocity(model,q,velocity):
    weight=np.array([1.,1.,1.,.1,.1,.1])
    return np.linalg.lstsq(model.jacobian(q)*weight[:,None],np.r_[velocity,0.,0.,0.]*weight,rcond=None)[0]


def verify_xyz_branch(model,q,origin,rotation,displacement):
    for fraction in np.linspace(0,1,21):
        q=solve_stroke_pose(model,q,origin+displacement*fraction,rotation)


def verify_xyz_branch_from_xml(xml,q,origin,rotation,displacement):
    # Return-leg preflight runs while the live node keeps publishing its top
    # hold. Build the worker's FK cache from immutable XML, not live cache data.
    from .wrench import LocalModel
    model=LocalModel(xml);model.enable_cache(True)
    verify_xyz_branch(model,q,origin,rotation,displacement)


class XYZLeader(ArmOnlyLeader):
    def __init__(self,**kwargs):
        super().__init__(**kwargs)
        self.xy_enabled=True  # vector-valued completion/preflight bookkeeping
        self.preflight_xml=Path(self.p('urdf_file')).read_text()
        self.declare_parameter('z_return_ramp_enabled',False)
        self.declare_parameter('z_ascent_ramp_enabled',False)
        self.declare_parameter('z_return_speed_m_s',.001)
        self.declare_parameter('z_first_leg_downward',False)

    def path_reference(self,t,displacement):
        sign=-1 if self.p('z_first_leg_downward') else 1
        returning=self.p('z_return_ramp_enabled') and displacement[2]*sign<0
        ascending=(self.p('z_ascent_ramp_enabled') and displacement[2]*sign>0
                   and np.linalg.norm(displacement[:2])<1e-12)
        profile=xyz_ramped_reference if returning or ascending else xyz_reference
        speed=min(self.motion_speed,self.p('z_return_speed_m_s')) if returning else self.motion_speed
        return profile(t,displacement,speed,self.p('arm_acceleration_m_s2'))

    def goal(self,msg):
        xy_enabled=getattr(self,'xy_enabled',False)
        try:
            if (self.state!='READY' or (self.motion is not None and not self.motion_done)
                    or self.pending_motion is not None or not self.homed or not self.local_health()[0]):
                raise ValueError('arm trajectory requires completed prior motion and local homed READY state')
            value=finite([msg.vector.x,msg.vector.y,msg.vector.z],(3,))
            if (msg.header.frame_id!='leader/base_footprint' or abs(value[1])>1e-12
                    or not 0<np.linalg.norm(value)<=self.p('max_distance_m')+1e-12):
                raise ValueError('bounded local X/Z arm translation required')
            displacement=value.copy()
            if stamp(msg)<=self.last_goal_stamp or not -.02<=self.sim-stamp(msg)<=self.p('timeout_s'):
                raise ValueError('fresh monotonic arm goal required')
            q=self.q_actual();origin,sensor=self.model.frames(q)
            rotation=sensor[:3,:3].copy()
            # A completed stroke keeps holding its endpoint while the reverse
            # branch is checked. Never change the active origin during that
            # asynchronous check or a rejected goal could move the held arm.
            base_home=self.base_pose() if self.base_home is None else self.base_home.copy()
            # Verify the full branch before accepting a motion, never move a
            # base to recover an unreachable five-joint arm pose.
            # A full 31-pose check can exceed the 150ms receive watchdog.
            # The worker uses only immutable model data and copied local state;
            # acceptance remains on the ROS thread after fresh health checks.
            future=self.preflight_executor.submit(verify_xyz_branch_from_xml,self.preflight_xml,q.copy(),
                origin.copy(),rotation.copy(),self.preflight_displacement(displacement))
            self.pending_motion=(future,time.monotonic(),displacement,stamp(msg),q.copy(),
                                 origin.copy(),rotation.copy(),base_home)
        except (ValueError,np.linalg.LinAlgError,BrokenProcessPool) as exc:
            self.rejected+=1;self.last_rejection=str(exc)

    def base_request(self,command):
        xy_enabled=getattr(self,'xy_enabled',False)
        self.finish_preflight()
        if self.motion is None or self.latched:
            return np.zeros(3)
        try:
            drift=self.base_pose()-self.base_home
            drift[2]=np.arctan2(np.sin(drift[2]),np.cos(drift[2]))
            twist=self.encoder.twist.twist
            if np.linalg.norm(drift[:2])>=.001 or abs(drift[2])>=.002 or max(
                    abs(twist.linear.x),abs(twist.linear.y),abs(twist.angular.z))>=.001:
                raise ValueError('leader ARM_ONLY measured base drift/speed')
            start,distance=self.motion
            if xy_enabled:
                offset,velocity,total=self.path_reference(self.sim-start,distance)
                end_offset=distance.copy()
            else:
                x,v,total=reference(self.sim-start,distance,self.motion_speed,self.p('arm_acceleration_m_s2'))
                offset,velocity,end_offset=np.array([x,0.,0.]),np.array([v,0.,0.]),np.array([distance,0.,0.])
            q=self.q_actual();actual,sensor=self.model.frames(q)
            target=self.origin+offset
            if position_error_exceeded(np.linalg.norm(actual-target),self.p('position_tracking_tolerance_m')) or np.linalg.norm(rotation_error(sensor[:3,:3],self.rotation_home))>.01:
                raise ValueError('leader arm-only measured tracking/orientation')
            solver=solve_stroke_pose
            desired=solver(self.model,q,target,self.rotation_home)
            if xy_enabled:
                ahead,_,_=self.path_reference(self.sim-start+.08,distance)
            else:
                ahead_x,_,_=reference(self.sim-start+.08,distance,self.motion_speed,self.p('arm_acceleration_m_s2'))
                ahead=np.array([ahead_x,0.,0.])
            future=solver(self.model,desired,self.origin+ahead,self.rotation_home)
            # Pose IK accepts a 1um residual. Differencing two independently
            # accepted solves turns that tolerance into spurious acceleration
            # at small velocities. Differentiate the same constrained path.
            qdot=xyz_pose_velocity(self.model,desired,velocity) if xy_enabled else stroke_pose_velocity(self.model,desired,velocity[0])
            knots=np.vstack((desired+self.tau*qdot,future+self.tau*qdot))
            joint_speed=self.p('arm_joint_speed_rad_s')
            if np.max(abs(qdot))>joint_speed or np.any(knots<=self.model.lower+.01) or np.any(knots>=self.model.upper-.01):
                raise ValueError('leader arm-only joint speed/position bound')
            if self.previous_stamp is not None:
                dt=self.sim-self.previous_stamp
                if dt==0:return np.zeros(3)
                if not 0<dt<=.05:raise ValueError('leader arm-only dt abnormal')
                if np.max(abs(knots-self.previous_knots))/dt>joint_speed+1e-6:
                    raise ValueError('leader arm-only trajectory knot rate')
                if np.max(abs(qdot-self.previous_qdot))/dt>self.p('arm_joint_acceleration_rad_s2')+1e-6:
                    raise ValueError('leader arm-only joint acceleration experiment bound')
            msg=JointTrajectory(joint_names=list(self.model.names))
            delay=self.p('arm_trajectory_start_delay_s')
            # At higher speeds a compensated servo reference is not reachable
            # in one 4ms tick. Give BOTH knots actual future times. Keep the
            # unchanged gate's q_actual -> first-point URDF rate validation;
            # do not backdate a larger duration while retaining a "now" knot.
            header,first,end=trajectory_times(self.sim,.004,.08,delay)
            msg.header.stamp=Time(seconds=header).to_msg()
            msg.header.frame_id='leader/base_footprint'
            for knot,seconds in zip(knots,(first,end)):
                point=JointTrajectoryPoint(positions=knot.tolist())
                point.time_from_start=Duration(sec=0,nanosec=round(seconds*1e9));msg.points.append(point)
            self.publish_command(self.arm_pub,msg)
            self.previous_stamp,self.previous_knots=self.sim,knots
            self.previous_qdot=qdot.copy()
            if (not self.motion_done and self.sim-start>=total+self.p('arm_hold_after_s')
                    and position_error_within(np.linalg.norm(actual-(self.origin+end_offset)),self.p('position_tracking_tolerance_m'))):
                self.completed+=1;self.state='READY';self.motion_done=True
            if not self.motion_done and self.sim-start>total+self.p('arm_hold_after_s')+3:
                raise ValueError('leader arm-only measured arrival timeout')
            self.arm_debug.publish(String(data=json.dumps({'mode':'LEADER_ARM_ONLY','p_target_m':target.tolist(),
                'position_tracking_tolerance_m':self.p('position_tracking_tolerance_m'),
                'p_actual_m':actual.tolist(),'p_home_m':self.origin.tolist(),'q_actual_rad':q.tolist(),
                'q_cmd_rad':knots[-1].tolist(),'qdot_rad_s':qdot.tolist(),'base_drift_xy_yaw':drift.tolist(),
                'preflight_wall_s':self.preflight_wall_s,
                'joint_speed_policy_rad_s':joint_speed,
                'joint_acceleration_policy_rad_s2':self.p('arm_joint_acceleration_rad_s2'),
                'trajectory_start_delay_s':delay,
                'stroke_speed_m_s':self.motion_speed,
                'arm_reference_velocity_m_s':float(np.linalg.norm(velocity)) if xy_enabled else float(velocity[0]),
                'arm_reference_velocity_xyz_m_s':velocity.tolist(),
                'xyz_position_task':True,
                'orientation_residual_rad':rotation_error(self.rotation_home,sensor[:3,:3]).tolist(),
                'sim_time':self.sim})))
        except (ValueError,np.linalg.LinAlgError) as exc:
            self.trip(str(exc))
        return np.zeros(3)



def main(args=None):
    rclpy.init(args=args);node=XYZLeader()
    try:rclpy.spin(node)
    finally:
        node.preflight_executor.shutdown(wait=False,cancel_futures=True)
        node.destroy_node();rclpy.try_shutdown()
