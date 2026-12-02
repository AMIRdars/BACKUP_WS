"""Opt-in XYZ follower. Existing XY controller implementation stays intact."""
import json
import time
from collections import deque
from concurrent.futures import ProcessPoolExecutor
from multiprocessing import get_context
from pathlib import Path
import numpy as np
import rclpy
from geometry_msgs.msg import TwistStamped, WrenchStamped
from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from .arm_trajectory_bounds import streaming_knots, trajectory_times
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import Trigger
from .strict_arm_only import StrictArmOnly
from .transport import TransportEndpoint
from .admittance import rotation_error
from .grasp_geometry import quaternion_matrix
from .sensor_coherence import local_sensor_qos
from .vertical_admittance import VerticalAdmittance
from .vertical_base_assist import VerticalBaseAssist
from .xyz_kinematics import xyz_velocity_dls, compensated_arm_velocity, reach_candidates_from_xml, orientation_deviation
from .xy_base_split import validate_xy_calibration


class XYZFollower(StrictArmOnly):
    def __init__(self,**kwargs):
        super().__init__(defer_policy_lock=True,**kwargs)
        settings={'z_mass_kg':2.,'z_damping_ns_m':50.,'z_force_deadband_n':.5,
            'z_speed_m_s':.02,'z_acceleration_m_s2':.05,'z_offset_limit_m':.03,
            'z_position_gain_s_inv':1.,'z_x_follow_enabled':False,'z_force_rate_limit_n_s':0.,
            'z_force_direction_confirmation':False,
            'z_reach_dry_run':False,'z_base_assist_enabled':False,
            'z_reach_limited_upward_reference':False,
            'z_reach_limited_downward_reference':False,
            'z_shared_collision_monitor':False,'z_margin_on_m':.015,'z_margin_off_m':.030,
            'z_reach_probe_step_m':.005,'z_reach_probe_max_m':.06,
            'z_base_step_m':.005,'z_base_speed_m_s':.001,'z_base_acceleration_m_s2':.005,
            'z_base_travel_m':.02,'follower_xy_odometry_calibration_file':''}
        for k,v in settings.items():self.declare_parameter(k,v)
        self.z_core=VerticalAdmittance(*(self.p(k) for k in ['z_mass_kg','z_damping_ns_m','z_force_deadband_n',
            'z_speed_m_s','z_acceleration_m_s2','z_offset_limit_m']),
            force_rate_limit=self.p('z_force_rate_limit_n_s'),
            confirm_direction=self.p('z_force_direction_confirmation'))
        self.assist=VerticalBaseAssist(on=self.p('z_margin_on_m'),off=self.p('z_margin_off_m'),
            speed=self.p('z_base_speed_m_s'),acceleration=self.p('z_base_acceleration_m_s2'))
        if self.p('z_base_assist_enabled')!=self.base_assist_capable:
            raise ValueError('explicit Z base-assist node/permission mismatch')
        if self.base_assist_capable and not self.p('z_shared_collision_monitor'):
            raise ValueError('Z mobile simulation requires the shared collision/stop observer')
        if self.p('z_reach_limited_upward_reference') and not self.base_assist_capable:
            raise ValueError('expanded Z reference requires the explicit reach-guarded mobile experiment')
        if self.p('z_reach_limited_downward_reference') and (not self.base_assist_capable or self.p('z_reach_limited_upward_reference')):
            raise ValueError('downward reference requires its separate reach-guarded mobile experiment')
        if not 0<self.p('z_position_gain_s_inv')<=4 or not 0<self.p('z_base_travel_m')<=.02:
            raise ValueError('bounded Z feedback/travel required')
        self.odom_scale=np.ones(2)
        if self.base_assist_capable:
            file=Path(self.p('follower_xy_odometry_calibration_file'))
            self.odom_scale=validate_xy_calibration(json.loads(file.read_text()),Path(self.p('urdf_file')).parent,robot='follower')
        self.z_window=deque(maxlen=100);self.raw_force=None;self.raw_stamp=None
        self.raw_sub=self.create_subscription(WrenchStamped,'wrench_at_grasp_raw',self.raw_wrench,local_sensor_qos(self.source_watchdog))
        if self.raw_sub.topic_name!='/follower/wrench_at_grasp_raw':raise ValueError('XYZ raw force must remain local')
        self.base_value=np.zeros(3);self.z_last_control=0.;self.z_reference_force=None
        self.stationary_anchor=None
        self.reach_executor=None;self.reach_pending=None;self.reach=None;self.reach_started=-float('inf')
        self.reach_model_xml=Path(self.p('urdf_file')).read_text()
        if self.p('z_reach_dry_run') or self.base_assist_capable:
            self.reach_executor=ProcessPoolExecutor(max_workers=1,mp_context=get_context('spawn'))
        self.shared_stop=self.create_client(Trigger,'/transport/safety/stop')
        self.shared_stop_requested=False
        self.lock_policy()

    def raw_wrench(self,msg):
        if msg.header.frame_id!='follower/grasp_aligned':return
        self.raw_force=np.array([msg.wrench.force.x,msg.wrench.force.y,msg.wrench.force.z])
        self.raw_stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9

    def filtered(self,msg):
        super().filtered(msg)
        if hasattr(self,'z_window') and self.core is None and self.last_wrench is not None:
            self.z_window.append(self.last_wrench[:3].copy())

    def odom_rotation(self):
        q=self.encoder.pose.pose.orientation
        r=quaternion_matrix([q.x,q.y,q.z,q.w])
        if np.linalg.norm(r[:,2]-[0.,0.,1.])>.002:raise ValueError('XYZ flat-floor roll/pitch guard')
        return r

    def task_pose(self,actual):
        p=self.encoder.pose.pose.position
        # The audited wheel-odom scale is applied only to horizontal travel.
        origin=np.array([p.x*self.odom_scale[0],p.y*self.odom_scale[1],p.z])
        r=self.odom_rotation()
        return origin+r@actual,r,origin

    def dls(self,q,v):
        return_value,info=xyz_velocity_dls(self.model,q,np.r_[v,0.] if len(v)==2 else v,
            damping=self.p('dls_damping_m'),singular_stop=self.p('singular_stop_m'),
            margin=self.p('joint_margin_rad'),speed=self.p('joint_request_speed_rad_s'))
        return return_value,info['sigma_xyz_m'],info['joint_margin_rad'],info['damping_m']

    def local_health(self):
        if not self.base_assist_capable:return super().local_health()
        good,reason=TransportEndpoint.local_health(self)
        if good and self.p('actuator_ack_required') and (self.gate.get('base_zero_only') is not False
                or self.actuator.get('base_zero_only') is not False
                or self.actuator.get('request_writer_name')!=self.get_name()):
            return False,'XYZ mobile single writer permission required'
        return good,reason

    def publish_command(self,publisher,msg):
        if self.base_assist_capable:
            if publisher is self.base_pub:self.zero_sent=True
            TransportEndpoint.publish_command(self,publisher,msg)
        else:super().publish_command(publisher,msg)

    def base_request(self,command):
        return self.base_value.copy() if self.core is not None and not self.latched else np.zeros(3)

    def enable(self,request,response):
        if len(self.z_window)<100 or self.raw_stamp is None or not -.02<=self.sim-self.raw_stamp<=.05:
            response.success=False;response.message='100 stationary tared force samples and fresh raw F/T required';return response
        try:
            if not np.all(np.isfinite(self.raw_force)):raise ValueError('nonfinite raw F/T')
            actual,_=self.model.frames(self.measured_q())
            home,rotation,_=self.task_pose(actual)
            bias=np.mean(self.z_window,axis=0)
        except (ValueError,KeyError) as exc:
            response.success=False;response.message=str(exc);return response
        response=super().enable(request,response)
        if response.success:
            self.task_home,self.rotation_initial=home,rotation
            self.z_bias=bias
            self.z_reference_force=float((self.rotation_initial@self.raw_force)[2])
            self.z_core.x=self.z_core.v=self.z_core.drive_force=0.;self.z_last_control=0.
            self.z_core.direction=0;self.z_core.reversal_time=0.
            self.z_core.established_direction=0;self.z_core.reversal_anchor=0.
            self.z_core.set_reachable_bounds(-self.p('z_offset_limit_m'),self.p('z_offset_limit_m'))
            self.assist=VerticalBaseAssist(on=self.p('z_margin_on_m'),off=self.p('z_margin_off_m'),
                speed=self.p('z_base_speed_m_s'),acceleration=self.p('z_base_acceleration_m_s2'))
            if self.reach_pending is not None:self.reach_pending[0].cancel()
            self.reach=self.reach_pending=None;self.reach_started=-float('inf')
            self.stationary_anchor=self.base_pose().copy()
            self.base_value[:]=0.;self.shared_stop_requested=False
            response.message='XYZ home and static Fz equilibrium latched once; Kz=0'
        return response

    def request_stop(self,reason):
        if not self.shared_stop_requested and self.shared_stop.service_is_ready():
            self.shared_stop.call_async(Trigger.Request());self.shared_stop_requested=True
        self.trip(reason)

    def trip(self,reason):
        if hasattr(self,'z_core'):self.z_core.freeze();self.base_value[:]=0.
        super().trip(reason)

    def update_reach(self,q,target_body,orientation,dt,direction):
        if self.reach_executor is None:return {}
        if self.reach_pending is not None and self.reach_pending[0].done():
            future,source,target=self.reach_pending;self.reach_pending=None
            try:candidates=future.result()
            except Exception as exc:raise ValueError('Z reach worker failed: '+str(exc)) from exc
            self.reach=(source,candidates,target)
        if self.reach_pending is None and self.sim-self.reach_started>=.5:
            future=self.reach_executor.submit(reach_candidates_from_xml,self.reach_model_xml,q.copy(),target_body.copy(),orientation.copy(),
                step=self.p('z_reach_probe_step_m'),max_height=self.p('z_reach_probe_max_m'),base_step=self.p('z_base_step_m'))
            self.reach_started=self.sim;self.reach_pending=(future,self.sim,target_body.copy())
        if self.reach is None:
            if self.base_assist_capable and self.sim-self.reach_started>1.:
                raise ValueError('XYZ reach worker not ready')
            return {'reach_pending':True}
        source,stored,target_snapshot=self.reach
        uncertainty=float(np.linalg.norm(target_body-target_snapshot))
        # Recompute this conservative deduction on every control cycle while
        # waiting for a new result, not only on the result's arrival cycle.
        candidates=[{**c,**({key:max(0.,c[key]-uncertainty) for key in ['h_up_m','h_down_m']} if c['valid'] else {})} for c in stored]
        if self.sim-source>1.:
            if self.base_assist_capable:raise ValueError('XYZ reach estimate stale; hold base and stop')
            return {'reach_stale':True}
        twist=self.encoder.twist.twist
        travel=float(np.linalg.norm((self.base_pose()[:2]-self.base_home[:2])*self.odom_scale))
        measured_speed=float(np.linalg.norm([twist.linear.x*self.odom_scale[0],twist.linear.y*self.odom_scale[1]]))
        decision=self.assist.step(candidates,direction,dt,enabled=self.base_assist_capable,
            collision_permit=self.p('z_shared_collision_monitor') and self.permit,
            travel_remaining_m=max(0.,self.p('z_base_travel_m')-travel) if self.base_assist_capable else None,
            measured_speed_m_s=measured_speed)
        self.base_value=np.array([decision['command_m_s']/self.odom_scale[0],0.,0.])
        zero=next((c for c in candidates if c['dx_body_m']==0 and c['valid']),{})
        selected=decision.pop('selected_candidate',None)
        evidence={'reach_candidates_json':json.dumps(candidates),'selected_candidate_json':json.dumps(selected),
                'h_up_m':zero.get('h_up_m'),'h_down_m':zero.get('h_down_m'),
                'reach_source_sim_s':source,**decision}
        if decision['stop_reason']:
            # Preserve the failing comparison, rather than the preceding
            # successful candidate, when common-stop freezes control.
            self.fault_debug.update(evidence)
            self.fault_debug['base_cmd']=self.base_value.tolist()
            raise ValueError('Z base assistance: '+decision['stop_reason'])
        if self.p('z_reach_limited_upward_reference') and zero:
            # Expand only upwards after micro qualification. Each fresh,
            # orientation-checked local reach estimate bounds the next target.
            # The original 30mm downward guard stays in place pending floor /
            # self-collision qualification of a large downward trajectory.
            upper=self.z_core.x+max(0.,zero['h_up_m']-self.p('z_reach_probe_step_m'))
            self.z_core.set_reachable_bounds(-self.p('z_offset_limit_m'),max(self.z_core.x,upper))
        if self.p('z_reach_limited_downward_reference') and zero:
            # Local F/T integral + own orientation-checked reach only. The
            # leader's endpoint/initial height never enters this controller.
            lower=self.z_core.x-max(0.,zero['h_down_m']-self.p('z_reach_probe_step_m'))
            self.z_core.set_reachable_bounds(min(self.z_core.x,lower),self.p('z_offset_limit_m'))
        return evidence

    def stream_arm(self,q,qdot,dt):
        # Same audited streaming position API/limits as StrictArmOnly.
        secondary_debug={}
        acceleration=self.p('joint_request_acceleration_rad_s2')
        if acceleration:
            qdot=np.clip(qdot,self.qdot_slew-acceleration*dt,self.qdot_slew+acceleration*dt)
        self.qdot_slew=qdot.copy()
        # Integrate the velocity request, while the measured FK
        # feedback closes tracking. Bound both per-cycle motion
        # and lookahead relative to the actual JTC state.
        horizon = self.p('arm_command_horizon_s')
        limits = np.minimum(self.model.velocity, self.p('joint_request_speed_rad_s'))
        previous = self.q_request.copy()
        command_lower = np.maximum(previous-limits*dt, q-limits*horizon)
        command_upper = np.minimum(previous+limits*dt, q+limits*horizon)
        if np.any(command_lower > command_upper):
            raise ValueError('ARM_ONLY measured/requested joint separation')
        # Keep the established integral as the default. The
        # measured-servo experiment supplies explicit current and
        # future position knots through that same position API.
        lead = qdot*(horizon+self.servo_compensation)
        mode = self.p('arm_command_reference')
        if mode == 'servo_trajectory':
            # Keep the velocity integral independent of measured
            # servo lag. Predict the interpolation endpoint and
            # compensate only empirically verified servo response.
            # Rebase after limiting to prevent reference windup.
            proposed = self.q_nominal+qdot*dt+lead
        else:
            proposed = previous+qdot*dt
        if mode == 'servo_trajectory':
            # The first sample of a replacement one-point JTC
            # trajectory starts at the previous desired state.
            # Supply an explicit current-time knot so streaming
            # never restarts that artificial initial segment.
            start_lower = np.maximum(self.q_start_request-limits*dt,q-limits*horizon)
            start_upper = np.minimum(self.q_start_request+limits*dt,q+limits*horizon)
            start,candidate,stream_velocity=streaming_knots(proposed,qdot,horizon,limits,
                start_lower,start_upper,command_lower,command_upper)
            secondary_debug['stream_velocity_rad_s']=stream_velocity.tolist()
            secondary_debug['stream_velocity_limited']=bool(np.any(abs(stream_velocity-qdot)>1e-12))
        else:
            candidate = np.clip(proposed, command_lower, command_upper)
        applied_qdot = (candidate-previous)/dt
        lower, upper = self.model.lower+self.p('joint_margin_rad'), self.model.upper-self.p('joint_margin_rad')
        if np.any(candidate <= lower) or np.any(candidate >= upper):
            raise ValueError('ARM_ONLY predicted joint margin')
        self.q_request = candidate
        if mode == 'servo_trajectory':
            self.q_nominal = candidate-lead
        msg = JointTrajectory(joint_names=list(self.model.names))
        msg.header.stamp, msg.header.frame_id = Time(seconds=self.sim).to_msg(), 'follower/base_footprint'
        point = JointTrajectoryPoint(positions=candidate.tolist())
        point.time_from_start = Duration(sec=int(horizon), nanosec=int(round(horizon%1*1e9)))
        msg.points = [point]
        if mode == 'servo_trajectory':
            if np.any(start <= lower) or np.any(start >= upper):
                raise ValueError('ARM_ONLY streaming start joint margin')
            period=self.servo_period
            delay=self.p('arm_trajectory_start_delay_s')
            header,first_time,end_time=trajectory_times(self.sim,period,horizon,delay)
            msg.header.stamp=Time(seconds=header).to_msg()
            # Positive duration is required by the unchanged gate;
            # its absolute knot time is the current local clock.
            first=JointTrajectoryPoint(positions=start.tolist())
            first.time_from_start=Duration(sec=int(first_time),nanosec=int(round(first_time%1*1e9)))
            point.time_from_start=Duration(sec=int(end_time),nanosec=int(round(end_time%1*1e9)))
            msg.points=[first,point]
            self.q_start_request=start
        self.publish_command(self.arm_pub, msg)
        return {**secondary_debug,'q_cmd_rad':candidate.tolist(),'qdot_cmd_rad_s':applied_qdot.tolist()}

    def tick(self):
        self.zero_sent=False;TransportEndpoint.tick(self)
        if not self.zero_sent:
            msg=TwistStamped();msg.header.stamp=Time(seconds=self.sim).to_msg();msg.header.frame_id='follower/base_footprint'
            self.publish_command(self.base_pub,msg)
        if not hasattr(self,'z_core'):return
        if self.core is not None:
            try:
                if not self.wrench_ready():raise ValueError('XYZ filtered F/T watchdog')
                if not self.p('allow_ungrasped_test') and (not self.grasp or time.monotonic()-self.grasp_wall>1.):
                    raise ValueError('XYZ grasp missing')
                q=self.measured_q();actual,sensor=self.model.frames(q)
                measured,r,origin=self.task_pose(actual)
                pose_error=orientation_deviation(sensor[:3,:3],self.rotation_home)
                if np.linalg.norm(pose_error)>=self.p('rotation_error_stop_rad'):raise ValueError('XYZ grasp orientation guard')
                drift=self.base_pose()-self.base_home;twist=self.encoder.twist.twist
                if self.base_assist_capable:
                    if (np.linalg.norm(drift[:2]*self.odom_scale)>=self.p('z_base_travel_m')
                            or abs(drift[2])>=.002 or abs(twist.angular.z)>=.002
                            or np.linalg.norm([twist.linear.x*self.odom_scale[0],twist.linear.y*self.odom_scale[1]])>=.006):
                        raise ValueError('XYZ own-base travel/yaw/speed guard')
                    if self.assist.state=='ARM_ONLY' and abs(self.assist.velocity)<1e-9:
                        if self.stationary_anchor is None:self.stationary_anchor=self.base_pose().copy()
                        if (np.linalg.norm((self.base_pose()[:2]-self.stationary_anchor[:2])*self.odom_scale)>=.001
                                or np.linalg.norm([twist.linear.x*self.odom_scale[0],twist.linear.y*self.odom_scale[1]])>=.001):
                            raise ValueError('XYZ ARM_ONLY unexpected measured base motion')
                    else:self.stationary_anchor=None
                else:self.check_base_motion(drift,twist)
                xyz_velocity_dls(self.model,q,np.zeros(3))  # guard at every F/T/timer sample
                dt_force=self.force_stamp-self.admittance_last_stamp
                delta_force=float((r@(self.last_wrench[:3]-self.z_bias))[2])
                if not np.isfinite(dt_force) or dt_force<0 or dt_force>.05:raise ValueError('XYZ F/T source dt guard')
                if dt_force>0:
                    force=self.control_force().copy();force[1]=0.
                    if not self.p('z_x_follow_enabled'):force[0]=0.
                    self.core.step(force,dt_force);self.z_core.step(delta_force,dt_force)
                    self.admittance_last_stamp=self.force_stamp;self.admittance_update_count+=1
                    if self.z_core.saturated or np.any(abs(self.core.x)>=self.core.limit):
                        raise ValueError('XYZ target saturation; integrator stopped')
                dt=self.force_stamp-self.last_step_stamp
                if self.control_schedule.due(self.force_stamp,self.last_step_stamp):
                    target=self.task_home+self.rotation_initial@np.array([self.core.x[0],0.,0.])
                    target[2]+=self.z_core.x
                    error=target-measured
                    if np.linalg.norm(error)>self.p('position_tracking_tolerance_m'):raise ValueError('XYZ measured tracking guard')
                    vx=(self.core.x[0]-self.last_control_displacement[0])/dt
                    vz=(self.z_core.x-self.z_last_control)/dt
                    desired=self.rotation_initial@np.array([vx,0.,0.])+self.p('tracking_gain_s_inv')*error
                    desired[2]=vz+self.p('z_position_gain_s_inv')*error[2]
                    desired=np.clip(desired,[-self.core.vmax[0],-self.core.vmax[1],-self.z_core.vmax],
                        [self.core.vmax[0],self.core.vmax[1],self.z_core.vmax])
                    target_body=r.T@(target-origin)
                    reach=self.update_reach(q,target_body,r.T@self.rotation_initial@self.rotation_home,dt,1 if vz>1e-6 else -1 if vz< -1e-6 else 0)
                    velocity=compensated_arm_velocity(r,desired,[twist.linear.x*self.odom_scale[0],
                        twist.linear.y*self.odom_scale[1],twist.angular.z],actual)
                    qdot,info=xyz_velocity_dls(self.model,q,velocity,angular_velocity=-self.p('nullspace_pose_gain_s_inv')*pose_error,
                        damping=self.p('dls_damping_m'),singular_stop=self.p('singular_stop_m'),
                        margin=self.p('joint_margin_rad'),speed=self.p('joint_request_speed_rad_s'))
                    if np.linalg.norm(info['residual_xyz_m_s'])>.001:raise ValueError('XYZ IK velocity residual guard')
                    command=self.stream_arm(q,qdot,dt)
                    self.control_update_count+=1
                    self.last_step_stamp=self.force_stamp;self.last_control_displacement=self.core.x.copy();self.z_last_control=self.z_core.x
                    self.measurements={**reach,**info,**command,'task_frame':'follower/odom',
                        'Fz_raw_N':None if self.raw_force is None else float((r@self.raw_force)[2]),
                        'Fz_ref_N':self.z_reference_force,'Fz_filtered_N':self.z_reference_force+delta_force,
                        'delta_Fz_N':delta_force,'v_z_adm_m_s':self.z_core.v,'z_ref_m':target[2],
                        'z_admittance_drive_Fz_N':self.z_core.drive_force,
                        'z_force_drive_limit_N':self.z_core.drive_limit,
                        'z_force_rate_limit_n_s':self.z_core.force_rate_limit,
                        'z_reference_motion_direction':self.z_core.direction,
                        'z_established_motion_direction':self.z_core.established_direction,
                        'z_direction_commit_distance_m':self.z_core.direction_commit_distance if self.z_core.confirm_direction else 0.,
                        'z_reversal_pending_s':self.z_core.reversal_time,
                        'z_reversal_confirmation_s':self.z_core.reversal_confirmation_s if self.z_core.confirm_direction else 0.,
                        'z_reference_lower_offset_m':self.z_core.lower,'z_reference_upper_offset_m':self.z_core.upper,
                        'z_meas_m':measured[2],'z_error_m':error[2],'p_actual_odom_m':measured.tolist(),
                        'p_ref_odom_m':target.tolist(),'p_actual_m':actual.tolist(),'p_home_m':self.reference.tolist(),
                        'e_arm_m':(actual-self.reference).tolist(),'e_track_xyz_m':error.tolist(),
                        'delta_p_adm_m':self.core.x.tolist(),'q_actual_rad':q.tolist(),
                        'qdot_actual_rad_s':[dict(zip(self.joints.name,self.joints.velocity))[n] for n in self.model.names],
                        'dt_control_s':dt,'orientation_error_rad':pose_error.tolist(),
                        'control_update_count':self.control_update_count,
                        'admittance_update_count':self.admittance_update_count,'admittance_dt_s':dt_force,
                        'base_cmd':self.base_value.tolist(),'base_odom_twist':[twist.linear.x,twist.linear.y,twist.angular.z],
                        'base_pose':self.base_pose().tolist(),'base_travel_m':float(np.linalg.norm(drift[:2]*self.odom_scale)),
                        'follower_control_rate_hz':self.p('follower_control_rate_hz'),'source_stamp_s':self.force_stamp}
            except (ValueError,KeyError,np.linalg.LinAlgError) as exc:self.request_stop(str(exc))
        self.debug_pub.publish(String(data=json.dumps({**self.measurements,**self.fault_debug,
            'mode':'XYZ_ARM_FIRST' if self.base_assist_capable else 'XYZ_ARM_ONLY','state':self.state,
            'reason':self.reason,'enabled':self.core is not None,'sim_time':self.sim,
            'wrench_source_mode':'sensor','enable_base_assist':self.base_assist_capable})))


class XYZMobileFollower(XYZFollower):
    base_assist_capable=True


def run(mobile=False,args=None):
    rclpy.init(args=args);node=(XYZMobileFollower if mobile else XYZFollower)()
    try:rclpy.spin(node)
    finally:
        if node.reach_executor:node.reach_executor.shutdown(wait=False,cancel_futures=True)
        node.destroy_node();rclpy.try_shutdown()


def main(args=None):run(args=args)
def mobile_main(args=None):run(True,args)
