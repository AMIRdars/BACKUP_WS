"""Opt-in AF controller; existing CP5/ARM_BASE/WHOLE_BODY are unchanged."""
import json
import time
import hashlib
from functools import partial
from types import SimpleNamespace
from pathlib import Path
import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from rcl_interfaces.msg import SetParametersResult
from geometry_msgs.msg import TwistStamped
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from .arm_admittance import ArmAdmittance
from .arm_only_dls import xy_velocity_dls, xy_task_guard, nullspace_pose_velocity
from .admittance import rotation_error
from .transport import TransportEndpoint
from .wrench import finite
from .arm_servo_response import validate_response
from .arm_trajectory_bounds import streaming_knots,trajectory_times
from .force_deadband import StationaryForceDeadband
from .control_schedule import ControlSchedule
from .tracking_tolerance import POSITION_TRACKING_TOLERANCE_M, position_error_exceeded, position_tolerance


class StrictArmOnly(ArmAdmittance):
    base_assist_capable = False
    def __init__(self, *, defer_policy_lock=False, **kwargs):
        super().__init__(node_name='follower_arm_only', mechanics_defaults={
            'virtual_mass': [2., 2.], 'virtual_damping': [34.6, 34.6],
            'virtual_stiffness': [150., 150.], 'displacement_limit_m': [.012, .012],
            'velocity_limit_m_s': [.01, .01]}, **kwargs)
        self.role = 'ARM_ONLY'
        for key, value in {'control_mode': 'ARM_ONLY', 'rotation_tracking_enabled': False,
                'enable_base_assist': False, 'wrench_source_mode': 'sensor',
                'force_deadband_N': 0., 'calibrate_stationary_deadband': False,
                'joint_request_acceleration_rad_s2': 0.,
                'simulation_micro_test': False, 'allow_ungrasped_test': False,
                'simulation_fault_injection_enabled': False,
                'tracking_gain_s_inv': 4., 'dls_damping_m': .001,
                'singular_stop_m': .001, 'joint_margin_rad': .01,
                'arm_displacement_stop_m': .01, 'height_error_stop_m': POSITION_TRACKING_TOLERANCE_M,
                'position_tracking_tolerance_m': POSITION_TRACKING_TOLERANCE_M,
                'rotation_error_stop_rad': .01, 'base_drift_stop_m': .001,
                'base_yaw_drift_stop_rad': .002, 'base_speed_stop': .001,
                'arm_command_horizon_s': .04,
                'arm_trajectory_start_delay_s': 0.,
                'arm_command_reference': 'integrated',
                'control_on_wrench': False,
                'follower_control_rate_hz': 100., 'kinematics_cache_enabled': False,
                'arm_servo_response_file': '',
                'arm_nullspace_pose_hold': False, 'nullspace_pose_gain_s_inv': 4.,
                'nullspace_angular_weight_m': .1,
                # No guessed force ratings: must be supplied explicitly by the
                # simulation experiment from its measured excitation envelope.
                'force_increment_stop_N': 0., 'torque_increment_stop_Nm': 0.}.items():
            self.declare_parameter(key, value)
        self.control_schedule = ControlSchedule(self.p('follower_control_rate_hz'))
        position_tolerance(self.p('position_tracking_tolerance_m'))
        position_tolerance(self.p('height_error_stop_m'))
        self.admittance_last_stamp = None
        self.admittance_update_count = 0
        self.admittance_dt = 0.
        self.model.enable_cache(self.p('kinematics_cache_enabled'))
        self.control_update_count = self.control_skip_count = 0
        self.control_compute_total_s = self.control_compute_cpu_total_s = 0.
        if self.p('control_mode') != ('ARM_FIRST_BASE' if self.base_assist_capable else 'ARM_ONLY') or self.p('rotation_tracking_enabled'):
            raise ValueError('AF launch permits ARM_ONLY with rotation disabled only')
        if self.p('enable_base_assist') is not self.base_assist_capable or self.p('wrench_source_mode') != 'sensor':
            self.destroy_node()
            raise ValueError('Phase 1 requires enable_base_assist=false and wrench_source_mode=sensor')
        if not self.p('simulation_micro_test'):
            raise ValueError('uncalibrated AF controller is simulation micro-test only')
        if not np.isfinite(self.p('force_deadband_N')) or self.p('force_deadband_N') < 0:
            raise ValueError('finite nonnegative force deadband required')
        if not np.isfinite(self.p('joint_request_acceleration_rad_s2')) or self.p('joint_request_acceleration_rad_s2') < 0:
            raise ValueError('finite nonnegative joint acceleration policy required')
        if not isinstance(self.p('arm_nullspace_pose_hold'), bool):
            raise ValueError('boolean arm_nullspace_pose_hold required')
        if self.p('arm_command_reference') not in ('integrated','servo_trajectory'):
            raise ValueError('explicit supported arm command reference required')
        if not isinstance(self.p('control_on_wrench'),bool):
            raise ValueError('boolean control_on_wrench required')
        if self.p('follower_control_rate_hz') != 100. and not self.p('control_on_wrench'):
            raise ValueError('50 Hz source-clock control requires control_on_wrench=true')
        for key in ('tracking_gain_s_inv', 'dls_damping_m', 'singular_stop_m', 'joint_margin_rad',
                    'arm_displacement_stop_m', 'height_error_stop_m', 'position_tracking_tolerance_m', 'rotation_error_stop_rad',
                    'base_drift_stop_m', 'base_yaw_drift_stop_rad', 'base_speed_stop',
                    'arm_command_horizon_s', 'force_increment_stop_N', 'torque_increment_stop_Nm',
                    'nullspace_pose_gain_s_inv', 'nullspace_angular_weight_m'):
            if not np.isfinite(self.p(key)) or self.p(key) <= 0:
                raise ValueError('explicit positive AF experiment policy required: '+key)
        if not .02 <= self.p('arm_command_horizon_s') <= .1:
            raise ValueError('AF JTC horizon must be 20..100 ms')
        if not np.isfinite(self.p('arm_trajectory_start_delay_s')) or not 0<=self.p('arm_trajectory_start_delay_s')<=.1:
            raise ValueError('bounded AF trajectory start delay required')
        self.servo_compensation = np.zeros(5)
        self.servo_period = None
        if self.p('arm_command_reference')=='servo_trajectory' and not self.p('arm_servo_response_file'):
            raise ValueError('servo_trajectory requires measured actuator response')
        if self.p('arm_servo_response_file'):
            if self.p('arm_command_reference')!='servo_trajectory':
                raise ValueError('servo response compensation requires servo_trajectory')
            cert=json.loads(Path(self.p('arm_servo_response_file')).read_text())
            urdf=Path(self.p('urdf_file')).resolve()
            self.servo_compensation=validate_response(cert,urdf.read_text(),urdf.parent)
            self.servo_period=1/float(cert['controller_update_rate_hz'])
            if hashlib.sha256(Path('/opt/ros/humble/lib/libgz_hardware_plugins.so').read_bytes()).hexdigest()!=cert['plugin_library_sha256']:
                raise ValueError('servo response plugin library changed')
        if not isinstance(self.p('calibrate_stationary_deadband'),bool):
            raise ValueError('boolean stationary deadband calibration mode required')
        self.deadband_calibrator=StationaryForceDeadband() if self.p('calibrate_stationary_deadband') else None
        self.deadband_evidence={}
        self.effective_deadband=self.p('force_deadband_N')
        self.measurements = {}
        self.rotation_home = self.base_home = None
        self.last_wrench = None
        self.qdot_last = np.zeros(5)
        self.qdot_slew = np.zeros(5)
        self.zero_sent = False
        self.fault_debug = {}
        self.test_fault_pending = None
        self.test_fault_services = []
        if self.p('simulation_fault_injection_enabled'):
            # Explicit AF-3 test hooks only. No alternate sensor publisher,
            # unsafe joint excursion, geometry change or ordinary data input.
            for fault in ('joint_margin','singularity','base_drift','dt'):
                self.test_fault_services.append(self.create_service(Trigger,
                    'arm_only/test/'+fault, partial(self.inject_test_fault, fault=fault)))
        if not defer_policy_lock:self.lock_policy()

    def lock_policy(self):
        self.add_on_set_parameters_callback(lambda params: SetParametersResult(
            successful=False, reason='AF experiment policies are immutable; restart disarmed with reviewed settings'))

    def filtered(self, msg):
        super().filtered(msg)
        w = msg.wrench
        if self.force is not None:
            if getattr(self,'deadband_calibrator',None) is not None and self.core is None:
                stationary=False
                try:
                    if self.wrench_ready() and self.joints is not None and self.encoder is not None:
                        values=dict(zip(self.joints.name,self.joints.velocity))
                        qdot=finite([values[n] for n in self.model.names],(5,))
                        twist=self.encoder.twist.twist
                        stationary=(self.state=='READY' and np.max(abs(qdot))<.0001
                            and max(abs(twist.linear.x),abs(twist.linear.y),abs(twist.angular.z))<.0001)
                except (KeyError,ValueError):
                    stationary=False
                self.deadband_calibrator.record(self.force_stamp,self.force,stationary)
            self.last_wrench = finite([w.force.x, w.force.y, w.force.z,
                                       w.torque.x, w.torque.y, w.torque.z], (6,))
            if getattr(self, 'core', None) is not None:
                if (np.linalg.norm(self.last_wrench[:3]) >= self.p('force_increment_stop_N')
                        or np.linalg.norm(self.last_wrench[3:]) >= self.p('torque_increment_stop_Nm')):
                    self.trip('ARM_ONLY incremental wrench experiment envelope')
            if getattr(self,'core',None) is not None and self.p('control_on_wrench'):
                # Each source stamp advances the arm at most once. The existing
                # steady timer continues zero-base output and dropout watchdogs.
                self.tick()

    def base_request(self, command):
        return np.zeros(3)

    def control_force(self):
        value = super().control_force()
        # Continuous dead zone, measured/tared base-frame force only.
        return np.sign(value)*np.maximum(np.abs(value)-getattr(self,'effective_deadband',self.p('force_deadband_N')),0.)

    def inject_test_fault(self, request, response, *, fault):
        response.success = self.core is not None and not self.latched and self.test_fault_pending is None
        if response.success:self.test_fault_pending = fault
        response.message = 'synthetic guard input queued; physical feedback unchanged' if response.success else 'active simulation test required'
        return response

    def test_guard_inputs(self, q, drift):
        fault = self.test_fault_pending
        if fault is None:return drift
        self.test_fault_pending = None
        self.fault_debug.update(simulation_fault_injection=fault,
            injection_scope='synthetic validation input only; actual measured state unchanged')
        if fault == 'joint_margin':
            test_q=q.copy();test_q[0]=self.model.lower[0]+self.p('joint_margin_rad')*.5
            self.dls(test_q,np.zeros(2))
        elif fault == 'singularity':
            test_model=SimpleNamespace(lower=self.model.lower,upper=self.model.upper,velocity=self.model.velocity,
                                       jacobian=lambda _:np.zeros((6,5)))
            xy_velocity_dls(test_model,q,np.zeros(2),damping=self.p('dls_damping_m'),
                singular_stop=self.p('singular_stop_m'),margin=self.p('joint_margin_rad'),
                speed=self.p('joint_request_speed_rad_s'))
        elif fault == 'dt':
            self.core.step(self.control_force(),.051)  # actual integrator rejects before changing state
        elif fault == 'base_drift':
            drift=drift.copy();drift[0]=1.01*self.p('base_drift_stop_m')
        return drift

    def local_health(self):
        good, reason = super().local_health()
        if good and self.p('actuator_ack_required'):
            if (self.gate.get('base_zero_only') is not True
                    or self.actuator.get('base_zero_only') is not True
                    or self.actuator.get('request_writer_name') != self.get_name()):
                return False, 'ARM_ONLY zero lock and command ownership audit required'
        return good, reason

    def publish_command(self, publisher, message):
        if publisher is self.base_pub:
            # Guard the final request even if an inherited path changes later.
            message.twist.linear.x = message.twist.linear.y = message.twist.linear.z = 0.
            message.twist.angular.x = message.twist.angular.y = message.twist.angular.z = 0.
            self.zero_sent = True
            publisher.publish(message)
        else:
            super().publish_command(publisher, message)

    def measured_q(self):
        mapping = dict(zip(self.joints.name, self.joints.position))
        return finite([mapping[n] for n in self.model.names], (5,))

    def base_pose(self):
        p = self.encoder.pose.pose
        return np.array([p.position.x, p.position.y,
            np.arctan2(2*(p.orientation.w*p.orientation.z+p.orientation.x*p.orientation.y),
                       1-2*(p.orientation.y**2+p.orientation.z**2))])

    def dls(self, q, v):
        return xy_velocity_dls(self.model, q, v, damping=self.p('dls_damping_m'),
            singular_stop=self.p('singular_stop_m'), margin=self.p('joint_margin_rad'),
            speed=self.p('joint_request_speed_rad_s'))

    def check_task_condition(self, q):
        xy_task_guard(self.model, q, damping=self.p('dls_damping_m'),
            singular_stop=self.p('singular_stop_m'), margin=self.p('joint_margin_rad'),
            speed=self.p('joint_request_speed_rad_s'))

    def check_base_motion(self, drift, twist):
        speed=max(abs(twist.linear.x),abs(twist.linear.y),abs(twist.angular.z))
        if (np.linalg.norm(drift[:2]) >= self.p('base_drift_stop_m')
                or abs(drift[2]) >= self.p('base_yaw_drift_stop_rad')
                or speed >= self.p('base_speed_stop')):
            raise ValueError('ARM_ONLY measured base drift/speed')

    def arm_reference_motion(self, actual, displacement, dt):
        self.motion_debug={}
        return self.reference[:2]+displacement,getattr(self,'control_reference_velocity',self.core.v).copy()

    def controller_debug(self):
        return {'mode':'ARM_ONLY','enable_base_assist':False,'base_cmd':[0.,0.,0.],
                'phase_mode':'SAFE_STOP' if self.latched or self.state=='SAFE_STOP' else
                             'ARM_ONLY' if self.core is not None else 'INIT'}

    def enable(self, request, response):
        response.success = False
        try:
            if not (self.state == 'READY' and not self.latched and self.permit and not self.emergency
                    and self.local_health()[0] and self.wrench_ready() and self.core is None):
                raise ValueError('fresh tared local READY state required')
            if not self.p('allow_ungrasped_test') and (not self.grasp or time.monotonic()-self.grasp_wall > 1.):
                raise ValueError('confirmed stable local grasp required')
            if (self.last_wrench is None or np.linalg.norm(self.last_wrench[:3]) >= self.p('force_increment_stop_N')
                    or np.linalg.norm(self.last_wrench[3:]) >= self.p('torque_increment_stop_Nm')):
                raise ValueError('initial wrench outside AF experiment envelope')
            if getattr(self,'deadband_calibrator',None) is not None:
                self.deadband_evidence=self.deadband_calibrator.freeze(self.sim,self.p('force_deadband_N'))
                self.effective_deadband=np.array(self.deadband_evidence['effective_force_deadband_xy_N'])
            q = self.measured_q()
            self.dls(q, np.zeros(2))
            self.reference, sensor = self.model.frames(q)
            self.rotation_home = sensor[:3, :3].copy()
            self.base_home = self.base_pose()
            self.q_request, self.qdot_last = q.copy(), np.zeros(5)
            self.qdot_slew[:] = 0.
            self.q_nominal = q.copy()
            self.q_start_request = q.copy()
            self.core, self.last_step_stamp = self.make_core(), self.force_stamp
            self.last_control_displacement = self.core.x.copy()
            self.control_reference_velocity = self.core.v.copy()
            self.control_schedule.reset(self.force_stamp)
            self.admittance_last_stamp = self.force_stamp
            self.admittance_update_count = 0
            self.admittance_dt = 0.
            self.state, self.reason = 'TRANSPORT', ''
            response.success, response.message = True, 'ARM_ONLY home latched from measured FK; base always zero'
        except (ValueError, KeyError) as exc:
            response.message = str(exc)
        return response

    def trip(self, reason):
        if not getattr(self, 'latched', False):
            self.fault_debug = {'fault_observed_sim_time_s': self.sim,
                'fault_observed_wall_time_s': time.monotonic(), 'fault_observed_reason': str(reason),
                **{k:v for k,v in getattr(self,'fault_debug',{}).items()
                   if k in ('simulation_fault_injection','injection_scope')}}
            if getattr(self, 'last_wrench', None) is not None:
                self.fault_debug['wrench_at_fault'] = self.last_wrench.tolist()
            if getattr(self, 'core', None) is not None:
                self.fault_debug.update(delta_p_at_fault_m=self.core.x.tolist(),
                                        admittance_limit_at_fault_m=self.core.limit.tolist())
        super().trip(reason)
        if hasattr(self, 'qdot_last'):
            self.qdot_last[:] = 0.
        if hasattr(self, 'measurements'):
            self.measurements['qdot_cmd_rad_s'] = [0.]*5

    def reset(self, request, response):
        response = super().reset(request, response)
        if response.success:
            self.fault_debug = {}
            self.test_fault_pending = None
        return response

    def tick(self):
        tick_start = time.perf_counter()
        self.zero_sent = False
        TransportEndpoint.tick(self)
        # Publish in INIT/disarmed/hold too. No second base writer or mux path.
        if not self.zero_sent:
            msg = TwistStamped()
            msg.header.stamp, msg.header.frame_id = Time(seconds=self.sim).to_msg(), 'follower/base_footprint'
            self.publish_command(self.base_pub, msg)
        if not hasattr(self, 'measurements'):
            return
        if self.core is not None:
            try:
                if not self.wrench_ready():
                    raise ValueError('ARM_ONLY filtered wrench watchdog')
                if not self.p('allow_ungrasped_test') and (not self.grasp or time.monotonic()-self.grasp_wall > 1.):
                    raise ValueError('ARM_ONLY local grasp missing')
                q = self.measured_q()
                actual, sensor = self.model.frames(q)
                arm = actual-self.reference
                pose_error = rotation_error(sensor[:3, :3], self.rotation_home)
                drift = self.base_pose()-self.base_home
                drift[2] = np.arctan2(np.sin(drift[2]), np.cos(drift[2]))
                guard_drift = self.test_guard_inputs(q, drift)
                twist = self.encoder.twist.twist
                self.check_base_motion(guard_drift,twist)
                if np.linalg.norm(arm[:2]) >= self.p('arm_displacement_stop_m'):
                    raise ValueError('ARM_ONLY measured arm displacement')
                if position_error_exceeded(abs(arm[2]),self.p('height_error_stop_m')) or np.linalg.norm(pose_error) >= self.p('rotation_error_stop_rad'):
                    raise ValueError('ARM_ONLY measured height/orientation envelope')
                self.check_arm_corridor(actual)
                dt = self.force_stamp-self.last_step_stamp
                update_due = self.control_schedule.due(self.force_stamp, self.last_step_stamp)
                # Keep the lightweight, acceleration-limited force dynamics at
                # the native F/T rate. Averaging force before this nonlinear
                # integrator loses intermediate acceleration/velocity changes.
                # Only the expensive DLS/trajectory updates use the 50-Hz gate.
                force_dt = self.force_stamp-self.admittance_last_stamp
                if not np.isfinite(force_dt) or force_dt < -1e-9 or force_dt > .05+1e-9:
                    raise ValueError('ARM_ONLY admittance source dt outside [0, 0.05] s')
                if force_dt > 0:
                    if np.any(np.abs(self.core.x) >= self.core.limit-1e-12):
                        raise ValueError('ARM_ONLY admittance displacement saturation')
                    self.core.step(self.control_force(), force_dt)
                    self.admittance_last_stamp, self.admittance_dt = self.force_stamp, force_dt
                    self.admittance_update_count += 1
                    if np.any(np.abs(self.core.x) >= self.core.limit-1e-12):
                        raise ValueError('ARM_ONLY admittance displacement saturation')
                if dt > 0 and not update_due:
                    # Keep joint-margin and singularity guards on the skipped
                    # sensor sample too. Only DLS/commands are decimated.
                    self.check_task_condition(q)
                    self.control_skip_count += 1
                if update_due:
                    compute_start, cpu_start = time.perf_counter(), time.process_time()
                    displacement = self.core.x.copy()
                    # A command period can contain multiple F/T integrations.
                    # Feed forward the velocity actually integrated over that
                    # interval, rather than aliasing an oscillating endpoint v.
                    self.control_reference_velocity=(
                        (displacement-self.last_control_displacement)/dt
                        if self.p('follower_control_rate_hz')==50. else self.core.v.copy())
                    target,reference_velocity = self.arm_reference_motion(actual,displacement,dt)
                    track = target-actual[:2]
                    if position_error_exceeded(np.linalg.norm(track),self.p('position_tracking_tolerance_m')):
                        raise ValueError('ARM_ONLY measured local position tracking error exceeds tolerance')
                    velocity = np.clip(reference_velocity+self.p('tracking_gain_s_inv')*track,
                                       -self.core.vmax, self.core.vmax)
                    qdot, sigma, margin, damping = self.dls(q, velocity)
                    secondary_debug = self.motion_debug.copy()
                    primary_qdot = qdot.copy()
                    if self.p('arm_nullspace_pose_hold'):
                        desired_secondary = -self.p('nullspace_pose_gain_s_inv')*np.r_[arm[2], pose_error]
                        qdot, pose_debug = nullspace_pose_velocity(self.model, q, qdot, desired_secondary,
                            damping=damping, angular_weight=self.p('nullspace_angular_weight_m'),
                            speed=self.p('joint_request_speed_rad_s'))
                        secondary_debug.update(pose_debug)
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
                    self.last_step_stamp, self.qdot_last = self.force_stamp, applied_qdot
                    self.last_control_displacement = displacement.copy()
                    self.measurements = {**secondary_debug,
                        'arm_nullspace_pose_hold': self.p('arm_nullspace_pose_hold'),
                        'arm_command_reference': self.p('arm_command_reference'),
                        'arm_command_horizon_s': horizon,
                        'arm_trajectory_start_delay_s':self.p('arm_trajectory_start_delay_s'),
                        'control_on_wrench': self.p('control_on_wrench'),
                        'servo_compensation_s': self.servo_compensation.tolist(),
                        'qdot_primary_xy_rad_s': primary_qdot.tolist(),
                        'delta_p_adm_m': displacement.tolist(), 'delta_p_dot_adm_m_s': self.core.v.tolist(),
                        'control_force_latest_N': self.control_force().tolist(),
                        'admittance_interval_velocity_m_s': self.control_reference_velocity.tolist(),
                        'p_home_m': self.reference.tolist(), 'p_ref_xy_m': target.tolist(),
                        'p_actual_m': actual.tolist(), 'e_track_xy_m': track.tolist(), 'e_arm_m': arm.tolist(),
                        'q_actual_rad': q.tolist(), 'q_cmd_rad': candidate.tolist(),
                        'q_nominal_rad': self.q_nominal.tolist(),
                        'q_start_cmd_rad': self.q_start_request.tolist(),
                        'trajectory_points':len(msg.points),
                        'qdot_dls_rad_s': qdot.tolist(), 'qdot_cmd_rad_s': applied_qdot.tolist(),
                        'r_arm_xy_m': float(np.linalg.norm(arm[:2])),
                        'ik_residual_xy_m_s': (self.model.jacobian(q)[:2]@qdot-velocity).tolist(),
                        'min_joint_margin_rad': margin, 'min_task_singular_value_m': sigma, 'dls_damping_m': damping,
                        'orientation_error_rad': pose_error.tolist(), 'base_drift_xy_yaw': drift.tolist(),
                        'wrench_increment': None if self.last_wrench is None else self.last_wrench.tolist(),
                        'dt_control_s': dt, 'v_ee_cmd_xy_m_s': velocity.tolist(),
                        'source_stamp_s': self.force_stamp}
                    elapsed, cpu = time.perf_counter()-compute_start, time.process_time()-cpu_start
                    self.control_update_count += 1
                    self.control_compute_total_s += elapsed
                    self.control_compute_cpu_total_s += cpu
                    self.measurements.update(control_compute_wall_s=elapsed, control_compute_cpu_s=cpu)
            except (ValueError, KeyError, np.linalg.LinAlgError) as exc:
                self.trip(str(exc))
        self.measurements.update(follower_control_rate_hz=self.p('follower_control_rate_hz'),
            position_tracking_tolerance_m=self.p('position_tracking_tolerance_m'),
            height_error_stop_m=self.p('height_error_stop_m'),
            admittance_source_stamp_s=self.admittance_last_stamp,admittance_dt_s=self.admittance_dt,
            admittance_update_count=self.admittance_update_count,
            kinematics_cache_enabled=self.p('kinematics_cache_enabled'),
            control_update_count=self.control_update_count, control_skip_count=self.control_skip_count,
            control_compute_total_wall_s=self.control_compute_total_s,
            control_compute_total_cpu_s=self.control_compute_cpu_total_s,
            control_tick_wall_s=time.perf_counter()-tick_start)
        self.debug_pub.publish(String(data=json.dumps({**self.measurements, **self.fault_debug,
            **getattr(self,'deadband_evidence',{}),
            'task_frame': 'follower/base_footprint',
            **self.controller_debug(), 'rotation_tracking_enabled': False, 'state': self.state,
            'wrench_source_mode': self.p('wrench_source_mode'),
            'reason': self.reason, 'enabled': self.core is not None, 'sim_time': self.sim,
            'sample_is_last_control_step': self.core is None})))

    def check_arm_corridor(self, actual):
        """Subclass local workspace guard, evaluated before the rate gate."""


def main(args=None):
    rclpy.init(args=args)
    node = StrictArmOnly()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
