#!/usr/bin/env python3
"""Isolated chapter-24 evaluator. Peer/GT data never enter follower controller."""
import argparse
import csv
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import xml.etree.ElementTree as ET
import numpy as np
import rclpy
from geometry_msgs.msg import Twist, TwistStamped, Vector3Stamped, Wrench, WrenchStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Empty, String
from std_srvs.srv import Trigger
from ros_gz_interfaces.srv import DeleteEntity
from ros_gz_interfaces.msg import Entity
from controller_manager_msgs.srv import ListControllers, ListHardwareInterfaces
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rclpy.node import NodeNameNonExistentError
from rclpy.signals import SignalHandlerOptions
from rclpy.parameter import parameter_value_to_python
from rcl_interfaces.srv import GetParameters
from control_msgs.msg import JointTrajectoryControllerState
from amir_compliance_control.wrench import LocalModel, origin
from amir_compliance_control.tracking_tolerance import position_tolerance, position_error_exceeded
from amir_compliance_control.wrench import at_grasp
from amir_compliance_control.arm_reach import translation_progress
from tf2_msgs.msg import TFMessage
from amir_af_local_trace import LocalControlTrace, RecordFieldNames, received_json_line
from af_gui_hold import (hold_until_stopped, pump_feedback, coherent_source_ages,
                         pause_world_for_review, GUI_REVIEW_SECONDS, close_owned_gui_clients)

ROOT = Path(__file__).resolve().parents[1]
SEED = ROOT/'audits/whole_body_compliance_20261019/cp6'


def sha(p): return hashlib.sha256(p.read_bytes()).hexdigest()


def relocate_fixture(folder, ungrasped):
    """Relocate certified artifacts ONLY when exact contents except paths match."""
    evidence = {}
    for r in ('leader', 'follower'):
        old = SEED/'generated'
        for name in (r+'.urdf', r+'_controllers.yaml', r+'_base_controller.yaml', 'world.sdf'):
            expected = (old/name).read_text().replace(str(old), str(folder))
            if (folder/name).read_text() != expected:
                raise ValueError('AF fixture differs from measured CP6 evidence: '+name)
        profile = json.loads((old/(r+'_safety.json')).read_text())
        profile.update(urdf_sha256=sha(folder/(r+'.urdf')), world_sha256=sha(folder/'world.sdf'),
                       controller_yaml_file=str(folder/(r+'_controllers.yaml')),
                       base_controller_yaml_file=str(folder/(r+'_base_controller.yaml')),
                       require_grasp_for_base_motion=not ungrasped, ungrasped_base_test_only=ungrasped)
        (folder/(r+'_safety.json')).write_text(json.dumps(profile, indent=2))
        evidence[r] = {'old_urdf': sha(old/(r+'.urdf')), 'new_urdf': profile['urdf_sha256'],
                       'only_controller_path_changed': True, 'world_unchanged': True}
    cert = json.loads((SEED/'calibration/calibration.json').read_text())
    cert['artifact_relocation'] = evidence['follower']
    cert['urdf_sha256'] = sha(folder/'follower.urdf')
    (folder/'calibration.json').write_text(json.dumps(cert, indent=2))
    (folder/'fixture_relocation.json').write_text(json.dumps(evidence, indent=2))


def pose_matrix(t):
    q = t.rotation; x,y,z,w = q.x,q.y,q.z,q.w
    a = np.eye(4)
    a[:3,:3] = [[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                  [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                  [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]
    a[:3,3] = [t.translation.x,t.translation.y,t.translation.z]
    return a


def wait_for_grasps(grasp, publishers, wait, clock=time.monotonic):
    """Bounded preparation handshake; never used to regrasp during transport."""
    last_send=[float('-inf')]
    def ready():
        pending=[r for r in publishers if grasp.get(r)!='attached']
        if not pending:return True
        now=clock()
        if now-last_send[0]>=.05:
            for robot in pending:publishers[robot].publish(Empty())
            last_send[0]=now
        return False
    # The fixed-grasp plugin treats attach as idempotent desired=true. Keep
    # the support in place until real ECM attachment state confirms both ends.
    wait(ready,10.,True)


def owned_children():
    """Only this explicit experiment domain/partition; ignore reaped zombies."""
    found=[]
    for path in Path('/proc').iterdir():
        if not path.name.isdigit() or int(path.name)==os.getpid():continue
        try:
            env=(path/'environ').read_bytes().split(b'\0')
            stat=(path/'stat').read_text().rsplit(')',1)[1].split()
            if (stat[0]!='Z' and ('IGN_PARTITION='+os.environ['IGN_PARTITION']).encode() in env
                    and ('ROS_DOMAIN_ID='+os.environ['ROS_DOMAIN_ID']).encode() in env):
                found.append(int(path.name))
        except (OSError,ValueError):pass
    return found


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--stage',choices=['AF-0','AF-1','AF-2','AF-3'],required=True)
    p.add_argument('--gui',action='store_true',help='show the existing Gazebo scene GUI')
    p.add_argument('--keep-gui-open',action='store_true',help='after verified stop/hold and log export, review GUI for 30 wall seconds, then close')
    p.add_argument('--pause-gui-after-stop',action='store_true',help='native GUI: pause physics after verified stop for final-state review; not live hold endurance')
    p.add_argument('--simulation-profile',choices=['baseline','lightweight'],default='baseline',
                   help='native render/unused-contact-bridge profile; no physics/URDF change')
    p.add_argument('--start-delay-s',type=float,default=0.,help='stationary wall-time observation before AF-2 goal (0..60 s)')
    p.add_argument('--native-arm-stroke',action='store_true',help='CP13 native grasp then fixed follower base; leader arm compensates half base travel')
    p.add_argument('--dual-arm-only',action='store_true',help='physical base approach then both bases zero; leader arm translation only')
    p.add_argument('--dual-arm-xy',action='store_true',help='one world XY goal; both bases zero unless --xy-phase2')
    p.add_argument('--z-trial-config',type=Path,help='explicit opt-in Z/XZ micro-trial configuration; established XY path unchanged')
    p.add_argument('--xy-phase2',action='store_true',help='leader base+arm XY; follower remains strict ARM_ONLY')
    p.add_argument('--xy-phase3',action='store_true',help='explicit local-force arm-first follower with own-odom base assistance')
    p.add_argument('--leader-base-world-x',type=float,default=.01)
    p.add_argument('--leader-base-world-y',type=float,default=0.)
    p.add_argument('--arm-xy-world-x',type=float,default=0.)
    p.add_argument('--arm-xy-world-y',type=float,default=0.)
    p.add_argument('--dual-arm-return',action='store_true',help='dual arm only: pull, stationary hold, then push back along the same path')
    p.add_argument('--dual-arm-push-speed',type=float,default=.005,help='return peak request; capped by selected outward speed')
    p.add_argument('--dual-arm-push-distance',type=float,help='reverse distance; default full pull distance for direct trials')
    p.add_argument('--dual-arm-follow-tolerance',type=float,default=.01,
                   help='Dual-arm position tracking, endpoint, height and grasp-offset tolerance [m]; default 10 mm')
    p.add_argument('--dual-arm-joint-speed',type=float,default=.03)
    p.add_argument('--dual-arm-joint-acceleration',type=float,default=.15)
    p.add_argument('--dual-arm-acceleration',type=float,default=.0012)
    p.add_argument('--leader-base-distance-calibration',type=Path,help='native only: offline measured leader odometry distance certificate')
    p.add_argument('--prefer-smt-cores',action='store_true',help='native only: runner/children use measured SMT CPU subset; watchdog limits unchanged')
    p.add_argument('--follower-base-fixture',action='store_true',help='Gazebo test only: lock follower base to ground AFTER native grasp')
    p.add_argument('--progressive-stroke',action='store_true',help='native only: stop/hold at 0.1, 0.3 and final base distance; home stays latched')
    p.add_argument('--fault',choices=['none','dropout','force','saturation','constraint',
                                    'joint_margin','singularity','base_drift','dt'],default='none')
    p.add_argument('--distance',type=float,default=.005)
    p.add_argument('--direction',choices=['forward','backward'],default='forward',
                   help='AF-2 only: signed leader local x; follower receives no goal')
    p.add_argument('--speed',type=float,default=.005)
    p.add_argument('--profile',choices=['chapter24','damped','pose_hold','pose_hold_micro'],default='chapter24',
                   help='explicit simulation gain/acceleration exploration; force guards unchanged')
    p.add_argument('--arm-nullspace-pose-hold',action=argparse.BooleanOptionalAction,default=None,
                   help='opt-in measured z/orientation hold in the XY nullspace; no base motion')
    p.add_argument('--leader-acceleration',type=float,
                   help='explicit simulation-only acceleration for a matched comparison (m/s^2)')
    p.add_argument('--leader-reference-acceleration',type=float)
    p.add_argument('--fault-during-motion',action='store_true',
                   help='AF-3: verify the leader is actually moving before fault injection')
    p.add_argument('--fault-min-speed-fraction',type=float,default=0.,
                   help='AF-3 moving fault: require both actual odom and final output at this fraction of cap')
    p.add_argument('--require-speed-fraction',type=float,default=0.,
                   help='AF-2: require measured odom and command peak >= this fraction of speed cap')
    p.add_argument('--virtual-mass-kg',type=float)
    p.add_argument('--native-contact-cfm',type=float,
                   help='Explicit dual ARM_ONLY DART solver comparison; source world and URDF stay unchanged')
    p.add_argument('--virtual-damping-ns-m',type=float)
    p.add_argument('--phase3-extended-travel',action='store_true',help='Explicit bounded long-distance Phase3 simulation envelope')
    p.add_argument('--phase3-y-damping-ns-m',type=float,
                   help='Explicit Phase3-only simulation lateral admittance damping (0.5..34.6 Ns/m)')
    p.add_argument('--virtual-stiffness-n-m',type=float)
    p.add_argument('--arm-command-reference',choices=['integrated','servo_trajectory'])
    p.add_argument('--arm-horizon',type=float)
    p.add_argument('--control-on-wrench',action=argparse.BooleanOptionalAction,default=None)
    p.add_argument('--follower-control-rate-hz',type=float,choices=[50.,100.],default=100.)
    p.add_argument('--kinematics-cache-enabled',action=argparse.BooleanOptionalAction,default=False)
    p.add_argument('--wrench-cutoff-hz',type=float)
    p.add_argument('--wrench-on-measurement',action=argparse.BooleanOptionalAction,default=None)
    p.add_argument('--servo-response',type=Path,
                   help='measured ungrasped position-servo response; never changes plugin/controller gain')
    p.add_argument('--af1-force-axis',type=int,choices=[0,1],
                   help='AF-1 only: one isolated pulse from rest, paired with --af1-force-sign')
    p.add_argument('--af1-force-sign',type=int,choices=[-1,1])
    a=p.parse_args()
    z_config=None;z_mobile=False
    if a.z_trial_config:
        from z_admittance_trial import load
        z_config=load(a.z_trial_config);z_mobile=z_config.get('base_assist',False)
        if not (a.native_arm_stroke and a.dual_arm_only and a.stage=='AF-2') or a.dual_arm_xy or a.dual_arm_return:
            raise ValueError('Z trial requires native dual-arm AF-2, separate from XY/return modes')
        a.distance=float(np.linalg.norm(z_config['displacement_xyz_m']));a.speed=z_config['speed_m_s']
    from amir_compliance_control.phase3_envelope import travel_envelope
    if a.phase3_extended_travel and not a.xy_phase3:raise ValueError('extended travel requires explicit Phase3')
    envelope=travel_envelope(a.phase3_extended_travel)
    if a.phase3_y_damping_ns_m is not None and (not a.xy_phase3 or not np.isfinite(a.phase3_y_damping_ns_m)
            or not (.05 if a.phase3_extended_travel else .5)<=a.phase3_y_damping_ns_m<=34.6):
        raise ValueError('Phase3 explicit Y damping >=0.5 (extended comparison >=0.05), <=34.6 required')
    if not np.isfinite(a.dual_arm_follow_tolerance) or not 0<a.dual_arm_follow_tolerance<=.01:
        raise ValueError('dual-arm-follow-tolerance must be in (0,0.01] m')
    if not a.dual_arm_only and a.dual_arm_follow_tolerance!=.01:
        raise ValueError('follower tolerance override requires dual ARM_ONLY')
    tracking_tolerance=position_tolerance(a.dual_arm_follow_tolerance)
    # Legacy AF fixture experiments keep their independent constraint policy.
    grasp_translation_tolerance=tracking_tolerance if a.dual_arm_only else .002
    if a.native_contact_cfm is not None and (not a.dual_arm_only or not np.isfinite(a.native_contact_cfm)
            or not .01<=a.native_contact_cfm<=.05):
        raise ValueError('native-contact-cfm requires dual ARM_ONLY and [0.01,0.05]')
    if a.dual_arm_return and not a.dual_arm_only:
        raise ValueError('--dual-arm-return requires --dual-arm-only')
    if not np.isfinite(a.dual_arm_push_speed) or not 0<a.dual_arm_push_speed<=.2:
        raise ValueError('positive finite push speed <=0.2 m/s required')
    push_distance=a.distance if a.dual_arm_push_distance is None else a.dual_arm_push_distance
    if not np.isfinite(push_distance) or not push_distance>0:
        raise ValueError('push distance must be positive and finite')
    if a.dual_arm_only and (not a.native_arm_stroke or a.follower_base_fixture or a.leader_base_distance_calibration
            or a.progressive_stroke):
        raise ValueError('dual arm experiment: native, no base fixture/calibration/progressive base stroke')
    if a.dual_arm_xy and (not a.dual_arm_only or a.dual_arm_return or a.stage not in (('AF-2','AF-3') if a.xy_phase3 else ('AF-2',)) or a.require_speed_fraction):
        raise ValueError('Phase 1 XY requires dual ARM_ONLY AF-2, no legacy return or base speed acceptance')
    if not a.dual_arm_xy and (a.arm_xy_world_x or a.arm_xy_world_y):
        raise ValueError('world XY displacement requires --dual-arm-xy')
    if a.xy_phase2 and not a.dual_arm_xy:raise ValueError('Phase 2 requires explicit dual-arm-xy')
    if a.xy_phase3 and not a.xy_phase2:raise ValueError('Phase 3 requires explicit native XY leader base split')
    if z_config:
        from z_admittance_trial import plan
        xy_plan=plan(ROOT,z_config);dual_speed_policy=xy_plan['speed_policy'];dual_rate=xy_plan
        push_speed=a.speed;push_reach=None
    elif a.dual_arm_xy:
        if a.xy_phase3:
            from phase3_xy_plan import plan
            xy_plan=plan(ROOT,[a.arm_xy_world_x,a.arm_xy_world_y],[a.leader_base_world_x,a.leader_base_world_y],a.speed,a.dual_arm_acceleration,extended_travel=a.phase3_extended_travel)
        elif a.xy_phase2:
            from phase2_xy_plan import plan
            xy_plan=plan(ROOT,[a.arm_xy_world_x,a.arm_xy_world_y],[a.leader_base_world_x,a.leader_base_world_y],a.speed,a.dual_arm_acceleration)
        else:
            from dual_arm_xy_plan import plan
            xy_plan=plan(ROOT,[a.arm_xy_world_x,a.arm_xy_world_y],a.speed,a.dual_arm_acceleration)
        a.distance=float(np.hypot(a.arm_xy_world_x,a.arm_xy_world_y))
        dual_speed_policy=xy_plan['speed_policy'];dual_rate=xy_plan
        push_speed=a.speed;push_reach=None
    elif a.dual_arm_only:
        from dual_arm_workspace import common_reach,push_reach_proof
        if not 0<a.distance<=common_reach(ROOT)['maximum_common_verified_m']:
            raise ValueError('dual arm distance exceeds actual common URDF horizontal reach')
        push_reach=push_reach_proof(ROOT,a.distance,push_distance) if a.dual_arm_return else None
        from dual_arm_speed_policy import select_speed
        dual_speed_policy,dual_rate=select_speed(ROOT,a.distance,a.speed,a.dual_arm_joint_speed,
            a.dual_arm_joint_acceleration,a.dual_arm_acceleration)
        a.speed=dual_speed_policy['selected_speed_m_s']
        push_speed=min(a.speed,a.dual_arm_push_speed)
        push_policy,push_rate=select_speed(ROOT,-push_distance,push_speed,a.dual_arm_joint_speed,
            a.dual_arm_joint_acceleration,a.dual_arm_acceleration,start_offset=a.distance) if a.dual_arm_return else (None,None)
        if a.dual_arm_return:push_speed=push_policy['selected_speed_m_s']
        dual_speed_policy['return_speed_m_s']=push_speed
        dual_speed_policy['reverse_distance_limit_m']=push_distance if a.dual_arm_return else a.distance
    elif (a.dual_arm_joint_speed,a.dual_arm_joint_acceleration,a.dual_arm_acceleration)!=(.03,.15,.0012):
        raise ValueError('dual arm speed policy requires --dual-arm-only')
    if a.follower_base_fixture and not a.native_arm_stroke:raise ValueError('post-grasp base fixture requires native arm stroke')
    if a.progressive_stroke and not a.native_arm_stroke:raise ValueError('progressive stroke requires native arm stroke')
    if a.keep_gui_open and (not a.gui or a.stage!='AF-2'):
        raise ValueError('keep-gui-open requires GUI AF-2')
    if a.pause_gui_after_stop and not (a.keep_gui_open and a.native_arm_stroke):
        raise ValueError('paused review requires native ARM_ONLY GUI keep-open')
    if a.leader_base_distance_calibration and not a.native_arm_stroke:
        raise ValueError('base distance calibration is restricted to native strokes')
    if a.prefer_smt_cores and not a.native_arm_stroke:raise ValueError('CPU experiment is native only')
    if not np.isfinite(a.start_delay_s) or not 0<=a.start_delay_s<=60:
        raise ValueError('start-delay-s must be finite in 0..60 seconds')
    if a.direction!='forward' and a.stage!='AF-2':
        raise ValueError('backward direction is currently an AF-2 transport test only')
    signed_distance=a.distance*(1. if a.direction=='forward' else -1.)
    if ((a.af1_force_axis is None)!=(a.af1_force_sign is None)
            or (a.af1_force_axis is not None and a.stage!='AF-1')):
        raise ValueError('isolated force axis/sign must be paired and require AF-1')
    if a.native_arm_stroke:
        if a.stage not in (('AF-2','AF-3') if a.xy_phase3 else ('AF-2',)) or a.direction!='forward' or not (0<a.distance<=(envelope['world_norm_m'] if a.xy_phase3 else .5) and 0<a.speed<=(.2 if a.dual_arm_only else .005)):
            raise ValueError('native compensated stroke: AF-2 forward, <=0.5m base and <=0.005m/s only')
        if not os.getenv('IGN_PARTITION','').startswith('amir_cp9_'):raise ValueError('native preparation requires isolated amir_cp9_ partition')
        from amir_native_arm_support import controller_isolation_evidence,verify_loaded_controller
        controller_isolation=controller_isolation_evidence()
    elif not (0<a.distance<=.01 and 0<a.speed<=.01): raise ValueError('micro-test envelope exceeded')
    if a.leader_acceleration is not None and (not np.isfinite(a.leader_acceleration)
            or not 0<a.leader_acceleration<=.01 or a.stage=='AF-0'):
        raise ValueError('AF acceleration must be positive and <=0.01 m/s^2; not a legacy AF-0 option')
    if a.leader_reference_acceleration is not None and (not np.isfinite(a.leader_reference_acceleration)
            or not 0<a.leader_reference_acceleration<=.01 or a.stage=='AF-0'):
        raise ValueError('positive experimental reference acceleration <=0.01 required')
    if a.fault_during_motion and a.stage!='AF-3':raise ValueError('fault-during-motion requires AF-3')
    if (not np.isfinite(a.fault_min_speed_fraction) or not 0<=a.fault_min_speed_fraction<=1
            or (a.fault_min_speed_fraction and (not a.fault_during_motion or a.fault=='saturation'))):
        raise ValueError('speed-fraction injection requires moving AF-3; saturation boundary is tested separately')
    if not np.isfinite(a.require_speed_fraction) or not 0<=a.require_speed_fraction<=1 or (a.require_speed_fraction and a.stage!='AF-2'):
        raise ValueError('speed fraction must be in [0,1] and is an AF-2 check')
    for v in (a.virtual_mass_kg,a.virtual_damping_ns_m):
        if v is not None and (not np.isfinite(v) or v<=0 or a.stage=='AF-0'):
            raise ValueError('virtual mechanics overrides must be finite positive AF experiment values')
    if a.virtual_stiffness_n_m is not None and (not np.isfinite(a.virtual_stiffness_n_m)
            or a.virtual_stiffness_n_m<0 or a.stage=='AF-0'):
        raise ValueError('nonnegative finite virtual stiffness required')
    if a.dual_arm_only and a.virtual_stiffness_n_m is not None and a.virtual_stiffness_n_m>1.:
        raise ValueError('dual-arm local home spring experiment must remain in [0,1] N/m')
    if a.arm_horizon is not None and (not np.isfinite(a.arm_horizon) or not .02<=a.arm_horizon<=.1):
        raise ValueError('AF arm horizon must remain in [0.02,0.1] seconds')
    if a.wrench_cutoff_hz is not None and (not np.isfinite(a.wrench_cutoff_hz) or a.wrench_cutoff_hz<=0):
        raise ValueError('positive finite experimental wrench cutoff required')
    if os.getenv('ROS_LOCALHOST_ONLY')!='1' or not os.getenv('IGN_PARTITION') or not os.getenv('ROS_DOMAIN_ID'):
        raise ValueError('explicit isolated localhost ROS domain and Gazebo partition required')
    if a.simulation_profile=='lightweight' and (not a.native_arm_stroke or a.follower_base_fixture or a.native_contact_cfm is not None):
        raise ValueError('lightweight environment requires native contact without fixture/solver variants')
    out=a.output.resolve();out.mkdir(parents=True,exist_ok=False);folder=out/'generated';folder.mkdir()
    history_compact=a.phase3_extended_travel or bool(z_config)
    observer_gc=None
    if history_compact:
        from observer_gc import BoundedObserverGC
        observer_gc=BoundedObserverGC(out)
    cpu_policy=None
    if a.prefer_smt_cores:
        from af_cpu_affinity import prefer_smt_cores
        cpu_policy=prefer_smt_cores()
        (out/'cpu_affinity.json').write_text(json.dumps(cpu_policy,indent=2))
    if a.native_arm_stroke:
        (out/'controller_isolation.json').write_text(json.dumps(controller_isolation,indent=2))
    (out/'command.json').write_text(json.dumps({'argv':__import__('sys').argv,
        'env':{k:os.getenv(k) for k in ('ROS_DOMAIN_ID','IGN_PARTITION','ROS_LOCALHOST_ONLY')},
        'stage':a.stage,'fault':a.fault,'base_fixture':'post-grasp Gazebo kinematic base velocity clamp' if a.follower_base_fixture else 'none; original wheel/floor physics',
        'grasp_fixture':'native friction contact (CP13 preparation)' if a.native_arm_stroke else 'fixed constraint; weld_cfm=0.1 (existing CP6)'},indent=2))
    code=ROOT/'src/humbleble_ws/amir_compliance_control'
    sources=[Path(__file__),Path(__file__).with_name('amir_af_local_trace.py'),
             Path(__file__).with_name('af_gui_hold.py'),Path(__file__).with_name('arm_only_micro_runtime.py'),
             Path(__file__).with_name('af_cpu_affinity.py'),
             ROOT/'src/humbleble_ws/cooperative_transport_bringup/launch/compliance_round_trip.launch.py',
             ROOT/'src/humbleble_ws/cooperative_transport_bringup/launch/compliance_arm_first.launch.py',
             *code.glob('amir_compliance_control/*.py'),*code.glob('launch/*.py')]
    if a.leader_base_distance_calibration:sources.append(a.leader_base_distance_calibration.resolve())
    if z_config:sources += [ROOT/'tools'/name for name in ('z_admittance_trial.py','z_assist_observation.py','z_ascent_evidence.py','z_observer_coherence.py','z_admittance_runtime.py','z_ungrasped_probe.py','compact_history.py','observer_gc.py','z_motion_progress.py','z_downward_plan.py','native_preparation_cache.py')]
    if z_config:sources += [ROOT/'src/humbleble_ws/cooperative_transport_bringup/launch'/name
        for name in ('compliance_z_admittance.launch.py','compliance_z_round_trip.launch.py','compliance_z_lower_return.launch.py')]
    if a.native_arm_stroke:
        sources += [ROOT/'tools/native_simulation_environment.py',
                    ROOT/'src/humbleble_ws/amir740_ros/amir_gazebo/launch/robot_bringup.launch.py',
                    ROOT/'src/humbleble_ws/cooperative_transport_bringup/launch/compliance_round_trip_scene.launch.py',
                    ROOT/'src/humbleble_ws/cooperative_transport_bringup/config/compliance_lightweight_gui.config']
        sources += [Path(__file__).with_name(name) for name in ('amir_native_arm_support.py',
            'native_arm_stroke_runtime.py','cp9_transport_preparation.py','amir_cp9_grasp_preparation.py')]
        if a.dual_arm_only:
            sources += [ROOT/'tools/dual_arm_only_runtime.py',ROOT/'tools/dual_arm_preparation.py',ROOT/'tools/dual_arm_single_probe.py',ROOT/'tools/dual_arm_workspace.py']
            sources += [ROOT/'tools/dual_arm_speed_policy.py',ROOT/'tools/dual_arm_sequence.py']
            if a.xy_phase2:sources += [ROOT/'tools'/n for n in ('phase2_xy_plan.py','phase2_xy_preparation.py','phase2_xy_evidence.py','amir_phase2_xy_report.py')]
            if a.xy_phase3:sources += [ROOT/'tools'/n for n in ('phase3_xy_plan.py','phase3_base_metrology.py','phase3_xy_evidence.py','amir_phase3_xy_report.py','phase3_local_replay.py','extended_grip_evidence.py','observer_gc.py','deferred_xy_evidence.py')]
            if a.dual_arm_xy:sources += [ROOT/'tools'/n for n in ('dual_arm_xy_plan.py','dual_arm_xy_runtime.py','dual_arm_xy_evidence.py','amir_xy_report.py')]
            if a.phase3_extended_travel:sources += [ROOT/'tools'/n for n in ('xy_motion_progress.py','xy_motion_progress_gui.py','compact_history.py')]
            sources += [ROOT/'src/humbleble_ws/cooperative_transport_bringup/config/compliance_dual_arm_gui.config']
            if a.phase3_extended_travel:sources += [ROOT/'src/humbleble_ws/cooperative_transport_bringup/config/compliance_extended_xy_gui.config']
        sources += list((ROOT/'src/vendor/joint_trajectory_controller').rglob('*.cpp'))
        sources += [ROOT/'src/vendor/joint_trajectory_controller/AMIR_PATCH.json']
        if a.follower_base_fixture:
            sources += [ROOT/'src/humbleble_ws/amir_follower_gazebo/src/base_hold_fixture.cpp',
                ROOT/'src/humbleble_ws/amir_follower_gazebo/CMakeLists.txt',
                ROOT/'src/humbleble_ws/cooperative_transport_bringup/launch/compliance_native_arm_scene.launch.py']
    (out/'source_hashes.json').write_text(json.dumps({str(f.relative_to(ROOT)):sha(f) for f in sources},indent=2))
    for source in sources:
        copy=out/'source_snapshot'/source.relative_to(ROOT)
        copy.parent.mkdir(parents=True,exist_ok=True);copy.write_bytes(source.read_bytes())
    processes=[];logs=[];paused=[];rows=[];events=[];latest={};state={};gates={};interlocks={};poses={};adm={};status={}
    if history_compact:
        from compact_history import CompactHistory
        rows=CompactHistory();events=CompactHistory()
    deferred_xy=None
    motion_progress=None
    if a.phase3_extended_travel:
        from xy_motion_progress import MotionProgress
        motion_progress=MotionProgress(out,[a.arm_xy_world_x,a.arm_xy_world_y],xy_plan['duration_s'],
            emit=lambda message:print(message,flush=True))
    if z_config:
        from z_motion_progress import ZMotionProgress
        motion_progress=ZMotionProgress(out,z_config['displacement_xyz_m'])
    grasp={};grasp_wall={};sim=[0.];phase=['startup'];filtered=[None];filter_state=[''];base={};output={};final_output={};qcmd={};models={};pose_receipt_sim={};pose_source_stamp={};odom_peak={}
    gui_holding=[False];gui_process=[None];gui_clients=[]
    native_prep={};native_monitor={};native_maintenance={};native_jtc_samples={r:[] for r in ('leader','follower')}
    native_maintenance_event_key={}
    native_monitor_wall={};native_wrench_limits={}
    native_base_home={};native_base_radii={};native_leader_debug={};native_grasp_offsets={};native_grasp_world_offsets={};native_payload_rotation_home=[None]
    native_wrench_violation_since={}
    base_fixture_state=['unknown']
    if a.native_arm_stroke:
        import yaml
        native_wrench_limits=yaml.safe_load((ROOT/'src/humbleble_ws/cooperative_transport_control/config/friction_transport.yaml').read_text())['/**']['ros__parameters']
    constraint_home={};last_record=[0.];applied=[0.]*6;last_force=[0.]
    injected_constraint_error=[0.];constraint_stop=[None]
    trace=(out/'events.jsonl').open('w',buffering=1)
    z_alignment_trace=(out/'z_observer_unaligned.jsonl').open('w',buffering=1) if z_config else None
    jtc_trace=(out/'jtc_state_samples.jsonl').open('w',buffering=1);jtc_state={}
    local_trace=LocalControlTrace(out)
    def start(name,argv):
        if name in ('gui','motion_progress_gui') and a.dual_arm_only:
            from af_cpu_affinity import gui_command
            argv,proof=gui_command(argv,cpu_policy)
            (out/(name+'_cpu_affinity.json')).write_text(json.dumps(proof,indent=2))
        if a.native_arm_stroke and name=='grasp_monitor':argv=[*argv,'hold_safe_force_imbalance:=true','simulation_source_watchdog:=true']
        if z_config and name=='grasp_monitor' and z_config.get('grip_position_hold_validation'):
            argv=[*argv,'position_hold_only:=true']
        f=(out/(name+'.log')).open('w');logs.append(f)
        proc=subprocess.Popen(argv,stdout=f,stderr=subprocess.STDOUT,start_new_session=True);processes.append(proc)
        return proc
    # Keep the ROS context alive on launch Ctrl+C so finally can request the
    # shared stop, verify grip/hold and reap the separately owned process groups.
    cancel_requested=[None];cleaning_up=[False]
    rclpy.init(args=[],signal_handler_options=SignalHandlerOptions.NO)
    old_signals={s:signal.getsignal(s) for s in (signal.SIGINT,signal.SIGTERM)}
    def cancel(signum,frame):cancel_requested[0]=signal.Signals(signum).name
    for s in old_signals:signal.signal(s,cancel)
    n=rclpy.create_node('af_experiment_recorder')
    recorder_pump=None
    if z_config:
        from z_observer_coherence import ZRecorderPump
        recorder_pump=ZRecorderPump(n)
    def spin_recorder(timeout):
        if recorder_pump is not None:recorder_pump.spin_once(timeout)
        else:rclpy.spin_once(n,timeout_sec=timeout)
    first_guard_stop=[None]
    def event(kind,r,value,serialized_value=None):
        if gui_holding[0]:return
        row={'sim_time':sim[0],'wall_time':time.monotonic(),'phase':phase[0],'kind':kind,'robot':r,'value':value}
        if kind.endswith('guard_stop') and first_guard_stop[0] is None:
            reason=kind
            if kind=='native_grasp_translation_guard_stop':
                reason=f"{value['robot']} grasp offset {value['residual_m']*1000:.3f} mm exceeds {grasp_translation_tolerance*1000:g} mm"
            first_guard_stop[0]={**row,'reason':reason}
        events.append(row);trace.write(received_json_line(row,serialized_value))
    subs=[]
    def receive_arm_actuator(msg):
        # Evaluation only: measure request-to-final-JTC interpolation latency.
        event('arm_actuator_cmd','follower',{
            'stamp_s':msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9,
            'positions':list(msg.points[-1].positions) if msg.points else [],
            'points':[{'positions':list(p.positions),
                       'time_from_start_s':p.time_from_start.sec+p.time_from_start.nanosec*1e-9}
                      for p in msg.points],
            'horizon_s':msg.points[-1].time_from_start.sec+msg.points[-1].time_from_start.nanosec*1e-9 if msg.points else None})
    from trajectory_msgs.msg import JointTrajectory
    subs.append(n.create_subscription(JointTrajectory,'/follower/arm_controller/joint_trajectory',receive_arm_actuator,10))
    def receive_jtc(msg,robot='follower'):
        value={'robot':robot,'sim_time':sim[0],'wall_time':time.monotonic(),'phase':phase[0],
            'stamp_s':msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9,'joint_names':list(msg.joint_names)}
        for name in ('reference','feedback','output','error'):
            point=getattr(msg,name)
            value[name+'_positions']=list(point.positions);value[name+'_velocities']=list(point.velocities)
        if robot=='follower':jtc_state.clear();jtc_state.update(value)
        if a.native_arm_stroke and phase[0] in ('servo_probe_readiness','servo_probe'):
            native_jtc_samples[robot].append(value)
        if not gui_holding[0]:jtc_trace.write(json.dumps(value)+'\n')
    subs.append(n.create_subscription(JointTrajectoryControllerState,'/follower/arm_controller/controller_state',receive_jtc,qos_profile_sensor_data))
    if a.native_arm_stroke:
        subs.append(n.create_subscription(String,'/leader/arm_compensation/debug',lambda m:native_leader_debug.update(json.loads(m.data)),1000 if a.xy_phase3 or z_config else 10))
        subs.append(n.create_subscription(JointTrajectoryControllerState,'/leader/arm_controller/controller_state',
            lambda m:receive_jtc(m,'leader'),qos_profile_sensor_data))
        for robot in ('leader','follower'):
            for suffix,dest in (('grasp/debug',native_prep),('grasp/monitor_debug',native_monitor),('grasp/maintenance_debug',native_maintenance)):
                def receive_native(m,r=robot,d=dest,component=suffix):
                    value=json.loads(m.data)
                    if value.get('first_fault_context') and not d.get(r,{}).get('first_fault_context'):
                        event('native_grasp_component_fault',r,{'component':component,'context':value['first_fault_context']})
                    d[r]=value
                    if z_config and d is native_maintenance:
                        key=tuple(value.get(k) for k in ('state','reason','sent_goals','accepted_goals',
                            'last_command_rad','last_command_sim_s','position_hold_only'))
                        if key!=native_maintenance_event_key.get(r):
                            event('native_grip_maintenance_transition',r,value,serialized_value=m.data)
                            native_maintenance_event_key[r]=key
                    if d is native_monitor:
                        native_monitor_wall[r]=time.monotonic()
                        if a.phase3_extended_travel or z_config:event('native_grasp_monitor_sample',r,value,serialized_value=m.data)
                subs.append(n.create_subscription(String,'/'+robot+'/'+suffix,receive_native,10))
        if a.follower_base_fixture:
            subs.append(n.create_subscription(String,'/experiment/follower/base_fixture/state',lambda m:base_fixture_state.__setitem__(0,m.data),10))
    def receive_local(m,robot,key):
        latest[robot,key]=m
        if key=='odom':odom_peak[robot]=max(odom_peak.get(robot,0.),abs(m.twist.twist.linear.x))
        if key=='ft':trace_wrench(m,robot,'raw')
        if key=='ft' and a.native_arm_stroke and status.get('armed') and robot in models and (robot,'q') in latest:
            mapping=dict(zip(latest[robot,'q'].name,latest[robot,'q'].position))
            grasp_point,sensor=models[robot].frames([mapping[name] for name in models[robot].names])
            w=m.wrench;absolute=at_grasp([w.force.x,w.force.y,w.force.z,w.torque.x,w.torque.y,w.torque.z],sensor,grasp_point,1.)
            if (np.linalg.norm(absolute[:2])>=native_wrench_limits['planar_force_stop']
                    or abs(absolute[2])>=native_wrench_limits['vertical_force_stop']
                    or np.linalg.norm(absolute[3:])>=native_wrench_limits['torque_stop']):
                wall=time.monotonic()
                if robot not in native_wrench_violation_since:native_wrench_violation_since[robot]=wall
                if wall-native_wrench_violation_since[robot]>=native_wrench_limits['fault_duration'] and constraint_stop[0] is None:
                    event('inherited_native_absolute_wrench_stop',robot,absolute.tolist())
                    constraint_stop[0]=constraint_stop_client.call_async(Trigger.Request())
            else:native_wrench_violation_since.pop(robot,None)
    def trace_wrench(msg,robot,kind):
        if gui_holding[0]:return
        w=msg.wrench
        local_trace.wrench(kind=kind,robot=robot,phase=phase[0],
            source_stamp_s=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9,
            receipt_sim_time_s=sim[0],receipt_wall_time_s=time.monotonic(),
            frame_id=msg.header.frame_id,admittance_enabled=bool(adm.get('enabled')),
            values=[w.force.x,w.force.y,w.force.z,w.torque.x,w.torque.y,w.torque.z])
    def receive_filtered(msg):
        filtered[0]=msg
        trace_wrench(msg,'follower','filtered')
    def receive_admittance(msg):
        value=json.loads(msg.data)
        adm.update(value)
        if not gui_holding[0]:
            local_trace.control(value,phase=phase[0],receipt_sim_time_s=sim[0],
                                receipt_wall_time_s=time.monotonic(),serialized_value=msg.data)
    for r in ('leader','follower'):
        for key,suffix,typ in [('q','joint_states',JointState),('odom','mecanum_drive_controller/odometry',Odometry),('ft','ft_sensor',WrenchStamped)]:
            subs.append(n.create_subscription(typ,f'/{r}/{suffix}',lambda m,r=r,k=key:receive_local(m,r,k),qos_profile_sensor_data))
        for key,topic,dest in [('endpoint',f'/{r}/transport/state',state),('gate',f'/{r}/safety_debug',gates),('interlock',f'/{r}/interlock/debug',interlocks)]:
            subs.append(n.create_subscription(String,topic,lambda m,r=r,d=dest:d.__setitem__(r,json.loads(m.data)),10))
        def receive_grasp(m,r=r):
            grasp[r]=m.data;grasp_wall[r]=time.monotonic()
        subs.append(n.create_subscription(String,f'/{r}/grasp/state',receive_grasp,10))
        def base_cb(m,r=r):
            base[r]=[m.twist.linear.x,m.twist.linear.y,m.twist.angular.z];event('base_cmd',r,base[r])
        def output_cb(m,r=r):
            output[r]=[m.linear.x,m.linear.y,m.angular.z];event('rover_twist',r,output[r])
        def final_output_cb(m,r=r):
            final_output[r]=[m.linear.x,m.linear.y,m.angular.z];event('base_final_reference',r,final_output[r])
        def arm_cb(m,r=r):
            qcmd[r]=list(m.points[-1].positions) if m.points else [];event('arm_cmd',r,qcmd[r])
        from trajectory_msgs.msg import JointTrajectory
        subs += [n.create_subscription(TwistStamped,f'/{r}/base_cmd',base_cb,10),
                 n.create_subscription(Twist,f'/{r}/rover_twist',output_cb,10),
                 n.create_subscription(Twist,f'/{r}/mecanum_drive_controller/reference_unstamped',final_output_cb,10),
                 n.create_subscription(JointTrajectory,f'/{r}/arm_joint_cmd',arm_cb,10)]
    def receive_poses(msg):
        for t in msg.transforms:
            poses[t.child_frame_id]=t.transform;pose_receipt_sim[t.child_frame_id]=sim[0]
            pose_source_stamp[t.child_frame_id]=t.header.stamp.sec+t.header.stamp.nanosec*1e-9
    subs += [n.create_subscription(Clock,'/clock',lambda m:sim.__setitem__(0,m.clock.sec+m.clock.nanosec*1e-9),qos_profile_sensor_data),
             n.create_subscription(String,'/transport/safety_status',lambda m:status.update(json.loads(m.data)),10),
             n.create_subscription(String,'/follower/admittance/debug',receive_admittance,1000 if a.xy_phase3 or z_config else 10),
             n.create_subscription(String,'/follower/wrench_status',lambda m:filter_state.__setitem__(0,m.data),10),
             n.create_subscription(WrenchStamped,'/follower/wrench_filtered',receive_filtered,qos_profile_sensor_data),
             n.create_subscription(TFMessage,'/world/cooperative_transport/pose/info',receive_poses,qos_profile_sensor_data)]
    goal=n.create_publisher(Vector3Stamped,'/leader/transport_goal',1)
    excitation=n.create_publisher(Wrench,'/experiment/follower/calibration_wrench',1)
    base_fixture_lock=n.create_publisher(Empty,'/experiment/follower/base_fixture/lock',1) if a.follower_base_fixture else None
    attach={r:n.create_publisher(Empty,f'/{r}/grasp/attach',1) for r in ('leader','follower')}
    report={'passed':False,'stage':a.stage,'fault':a.fault,'native_arm_stroke':a.native_arm_stroke,
            'follower_control_rate_hz':a.follower_control_rate_hz,'kinematics_cache_enabled':a.kinematics_cache_enabled,
            'observer_history_format':'shared_schema_values_v1' if history_compact else 'dictionaries',
            'dual_arm_only':a.dual_arm_only,
            'phase3_extended_travel':a.phase3_extended_travel,'xy_phase2':a.xy_phase2,'xy_phase3':a.xy_phase3,'phase':3 if a.xy_phase3 else 2 if a.xy_phase2 else 1,
            'leader_base_world_xy_m':[a.leader_base_world_x,a.leader_base_world_y] if a.xy_phase2 else [0.,0.],
            'dual_arm_return':a.dual_arm_return,
            'dual_arm_xy':a.dual_arm_xy,'requested_world_xy_m':[a.arm_xy_world_x,a.arm_xy_world_y] if a.dual_arm_xy else None,
            'follower_tracking_tolerance_m':a.dual_arm_follow_tolerance if a.dual_arm_only else None,
            'dual_arm_stiffness_n_m':(a.virtual_stiffness_n_m or 0.) if a.dual_arm_only else None,
            'native_contact_cfm':a.native_contact_cfm,
            'simulation_profile':a.simulation_profile,
            'leader_push_speed_m_s':push_speed if a.dual_arm_only else None,
            'leader_push_distance_m':push_distance if a.dual_arm_only else None,
            'leader_arm_signed_strokes_m':[a.distance,-push_distance] if a.dual_arm_return else [signed_distance],
            'grasp_fixture':'native friction contact' if a.native_arm_stroke else 'fixed constraint',
            'follower_base_fixture':a.follower_base_fixture}
    if z_config:report['z_experiment']=z_config
    constraint_stop_client=n.create_client(Trigger,'/transport/safety/stop')
    z_follow_guard=None
    z_floor_guard=[None]
    if z_config and z_config.get('return_to_start'):
        from z_admittance_trial import ZFollowingGuard
        z_follow_guard=ZFollowingGuard()
    z_observer=None
    if z_config:
        from z_observer_coherence import ZObserverCoherence,NOMINAL_PHASES
        z_observer=ZObserverCoherence()
    z_ascent_evidence=None
    if z_config and z_config.get('return_to_start'):
        from z_ascent_evidence import ZAscentEvidence
        z_ascent_evidence=ZAscentEvidence(z_config,a.dual_arm_follow_tolerance)
    def native_grip_held(robot=None):
        return all(time.monotonic()-native_monitor_wall.get(r,0.)<.25
            and all(native_monitor.get(r,{}).get('own_contacts',{}).get(side) is True
                    and 8.<=native_monitor[r].get('own_forces_N',{}).get(side,float('inf'))<=26.
                    for side in ('left','right')) for r in ((robot,) if robot else ('leader','follower')))
    def vector(w):return [w.force.x,w.force.y,w.force.z,w.torque.x,w.torque.y,w.torque.z]
    def z_source_stamps():
        stamps={}
        for robot in ('leader','follower'):
            for kind,name in [('q','joint'),('ft','wrench'),('odom','odom')]:
                msg=latest.get((robot,kind))
                if msg is not None:stamps[robot+'_'+name]=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        if filtered[0] is not None:
            stamps['filtered_wrench']=filtered[0].header.stamp.sec+filtered[0].header.stamp.nanosec*1e-9
        for robot in ('leader','follower','cooperative_payload'):
            if robot in pose_receipt_sim:stamps[robot+'_GT_receipt']=pose_receipt_sim[robot]
        return sim[0],stamps
    def z_pending_raw(value):
        # Preserve the actual unsynchronized inputs, rather than inventing an
        # FK measurement or silently dropping a timed sample. No ROS messages
        # or targets are sent to either controller by this recorder operation.
        raw={}
        for robot in ('leader','follower'):
            raw[robot]={}
            q=latest.get((robot,'q'));w=latest.get((robot,'ft'));o=latest.get((robot,'odom'))
            if q is not None:raw[robot]['joint_states']={'names':list(q.name),'position':list(q.position),
                'velocity':list(q.velocity),'effort':list(q.effort),'frame_id':q.header.frame_id}
            if w is not None:raw[robot]['wrench']={'value':vector(w.wrench),'frame_id':w.header.frame_id}
            if o is not None:
                p=o.pose.pose;t=o.twist.twist
                raw[robot]['odom']={'frame_id':o.header.frame_id,'child_frame_id':o.child_frame_id,
                    'position':[p.position.x,p.position.y,p.position.z],
                    'quaternion_xyzw':[p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w],
                    'linear_velocity':[t.linear.x,t.linear.y,t.linear.z],
                    'angular_velocity':[t.angular.x,t.angular.y,t.angular.z]}
        value={**value,'raw_inputs':raw,'follower_admittance':adm.copy(),
            'base_commands':base.copy(),'base_actuator_commands':output.copy(),
            'final_base_references':final_output.copy(),'arm_commands':qcmd.copy(),
            'native_grasp_monitors':native_monitor.copy(),
            'evaluation_only_world_poses':{name:[p.translation.x,p.translation.y,p.translation.z,
                p.rotation.x,p.rotation.y,p.rotation.z,p.rotation.w] for name,p in poses.items()}}
        for key in ('source_stamps_s','ages_s'):
            value[key]={k:v if np.isfinite(v) else None for k,v in value[key].items()}
        z_alignment_trace.write(json.dumps({'sim_time':sim[0],'wall_time':time.monotonic(),
            'phase':phase[0],'value':value})+'\n')
        event('z_observer_alignment_pending','recorder',{'raw_input_log':'z_observer_unaligned.jsonl',
            'raw_snapshot_number':z_observer.metrics['deferred_raw_snapshots'],
            'source_stamps_s':value['source_stamps_s'],'ages_s':value['ages_s']})
    def z_alignment_spin():
        if cancel_requested[0]:raise RuntimeError('requested stop signal: '+cancel_requested[0])
        if status.get('fault'):raise RuntimeError('shared stop: '+status['fault'])
        spin_recorder(.001)
    record_field_names=RecordFieldNames()
    def record():
        if z_observer is not None:
            if not cleaning_up[0] and phase[0] in NOMINAL_PHASES and adm.get('enabled'):
                z_observer.acquire(z_source_stamps,z_alignment_spin,z_pending_raw,
                    lambda value:event('z_observer_alignment_ready','recorder',value))
            else:z_observer.inactive()
        row={'wall_time':time.monotonic(),'sim_time':sim[0],'phase':phase[0],'mode':adm.get('mode','ARM_BASE' if a.stage=='AF-0' else 'ARM_ONLY'),
             'position_tracking_tolerance_m':tracking_tolerance if a.dual_arm_only else '',
             'grasp_translation_tolerance_m':grasp_translation_tolerance,
             'stop_reason':first_guard_stop[0]['reason'] if first_guard_stop[0] else status.get('fault',''),
             'follower_reason':adm.get('reason',''), 'admittance_enabled':adm.get('enabled',False)}
        if a.follower_base_fixture:row['follower_base_fixture_state']=base_fixture_state[0]
        def fields(prefix,v):
            if v is not None:
                if isinstance(v,(list,tuple,np.ndarray)):
                    for name,x in zip(record_field_names.array(prefix,len(v)),v):row[name]=float(x)
                elif isinstance(v,(int,float,bool,str)):row[record_field_names.scalar(prefix)]=v
        for k,v in adm.items(): fields('adm_'+k,v)
        if a.dual_arm_only:
            stages={'startup':'INIT','servo_probe':'INIT','servo_probe_readiness':'INIT',
                    'BASE_APPROACH':'BASE_APPROACH','BASE_STOP':'BASE_STOP','pre_grasp':'BASE_STOP',
                    'DUAL_GRASP':'DUAL_GRASP','explicit_monitor_handoff':'DUAL_GRASP',
                    'home':'SETTLE_AND_BIAS','SETTLE_AND_BIAS':'SETTLE_AND_BIAS','tare':'SETTLE_AND_BIAS',
                    'baseline':'ARM_ONLY','stationary_before_goal':'ARM_ONLY','leader_translation':'ARM_ONLY',
                    'pull_hold':'HOLD','leader_push':'ARM_ONLY','HOLD':'HOLD'}
            record.experiment_state=stages.get(phase[0],getattr(record,'experiment_state','INIT'))
            if a.xy_phase2 and phase[0]=='leader_translation':record.experiment_state='LEADER_BASE_ARM_FOLLOWER_ARM_ONLY'
            row['experiment_state']='ABORT' if report.get('error') else record.experiment_state
            if z_config and adm.get('enabled') and not report.get('error'):
                row['experiment_state']=adm.get('predicted_state','ARM_ONLY')
        if a.native_arm_stroke:
            for k,v in native_leader_debug.items():fields('leader_comp_'+k,v)
        for k in ('reference_positions','feedback_positions','feedback_velocities','output_positions','error_positions'):
            fields('follower_jtc_'+k,jtc_state.get(k))
        row['follower_jtc_stamp_s']=jtc_state.get('stamp_s')
        for r in ('leader','follower'):
            fields(r+'_base_cmd',base.get(r));fields(r+'_rover_twist',output.get(r));fields(r+'_q_cmd',qcmd.get(r))
            fields(r+'_base_final_reference',final_output.get(r))
            row[r+'_state']=state.get(r,{}).get('state');row[r+'_grasp']=grasp.get(r)
            if a.native_arm_stroke:
                row[r+'_native_monitor_state']=native_monitor.get(r,{}).get('state')
                row[r+'_maintenance_state']=native_maintenance.get(r,{}).get('state')
                row[r+'_maintenance_reason']=native_maintenance.get(r,{}).get('reason')
                row[r+'_maintenance_heartbeat_age_wall_s']=native_monitor.get(r,{}).get('maintenance_heartbeat_age_wall_s')
                row[r+'_keeper_tick_gap_wall_s']=native_maintenance.get(r,{}).get('tick_gap_wall_s')
                for side in ('left','right'):
                    fields(r+'_native_'+side+'_force_N',native_monitor.get(r,{}).get('own_forces_N',{}).get(side))
                    fields(r+'_native_'+side+'_contact',native_monitor.get(r,{}).get('own_contacts',{}).get(side))
            if (r,'q') in latest:
                m=latest[r,'q'];q=dict(zip(m.name,m.position));v=dict(zip(m.name,m.velocity))
                row[r+'_joint_stamp_s']=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
                if r in models:
                    arm=[q[k] for k in models[r].names];fields(r+'_q_actual',arm);fields(r+'_qdot_actual',[v[k] for k in models[r].names])
                    fields(r+'_wheel_qdot_actual_rad_s',[v[k] for k in ('front_left_joint','front_right_joint','back_left_joint','back_right_joint')])
                    try:
                        tcp,sensor=models[r].frames(arm);fields(r+'_p_actual',tcp)
                        row[r+'_fk_valid']=True
                    except ValueError as exc:
                        # During native controller discovery an initial zero
                        # state can lie just outside a URDF bound. Preserve raw
                        # q and invalid-FK evidence, without treating startup as
                        # an armed transport sample. No q is clamped/fabricated.
                        if not a.native_arm_stroke or status.get('armed'):raise
                        row[r+'_fk_valid']=False;row[r+'_fk_error']=str(exc)
                    if not a.native_arm_stroke and r in poses and 'cooperative_payload' in poses and constraint_home:
                        anchor=ET.parse(folder/'world.sdf').find(f"world/model[@name='cooperative_payload']/link[@name='grasp_r{1 if r=='leader' else 2}_link']/pose")
                        xyzrpy=anchor.text.split();el=ET.Element('origin',xyz=' '.join(xyzrpy[:3]),rpy=' '.join(xyzrpy[3:]))
                        error=(pose_matrix(poses['cooperative_payload'])@origin(el))[:3,3]-(pose_matrix(poses[r])@sensor)[:3,3]
                        if r not in constraint_home:constraint_home[r]=error
                        row[r+'_constraint_error_m']=float(np.linalg.norm(error-constraint_home[r]))
            if (r,'ft') in latest:
                m=latest[r,'ft'];fields(r+'_wrench_raw',vector(m.wrench))
                row[r+'_wrench_stamp_s']=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
                row[r+'_wrench_frame']=m.header.frame_id
            if (r,'odom') in latest:
                m=latest[r,'odom'];fields(r+'_odom_pose',[m.pose.pose.position.x,m.pose.pose.position.y,m.pose.pose.orientation.z,m.pose.pose.orientation.w])
                fields(r+'_odom_twist',[m.twist.twist.linear.x,m.twist.twist.linear.y,m.twist.twist.angular.z])
                row[r+'_odom_stamp_s']=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
            for k in ('reaction_torque_Nm','peak_reaction_torque_Nm'):fields(r+'_'+k,gates.get(r,{}).get(k))
            if r in poses:
                fields(r+'_gt_position',[poses[r].translation.x,poses[r].translation.y,poses[r].translation.z])
                row[r+'_gt_receipt_sim_time']=pose_receipt_sim[r]
                row[r+'_gt_source_stamp_s']=pose_source_stamp[r]
                if a.dual_arm_only:
                    row[r+'_gt_yaw_rad']=2*np.arctan2(poses[r].rotation.z,poses[r].rotation.w)
                    if row.get(r+'_fk_valid'):
                        fields(r+'_tcp_world_evaluation',(pose_matrix(poses[r])@np.r_[row[r+'_p_actual_0'],row[r+'_p_actual_1'],row[r+'_p_actual_2'],1.])[:3])
        if 'cooperative_payload' in poses:
            payload=poses['cooperative_payload']
            fields('payload_model_gt_position',[payload.translation.x,payload.translation.y,payload.translation.z])
            fields('payload_model_gt_orientation_xyzw',[
                payload.rotation.x,payload.rotation.y,payload.rotation.z,payload.rotation.w])
            row['payload_model_gt_receipt_sim_time']=pose_receipt_sim['cooperative_payload']
            row['payload_model_gt_source_stamp_s']=pose_source_stamp['cooperative_payload']
        if filtered[0] is not None:
            fields('wrench_filtered',vector(filtered[0].wrench))
            row['filtered_wrench_stamp_s']=filtered[0].header.stamp.sec+filtered[0].header.stamp.nanosec*1e-9
        row['injected_constraint_error_m']=injected_constraint_error[0]
        error=max(row.get('leader_constraint_error_m',0.),row.get('follower_constraint_error_m',0.),injected_constraint_error[0])
        if a.native_arm_stroke and adm.get('enabled') and all(r in poses for r in ('leader','follower')):
            xy={r:np.array([poses[r].translation.x,poses[r].translation.y]) for r in ('leader','follower')}
            if not native_base_home:native_base_home.update({r:v.copy() for r,v in xy.items()})
            drift=float(max(np.linalg.norm(xy[r]-native_base_home[r]) for r in ('leader','follower')) if a.dual_arm_only and not a.xy_phase2 else np.linalg.norm(xy['follower']-native_base_home['follower']))
            separation=float(np.linalg.norm(xy['leader']-xy['follower']))
            clearance=separation-sum(native_base_radii.values())
            row['follower_gt_drift_since_grasp_m']=drift
            row['base_collision_circle_clearance_m']=clearance
            if a.dual_arm_only and 'cooperative_payload' in poses:
                payload=np.array([poses['cooperative_payload'].translation.x,
                    poses['cooperative_payload'].translation.y,poses['cooperative_payload'].translation.z])
                if a.phase3_extended_travel or z_config:
                    from amir_compliance_control.grasp_geometry import quaternion_matrix,relative_translation
                    q_payload=[getattr(poses['cooperative_payload'].rotation,k) for k in ['x','y','z','w']]
                    payload_rotation=quaternion_matrix(q_payload)
                    if native_payload_rotation_home[0] is None:native_payload_rotation_home[0]=payload_rotation.copy()
                    angle=float(np.arccos(np.clip((np.trace(native_payload_rotation_home[0].T@payload_rotation)-1)/2,-1,1)))
                    row['native_object_rotation_since_grasp_rad']=angle
                    if status.get('armed') and angle>=.01 and constraint_stop[0] is None:
                        event('native_object_rotation_guard_stop','recorder',{'angle_rad':angle})
                        constraint_stop[0]=constraint_stop_client.call_async(Trigger.Request())
                for robot in ('leader','follower'):
                    if robot+'_tcp_world_evaluation_0' not in row:continue
                    tcp=np.array([row[robot+'_tcp_world_evaluation_'+str(i)] for i in range(3)])
                    offset=tcp-payload
                    if robot not in native_grasp_world_offsets:native_grasp_world_offsets[robot]=offset.copy()
                    row[robot+'_native_grasp_world_offset_change_m']=float(np.linalg.norm(offset-native_grasp_world_offsets[robot]))
                    if a.phase3_extended_travel or z_config:offset=relative_translation(tcp,payload,q_payload)
                    if robot not in native_grasp_offsets:native_grasp_offsets[robot]=offset.copy()
                    residual=float(np.linalg.norm(offset-native_grasp_offsets[robot]))
                    row[robot+'_native_grasp_translation_residual_m']=residual
                    if status.get('armed') and position_error_exceeded(residual,grasp_translation_tolerance) and constraint_stop[0] is None:
                        event('native_grasp_translation_guard_stop','recorder',{'robot':robot,'residual_m':residual,'tolerance_m':grasp_translation_tolerance})
                        constraint_stop[0]=constraint_stop_client.call_async(Trigger.Request())
            drift_limit=(z_config.get('controller_parameters',{}).get('z_base_travel_m',.02) if z_mobile else envelope['base_travel_stop_m'] if a.xy_phase3 else .001)
            if status.get('armed') and constraint_stop[0] is None and (drift>=drift_limit or clearance<=a.speed*.15):
                event('native_base_drift_or_collision_stop','recorder',{'drift_m':drift,'circle_clearance_m':clearance})
                constraint_stop[0]=constraint_stop_client.call_async(Trigger.Request())
        if status.get('armed') and position_error_exceeded(error,grasp_translation_tolerance) and constraint_stop[0] is None:
            event('constraint_guard_stop','recorder',error)
            constraint_stop[0]=constraint_stop_client.call_async(Trigger.Request())
        if z_follow_guard is not None:
            measured_gap=z_follow_guard.observe(row)
            row['z_measured_following_difference_m']=measured_gap
            if (measured_gap is not None and status.get('armed') and constraint_stop[0] is None
                    and position_error_exceeded(measured_gap,tracking_tolerance)):
                event('z_following_budget_stop','recorder',{'difference_m':measured_gap,'tolerance_m':tracking_tolerance})
                constraint_stop[0]=constraint_stop_client.call_async(Trigger.Request())
        if z_config and z_config.get('motion_order')=='down_up' and adm.get('enabled') and 'payload_model_gt_position_2' in row:
            from z_downward_plan import DownwardFloorGuard
            if z_floor_guard[0] is None:z_floor_guard[0]=DownwardFloorGuard(folder/'world.sdf')
            low=z_floor_guard[0].lowest(row);row['downward_payload_lowest_z_m']=low
            if status.get('armed') and low<=.05 and constraint_stop[0] is None:
                event('z_downward_floor_clearance_stop','recorder',{'lowest_z_m':low,'minimum_m':.05})
                constraint_stop[0]=constraint_stop_client.call_async(Trigger.Request())
        fields('applied_wrench',applied)
        if z_ascent_evidence is not None:z_ascent_evidence.observe(row)
        rows.append(row)
        if motion_progress is not None:motion_progress.update(row)
    def step():
        if gui_process[0] is not None and gui_process[0].poll() is not None and not cleaning_up[0]:
            cancel_requested[0]='GUI_CLIENT_EXIT'
        if cancel_requested[0] and not cleaning_up[0]:
            raise RuntimeError('requested stop signal: '+cancel_requested[0])
        spin_recorder(.001);now=time.monotonic()
        if now-last_force[0]>.025:
            w=Wrench();w.force.x,w.force.y,w.force.z,w.torque.x,w.torque.y,w.torque.z=applied;excitation.publish(w);last_force[0]=now
        if now-last_record[0]>.02:
            last_record[0]=now;record()
    def wait(predicate,timeout=40.,healthy=False):
        end=time.monotonic()+timeout
        while not predicate():
            if healthy and status.get('fault'):raise RuntimeError('shared stop: '+status['fault'])
            if time.monotonic()>end:raise RuntimeError('timeout at '+phase[0]+' status='+str(status)+' states='+str(state))
            step()
    def simwait(seconds,healthy=True):
        begin=sim[0];wait(lambda:sim[0]-begin>=seconds,max(40.,seconds*30),healthy)
    def wallwait(seconds):
        end=time.monotonic()+seconds;wait(lambda:time.monotonic()>=end,seconds+5)
    def call(name,retry=False):
        c=n.create_client(Trigger,name);wait(c.service_is_ready,20.)
        end=time.monotonic()+10.
        while True:
            f=c.call_async(Trigger.Request());wait(f.done,10.);res=f.result()
            event('service',name,{'success':res.success,'message':res.message})
            if res.success or not retry or time.monotonic()>end:break
            wallwait(.2)
        n.destroy_client(c)
        if not res.success:raise RuntimeError(name+': '+res.message)
        return res
    def ensure_grippers():
        """Recover a stuck disarmed spawner, preserving its exact type/config.

        Some installed spawner parameter calls have no bounded reply wait.
        Recreate ONLY that experiment-owned client process; never unload an
        active controller or proceed with an unready gripper.
        """
        for robot in ('leader','follower'):
            c=n.create_client(ListControllers,f'/{robot}/controller_manager/list_controllers')
            wait(c.service_is_ready,15.)
            def controllers():
                f=c.call_async(ListControllers.Request())
                try:
                    wait(f.done,2.)
                    return {v.name:v.state for v in f.result().controller}
                except RuntimeError:
                    if not f.done():c.remove_pending_request(f);f.cancel()
                    return {}
            try:
                deadline=time.monotonic()+10.;value={}
                while time.monotonic()<deadline:
                    value=controllers()
                    if value.get('gripper_controller')=='active':break
                    wallwait(.2)
                if value.get('gripper_controller')=='active':continue
                if 'gripper_controller' in value:
                    raise RuntimeError('gripper loaded but not active; preserve state for review: '+robot)
                candidates=[]
                for pid in owned_children():
                    try:argv=[s.decode() for s in Path(f'/proc/{pid}/cmdline').read_bytes().split(b'\0') if s]
                    except OSError:continue
                    manager=f'/{robot}/controller_manager'
                    if ('gripper_controller' in argv and manager in argv
                            and any(v.endswith('/controller_manager/spawner') for v in argv)):
                        candidates.append((pid,argv))
                if len(candidates)!=1:raise RuntimeError('exact owned gripper spawner unavailable: '+robot)
                pid,argv=candidates[0]
                event('disarmed_gripper_spawner_recovery',robot,{'pid':pid,'original_argv':argv})
                os.kill(pid,signal.SIGINT)
                def ended():
                    try:return Path(f'/proc/{pid}/stat').read_text().rsplit(')',1)[1].split()[0]=='Z'
                    except OSError:return True
                wait(ended,3.)
                argv[argv.index('--service-call-timeout')+1]='3.0'
                for attempt in range(3):
                    proc=start(f'gripper_{robot}_retry_{attempt+1}',argv)
                    deadline=time.monotonic()+10.
                    while time.monotonic()<deadline:
                        value=controllers()
                        if value.get('gripper_controller')=='active':break
                        wallwait(.2)
                    if value.get('gripper_controller')=='active':break
                    if proc.poll() is None:
                        os.killpg(proc.pid,signal.SIGINT)
                        try:proc.wait(timeout=2.)
                        except subprocess.TimeoutExpired:
                            proc.kill();proc.wait(timeout=2.)
                    if 'gripper_controller' in value:break
                if value.get('gripper_controller')!='active':raise RuntimeError('bounded gripper startup recovery failed: '+robot)
                event('disarmed_gripper_spawner_recovered',robot,value)
            finally:n.destroy_client(c)
    def graph():
        phase[0]='disarmed_graph_audit'
        expected_node='follower_arm_base' if a.stage=='AF-0' else 'follower_arm_only'
        observed_subscriptions={}
        for name in (expected_node,'wrench_preprocessor'):
            def discovered(name=name):
                try:value=n.get_subscriber_names_and_types_by_node(name,'/follower')
                except NodeNameNonExistentError:return False
                if value:observed_subscriptions[name]=value
                return bool(value)
            wait(discovered,10.)
        result={'nodes':n.get_node_names_and_namespaces(),'topics':n.get_topic_names_and_types(), 'controller_states':{}}
        if a.native_arm_stroke:
            raw_contacts={}
            for robot in ('leader','follower'):
                for side in ('left','right'):
                    topic=f'/{robot}/finger_{side}_contact'
                    raw_contacts[topic]={'publishers':len(n.get_publishers_info_by_topic(topic)),
                        'subscribers':len(n.get_subscriptions_info_by_topic(topic))}
            result['native_contact_transport']={'profile':a.simulation_profile,
                'raw_contacts':raw_contacts,'aggregator_present':('finger_contact_aggregator','/') in result['nodes']}
            if a.simulation_profile=='lightweight' and (not result['native_contact_transport']['aggregator_present']
                    or any(v['subscribers'] or v['publishers'] for v in raw_contacts.values())):
                raise ValueError('lightweight native contact path needs the aggregator and no raw ROS Contacts consumers; use baseline profile for raw contact diagnostics')
        topics=('/follower/base_cmd','/follower/rover_twist','/follower/mecanum_drive_controller/reference_unstamped','/follower/arm_controller/joint_trajectory')
        if a.dual_arm_only:topics+=tuple(t.replace('/follower/','/leader/') for t in topics)
        for topic in topics:
            result[topic]=[{'node':x.node_namespace+'/'+x.node_name,'types':x.topic_type} for x in n.get_publishers_info_by_topic(topic)]
        for name in (expected_node,'wrench_preprocessor'):
            result['/follower/'+name+'/subscriptions']=observed_subscriptions[name]
        if a.xy_phase2:
            result['/leader/leader_trajectory_node/subscriptions']=n.get_subscriber_names_and_types_by_node('leader_trajectory_node','/leader')
            result['phase2_live_parameters']={}
            for robot in ('leader','follower'):
                for name,keys in [('safety_gate',['base_zero_only']),('actuator_interlock',['base_zero_only']),
                        ('controller_audit',['request_writer_name'])]:
                    client=n.create_client(GetParameters,f'/{robot}/{name}/get_parameters')
                    try:
                        wait(client.service_is_ready,10.)
                        response=client.call_async(GetParameters.Request(names=keys));wait(response.done,5.)
                        result['phase2_live_parameters'][f'/{robot}/{name}']={key:parameter_value_to_python(value)
                            for key,value in zip(keys,response.result().values)}
                    finally:n.destroy_client(client)
        for r in ('leader','follower'):
            for typ,suffix in ((ListControllers,'list_controllers'),(ListHardwareInterfaces,'list_hardware_interfaces')):
                c=n.create_client(typ,f'/{r}/controller_manager/{suffix}');wait(c.service_is_ready,10.)
                for attempt in range(3):
                    f=c.call_async(typ.Request())
                    try:
                        wait(f.done,5.)
                        result[r+'/'+suffix]=str(f.result())
                        if suffix=='list_controllers':
                            result['controller_states'][r]={v.name:v.state for v in f.result().controller}
                        break
                    except RuntimeError:
                        if f.done():raise
                        c.remove_pending_request(f);f.cancel()
                        event('disarmed_read_retry',r+'/'+suffix,attempt+1)
                        if attempt==2:raise
                n.destroy_client(c)
        result['follower_servo_parameters']={}
        for node,names in [('gz_ros2_control',['position_proportional_gain']),('controller_manager',['update_rate']),
                           ('arm_controller',['open_loop_control','state_publish_rate','command_interfaces','state_interfaces'])]:
            c=n.create_client(GetParameters,f'/follower/{node}/get_parameters');wait(c.service_is_ready,10.)
            for attempt in range(3):
                future=c.call_async(GetParameters.Request(names=names))
                try:
                    wait(future.done,5.)
                    result['follower_servo_parameters'][node]={name:parameter_value_to_python(v) for name,v in zip(names,future.result().values)}
                    break
                except RuntimeError:
                    if future.done():raise
                    c.remove_pending_request(future);future.cancel()
                    if attempt==2:raise
            n.destroy_client(c)
        (out/'graph.json').write_text(json.dumps(result,indent=2))
        if a.servo_response:
            cert=json.loads(a.servo_response.read_text());params=result['follower_servo_parameters']
            if (cert['position_proportional_gain']!=params['gz_ros2_control']['position_proportional_gain']
                    or cert['controller_update_rate_hz']!=params['controller_manager']['update_rate']
                    or cert['open_loop_control']!=params['arm_controller']['open_loop_control']):
                raise ValueError('live actuator parameters differ from measured servo response')
        return result
    try:
        # Separate GUI client uses the existing side-view config. Server/world
        # generation stays byte-identical; GUI settings never touch URDF/SDF.
        if a.native_arm_stroke:
            from amir_native_arm_support import copy_native,measure_servo,stroke_plan
            copy_native(ROOT,folder,base_fixture=a.follower_base_fixture,contact_cfm=a.native_contact_cfm,
                        simulation_profile=a.simulation_profile)
            if a.leader_base_distance_calibration:
                from amir_compliance_control.base_odometry_calibration import validate_distance_calibration
                a.leader_base_distance_calibration=a.leader_base_distance_calibration.resolve()
                measured=json.loads(a.leader_base_distance_calibration.read_text())
                distance_scale=validate_distance_calibration(measured,folder)
                if a.speed!=measured['raw_command_cap_m_s']:
                    raise ValueError('distance calibration is measured only for raw speed cap 0.005 m/s')
                (out/'leader_base_distance_calibration.json').write_text(json.dumps(measured,indent=2))
            native_base_radii.update({r:p['xy_radius_bound_m'] for r,p in
                json.loads((folder/'base_collision_envelopes.json').read_text()).items()})
            if a.dual_arm_only:
                from dual_arm_only_runtime import arm_plan
                plan=xy_plan if a.dual_arm_xy or z_config else arm_plan(ROOT,a.distance)
            else:plan=stroke_plan((folder/'follower.urdf').read_text(),a.distance)
            (out/'stroke_plan.json').write_text(json.dumps(plan,indent=2))
        start('scene',['ros2','launch','cooperative_transport_bringup',
            ('compliance_native_arm_scene.launch.py' if a.follower_base_fixture else 'compliance_round_trip_scene.launch.py') if a.native_arm_stroke else 'compliance_cp6_fixture.launch.py',
            'run_directory:='+str(folder)]+(['allow_contact_solver_comparison:=true'] if a.native_contact_cfm is not None else [])
            +(['simulation_profile:='+a.simulation_profile] if a.native_arm_stroke and not a.follower_base_fixture else [])
            +([] if a.native_arm_stroke else ['headless:=true']))
        if a.gui:
            from ament_index_python.packages import get_package_share_directory
            gui_config=Path(get_package_share_directory('cooperative_transport_bringup'))/'config'/('compliance_extended_xy_gui.config' if a.phase3_extended_travel else 'compliance_dual_arm_gui.config' if a.dual_arm_only else 'compliance_contact_gui.config')
            if a.simulation_profile=='lightweight' and not a.phase3_extended_travel:
                gui_config=gui_config.with_name('compliance_lightweight_gui.config')
            if not gui_config.is_file():raise ValueError('existing side-view GUI config missing: '+str(gui_config))
            gui_process[0]=start('gui',['ign','gazebo','-g','--gui-config',str(gui_config),'--force-version','6'])
            gui_clients.append(gui_process[0])
            if motion_progress is not None and not z_config:
                progress_gui=start('motion_progress_gui',['/usr/bin/python3','-u',str(ROOT/'tools/xy_motion_progress_gui.py'),'--case',str(out)])
                gui_clients.append(progress_gui)
                report['motion_progress_gui_pid']=progress_gui.pid
                report['motion_progress_scope']='read-only file viewer; closing it does not cancel motion'
        wait(lambda:sim[0]>0 and all((r,k) in latest for r in ('leader','follower') for k in ('q','ft','odom')),110.)
        if a.native_arm_stroke:
            controller_isolation=verify_loaded_controller(controller_isolation,os.environ['IGN_PARTITION'])
            (out/'controller_isolation.json').write_text(json.dumps(controller_isolation,indent=2))
        ungrasped=a.stage in ('AF-0','AF-1')
        if not a.native_arm_stroke:relocate_fixture(folder,ungrasped)
        for r in ('leader','follower'):
            models[r]=LocalModel((folder/(r+'.urdf')).read_text())
            models[r].enable_cache(a.kinematics_cache_enabled)
        start('evaluation',['ros2','run','ros_gz_bridge','parameter_bridge',
            '/world/cooperative_transport/remove@ros_gz_interfaces/srv/DeleteEntity',
            *(['/world/cooperative_transport/set_pose@ros_gz_interfaces/srv/SetEntityPose'] if a.native_arm_stroke and not a.dual_arm_only else []),
            *(['/experiment/follower/base_fixture/lock@std_msgs/msg/Empty]gz.msgs.Empty',
                '/experiment/follower/base_fixture/state@std_msgs/msg/String[gz.msgs.StringMsg'] if a.follower_base_fixture else []),
            '/world/cooperative_transport/pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
            *([] if a.native_arm_stroke else [s for r in ('leader','follower') for s in (f'/{r}/grasp/attach@std_msgs/msg/Empty]gz.msgs.Empty',f'/{r}/grasp/state@std_msgs/msg/String[gz.msgs.StringMsg')])])
        if a.native_arm_stroke:
            ensure_grippers()
            reused_preparation=False
            if z_config and z_config.get('preparation_profile')=='fast':
                from native_preparation_cache import reuse
                reused_preparation=reuse(cache=z_config['preparation_cache_directory'],folder=folder,out=out,
                    workspace=ROOT,node=n,latest=latest,sim=sim,phase=phase,wait=wait,
                    controller=controller_isolation,report=report,event=event)
            if not reused_preparation:
                measure_servo(node=n,folder=folder,out=out,latest=latest,jtc_samples=native_jtc_samples,sim=sim,
                    wait=wait,simwait=simwait,phase=phase,event=event)
            if a.xy_phase2:
                from phase2_xy_preparation import qualify
                qualify(node=n,folder=folder,out=out,latest=latest,sim=sim,wait=wait,phase=phase,poses=poses,pose_receipt_sim=pose_receipt_sim)
            if (a.xy_phase3 or z_mobile) and not reused_preparation:
                from phase3_base_metrology import qualify as qualify_follower
                qualify_follower(node=n,folder=folder,out=out,latest=latest,sim=sim,wait=wait,phase=phase,poses=poses,pose_receipt_sim=pose_receipt_sim)
            if a.dual_arm_only and not reused_preparation:
                from dual_arm_single_probe import ungrasped_arm_probe
                ungrasped_arm_probe(node=n,folder=folder,out=out,latest=latest,sim=sim,wait=wait,phase=phase,poses=poses)
                if z_config:
                    from z_ungrasped_probe import qualify as qualify_z
                    qualify_z(node=n,folder=folder,out=out,latest=latest,sim=sim,wait=wait,phase=phase)
            from cp9_transport_preparation import prepare
            def native_wait(predicate,timeout=40.,check_fault=False):return wait(predicate,timeout,check_fault)
            def native_simwait(seconds,check_fault=False):return simwait(seconds,check_fault)
            def native_service(name,**_):return call(name,True)
            prepare(node=n,robots=('leader','follower'),generated=folder,output=out,start=start,wait=native_wait,
                sim_wait=native_simwait,wall_wait=wallwait,service=native_service,poses=poses,now=sim,
                phase=phase,prep=native_prep,monitor=native_monitor,report=report,grip_maintenance=True,
                physical_base_approach=a.dual_arm_only)
            if a.follower_base_fixture:
                phase[0]='lock_follower_base_after_grasp';last_lock=[float('-inf')]
                def locked():
                    if base_fixture_state[0]=='locked':return True
                    if time.monotonic()-last_lock[0]>.05:
                        base_fixture_lock.publish(Empty());last_lock[0]=time.monotonic()
                    return False
                wait(locked,10.)
                report['base_fixture_locked_after_native_grasp']=True
        start('safety',['ros2','launch','amir_compliance_control','guarded_safety.launch.py','run_directory:='+str(folder),
                        'follower_arm_only:='+str(a.stage!='AF-0').lower(),
                        'both_bases_zero:='+str(a.dual_arm_only and not a.xy_phase2 and not z_mobile).lower(),
                        *(['follower_z_assist:=true'] if z_mobile else []),
                        'leader_xy_split:='+str(a.xy_phase2).lower(),
                        'follower_base_assist:='+str(a.xy_phase3 or z_mobile).lower(),
                        'coherent_sensor_history:='+str(a.native_arm_stroke).lower(),
                        'simulation_source_watchdog:='+str(a.native_arm_stroke).lower(),
                        *(['leader_servo_response_file:='+str(out/'leader_servo_response.json'),
                           'follower_servo_response_file:='+str(out/'follower_servo_response.json')]
                          if a.dual_arm_only and a.speed>.008 else [])])
        wait(lambda:len(grasp)==2,45.)
        if a.stage!='AF-0':ensure_grippers()
        policy={'scope':'simulation_micro_test_only_not_hardware_ratings','force_source':str(SEED/'calibration/calibration.json'),
                'leader_goal_tolerance_m':.00001,
                'controller_parameters':{'force_increment_stop_N':.5,'torque_increment_stop_Nm':.05,
                    'enable_base_assist':False,'wrench_source_mode':'sensor'}}
        if a.dual_arm_only:
            policy.update(position_tracking_tolerance_m=tracking_tolerance,
                native_grasp_translation_guard_m=grasp_translation_tolerance,
                leader_goal_tolerance_m=tracking_tolerance)
            policy['controller_parameters'].update(position_tracking_tolerance_m=tracking_tolerance,
                height_error_stop_m=tracking_tolerance)
            report['position_tracking_tolerance_m']=tracking_tolerance
            report['native_grasp_translation_guard_m']=grasp_translation_tolerance
        if a.profile in ('damped','pose_hold'):
            policy['leader_acceleration_m_s2']=.00005
            policy['controller_parameters'].update(virtual_mass=[20.,20.],virtual_damping=[1200.,1200.],virtual_stiffness=[50.,50.])
        if a.profile=='pose_hold':
            policy['leader_reference_acceleration_m_s2']=.00001
        if a.profile=='pose_hold_micro':
            policy['leader_acceleration_m_s2']=.01
            policy['leader_reference_acceleration_m_s2']=.005
            policy['controller_parameters'].update(virtual_mass=[2.,2.],virtual_damping=[34.6,34.6],virtual_stiffness=[50.,50.])
        if a.profile in ('pose_hold','pose_hold_micro'):policy['controller_parameters']['arm_nullspace_pose_hold']=True
        for key,v in [('virtual_mass',a.virtual_mass_kg),('virtual_damping',a.virtual_damping_ns_m),('virtual_stiffness',a.virtual_stiffness_n_m)]:
            if v is not None:policy['controller_parameters'][key]=[v,v]
        if a.arm_command_reference is not None:policy['controller_parameters']['arm_command_reference']=a.arm_command_reference
        if a.arm_horizon is not None:policy['controller_parameters']['arm_command_horizon_s']=a.arm_horizon
        if a.control_on_wrench is not None:policy['controller_parameters']['control_on_wrench']=a.control_on_wrench
        if a.follower_control_rate_hz!=100. and not a.control_on_wrench:
            raise ValueError('50 Hz source-clock control requires --control-on-wrench')
        policy['controller_parameters'].update(follower_control_rate_hz=a.follower_control_rate_hz,
            kinematics_cache_enabled=a.kinematics_cache_enabled)
        policy['kinematics_cache_enabled']=a.kinematics_cache_enabled
        if a.wrench_cutoff_hz is not None:
            rate=float(ET.parse(folder/'follower.urdf').findtext("gazebo[@reference='Joint_5']/sensor[@type='force_torque']/update_rate"))
            if a.wrench_cutoff_hz>=rate/2:raise ValueError('wrench cutoff must be below audited F/T Nyquist frequency')
            policy['wrench_cutoff_hz']=a.wrench_cutoff_hz
            policy['audited_ft_rate_hz']=rate
        if a.wrench_on_measurement is not None:policy['wrench_process_on_measurement']=a.wrench_on_measurement
        if a.servo_response:
            a.servo_response=a.servo_response.resolve()
            policy['controller_parameters']['arm_servo_response_file']=str(a.servo_response)
            (out/'servo_response_used.json').write_bytes(a.servo_response.read_bytes())
        if a.native_arm_stroke:
            policy['scope']='simulation_native_stroke_only_not_hardware_ratings'
            policy['grip_safe_force_imbalance_hold']=True
            policy['force_source']=str(ROOT/'audits/whole_body_compliance_20261019/cp9_transport/metrology_02/calibration/calibration.json')
            policy['leader_arm_compensation']=True
            policy['controller_parameters']['simulation_source_watchdog']=True
            if a.leader_base_distance_calibration:
                policy['leader_base_distance_calibration_file']=str(out/'leader_base_distance_calibration.json')
                policy['leader_distance_metres_per_raw_odom_metre']=distance_scale
                report['leader_base_distance_calibrated']=True
                report['leader_distance_metres_per_raw_odom_metre']=distance_scale
            policy['leader_servo_response_file']=str(out/'leader_servo_response.json')
            policy['native_arm_stroke']=True
            policy['controller_parameters'].update(arm_servo_response_file=str(out/'follower_servo_response.json'),
                arm_command_reference='servo_trajectory',arm_displacement_stop_m=.26,
                displacement_limit_m=[.26,.012],torque_increment_stop_Nm=float(native_wrench_limits['torque_stop']),
                force_increment_stop_N=float(native_wrench_limits['planar_force_stop']))
            policy['native_wrench_limits_source']='cooperative_transport_control/config/friction_transport.yaml'
            policy['native_absolute_wrench_limits']={k:native_wrench_limits[k] for k in ('planar_force_stop','vertical_force_stop','torque_stop','fault_duration')}
            (out/'servo_response_used.json').write_bytes((out/'follower_servo_response.json').read_bytes())
            if a.dual_arm_only:
                policy['dual_arm_only']=True
                policy['dual_arm_xy']=a.dual_arm_xy
                policy['xy_phase2']=a.xy_phase2
                policy['xy_phase3']=a.xy_phase3
                policy['phase3_extended_travel']=a.phase3_extended_travel
                if a.xy_phase2:
                    policy['leader_base_world_xy_m']=[a.leader_base_world_x,a.leader_base_world_y]
                    policy['leader_xy_odometry_calibration_file']=str(out/'leader_xy_odometry_calibration.json')
                if a.dual_arm_xy:policy['controller_parameters']['calibrate_stationary_deadband']=True
                policy['dual_arm_return']=a.dual_arm_return
                policy['dual_arm_speed_policy']=dual_speed_policy
                (out/'trajectory_rate_proof.json').write_text(json.dumps(dual_rate,indent=2))
                if a.dual_arm_return:
                    (out/'push_trajectory_rate_proof.json').write_text(json.dumps(push_rate,indent=2))
                    (out/'push_workspace_reach.json').write_text(json.dumps(push_reach,indent=2))
                policy['controller_parameters'].update(virtual_stiffness=[a.virtual_stiffness_n_m or 0.]*2,force_deadband_N=.003,
                    arm_trajectory_start_delay_s=dual_speed_policy['trajectory_start_delay_s'],
                    joint_request_speed_rad_s=a.dual_arm_joint_speed,
                    joint_request_acceleration_rad_s2=a.dual_arm_joint_acceleration,
                    velocity_limit_m_s=[max(.01,2*a.speed),.01],
                    acceleration_limit_m_s2=dual_speed_policy['follower_acceleration_limit_m_s2'],
                    arm_displacement_stop_m=.26,displacement_limit_m=[.26,.012])
                if a.xy_phase3:
                    policy['controller_parameters'].update(enable_base_assist=True,
                        follower_xy_odometry_calibration_file=str(out/'follower_xy_odometry_calibration.json'),
                        phase3_extended_travel=a.phase3_extended_travel,
                        base_travel_stop_m=envelope['base_travel_stop_m'],
                        displacement_limit_m=envelope['admittance_limit_xy_m'])
                    if a.phase3_y_damping_ns_m is not None:
                        policy['controller_parameters']['virtual_damping'][1]=a.phase3_y_damping_ns_m
        if a.arm_nullspace_pose_hold is not None:
            policy['controller_parameters']['arm_nullspace_pose_hold']=a.arm_nullspace_pose_hold
        if a.leader_acceleration is not None:policy['leader_acceleration_m_s2']=a.leader_acceleration
        if a.leader_reference_acceleration is not None:policy['leader_reference_acceleration_m_s2']=a.leader_reference_acceleration
        if a.fault=='saturation':policy['controller_parameters']['displacement_limit_m']=[.000015 if a.fault_during_motion else .00005]*2
        if a.stage=='AF-3' and a.fault in ('joint_margin','singularity','base_drift','dt'):
            policy['controller_parameters']['simulation_fault_injection_enabled']=True
        if z_config:
            from z_admittance_trial import configure_policy
            configure_policy(policy,z_config,out)
        (out/'experiment_policy.json').write_text(json.dumps(policy,indent=2))
        if a.stage=='AF-0':
            control=['ros2','launch','amir_compliance_control','arm_base.launch.py','ungrasped_test:=true']
        else:
            control=['ros2','launch','amir_compliance_control','arm_only_af.launch.py','experiment_policy:='+str(out/'experiment_policy.json'),
                     'enable_base_assist:='+str(a.xy_phase3 or z_mobile).lower(),
                     'ungrasped_test:='+str(ungrasped).lower(),'leader_speed:='+str(a.speed),'leader_distance_limit:='+str(a.distance)]
        start('transport',control+['run_directory:='+str(folder),'calibration_file:='+str(folder/'calibration.json')])
        wait(lambda:status.get('ready') and all(state.get(r,{}).get('local_ready') for r in ('leader','follower')),120.)
        for r in ('leader','follower'):call(f'/{r}/transport/prepare',True)
        graph_info=graph()
        if a.stage!='AF-0' and not all(graph_info['controller_states'][r].get('gripper_controller')=='active'
                                      for r in ('leader','follower')):
            raise RuntimeError('both gripper controllers must be active before arming')
        if any(len(graph_info[t])!=1 for t in ('/follower/base_cmd','/follower/rover_twist',
                '/follower/mecanum_drive_controller/reference_unstamped','/follower/arm_controller/joint_trajectory')):
            raise RuntimeError('single-writer violation')
        if a.native_arm_stroke:
            wallwait(2.)
            for r in ('leader','follower'):call('/'+r+'/grasp/enable_maintenance',True)
            from amir_native_arm_support import wait_native_keep_ready
            wait_native_keep_ready(wait,native_monitor,native_maintenance,status,state,native_monitor_wall)
            if z_config and z_config.get('grip_position_hold_validation'):
                from z_admittance_trial import verify_grip_position_hold_ready
                verify_grip_position_hold_ready(native_maintenance)
            (out/'native_prearm_readiness.json').write_text(json.dumps({'monitor':native_monitor,
                'maintenance':native_maintenance,'stable_window_wall_s':1.},indent=2))
        call('/transport/safety/arm',True)
        phase[0]='home';wait(lambda:all(state.get(r,{}).get('state')=='READY' for r in ('leader','follower')),35.,True)
        if not ungrasped:
            phase[0]='attach'
            if not a.native_arm_stroke:
                for _ in range(12):
                    for pub in attach.values():pub.publish(Empty())
                    wallwait(.05)
                wait_for_grasps(grasp,attach,wait)
            else:
                wait(lambda:all(grasp.get(r)=='attached' for r in ('leader','follower')),10.,True)
            c=n.create_client(DeleteEntity,'/world/cooperative_transport/remove');wait(c.service_is_ready)
            req=DeleteEntity.Request();req.entity.name='grasp_support';req.entity.type=Entity.MODEL
            f=c.call_async(req);wait(f.done);assert f.result().success;n.destroy_client(c)
            phase[0]='SETTLE_AND_BIAS' if a.dual_arm_only else 'static_grasp';simwait(10. if a.native_arm_stroke else 5.)
            constraint_home['_active']=True
        phase[0]='tare';simwait(1.);call('/follower/tare_wrench',True);wait(lambda:filter_state[0]=='READY',10.,True);simwait(1.5 if a.dual_arm_xy or z_config else .2)
        call('/follower/admittance/enable',a.xy_phase3);wait(lambda:adm.get('enabled'),5.,True)
        phase[0]='baseline';simwait(.5)
        if a.stage in ('AF-0','AF-1'):
            signs=[]
            pulses=([(a.af1_force_axis,float(a.af1_force_sign))] if a.af1_force_axis is not None
                    else [(axis,sign) for axis in (0,1) for sign in (1.,-1.)])
            report['force_test_protocol']=('single isolated pulse from rest' if a.af1_force_axis is not None
                                           else 'four sequential signed pulses (legacy AF-1)')
            for axis,sign in pulses:
                phase[0]=f'force_{axis}_{sign}';applied[axis]=sign*.1;simwait(1.5)
                selected=[r for r in rows if r['phase']==phase[0]];last=selected[-1]
                actual=last.get(f'adm_e_arm_m_{axis}',last.get(f'follower_p_actual_{axis}',0.))
                signs.append({'axis':axis,'sign':sign,'measured_arm_component_m':actual})
                applied[axis]=0.;phase[0]='release';simwait(2.)
            report['signs']=signs
            if a.stage=='AF-1' and not all(s['sign']*s['measured_arm_component_m']>.00005 for s in signs):raise RuntimeError('measured FK force-direction test failed')
        elif a.stage=='AF-2':
            phase[0]='stationary_before_goal';wallwait(a.start_delay_s)
            phase[0]='leader_translation'
            waypoints=([d for d in (.1,.3) if d<a.distance-1e-12]+[a.distance]) if a.progressive_stroke else [a.distance]
            previous=0.;report['completed_waypoints']=[]
            if z_config and z_config.get('ascent_step_m',0.):
                from z_admittance_trial import run_segmented_ascent
                run_segmented_ascent(c=z_config,out=out,report=report,phase=phase,sim=sim,
                    state=state,goal=goal,wait=wait,adm=adm,checkpoint=lambda total:{
                        'leader_target_total_m':total,'leader_odom_x_m':latest['leader','odom'].pose.pose.position.x,
                        'follower_arm_actual_m':adm.get('e_arm_m'),'grasp_held':native_grip_held()})
                waypoints=[]  # The opt-in helper already completed the leader goals.
            for index,d in enumerate(waypoints,1):
                g=Vector3Stamped();g.header.stamp=Time(seconds=sim[0]).to_msg();g.header.frame_id='leader/base_footprint'
                g.vector.x=(d-previous)*(1 if a.direction=='forward' else -1)
                if a.dual_arm_xy:
                    g.header.frame_id='world';g.vector.x=a.arm_xy_world_x;g.vector.y=a.arm_xy_world_y
                if z_config:
                    g.vector.x,g.vector.y,g.vector.z=map(float,z_config['displacement_xyz_m'])
                goal.publish(g);wait(lambda:state['leader'].get('accepted_goals')==index,5.,True)
                if a.dual_arm_only:
                    from dual_arm_workspace import wait_for_arm_completion
                    wait_for_arm_completion(wait,sim,lambda:state['leader'].get('completed_goals')==index,d-previous,a.speed,a.dual_arm_acceleration)
                else:
                    wait(lambda:state['leader'].get('completed_goals')==index,max(60.,(d-previous)/a.speed*4+30),True)
                simwait(2. if a.progressive_stroke else 0.)
                checkpoint={'leader_target_total_m':d,'leader_odom_x_m':latest['leader','odom'].pose.pose.position.x,
                    'follower_arm_actual_m':adm.get('e_arm_m'),'grasp_held':native_grip_held() if a.native_arm_stroke else all(grasp.get(r)=='attached' for r in ('leader','follower')),
                    'sim_time_s':sim[0]}
                report['completed_waypoints'].append(checkpoint)
                (out/'waypoints.json').write_text(json.dumps(report['completed_waypoints'],indent=2))
                print('STROKE_WAYPOINT '+json.dumps(checkpoint),flush=True)
                previous=d
            phase[0]='HOLD' if a.dual_arm_only else 'hold'
            simwait(z_config.get('top_hold_s',2.) if z_config and z_config.get('return_to_start') else 2. if a.dual_arm_only else 1.)
            if a.xy_phase3:
                settled_since=[None]
                def follower_settled():
                    command=base.get('follower',[1.,1.,1.]);twist=latest['follower','odom'].twist.twist
                    good=(adm.get('assist_state')=='ARM_PRIORITY' and adm.get('r_arm_xy_m',float('inf'))<.04
                        and command[0]==0. and command[2]==0. and abs(command[1])<.0001
                        and np.hypot(twist.linear.x,twist.linear.y)<.0001)
                    if not good:settled_since[0]=None
                    elif settled_since[0] is None:settled_since[0]=sim[0]
                    return good and sim[0]-settled_since[0]>=.2
                wait(follower_settled,120.,True)
            if z_mobile:
                z_settled_since=[None]
                def z_follower_settled():
                    command=base.get('follower',[1.,1.,1.]);twist=latest['follower','odom'].twist.twist
                    good=(adm.get('predicted_state')=='ARM_ONLY' and max(abs(v) for v in command)<1e-6
                          and np.hypot(twist.linear.x,twist.linear.y)<.0001)
                    if not good:z_settled_since[0]=None
                    elif z_settled_since[0] is None:z_settled_since[0]=sim[0]
                    return good and sim[0]-z_settled_since[0]>=.2
                wait(z_follower_settled,120.,True)
            if z_config and z_config.get('return_to_start'):
                from z_admittance_trial import run_lowering
                run_lowering(rows=rows,c=z_config,tolerance=a.dual_arm_follow_tolerance,out=out,report=report,
                    phase=phase,sim=sim,state=state,goal=goal,wait=wait,simwait=simwait,adm=adm,base=base,latest=latest,
                    ascent_evidence=z_ascent_evidence)
            if z_config:
                from z_admittance_trial import stop_z_before_historical_review
                stop_z_before_historical_review(report=report,phase=phase,sim=sim,state=state,
                    output=output,call=call,wait=wait)
            report['leader_pull_completed']=True
            report['leader_odom_peak_m_s']=odom_peak.get('leader',0.)
            report['leader_command_peak_m_s']=max(abs(e['value'][0]) for e in events if e['robot']=='leader' and e['kind']=='base_cmd')
            report['leader_velocity_cap_m_s']=a.speed
            report['required_speed_fraction']=a.require_speed_fraction
            movement=[r for r in rows if r['phase']=='leader_translation']
            report['leader_odom_distance_m']=movement[-1]['leader_odom_pose_0']-movement[0]['leader_odom_pose_0']
            payload_rows=[r for r in movement if 'payload_model_gt_position_0' in r]
            if payload_rows:
                report['payload_model_gt_displacement_xyz_m']=[payload_rows[-1]['payload_model_gt_position_'+str(i)]
                    -payload_rows[0]['payload_model_gt_position_'+str(i)] for i in range(3)]
                report['payload_model_gt_last_age_sim_s']=(payload_rows[-1]['sim_time']
                    -payload_rows[-1]['payload_model_gt_receipt_sim_time'])
                report['payload_model_gt_last_receipt_age_sim_s']=report['payload_model_gt_last_age_sim_s']
                report['payload_model_gt_source_time_available']=payload_rows[-1]['payload_model_gt_source_stamp_s']>0
                report['payload_model_gt_age_basis']='receipt in evaluator clock; zero TF source stamp is not reconstructed'
            if z_config:
                from z_admittance_trial import motion_evidence
                report['z_motion_evidence']=motion_evidence(rows,z_config,a.dual_arm_follow_tolerance)
                if report.get('z_ascent_review_mode')=='incremental_measured_rows':
                    report['z_ascent_incremental_matches_offline']=(
                        report['z_ascent_evidence']==report['z_motion_evidence'].get('ascent'))
                    if not report['z_ascent_incremental_matches_offline']:
                        raise RuntimeError('incremental Z ascent acceptance differs from complete historical review')
                (out/'z_motion_evidence.json').write_text(json.dumps(report['z_motion_evidence'],indent=2))
                if not report['z_motion_evidence']['passed']:
                    raise RuntimeError('measured Z motion acceptance failed: '+str(report['z_motion_evidence']['checks']))
            elif a.dual_arm_xy:
                if a.xy_phase3 and a.phase3_extended_travel:
                    # Freeze the nominal window without blocking the common
                    # stop on a full-trajectory, multi-gigabyte calculation.
                    from deferred_xy_evidence import DeferredXYEvidence
                    deferred_xy=DeferredXYEvidence(rows,events)
                elif a.xy_phase3:
                    from phase3_xy_evidence import motion_evidence
                    report['xy_motion_evidence']=motion_evidence(rows,[a.arm_xy_world_x,a.arm_xy_world_y],
                        [a.leader_base_world_x,a.leader_base_world_y],a.dual_arm_follow_tolerance,extended_travel=a.phase3_extended_travel,
                        grasp_evidence=__import__('extended_grip_evidence').evaluate(events,
                            min(r['sim_time'] for r in rows if r['phase']=='leader_translation'),rows[-1]['sim_time'],
                            sha(code/'amir_compliance_control/native_grasp.py')) if a.phase3_extended_travel else None)
                elif a.xy_phase2:
                    from phase2_xy_evidence import motion_evidence
                    report['xy_motion_evidence']=motion_evidence(rows,[a.arm_xy_world_x,a.arm_xy_world_y],
                        [a.leader_base_world_x,a.leader_base_world_y],a.dual_arm_follow_tolerance)
                else:
                    from dual_arm_xy_evidence import motion_evidence
                    report['xy_motion_evidence']=motion_evidence(rows,[a.arm_xy_world_x,a.arm_xy_world_y],a.dual_arm_follow_tolerance)
                if deferred_xy is None:
                    (out/'xy_motion_evidence.json').write_text(json.dumps(report['xy_motion_evidence'],indent=2))
                    if not report['xy_motion_evidence']['passed']:
                        raise RuntimeError('measured XY motion acceptance failed: '+str([k for k,v in report['xy_motion_evidence']['checks'].items() if not v]))
            else:
                payload_distance=a.distance*(.5 if a.native_arm_stroke and not a.dual_arm_only else 1.)
                leader_motion=report['leader_odom_distance_m']
                if a.dual_arm_only:
                    leader_motion=movement[-1]['leader_p_actual_0']-movement[0]['leader_p_actual_0']
                    report['leader_actual_arm_displacement_m']=leader_motion
                    report['both_bases_max_abs_command']={r:max((abs(v) for e in events if e['robot']==r and e['kind']=='base_cmd' for v in e['value']),default=float('inf')) for r in ('leader','follower')}
                    if any(report['both_bases_max_abs_command'].values()):raise RuntimeError('dual arm nonzero base command')
                if (not payload_rows or not 0<=report['payload_model_gt_last_age_sim_s']<=.1
                        or not .9*a.distance<=leader_motion*(1 if a.direction=='forward' else -1)<=1.1*a.distance
                        or not translation_progress(payload_distance,a.direction,payload_distance*(1 if a.direction=='forward' else -1),
                                                    report['payload_model_gt_displacement_xyz_m'])):
                    raise RuntimeError('signed leader/payload straight translation not demonstrated with fresh evaluation data')
                report['follower_measured_arm_xy_max_m']=max(np.hypot(r.get('adm_e_arm_m_0',0.),r.get('adm_e_arm_m_1',0.)) for r in movement)
                if report['follower_measured_arm_xy_max_m']<payload_distance*.5:raise RuntimeError('insufficient measured arm following')
                if min(report['leader_odom_peak_m_s'],report['leader_command_peak_m_s'])<a.speed*a.require_speed_fraction:
                    raise RuntimeError('requested measured peak speed not reached')
            if a.dual_arm_return:
                # The follower is neither re-homed nor re-tared. It sees only
                # its own changing interaction force through the reversal.
                phase[0]='pull_hold';simwait(1.)
                if not native_grip_held():raise RuntimeError('native grasp not held before push')
                phase[0]='leader_push'
                g=Vector3Stamped();g.header.stamp=Time(seconds=sim[0]).to_msg()
                g.header.frame_id='leader/base_footprint';g.vector.x=-push_distance
                goal.publish(g);wait(lambda:state['leader'].get('accepted_goals')==2,5.,True)
                wait_for_arm_completion(wait,sim,lambda:state['leader'].get('completed_goals')==2,
                                        push_distance,push_speed,a.dual_arm_acceleration)
                report['leader_push_completed']=True
                phase[0]='HOLD';simwait(2.)
                from dual_arm_sequence import round_trip_evidence
                report['pull_push_evidence']=round_trip_evidence(rows,a.distance,push_distance,a.dual_arm_follow_tolerance)
                (out/'pull_push_evidence.json').write_text(json.dumps(report['pull_push_evidence'],indent=2))
                if not report['pull_push_evidence']['passed']:
                    raise RuntimeError('measured pull/push acceptance failed: '+str([
                        k for k,v in report['pull_push_evidence']['checks'].items() if not v]))
                checkpoint={'leader_target_total_m':a.distance-push_distance,'leader_signed_stroke_m':-push_distance,
                    'motion':'push','follower_arm_actual_m':adm.get('e_arm_m'),
                    'grasp_held':native_grip_held(),'sim_time_s':sim[0]}
                report['completed_waypoints'].append(checkpoint)
                (out/'waypoints.json').write_text(json.dumps(report['completed_waypoints'],indent=2))
                print('PUSH_WAYPOINT '+json.dumps(checkpoint),flush=True)
            report['leader_completed']=True
        else:
            if a.fault_during_motion:
                phase[0]='leader_translation_before_fault'
                g=Vector3Stamped();g.header.stamp=Time(seconds=sim[0]).to_msg()
                g.header.frame_id='leader/base_footprint';g.vector.x=a.distance
                if a.xy_phase3:
                    g.header.frame_id='world';g.vector.x=a.arm_xy_world_x;g.vector.y=a.arm_xy_world_y
                goal.publish(g);wait(lambda:state['leader'].get('accepted_goals')==1,5.,True)
                threshold=min(.000005 if a.fault=='saturation' else .00005,a.speed/4)
                actual_threshold=threshold/2
                if a.fault_min_speed_fraction:
                    threshold=max(threshold,a.speed*a.fault_min_speed_fraction)
                    actual_threshold=threshold
                if a.xy_phase3:
                    wait(lambda:np.linalg.norm(output.get('leader',[0.,0.])[:2])>=threshold
                         and np.hypot(latest['leader','odom'].twist.twist.linear.x,
                                      latest['leader','odom'].twist.twist.linear.y)>=actual_threshold,30.,True)
                else:
                    wait(lambda:output.get('leader',[0.])[0]>=threshold
                         and latest['leader','odom'].twist.twist.linear.x>=actual_threshold,30.,True)
                if a.xy_phase3:
                    wait(lambda:(adm.get('assist_state')=='BASE_ASSIST' and
                         np.hypot(latest['follower','odom'].twist.twist.linear.x,latest['follower','odom'].twist.twist.linear.y)>.001)
                         or (adm.get('lateral_base_primary') is True and abs(a.arm_xy_world_y)>0
                             and abs(base.get('follower',[0.,0.,0.])[1])>.0001
                             and abs(latest['follower','odom'].twist.twist.linear.y)>.0001),120.,True)
                report['leader_command_at_injection']=output['leader'].copy()
                report['leader_odom_velocity_at_injection']=latest['leader','odom'].twist.twist.linear.x
                report['fault_min_speed_fraction']=a.fault_min_speed_fraction
            if a.xy_phase3:
                report['phase3_fault_injection_context']={'sim_time_s':sim[0],
                    'assist_state':adm.get('assist_state'),'e_arm_m':adm.get('e_arm_m'),
                    'lateral_base_primary':adm.get('lateral_base_primary',False),
                    'follower_base_command':base.get('follower'),
                    'follower_odom_xy_m_s':[latest['follower','odom'].twist.twist.linear.x,
                                             latest['follower','odom'].twist.twist.linear.y]}
            phase[0]='fault_injected';injection=time.monotonic()
            if a.fault=='dropout':
                found=[]
                for x in Path('/proc').iterdir():
                    if not x.name.isdigit():continue
                    try:
                        args=(x/'cmdline').read_bytes();env=(x/'environ').read_bytes()
                        if b'/follower/ft_sensor@geometry_msgs/msg/WrenchStamped[' in args and ('IGN_PARTITION='+os.environ['IGN_PARTITION']).encode()+b'\0' in env:found.append(int(x.name))
                    except OSError:pass
                if len(found)!=1:raise RuntimeError('cannot identify owned sensor bridge '+str(found))
                os.kill(found[0],signal.SIGSTOP);paused.extend(found)
            elif a.fault in ('force','saturation'):
                applied[0]=(-1. if a.fault_during_motion else 1.)*(.6 if a.fault=='force' else .1)
            elif a.fault=='constraint':
                report['constraint_injection']='recorder constraint-error guard synthetic 3 mm; physical weld retained'
                injected_constraint_error[0]=.003
            elif a.fault in ('joint_margin','singularity','base_drift','dt'):
                report['fault_injection_scope']='synthetic local guard input; physical q/odom/FK and Gazebo geometry unchanged'
                call('/follower/arm_only/test/'+a.fault)
            else:raise ValueError('AF-3 requires fault')
            wait(lambda:all(state.get(r,{}).get('state')=='SAFE_STOP' and max(abs(x) for x in output.get(r,[1.]))<1e-12 for r in ('leader','follower')),3.)
            stopped=time.monotonic()
            report['injection_to_stop_wall_s']=stopped-injection
            report['stop_latency_wall_s']=stopped-injection
            report['stop_latency_basis']='fault injection to both endpoints SAFE_STOP and both final commands zero'
            if a.fault=='saturation':
                wait(lambda:adm.get('fault_observed_reason')=='ARM_ONLY admittance displacement saturation',1.)
                onset=float(adm['fault_observed_wall_time_s'])
                report['condition_to_stop_wall_s']=max(0.,stopped-onset)
                report['injection_to_condition_wall_s']=onset-injection
                report['stop_latency_wall_s']=report['condition_to_stop_wall_s']
                report['stop_latency_basis']='admittance boundary detection to both endpoints SAFE_STOP and both final commands zero'
            if report['stop_latency_wall_s']>.4:raise RuntimeError('stop latency >0.4s')
            applied[:]=[0.]*6
            for pid in paused:os.kill(pid,signal.SIGCONT)
            paused.clear();simwait(.5,False)
            # Native monitors latch logical FAULT on a common stop even when
            # both fingers still contact and hold force remains valid. Use the
            # same fresh physical proof as final teardown for Phase 3 faults.
            held=native_grip_held() if a.xy_phase3 and a.native_arm_stroke else all(
                grasp.get(r)=='attached' for r in ('leader','follower'))
            if not held:raise RuntimeError('grasp lost on stop')
            report['grasp_held']=True
        zeros=[e for e in events if e['robot']=='follower' and e['kind'] in ('base_cmd','rover_twist','base_final_reference')]
        if a.dual_arm_only:
            zeros=[e for e in zeros if e['sim_time']>=report['physical_base_approach']['sim_stopped_s']]
        report['follower_zero_command_samples']=len(zeros)
        report['follower_max_abs_base_cmd']=max([abs(x) for e in zeros for x in e['value']],default=0.)
        if a.stage=='AF-0':
            report['simultaneous_base_arm_reproduced']=report['follower_max_abs_base_cmd']>0 and any(e['kind']=='arm_cmd' and e['robot']=='follower' for e in events)
            if not report['simultaneous_base_arm_reproduced']:raise RuntimeError('baseline simultaneous motion not reproduced')
        elif not a.xy_phase3 and not z_mobile and (not zeros or report['follower_max_abs_base_cmd']!=0.):raise RuntimeError('ARM_ONLY nonzero base command')
        if a.stage not in ('AF-0','AF-1') and any(position_error_exceeded(r.get('leader_constraint_error_m',0.),grasp_translation_tolerance) or position_error_exceeded(r.get('follower_constraint_error_m',0.),grasp_translation_tolerance) for r in rows):raise RuntimeError(f'grasp constraint error >{grasp_translation_tolerance*1000:g}mm')
        report['passed']=True
    except Exception as exc:
        report['error']=str(exc)
    finally:
        cleaning_up[0]=True
        if first_guard_stop[0] is not None:report['first_guard_stop']=first_guard_stop[0]
        report['cancelled']=cancel_requested[0] is not None
        if cancel_requested[0]:report['requested_stop_signal']=cancel_requested[0]
        applied[:]=[0.]*6
        for pid in paused:
            try:os.kill(pid,signal.SIGCONT)
            except ProcessLookupError:pass
        if any(state.get(r,{}).get('prepared') for r in ('leader','follower')):
            try:
                if status.get('armed'):call('/transport/safety/stop')
                simwait(.7,False)
            except Exception as exc:report['cleanup_stop_error']=str(exc)
        report['post_stop_controllers']={}
        for r in ('leader','follower'):
            c=n.create_client(ListControllers,f'/{r}/controller_manager/list_controllers')
            try:
                if not c.service_is_ready():continue
                for attempt in range(2):
                    f=c.call_async(ListControllers.Request())
                    try:
                        wait(f.done,3.);report['post_stop_controllers'][r]={v.name:v.state for v in f.result().controller};break
                    except RuntimeError:
                        if not f.done():c.remove_pending_request(f);f.cancel()
            finally:n.destroy_client(c)
        late=[r for r in rows if r['sim_time']>=sim[0]-.2]
        span={r:[float(np.ptp([x.get(f'{r}_q_actual_{i}',float('nan')) for x in late])) for i in range(5)]
              for r in ('leader','follower')} if late else {}
        report['post_stop_joint_span_rad']=span
        report['post_stop_odom_twist']={r:[latest[r,'odom'].twist.twist.linear.x,
            latest[r,'odom'].twist.twist.linear.y,latest[r,'odom'].twist.twist.angular.z]
            for r in ('leader','follower') if (r,'odom') in latest}
        report['safe_stop_verified']=(all(state.get(r,{}).get('state')=='SAFE_STOP'
            and max(abs(x) for x in output.get(r,[1.]))<1e-12 for r in ('leader','follower'))
            and bool(span) and all(np.isfinite(v) and v<1e-5 for s in span.values() for v in s))
        report['base_stop_evidence']={}
        for r in ('leader','follower'):
            if (r,'q') not in latest or (r,'odom') not in latest:continue
            qmsg=latest[r,'q'];vel=dict(zip(qmsg.name,qmsg.velocity))
            wheel=max(abs(vel.get(k,float('inf'))) for k in ('front_left_joint','front_right_joint','back_left_joint','back_right_joint'))
            qage=sim[0]-qmsg.header.stamp.sec-qmsg.header.stamp.nanosec*1e-9
            omsg=latest[r,'odom'];oage=sim[0]-omsg.header.stamp.sec-omsg.header.stamp.nanosec*1e-9
            gtspan=float(np.linalg.norm([np.ptp([float(x.get(r+'_gt_position_'+str(i),float('nan'))) for x in late]) for i in range(3)])) if late else float('inf')
            gt_age=sim[0]-pose_receipt_sim.get(r,float('-inf'))
            inactive=report['post_stop_controllers'].get(r,{}).get('mecanum_drive_controller')=='inactive'
            fresh_odom=-.02<=oage<=.05
            evidence={'odom_fresh':fresh_odom,'odom_age_sim_s':oage,'wheel_velocity_peak_rad_s':wheel,
                'wheel_sample_age_sim_s':qage,'ground_truth_position_span_m':gtspan,
                'ground_truth_receipt_age_sim_s':gt_age,'base_controller_inactive':inactive}
            evidence['ground_truth_span_bound_m']=.001 if a.native_arm_stroke else 1e-6
            evidence['stopped']=(wheel<1e-4 and -.02<=qage<=.05 and gtspan<evidence['ground_truth_span_bound_m'] and 0<=gt_age<=.1
                and (all(abs(v)<1e-6 for v in report['post_stop_odom_twist'][r]) if fresh_odom else inactive))
            report['base_stop_evidence'][r]=evidence
        report['safe_stop_verified']=report['safe_stop_verified'] and len(report['base_stop_evidence'])==2 and all(
            e['stopped'] for e in report['base_stop_evidence'].values())
        report['grasp_held_after_stop']=native_grip_held() if a.native_arm_stroke else all(grasp.get(r)=='attached' for r in ('leader','follower'))
        if a.native_arm_stroke:
            report['last_native_monitor']=native_monitor.copy()
            report['last_native_maintenance']=native_maintenance.copy()
            report['native_stop_grasp_basis']='fresh bilateral finger contact and 8..26N inherited grip band; latched FAULT/detached does not mean physical release'
        report['gripper_hold_verified']=all(report['post_stop_controllers'].get(r,{}).get('gripper_controller')=='active'
                                             for r in ('leader','follower'))
        if report['passed'] and (not report['safe_stop_verified'] or
                (a.stage in ('AF-2','AF-3') and (not report['grasp_held_after_stop'] or not report['gripper_hold_verified']))):
            report['passed']=False;report['error']='post-stop arm/base hold verification failed'
        if deferred_xy is not None:
            try:
                from phase3_xy_evidence import motion_evidence
                from extended_grip_evidence import evaluate as evaluate_grip
                analysis_start=time.monotonic()
                evidence=deferred_xy.evaluate_after_stop(report,lambda nominal,nominal_events:
                    motion_evidence(nominal,[a.arm_xy_world_x,a.arm_xy_world_y],
                        [a.leader_base_world_x,a.leader_base_world_y],a.dual_arm_follow_tolerance,
                        extended_travel=True,grasp_evidence=evaluate_grip(nominal_events,
                            min(r['sim_time'] for r in nominal if r['phase']=='leader_translation'),
                            nominal[-1]['sim_time'],sha(code/'amir_compliance_control/native_grasp.py'))))
                report['xy_post_stop_analysis_wall_s']=time.monotonic()-analysis_start
                (out/'xy_motion_evidence.json').write_text(json.dumps(evidence,indent=2))
            except Exception as exc:
                report['passed']=False
                report['xy_post_stop_analysis_error']=str(exc)
                report.setdefault('error','post-stop XY validation failed: '+str(exc))
        report.update(final_safety=status.copy(),final_endpoints=state.copy(),final_grasp=grasp.copy(),rows=len(rows),
                      final_gate_debug=gates.copy(),final_interlock_debug=interlocks.copy())
        if z_observer is not None:
            report['z_observer_alignment']={**z_observer.metrics,
                'deferred_raw_inputs':'z_observer_unaligned.jsonl',
                'deferred_event_index':'events.jsonl: z_observer_alignment_pending',
                'scope':'wait for coherent inputs before assembling CSV rows; no timestamp changes/interpolation'}
        report.update(leader_odom_peak_m_s=odom_peak.get('leader',0.),
            leader_command_peak_m_s=max((abs(e['value'][0]) for e in events if e['robot']=='leader' and e['kind']=='base_cmd'),default=0.),
            leader_velocity_cap_m_s=a.speed,required_speed_fraction=a.require_speed_fraction,
            requested_distance_m=a.distance,direction=a.direction,signed_leader_goal_m=signed_distance)
        if a.xy_phase2:
            motion_rows=[r for r in rows if r.get('phase') in ('leader_translation','HOLD') and r.get('admittance_enabled')]
            report.update(leader_EE_reference_speed_cap_m_s=a.speed,leader_base_speed_cap_m_s=.005,
                leader_base_raw_odom_xy_motion_peak_m_s=max((np.hypot(r.get('leader_odom_twist_0',0.),r.get('leader_odom_twist_1',0.)) for r in motion_rows),default=0.),
                leader_base_cmd_xy_motion_peak_m_s=max((np.hypot(r.get('leader_base_cmd_0',0.),r.get('leader_base_cmd_1',0.)) for r in motion_rows),default=0.),
                legacy_peak_fields_scope='legacy scalar X and preparation-inclusive odom; use Phase 2 motion-only XY fields')
        export_start=time.monotonic()
        if rows:
            with (out/'timeseries.csv').open('w') as f:
                if history_compact:rows.write_csv(f)
                else:
                    keys=sorted(set().union(*(r.keys() for r in rows)))
                    w=csv.DictWriter(f,fieldnames=keys);w.writeheader();w.writerows(rows)
        report['timeseries_export_wall_s']=time.monotonic()-export_start
        export_start=time.monotonic()
        trace.close();jtc_trace.close();local_trace.close()
        if z_alignment_trace is not None:z_alignment_trace.close()
        report['local_trace_export_wall_s']=time.monotonic()-export_start
        if history_compact:
            report['observer_history_schemas']={'timeseries':rows.schema_count,'events':events.schema_count}
        if observer_gc is not None:observer_gc.save()
        from deferred_xy_evidence import allow_stopped_review
        if a.keep_gui_open and allow_stopped_review(report,a.phase3_extended_travel) and not cancel_requested[0]:
            # Save evidence before waiting; observation must not grow the high-
            # rate traces indefinitely. No controller is rearmed or restarted.
            gui_holding[0]=True
            report['gui_review_duration_s']=GUI_REVIEW_SECONDS
            report['gui_review_evaluation_passed']=report['passed']
            pause_error=None
            if a.pause_gui_after_stop:
                try:
                    # CSV export/analysis can take seconds. Drain queued data
                    # and demand fresh physical hold before pausing the GUI.
                    deadline=time.monotonic()+5.
                    while True:
                        pump_feedback(spin_recorder)
                        held=(native_grip_held() if a.native_arm_stroke else all(grasp.get(r)=='attached' for r in ('leader','follower')))
                        stopped=all(state.get(r,{}).get('state')=='SAFE_STOP' and max(abs(x) for x in output.get(r,[1.]))==0. for r in ('leader','follower'))
                        if held and stopped:break
                        if time.monotonic()>deadline:raise RuntimeError('fresh stopped grasp not verified before GUI pause')
                    report['gui_review_fresh_grasp_verified']=True
                    proof=pause_world_for_review()
                    # Drain feedback queued before the pause, then verify the
                    # simulator clock is stationary before saving its value.
                    stable_since=time.monotonic();previous_clock=sim[0];deadline=stable_since+3.
                    while time.monotonic()-stable_since<.3:
                        if time.monotonic()>deadline:raise RuntimeError('review pause clock did not settle')
                        pump_feedback(spin_recorder)
                        if sim[0]!=previous_clock:previous_clock=sim[0];stable_since=time.monotonic()
                    proof['frozen_sim_time_s']=sim[0]
                    (out/'paused_review_proof.json').write_text(json.dumps(proof,indent=2))
                    report['gui_review_physics_paused']=True
                    # Paused review health only needs /clock and server PIDs.
                    # Stop decoding queued high-rate telemetry after evidence
                    # is closed; no controller/safety subscription is altered.
                    for subscription in subs:
                        if subscription.topic_name!='/clock':n.destroy_subscription(subscription)
                    report['paused_review_recorder_subscriptions']=[s.topic_name for s in n.subscriptions]
                except Exception as exc:
                    pause_error=exc;report['passed']=False
                    report['gui_hold_error']='review pause failed: '+str(exc)
            snapshot={**report,'cleanup_pending':True,'gui_hold':True,'runner_pid':os.getpid()}
            if motion_progress is not None:
                motion_progress.status('SAFE_STOP_GUI_PAUSED_REVIEW' if a.pause_gui_after_stop else 'SAFE_STOP_GUI_HOLD',
                    evaluation_passed=report['passed'],
                    **({'stop_reason':first_guard_stop[0]['reason']} if first_guard_stop[0] else {}))
            (out/'held_result.json').write_text(json.dumps(snapshot,indent=2))
            if not report['passed']:print('GUI_REVIEW_EVALUATION_FAILED: '+str(report.get('error')),flush=True)
            print(('GUI_PAUSED_REVIEW_READY: measured stop/grip verified, physics paused; ' if a.pause_gui_after_stop
                   else 'GUI_HOLD_READY: robots stopped, grasp held; ')
                  +f'GUI closes automatically after {GUI_REVIEW_SECONDS:g} wall seconds; Ctrl+C closes it earlier. '+str(out),flush=True)
            held_q={r:dict(zip(latest[r,'q'].name,latest[r,'q'].position)) for r in ('leader','follower')}
            held_base={r:np.array([poses[r].translation.x,poses[r].translation.y]) for r in ('leader','follower')}
            last_clock=[sim[0],time.monotonic()]
            def hold_health():
                now=time.monotonic()
                if sim[0]>last_clock[0]:last_clock[:]=[sim[0],now]
                if now-last_clock[1]>1.:raise RuntimeError('GUI hold clock stopped')
                ages=coherent_source_ages(sim[0],{r:latest[r,'q'].header.stamp.sec+
                    latest[r,'q'].header.stamp.nanosec*1e-9 for r in ('leader','follower')},
                    max_skew=.25 if a.native_arm_stroke else .1)
                for r in ('leader','follower'):
                    if (not native_grip_held(r) if a.native_arm_stroke else grasp.get(r)!='attached' or now-grasp_wall.get(r,0)>1.):
                        raise RuntimeError('GUI hold grasp missing: '+r)
                    msg=latest[r,'q'];q=dict(zip(msg.name,msg.position));vel=dict(zip(msg.name,msg.velocity))
                    if ages[r]>(.25 if a.native_arm_stroke else .1):raise RuntimeError(f'GUI hold joint feedback stale: {r}')
                    if any(abs(q[name]-held_q[r][name])>=1e-5 for name in models[r].names):
                        raise RuntimeError('GUI hold arm moved: '+r)
                    if max(abs(vel.get(k,float('inf'))) for k in ('front_left_joint','front_right_joint','back_left_joint','back_right_joint'))>=1e-4:
                        raise RuntimeError('GUI hold wheels moving: '+r)
                    xy=np.array([poses[r].translation.x,poses[r].translation.y])
                    if np.linalg.norm(xy-held_base[r])>=.001 or not 0<=sim[0]-pose_receipt_sim[r]<=(.25 if a.native_arm_stroke else .1):
                        raise RuntimeError('GUI hold physical base drift/stale pose: '+r)
                    if max(abs(x) for x in output.get(r,[1.]))!=0. or state.get(r,{}).get('state')!='SAFE_STOP':
                        raise RuntimeError('GUI hold command/state invalid: '+r)
            frozen_sim=sim[0]
            def paused_health():
                if pause_error is not None:raise RuntimeError(str(pause_error))
                if sim[0]!=frozen_sim:raise RuntimeError('paused review was unpaused')
                for process in controller_isolation['loaded_processes']:
                    if not Path('/proc/'+str(process['pid'])).exists():raise RuntimeError('paused review Gazebo server exited')
            try:
                hold_exit=hold_until_stopped(pump=lambda:pump_feedback(spin_recorder),
                    health=paused_health if a.pause_gui_after_stop else hold_health,
                    cancelled=lambda:cancel_requested[0] is not None or gui_process[0].poll() is not None,
                    status_file=out/'gui_hold_status.json',
                    metadata={'runner_pid':os.getpid(),'ROS_DOMAIN_ID':os.getenv('ROS_DOMAIN_ID'),
                              'IGN_PARTITION':os.getenv('IGN_PARTITION'),
                              'physics_paused':a.pause_gui_after_stop,'live_grasp_monitor':not a.pause_gui_after_stop},
                    holding_state='SAFE_STOP_GUI_PAUSED_REVIEW' if a.pause_gui_after_stop else 'SAFE_STOP_GUI_HOLD')
                report['gui_hold_exit_reason']=hold_exit
                if hold_exit=='TIMEOUT':
                    # Close the visible clients now, before controller/server
                    # teardown, which can itself take several more seconds.
                    report['gui_auto_close_signalled_pids']=close_owned_gui_clients(gui_clients)
                    print('GUI_REVIEW_TIMEOUT: 30 wall seconds elapsed; closing owned GUI clients.',flush=True)
                else:
                    report['gui_hold_closed_by_signal']=cancel_requested[0] or 'GUI_CLIENT_EXIT'
            except Exception as exc:
                report['passed']=False;report['gui_hold_error']=str(exc)
                report['gui_hold_fault_context']={'sim_time_s':sim[0],
                    'native_monitor':native_monitor.copy(),
                    'native_monitor_receipt_age_wall_s':{r:time.monotonic()-native_monitor_wall.get(r,0.) for r in ('leader','follower')}}
                try:call('/transport/safety/stop')
                except Exception:pass
            report['gui_hold_monitor_completed']=True
        for proc in reversed(processes):
            if proc.poll() is None:
                try:os.killpg(proc.pid,signal.SIGINT);proc.wait(timeout=12.)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid,signal.SIGTERM)
                    try:proc.wait(timeout=3.)
                    except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait(timeout=3.)
                except ProcessLookupError:pass
        cleanup=[]
        for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGKILL):
            children=owned_children()
            if not children:break
            cleanup.append({'signal':sig.name,'pids':children})
            for pid in children:
                try:os.kill(pid,sig)
                except ProcessLookupError:pass
            deadline=time.monotonic()+1.
            while owned_children() and time.monotonic()<deadline:time.sleep(.05)
        report['cleanup_escalations']=cleanup
        report['remaining_owned_pids']=owned_children()
        if report['remaining_owned_pids']:
            report['passed']=False;report['cleanup_error']='owned child process survived teardown'
        if recorder_pump is not None:
            try:recorder_pump.close()
            except Exception as exc:report['passed']=False;report['recorder_executor_cleanup_error']=str(exc)
            report['recorder_executor']=recorder_pump.stats.copy()
        (out/'result.json').write_text(json.dumps(report,indent=2))
        if motion_progress is not None:motion_progress.status('FINISHED' if report['passed'] else 'STOPPED',evaluation_passed=report['passed'],error=report.get('error'))
        for f in logs:f.close()
        n.destroy_node();rclpy.try_shutdown()
        if observer_gc is not None:observer_gc.close()
        for s,handler in old_signals.items():signal.signal(s,handler)
    print(json.dumps(report,indent=2));return 0 if report['passed'] else 1


if __name__=='__main__':raise SystemExit(main())
