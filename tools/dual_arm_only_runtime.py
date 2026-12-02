"""Public approach -> stop both bases -> native grasp -> local arm following."""
from datetime import datetime
import json
import math
from pathlib import Path
from uuid import uuid4
from launch.actions import ExecuteProcess, LogInfo, RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from amir_native_arm_support import SCENE
from dual_arm_workspace import common_reach,trajectory_rate_proof,push_reach_proof
from dual_arm_speed_policy import select_speed
from amir_compliance_control.wrench import LocalModel
from amir_compliance_control.stroke_kinematics import solve_stroke_pose
import xml.etree.ElementTree as ET
import numpy as np


def arm_plan(root,distance,start_offset=0.):
    proof={}
    for robot,sign in (('leader',1.),('follower',-1.)):
        path=root/SCENE/(robot+'.urdf');tree=ET.parse(path);model=LocalModel(path.read_text())
        q=np.array([float(tree.find(f"ros2_control/joint[@name='{n}']/state_interface[@name='position']/param").text) for n in model.names])
        home,sensor=model.frames(q);samples=[]
        for value in np.linspace(0,start_offset,61):
            q=solve_stroke_pose(model,q,home+[sign*value,0.,0.],sensor[:3,:3])
        for value in np.linspace(0,distance,61):
            q=solve_stroke_pose(model,q,home+[sign*(start_offset+value),0.,0.],sensor[:3,:3])
            samples.append({'distance_m':float(value),'q_rad':q.tolist(),
                'joint_margin_rad':float(np.min(np.minimum(q-model.lower,model.upper-q))),
                'sigma_xy_m':float(np.linalg.svd(model.jacobian(q)[:2],compute_uv=False)[-1])})
        proof[robot]={'local_direction_x':sign,'home_TCP_m':home.tolist(),'start_offset_m':start_offset,
                      'signed_distance_m':distance,'end_offset_m':start_offset+distance,'samples':samples}
    return proof


def setup(context):
    config=context.launch_configurations
    root=Path(config['workspace_directory']).expanduser().resolve()
    distance=float(config['dual_arm_distance_m']);speed=float(config['dual_arm_speed_m_s'])
    reach=common_reach(root)
    if not math.isfinite(distance) or not 0<distance<=reach['maximum_common_verified_m']:
        raise ValueError('dual-arm distance exceeds common verified horizontal URDF reach: '+str(reach['maximum_common_verified_m']))
    requested_speed=speed
    return_enabled=config.get('dual_arm_return','true')=='true'
    push_setting=config.get('dual_arm_push_distance_m','auto')
    push_request_distance=(distance+common_reach(root,direction=-1)['maximum_common_verified_m']
                           if push_setting=='auto' else float(push_setting))
    if not math.isfinite(push_request_distance) or push_request_distance<=0:
        raise ValueError('positive finite push distance required')
    push_distance=push_request_distance
    push_reach=push_reach_proof(root,distance,push_distance) if return_enabled else None
    impedance=float(config.get('dual_arm_admittance_scale','0.125'))
    if not math.isfinite(impedance) or not .125<=impedance<=1.:
        raise ValueError('dual_arm_admittance_scale must be in [0.125,1] for bounded simulation comparison')
    mass_setting=config.get('dual_arm_virtual_mass_kg','2.0')
    damping_setting=config.get('dual_arm_virtual_damping_ns_m','2.0')
    mass=2*impedance if mass_setting=='auto' else float(mass_setting)
    damping=34.6*impedance if damping_setting=='auto' else float(damping_setting)
    if not math.isfinite(mass) or not .25<=mass<=2.:
        raise ValueError('dual_arm_virtual_mass_kg must be in [0.25,2] for simulation gain exploration')
    if not math.isfinite(damping) or not 2.<=damping<=34.6:
        raise ValueError('dual_arm_virtual_damping_ns_m must be in [2,34.6] for simulation gain exploration')
    tolerance=float(config.get('dual_arm_follow_tolerance_m','0.01'))
    if not math.isfinite(tolerance) or not 0<tolerance<=.01:
        raise ValueError('dual_arm_follow_tolerance_m must be in (0,0.01] m')
    contact_cfm=float(config.get('dual_arm_contact_cfm','0.05'))
    if not math.isfinite(contact_cfm) or not .01<=contact_cfm<=.05:
        raise ValueError('dual_arm_contact_cfm must be in [0.01,0.05] for explicit solver comparison')
    speed_policy,rate=select_speed(root,distance,speed,
        float(config.get('dual_arm_joint_speed_rad_s','.03')),
        float(config.get('dual_arm_joint_acceleration_rad_s2','.15')),
        float(config.get('dual_arm_acceleration_m_s2','.0012')))
    speed=speed_policy['selected_speed_m_s']
    push_request=float(config.get('dual_arm_push_speed_m_s','0.03'))
    if not math.isfinite(push_request) or not 0<push_request<=.2:
        raise ValueError('positive finite push peak request <=0.2 m/s required')
    push_speed=min(speed,push_request)
    push_policy,push_rate=select_speed(root,-push_distance,push_speed,
        speed_policy['joint_speed_rad_s'],speed_policy['joint_acceleration_rad_s2'],
        speed_policy['tcp_acceleration_m_s2'],start_offset=distance) if return_enabled else (None,None)
    if return_enabled:push_speed=push_policy['selected_speed_m_s']
    speed_policy['return_speed_m_s']=push_speed
    speed_policy['reverse_distance_limit_m']=push_distance if return_enabled else distance
    if config.get('enable_base_assist','false')!='false':raise ValueError('dual arm requires enable_base_assist=false')
    domain=int(config['ros_domain_id'])
    if not 0<=domain<=232:raise ValueError('invalid ROS domain')
    delay=float(config['start_delay_s'])
    if not math.isfinite(delay) or not 0<=delay<=60:raise ValueError('start delay must be 0..60 s')
    proof=arm_plan(root,distance)
    tag=datetime.now().strftime('%Y%m%d_%H%M%S')+'_'+uuid4().hex[:8]
    out=Path(config['output_directory']).expanduser() if config['output_directory'] else root/('audits/dual_arm_only_'+tag)
    if not out.is_absolute():out=root/out
    if out.exists():raise ValueError('output already exists: '+str(out))
    out.mkdir(parents=True);(out/'arm_plan.json').write_text(json.dumps(proof,indent=2))
    if return_enabled:
        (out/'push_workspace_reach.json').write_text(json.dumps(push_reach,indent=2))
        (out/'push_trajectory_rate_proof.json').write_text(json.dumps(push_rate,indent=2))
        (out/'push_arm_plan.json').write_text(json.dumps(arm_plan(root,-push_distance,start_offset=distance),indent=2))
    (out/'workspace_reach.json').write_text(json.dumps(reach,indent=2))
    (out/'trajectory_rate_proof.json').write_text(json.dumps(rate,indent=2))
    (out/'speed_policy.json').write_text(json.dumps(speed_policy,indent=2))
    (out/'launch_policy.json').write_text(json.dumps({'mode':'DUAL_ARM_ONLY','leader_arm_distance_m':distance,
        'dual_arm_return':return_enabled,'motion_sequence':['pull','push'] if return_enabled else ['pull'],
        'follower_tracking_tolerance_m':tolerance,'native_grasp_translation_guard_m':tolerance,
        'position_tracking_tolerance_m':tolerance,
        'tolerance_scope':'position following, endpoint, height and grasp-offset; force, angle, workspace and timing limits are separate',
        'leader_arm_push_speed_m_s':push_speed,
        'leader_arm_push_distance_m':push_distance,
        'leader_arm_signed_strokes_m':[distance,-push_distance] if return_enabled else [distance],
        'leader_arm_final_offset_m':distance-push_distance if return_enabled else distance,
        'reverse_profile_basis':'entire asymmetric segment independently verified for both arms; unchanged joint/acceleration bounds',
        'leader_arm_speed_m_s':speed,'requested_arm_speed_m_s':requested_speed,
        'base_fixture':False,'physical_base_approach':True,
        'both_base_commands_after_approach':[0.,0.,0.],'follower_force_source':'own Gazebo wrist F/T',
        'follower_stiffness_N_m':0.,'force_deadband_N':.003,
        'native_contact_cfm':contact_cfm,'native_baseline_contact_cfm':.05,
        'contact_solver_scope':'generated world only; source world and URDF unchanged; explicit requalification',
        'virtual_mass_kg':mass,'virtual_damping_Ns_m':damping,
        'admittance_scale':impedance,'mass_override':mass_setting,'damping_override':damping_setting,
        'admittance_scope':'independent virtual inertia/drag; actuator, force and grip limits unchanged',
        'admittance_time_constant_s':mass/damping,
        'deadband_basis':'previous native stationary measured absolute XY max 0.00287245N; experimental only',
        'legacy_forward_distance_m':config['forward_distance_m'],
        'legacy_translation_velocity_m_s':config['translation_velocity_m_s'],
        'legacy_route_used':False,'gui_review_mode':config['gui_review_mode']},indent=2))
    env={'ROS_DOMAIN_ID':str(domain),'ROS_LOCALHOST_ONLY':'1','IGN_PARTITION':'amir_cp9_dual_arm_'+tag,
         'OPENBLAS_NUM_THREADS':'1','OMP_NUM_THREADS':'1','PYTHONNOUSERSITE':'1'}
    if config['headless']=='false' and config['gui_nvidia_offload']=='true':
        env.update(__NV_PRIME_RENDER_OFFLOAD='1',__GLX_VENDOR_LIBRARY_NAME='nvidia')
    cmd=['/usr/bin/python3','-u',str(root/'tools/amir_af_trial.py'),'--stage','AF-2',
         '--native-arm-stroke','--dual-arm-only','--profile','pose_hold_micro',
         '--dual-arm-follow-tolerance',str(tolerance),
         '--virtual-mass-kg',str(mass),'--virtual-damping-ns-m',str(damping),'--virtual-stiffness-n-m','0',
         '--arm-horizon','.08','--control-on-wrench','--wrench-on-measurement','--wrench-cutoff-hz','8',
         '--distance',str(distance),'--speed',str(speed),'--start-delay-s',str(delay),
         '--dual-arm-joint-speed',str(speed_policy['joint_speed_rad_s']),
         '--dual-arm-joint-acceleration',str(speed_policy['joint_acceleration_rad_s2']),
         '--dual-arm-acceleration',str(speed_policy['tcp_acceleration_m_s2']),
         '--output',str(out/'trial')]
    if contact_cfm!=.05:cmd+=['--native-contact-cfm',str(contact_cfm)]
    if return_enabled:cmd+=['--dual-arm-return','--dual-arm-push-speed',str(push_speed),
                            '--dual-arm-push-distance',str(push_distance)]
    if config.get('native_cpu_policy','smt')=='smt':cmd+=['--prefer-smt-cores']
    if config['headless']=='false':
        cmd+=['--gui']
        if config['keep_gui_open']=='true':
            cmd+=['--keep-gui-open']
            if config['gui_review_mode']=='paused':cmd+=['--pause-gui-after-stop']
    process=ExecuteProcess(name='dual_arm_only',cwd=str(root),cmd=cmd,additional_env=env,
                           output='screen',sigterm_timeout='120',sigkill_timeout='20')
    def completed(event,ctx):
        path=out/'trial/result.json'
        result=json.loads(path.read_text()) if path.is_file() else {'passed':False,'error':'missing trial result'}
        (out/'result.json').write_text(json.dumps(result,indent=2))
        if ctx.is_shutdown:return []
        if event.returncode or not result.get('passed'):raise RuntimeError('dual arm experiment failed; '+str(path))
        return [EmitEvent(event=Shutdown(reason='dual arm experiment stopped; grip retained'))]
    return [LogInfo(msg='Physical base approach -> BOTH BASES ZERO -> native grasp -> leader ARM pull'
        + (f' -> hold -> push {push_distance}m to final home offset {distance-push_distance}m.' if return_enabled else '.')),
        LogInfo(msg=f'Legacy 1m/0.1m/s arguments do not move bases after grasp; arm {distance}m at <= {speed}m/s.'),
        LogInfo(msg=f'Push back speed request <= {push_speed}m/s; all grasp/position/base guards unchanged.'),
        LogInfo(msg=f'Position following and native grasp-offset tolerance: {tolerance} m.'),
        LogInfo(msg=f'Explicit generated-world DART contact CFM={contact_cfm}; source world/URDF unchanged.'),
        LogInfo(msg='Dual arm output: '+str(out)),RegisterEventHandler(OnProcessExit(target_action=process,on_exit=completed)),process]
