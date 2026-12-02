"""Opt-in Phase 1 XY; reuse native preparation, F/T, safety and command writers."""
from datetime import datetime
from pathlib import Path
from uuid import uuid4
import json
import math
from launch.actions import ExecuteProcess,LogInfo,RegisterEventHandler,EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from dual_arm_xy_plan import plan
from amir_compliance_control.tracking_tolerance import position_tolerance


def setup(context):
    c=context.launch_configurations
    phase=int(c.get('phase','1'))
    if phase not in (1,2,3):raise ValueError('only explicit Phase 1..3 XY are enabled')
    if c['control_mode']!='ARM_ONLY' or c['enable_base_assist']!=('true' if phase==3 else 'false'):
        raise ValueError('Explicit phase and matching follower base-assist permission required')
    root=Path(c['workspace_directory']).expanduser().resolve()
    x,y,speed=[float(c[k]) for k in ('arm_xy_world_x_m','arm_xy_world_y_m','arm_xy_speed_m_s')]
    extended=c.get('phase3_extended_travel','false')=='true'
    if extended and phase!=3:raise ValueError('extended travel is Phase3 only')
    control_rate=float(c.get('follower_control_rate_hz','50'))
    cache=c.get('kinematics_cache_enabled','true')=='true'
    tolerance=position_tolerance(c.get('dual_arm_follow_tolerance_m','.01'))
    if control_rate not in (50.,100.):raise ValueError('follower control rate must be 50 or 100 Hz')
    base=[float(c.get('leader_base_world_x_m','0.01')),float(c.get('leader_base_world_y_m','0.0'))]
    if phase==3:
        from phase3_xy_plan import plan as split_plan
        proof=split_plan(root,[x,y],base,speed,extended_travel=extended)
    elif phase==2:
        from phase2_xy_plan import plan as split_plan
        proof=split_plan(root,[x,y],base,speed)
    else:proof=plan(root,[x,y],speed)
    mass=float(c.get('dual_arm_virtual_mass_kg','2.0'))
    damping=float(c.get('dual_arm_virtual_damping_ns_m','2.0'))
    y_damping=float(c.get('phase3_y_damping_ns_m','2.0'))
    if not math.isfinite(y_damping) or not (.05 if extended else .5)<=y_damping<=34.6 or (phase!=3 and y_damping!=2.):
        raise ValueError('Phase3 explicit Y damping >=0.5 (extended comparison >=0.05), <=34.6 required')
    if not math.isfinite(mass) or not .25<=mass<=2. or not math.isfinite(damping) or not (.5 if extended else 2.)<=damping<=34.6:
        raise ValueError('Phase 1 XY requires explicit existing virtual M [0.25,2] and D [2,34.6]')
    delay=float(c['start_delay_s']);domain=int(c['ros_domain_id'])
    if not math.isfinite(delay) or not 0<=delay<=60 or not 0<=domain<=232:
        raise ValueError('bounded delay / ROS domain required')
    tag=datetime.now().strftime('%Y%m%d_%H%M%S')+'_'+uuid4().hex[:8]
    out=Path(c['output_directory']).expanduser() if c['output_directory'] else root/('audits/arm_xy_'+tag)
    if not out.is_absolute():out=root/out
    if out.exists():raise ValueError('output already exists: '+str(out))
    out.mkdir(parents=True);(out/'xy_plan.json').write_text(json.dumps(proof,indent=2))
    (out/'launch_policy.json').write_text(json.dumps({'phase':phase,'mode':'DUAL_ARM_XY',
        'world_displacement_m':[x,y],'both_bases_zero_after_approach':phase==1,
        'leader_base_world_xy_m':base if phase>=2 else [0.,0.],
        'phase3_extended_travel':extended,'enable_base_assist':phase==3,'rotation_tracking':False,'fixed_base_fixture':False,
        'virtual_mass_kg':mass,'virtual_damping_Ns_m':damping,
        'phase3_y_damping_Ns_m':y_damping if phase==3 else None,
        'follower_control_rate_hz':control_rate,'kinematics_cache_enabled':cache,
        'position_tracking_tolerance_m':tolerance,'native_grasp_translation_guard_m':tolerance,
        'source_world_and_URDF_changed':False,'follower_inputs':'own F/T, measured joint state, own odom only',
        'legacy_distance_arguments_used':False,'xy_plan':'xy_plan.json'},indent=2))
    cmd=['/usr/bin/python3','-u',str(root/'tools/amir_af_trial.py'),'--stage','AF-2',
        '--native-arm-stroke','--dual-arm-only','--dual-arm-xy',
        '--arm-xy-world-x',str(x),'--arm-xy-world-y',str(y),
        '--profile','pose_hold_micro','--virtual-mass-kg',str(mass),'--virtual-damping-ns-m',str(damping),
        '--virtual-stiffness-n-m','0','--arm-horizon','.08','--control-on-wrench',
        '--wrench-on-measurement','--wrench-cutoff-hz','8',
        '--follower-control-rate-hz',str(control_rate),
        '--kinematics-cache-enabled' if cache else '--no-kinematics-cache-enabled',
        '--dual-arm-follow-tolerance',str(tolerance),'--distance',str(math.hypot(x,y)),
        '--speed',str(speed),'--start-delay-s',str(delay),'--output',str(out/'trial')]
    if phase>=2:cmd+=['--xy-phase2','--leader-base-world-x',str(base[0]),'--leader-base-world-y',str(base[1])]
    if phase==3:cmd+=['--xy-phase3','--phase3-y-damping-ns-m',str(y_damping)]
    if extended:cmd+=['--phase3-extended-travel']
    if c.get('native_cpu_policy','smt')=='smt':cmd+=['--prefer-smt-cores']
    if c['headless']=='false':
        cmd+=['--gui']
        if c['keep_gui_open']=='true':
            cmd+=['--keep-gui-open']
            if c['gui_review_mode']=='paused':cmd+=['--pause-gui-after-stop']
    env={'ROS_DOMAIN_ID':str(domain),'ROS_LOCALHOST_ONLY':'1','IGN_PARTITION':'amir_cp9_xy_'+tag,
        'PYTHONNOUSERSITE':'1','OPENBLAS_NUM_THREADS':'1','OMP_NUM_THREADS':'1'}
    if c['headless']=='false' and c['gui_nvidia_offload']=='true':
        env.update(__NV_PRIME_RENDER_OFFLOAD='1',__GLX_VENDOR_LIBRARY_NAME='nvidia')
    process=ExecuteProcess(name='dual_arm_xy',cwd=str(root),cmd=cmd,additional_env=env,
        output='screen',sigterm_timeout='120',sigkill_timeout='20')
    def completed(event,ctx):
        path=out/'trial/result.json'
        result=json.loads(path.read_text()) if path.exists() else {'passed':False,'error':'missing result'}
        (out/'result.json').write_text(json.dumps(result,indent=2))
        if ctx.is_shutdown:return []
        if event.returncode or not result.get('passed'):raise RuntimeError(f'Phase {phase} XY failed: '+str(path))
        return [EmitEvent(event=Shutdown(reason='XY transport stopped; grip retained'))]
    follower_policy='X own-FK arm-first assist / Y own-force base-primary' if phase==3 else 'base locked at zero'
    return [LogInfo(msg=f'Phase {phase} XY world delta ({x}, {y})m; follower {follower_policy}. Output: {out}'),
        *([LogInfo(msg=f'Motion duration {proof["duration_s"]:.1f} simulation seconds ({proof["duration_s"]/60:.1f} sim min), plus calibration/grasp. Wall time increases when RTF<1. Watch XY_PROGRESS and the measured-progress window; the long quintic starts slowly.')] if extended else []),
        RegisterEventHandler(OnProcessExit(target_action=process,on_exit=completed)),process]
