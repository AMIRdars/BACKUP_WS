"""Isolated Z launch path, reusing native preparation and common stop/export."""
import json
import math
from datetime import datetime
from pathlib import Path
from uuid import uuid4
from launch.actions import ExecuteProcess,LogInfo,RegisterEventHandler,EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown


def setup(context):
    c=context.launch_configurations;root=Path(c['workspace_directory']).expanduser().resolve()
    phase=c['z_phase'];mobile=c['enable_base_assist']=='true'
    simulation_profile=c.get('simulation_profile','lightweight')
    if simulation_profile not in ('baseline','lightweight'):raise ValueError('unknown simulation profile')
    if mobile!=(phase in ['2B','2C','3']):raise ValueError('Z phase/base-assist permission mismatch; 1C/2A require false')
    order=c.get('z_motion_order','up_down')
    if order not in ('up_down','down_up'):raise ValueError('unknown Z motion order')
    downward=order=='down_up';down_plan=None
    if downward:
        import sys
        if str(root/'tools') not in sys.path:sys.path.insert(0,str(root/'tools'))
        from z_downward_plan import lower_envelope
        down_plan=lower_envelope(root)
    raw_distance=c['z_distance_m']
    distance=(down_plan['selected_depth_m'] if downward else .250) if raw_distance=='auto' else float(raw_distance)
    if downward and (not math.isfinite(distance) or not 0<distance<=down_plan['selected_depth_m']):
        raise ValueError('downward distance exceeds the measured IK envelope with reserve')
    d=[float(c['x_distance_m']),0.,-distance if downward else distance];speed=float(c['speed_m_s'])
    expanded=c.get('reach_limited_upward_reference','false')=='true'
    returning=c.get('z_return_to_start','false')=='true'
    continuous_return=c.get('z_return_continuous','false')=='true'
    if downward and (not returning or not mobile or phase!='2C' or d[0]!=0 or expanded):
        raise ValueError('down/up requires explicit mobile 2C round trip and no upward extension')
    if continuous_return and (not returning or d[0]!=0 or (d[2]>=0 if downward else d[2]<=0)):
        raise ValueError('continuous Z return requires a pure upward round trip')
    grip_hold=c.get('z_grip_position_hold_validation','false')=='true'
    if grip_hold and (not returning or d[0]!=0 or (d[2]>=0 if downward else d[2]<=0)):
        raise ValueError('position-hold grip validation requires a pure upward Z round trip')
    top_hold=float(c.get('z_top_hold_s','2.0'))
    return_speed=c.get('z_return_speed_m_s','auto')
    return_speed=min(speed,.001) if return_speed=='auto' else float(return_speed)
    if not math.isfinite(return_speed) or not 0<return_speed<=speed:raise ValueError('Z return speed must be positive and <= upward speed')
    return_step=float(c.get('z_return_step_m','.005'))
    if not math.isfinite(return_step) or not .001<=return_step<=.005:raise ValueError('Z return segment must be 1..5mm')
    ascent_step=float(c.get('z_ascent_step_m','0.0'))
    if not math.isfinite(ascent_step) or (ascent_step!=0 and not .001<=ascent_step<=.005):
        raise ValueError('Z ascent segment must be zero or 1..5mm')
    if ascent_step and not returning:raise ValueError('segmented Z ascent requires explicit round trip')
    ascent_ramp=c.get('z_ascent_ramp_enabled','false')=='true'
    if downward and ascent_step:raise ValueError('down/up uses continuous first-leg ramps')
    if ascent_ramp and (not returning or d[0]!=0 or (d[2]>=0 if downward else d[2]<=0) or ascent_step):
        raise ValueError('ramped Z ascent requires a pure upward round trip and zero ascent step')
    if ascent_ramp and abs(d[2])>.010 and not speed<float(c['z_max_speed_m_s']):
        raise ValueError('long ramped Z ascent requires follower Z recovery speed above leader cruise speed')
    if returning and (d[0]!=0 or (d[2]>=0 if downward else d[2]<=0)):raise ValueError('Z return requires a pure signed first leg')
    if not math.isfinite(top_hold) or not 2.<=top_hold<=10.:raise ValueError('Z top hold must be 2..10 simulation seconds')
    if expanded and (not mobile or phase not in ['2B','2C'] or d[0]!=0 or d[2]<=0):
        raise ValueError('expanded Z reference requires explicit mobile 2B/2C pure upward experiment')
    if not all(math.isfinite(v) for v in d+[speed]) or not 0<math.hypot(d[0],d[2])<=(.4 if downward else .25 if expanded else .01) or not 0<speed<=.005:
        raise ValueError('initial Z/XZ experiment <=10mm and <=5mm/s')
    mass_x=float(c.get('x_mass_kg','2.0'));damping_x=float(c.get('x_damping_ns_m','2.0'))
    z_acceleration=float(c.get('z_acceleration_m_s2','0.05'))
    if not math.isfinite(z_acceleration) or not 0<z_acceleration<=.05:
        raise ValueError('local Z reference acceleration must be finite and within (0, 0.05] m/s^2')
    force_rate=float(c.get('z_force_rate_limit_n_s','0.0'))
    if not math.isfinite(force_rate) or force_rate<0:
        raise ValueError('Z force reference slew must be finite and nonnegative')
    confirmation=c.get('z_force_direction_confirmation','false')
    if confirmation not in ('true','false') or (confirmation=='true' and not force_rate):
        raise ValueError('direction confirmation requires explicit positive force slew')
    off=c.get('z_margin_off_m','auto')
    off=(.020 if expanded or downward else .030) if off=='auto' else float(off)
    early=c.get('z_early_assist_validation','false')=='true'
    require_assist=c.get('z_require_base_assist_observed','true')=='true'
    if not require_assist and not ((expanded or downward) and mobile and phase=='2C' and returning
            and d[0]==0 and d[2]!=0 and not early):
        raise ValueError('optional assist observation requires a normal mobile 2C pure-Z round trip')
    on=float(c.get('z_margin_on_m','.015'))
    probe_step=float(c.get('z_reach_probe_step_m','.005'));probe_max=float(c.get('z_reach_probe_max_m','.060'))
    if early:
        if not (expanded and mobile and returning and phase=='2C' and d[:2]==[0.,0.] and 0<d[2]<=.020):
            raise ValueError('early assist validation requires explicit <=20mm pure-Z mobile 2C round trip')
        if (not all(math.isfinite(v) for v in [on,off,probe_step,probe_max])
                or not .015<=on<off<=probe_max-probe_step or off-on<.002-1e-12
                or not .005<=probe_step<=.020 or not .060<=probe_max<=.280):
            raise ValueError('bounded conservative early-assist reach profile required')
    elif (on,probe_step,probe_max)!=(.015,.005,.060):
        raise ValueError('nondefault reach reserve requires explicit early assist validation')
    if not all(math.isfinite(v) and v>0 for v in [mass_x,damping_x,off]) or off<=.015:
        raise ValueError('positive X admittance parameters and Z off margin >15mm required')
    prep_profile=c.get('preparation_profile','full')
    if prep_profile not in ('full','fast'):raise ValueError('unknown preparation profile')
    if prep_profile=='fast' and not (phase=='2C' and mobile and returning and d[0]==0):
        raise ValueError('fast preparation requires the native mobile 2C pure-Z round trip')
    tag=datetime.now().strftime('%Y%m%d_%H%M%S')+'_'+uuid4().hex[:8]
    out=Path(c['output_directory']).expanduser() if c['output_directory'] else root/('audits/z_trial_'+tag)
    if not out.is_absolute():out=root/out
    out.mkdir(parents=True,exist_ok=False)
    config={'phase':phase,'simulation_profile':simulation_profile,
            'displacement_xyz_m':d,'speed_m_s':speed,'base_assist':mobile,'reach_dry_run':phase!='1C',
            'reach_limited_upward_reference':expanded,
            'early_assist_validation':early,
            'return_to_start':returning,'top_hold_s':top_hold,'return_speed_m_s':return_speed,'return_step_m':return_step,
            'return_continuous':continuous_return,
            'ascent_step_m':ascent_step,'ascent_ramp_enabled':ascent_ramp,
            'grip_position_hold_validation':grip_hold,
            'require_base_assist_observed':require_assist,
            'x_admittance_profile':{'mass_kg':mass_x,'damping_ns_m':damping_x,'stiffness_n_m':0.},
            'scope':'supervised Gazebo micro-trial; not autonomous hardware operation',
            'controller_parameters':{'z_mass_kg':float(c['z_mass_kg']),'z_damping_ns_m':float(c['z_damping_ns_m']),
                'z_force_deadband_n':float(c['z_force_deadband_n']),'z_speed_m_s':float(c['z_max_speed_m_s']),
                'z_acceleration_m_s2':z_acceleration,'z_offset_limit_m':.03,'z_margin_off_m':off}}
    if force_rate:config['controller_parameters']['z_force_rate_limit_n_s']=force_rate
    if confirmation=='true':config['controller_parameters']['z_force_direction_confirmation']=True
    if downward:config.update(motion_order=order,reach_limited_downward_reference=True,downward_preflight=down_plan)
    if prep_profile=='fast':
        cache=c.get('preparation_cache_directory','auto')
        cache=root/'src/humbleble_ws/cooperative_transport_bringup/config/native_preparation_cache' if cache=='auto' else Path(cache).expanduser().resolve()
        config.update(preparation_profile='fast',preparation_cache_directory=str(cache))
    if early:config['controller_parameters'].update(z_margin_on_m=on,
        z_reach_probe_step_m=probe_step,z_reach_probe_max_m=probe_max)
    # The 245mm physical trial reached only 22.5mm margin before the inherited
    # 20mm travel guard. Use a measured-budget recovery target of 20mm for this
    # explicit extension, above the unchanged 15mm activation threshold.
    file=out/'z_config.json';file.write_text(json.dumps(config,indent=2))
    cmd=['/usr/bin/python3','-u',str(root/'tools/amir_af_trial.py'),'--stage','AF-2','--native-arm-stroke','--dual-arm-only',
         '--z-trial-config',str(file),'--profile','pose_hold_micro','--virtual-mass-kg',str(mass_x),'--virtual-damping-ns-m',str(damping_x),
         '--virtual-stiffness-n-m','0','--arm-horizon','.08','--control-on-wrench','--wrench-on-measurement',
         '--wrench-cutoff-hz','8','--follower-control-rate-hz','50','--kinematics-cache-enabled',
         '--dual-arm-follow-tolerance','.01','--start-delay-s','2','--prefer-smt-cores','--output',str(out/'trial'),
         '--simulation-profile',simulation_profile]
    if c['headless']=='false':
        cmd+=['--gui']
        if c['keep_gui_open']=='true':cmd+=['--keep-gui-open','--pause-gui-after-stop']
    env={'ROS_DOMAIN_ID':c['ros_domain_id'],'ROS_LOCALHOST_ONLY':'1','IGN_PARTITION':'amir_cp9_z_'+tag,
         'PYTHONNOUSERSITE':'1','OPENBLAS_NUM_THREADS':'1','OMP_NUM_THREADS':'1'}
    if c['gui_nvidia_offload']=='true':env.update(__NV_PRIME_RENDER_OFFLOAD='1',__GLX_VENDOR_LIBRARY_NAME='nvidia')
    process=ExecuteProcess(cmd=cmd,cwd=str(root),additional_env=env,
        output='screen',sigterm_timeout='120',sigkill_timeout='20')
    def completed(event,ctx):
        file=out/'trial/result.json'
        result=json.loads(file.read_text()) if file.exists() else {'passed':False,'error':'missing trial result'}
        (out/'result.json').write_text(json.dumps(result,indent=2))
        if ctx.is_shutdown:return []
        if event.returncode or not result.get('passed'):raise RuntimeError('Z trial failed; '+str(file))
        return [EmitEvent(event=Shutdown(reason='Z trial stopped; logs saved'))]
    return [LogInfo(msg='Z experiment output: '+str(out)),
        RegisterEventHandler(OnProcessExit(target_action=process,on_exit=completed)),process]
