"""Reuse qualified unloaded calibration only after exact artifact/live checks.

No actuator publishers. Never cache a grasp, contact state, tare, p_home or
force baseline. Mismatches select the original full qualification path.
"""
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET
from amir_compliance_control.arm_servo_response import validate_response
from amir_compliance_control.xy_base_split import validate_xy_calibration


def digest(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def validate_bundle(cache,folder,workspace,controller):
    cache,folder,workspace=Path(cache),Path(folder),Path(workspace)
    manifest=json.loads((cache/'manifest.json').read_text())
    if manifest.get('schema')!=1 or manifest.get('source_trial_passed') is not True:
        raise ValueError('qualified simulation calibration bundle required')
    source=workspace/manifest['source_trial']/'result.json'
    if digest(source)!=manifest['source_trial_result_sha256']:
        raise ValueError('cache qualification trial result integrity')
    original=json.loads(source.read_text())
    if original.get('passed') is not True or original.get('grasp_held_after_stop') is not True:
        raise ValueError('cache source trial did not pass with grasp maintained')
    required={'world.sdf','scene_staging.json',*[r+s for r in ('leader','follower') for s in ('.urdf','_controllers.yaml','_base_controller.yaml')]}
    if set(manifest.get('artifacts',{}))!=required:raise ValueError('cache artifact coverage')
    for name,value in manifest['artifacts'].items():
        if digest(folder/name)!=value:raise ValueError('cache model/controller/world mismatch: '+name)
    expected={'leader_servo_response.json','follower_servo_response.json','follower_xy_odometry_calibration.json','qualification_summary.json'}
    if set(manifest.get('calibration_files',{}))!=expected:raise ValueError('cache calibration coverage')
    for name,value in manifest['calibration_files'].items():
        if digest(cache/name)!=value:raise ValueError('cache file integrity: '+name)
    sources={'tools/amir_native_arm_support.py','tools/phase3_base_metrology.py','tools/dual_arm_single_probe.py',
             'tools/z_ungrasped_probe.py','tools/amir_cp9_grasp_preparation.py'}
    if set(manifest.get('qualification_source_hashes',{}))!=sources:raise ValueError('cache qualification source coverage')
    for name,value in manifest['qualification_source_hashes'].items():
        if digest(workspace/name)!=value:raise ValueError('cache qualification source mismatch: '+name)
    if controller['library_sha256']!=manifest['joint_trajectory_controller_library_sha256']:
        raise ValueError('cache JTC library mismatch')
    certs={name:json.loads((cache/name).read_text()) for name in expected}
    for robot in ('leader','follower'):
        cert=certs[robot+'_servo_response.json']
        validate_response(cert,(folder/(robot+'.urdf')).read_text(),folder)
        if digest('/opt/ros/humble/lib/libgz_hardware_plugins.so')!=cert['plugin_library_sha256']:
            raise ValueError('cache Gazebo hardware library mismatch')
    validate_xy_calibration(certs['follower_xy_odometry_calibration.json'],folder,robot='follower')
    proof=certs['qualification_summary.json']
    if (proof['leader_ungrasped_cartesian_probe.json']['result'].get('passed') is not True
            or proof['phase3_follower_unloaded.json']['result'].get('passed') is not True
            or any(proof['z_ungrasped_evidence.json']['result'].get(r,{}).get('passed') is not True for r in ('leader','follower'))):
        raise ValueError('cache unloaded qualifications not passed')
    return manifest,certs


def stationary_ready(latest,sim,homes):
    for robot,home in homes.items():
        for kind in ('q','ft','odom'):
            msg=latest.get((robot,kind))
            if msg is None:return False
            age=sim-msg.header.stamp.sec-msg.header.stamp.nanosec*1e-9
            if not -.02<=age<=.05:return False
        msg=latest[robot,'q'];q=dict(zip(msg.name,msg.position));v=dict(zip(msg.name,msg.velocity))
        # Same initial-state envelope as servo_probe_ready: reserve its 2mrad
        # excursion inside the established .03rad startup bound. Before any
        # approach the unchanged preparation node still homes to <0.1mrad.
        if not all(n in q and n in v and math.isfinite(q[n]) and math.isfinite(v[n])
                   and abs(q[n]-value)+.002<=.03 and abs(v[n])<.001 for n,value in home.items()):return False
        twist=latest[robot,'odom'].twist.twist
        speed=(twist.linear.x,twist.linear.y,twist.angular.z)
        if not all(math.isfinite(x) and abs(x)<.0001 for x in speed):return False
    return True


def reuse(*,cache,folder,out,workspace,node,latest,sim,phase,wait,controller,report,event):
    def fallback(reason):
        value={'requested':'fast','reused':False,'fallback_to_full':True,'reason':reason}
        report['preparation_calibration_reuse']=value
        (out/'preparation_calibration_reuse.json').write_text(json.dumps(value,indent=2))
        event('preparation_cache_fallback','both',value)
        return False
    try:manifest,certs=validate_bundle(cache,folder,workspace,controller)
    except (OSError,ValueError,KeyError,TypeError) as exc:return fallback(str(exc))
    from rcl_interfaces.srv import GetParameters
    from rclpy.parameter import parameter_value_to_python
    live={};phase[0]='preparation_cache_readiness'
    for robot in ('leader','follower'):
        cert=certs[robot+'_servo_response.json'];live[robot]={}
        for name,key,expected in [('gz_ros2_control','position_proportional_gain',cert['position_proportional_gain']),
                ('controller_manager','update_rate',cert['controller_update_rate_hz']),
                ('arm_controller','open_loop_control',cert['open_loop_control'])]:
            client=node.create_client(GetParameters,f'/{robot}/{name}/get_parameters')
            try:
                wait(client.service_is_ready,10.)
                future=client.call_async(GetParameters.Request(names=[key]));wait(future.done,5.)
                actual=parameter_value_to_python(future.result().values[0]);live[robot][key]=actual
                if actual!=expected:return fallback(f'live {robot} {name}/{key} differs from calibration')
            finally:node.destroy_client(client)
        for topic in ('arm_controller/joint_trajectory','rover_twist'):
            if node.get_publishers_info_by_topic('/'+robot+'/'+topic):
                raise RuntimeError('fast preparation writer conflict: '+robot+'/'+topic)
    homes={}
    for robot in ('leader','follower'):
        root=ET.parse(folder/(robot+'.urdf'))
        homes[robot]={f'Joint_{i}':float(root.find(f"ros2_control/joint[@name='Joint_{i}']/state_interface[@name='position']/param").text) for i in range(1,6)}
    stable=[None]
    def ready():
        good=stationary_ready(latest,sim[0],homes)
        if not good:stable[0]=None
        elif stable[0] is None:stable[0]=sim[0]
        return good and sim[0]-stable[0]>=.5
    # A failed live health check aborts; it is never hidden by cache fallback.
    wait(ready,15.)
    for name in ('leader_servo_response.json','follower_servo_response.json','follower_xy_odometry_calibration.json'):
        (out/name).write_text(json.dumps(certs[name],indent=2))
    value={'requested':'fast','reused':True,'fallback_to_full':False,'source_trial':manifest['source_trial'],
        'cache_manifest_sha256':digest(Path(cache)/'manifest.json'),'live_parameters':live,
        'fresh_stationary_confirmation_sim_s':.5,'initial_home_envelope_rad':.028,
        'exact_pregrasp_home_check_retained_rad':.0001,
        'unloaded_qualification_movements_executed_this_run':False,
        'grasp_and_tare_reused':False,'live_grasp_and_tare_required':True}
    report['preparation_calibration_reuse']=value
    (out/'preparation_calibration_reuse.json').write_text(json.dumps(value,indent=2))
    event('preparation_calibration_reused','both',value)
    return True
