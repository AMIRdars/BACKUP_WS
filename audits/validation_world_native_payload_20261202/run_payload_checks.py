"""Owned-process Gazebo scene smoke checks; no motion or grasp publisher."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time

OUT=Path(__file__).resolve().parent
ROOT=OUT.parents[1]


def run_case(scenario,robots,gui=False,tag=''):
    name=('robots_' if robots else 'world_only_')+scenario+('_'+tag if tag else '')
    folder=OUT/name
    if folder.exists():raise ValueError('use a new case name/output before repeating: '+str(folder))
    log=(OUT/(name+'_launch.log')).open('w')
    command=['ros2','launch','amir_transport_world','validation_world.launch.py',
        'scenario:='+scenario,'spawn_robots:='+str(robots).lower(),
        'headless:='+str(not gui).lower(),'gui_nvidia_offload:=true',
        'output_directory:='+str(folder)]
    proc=subprocess.Popen(command,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    started=time.monotonic();report={'command':command,'passed':False,'automatic_motion_test':False}
    partition=None
    try:
        while time.monotonic()-started<(150 if robots else 40):
            if proc.poll() is not None:raise RuntimeError('launch exited before checks: '+str(proc.returncode))
            if (folder/'run.json').exists():partition=json.loads((folder/'run.json').read_text())['IGN_PARTITION']
            if (folder/'scene_status.json').exists():
                data=json.loads((folder/'scene_status.json').read_text());row=data['latest']
                checks={'pose_received':row['payload_z_m'] is not None,
                    'payload_supported_at_specified_height':row['payload_lowest_z_m'] is not None and
                        abs(row['payload_lowest_z_m']-.635)<.001,
                    'native_initial_center_height_matches':row['payload_z_m'] is not None and abs(row['payload_z_m']-.650)<.001,
                    'payload_XY_kept':row['payload_x_m'] is not None and abs(row['payload_x_m']+3.5)<.002 and abs(row['payload_y_m'])<.002,
                    'support_contact_measured':row['start_support_payload_contact'] is True,
                    'enough_stationary_samples':data['samples']>=25}
                if robots:
                    checks.update({k:row[k] is True for k in ['leader_joints_present','follower_joints_present',
                        'leader_ft_present','follower_ft_present','all_robot_controllers_active']})
                    checks['both_models_in_scene']=all(r in data['model_poses'] for r in ('leader','follower'))
                    graph=data['command_and_sensor_publishers']
                    checks['no_unrequested_arm_or_base_writer']=all(not graph.get('/'+r+'/'+suffix,[]) for r in ('leader','follower') for suffix in ('rover_twist','arm_controller/joint_trajectory'))
                    checks['one_existing_base_relay_per_robot']=all(len(graph.get('/'+r+'/mecanum_drive_controller/reference_unstamped',[]))==1 for r in ('leader','follower'))
                if all(checks.values()):
                    report.update(passed=True,checks=checks,latest_status=data,ready_wall_s=time.monotonic()-started)
                    if gui:
                        # Capture only the owned Gazebo window, not the desktop.
                        import re
                        listing=subprocess.check_output(['xwininfo','-root','-tree'],text=True)
                        match=re.search(r'(0x[0-9a-f]+) "Gazebo":',listing)
                        if match:
                            details=subprocess.check_output(['xwininfo','-id',match.group(1)],text=True)
                            fields={k:int(re.search(pattern,details).group(1)) for k,pattern in {
                                'x':r'Absolute upper-left X:\s+(-?\d+)', 'y':r'Absolute upper-left Y:\s+(-?\d+)',
                                'w':r'Width:\s+(\d+)', 'h':r'Height:\s+(\d+)'}.items()}
                            from PIL import ImageGrab
                            time.sleep(1.)
                            ImageGrab.grab(bbox=(fields['x'],fields['y'],fields['x']+fields['w'],fields['y']+fields['h'])).save(folder/'gui.png')
                            report['GUI_window_captured']=True
                    break
            time.sleep(.5)
        else:raise RuntimeError('scene readiness timeout')
    except Exception as exc:report['error']=str(exc)
    finally:
        if proc.poll() is None:os.kill(proc.pid,signal.SIGINT)
        try:proc.wait(timeout=30)
        except subprocess.TimeoutExpired:
            report['cleanup_escalation']=True;os.killpg(proc.pid,signal.SIGTERM);proc.wait(timeout=15)
        log.close();report['launch_exit_code_after_requested_shutdown']=proc.returncode
        remaining=[]
        if partition:
            marker=('IGN_PARTITION='+partition).encode()
            for path in Path('/proc').iterdir():
                if not path.name.isdigit():continue
                try:
                    if marker in (path/'environ').read_bytes().split(b'\0'):
                        remaining.append(int(path.name))
                except OSError:pass
        report['remaining_owned_pids']=remaining
        report['passed']=report['passed'] and not remaining and not report.get('cleanup_escalation')
        (OUT/(name+'_result.json')).write_text(json.dumps(report,ensure_ascii=False,indent=2))
    print(json.dumps({'case':name,'passed':report['passed'],'error':report.get('error'),
                      'ready_wall_s':report.get('ready_wall_s'),'remaining':remaining}),flush=True)
    return report


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--scenario',choices=['avoid','over','regrasp'],required=True)
    parser.add_argument('--robots',action='store_true');parser.add_argument('--gui',action='store_true');parser.add_argument('--tag',default='')
    a=parser.parse_args();result=run_case(a.scenario,a.robots,a.gui,a.tag)
    raise SystemExit(0 if result['passed'] else 1)
