#!/usr/bin/env python3
"""Own one Fortress process group; never kill other Gazebo/user processes."""
import argparse
import importlib.util
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time
from ament_index_python.packages import get_package_share_directory


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--world',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True);parser.add_argument('--headless',action='store_true')
    args=parser.parse_args()
    # Reuse the installed ROS/Gazebo package resource discovery rather than
    # inventing model/plugin directories or moving ROS/Gazebo versions.
    entry=Path(get_package_share_directory('ros_gz_sim'))/'launch/gz_sim.launch.py'
    spec=importlib.util.spec_from_file_location('installed_gazebo_paths',entry)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    resources,plugins=module.GazeboRosPaths.get_paths();env=os.environ.copy()
    for key in ('IGN_GAZEBO_RESOURCE_PATH','GZ_SIM_RESOURCE_PATH'):
        env[key]=os.pathsep.join([env.get(key,''),resources])
    for key in ('IGN_GAZEBO_SYSTEM_PLUGIN_PATH','GZ_SIM_SYSTEM_PLUGIN_PATH'):
        env[key]=os.pathsep.join([env.get(key,''),env.get('LD_LIBRARY_PATH',''),plugins])
    cancelled=[False]
    def stop(signum,frame):cancelled[0]=True
    for sig in (signal.SIGINT,signal.SIGTERM):signal.signal(sig,stop)
    command=[shutil.which('ign'),'gazebo',*(['-s'] if args.headless else []),
             '-r','-v','2',str(args.world),'--force-version','6']
    child=subprocess.Popen(command,env=env,start_new_session=True)
    report={'command':command,'group':child.pid,'owned_signals':[]}
    try:
        while child.poll() is None and not cancelled[0]:time.sleep(.1)
    finally:
        # The CLI can fork a Ruby server child. Signalling only the shell
        # parent leaves that child alive, so signal this owned group only.
        for sig,timeout in ((signal.SIGINT,4.),(signal.SIGTERM,2.),(signal.SIGKILL,1.)):
            def members():
                result=[]
                for path in Path('/proc').iterdir():
                    if not path.name.isdigit():continue
                    try:
                        if os.getpgid(int(path.name))==child.pid and (path/'stat').read_text().split()[2]!='Z':result.append(int(path.name))
                    except (OSError,ProcessLookupError):pass
                return result
            if not members():break
            try:os.killpg(child.pid,sig);report['owned_signals'].append(sig.name)
            except ProcessLookupError:break
            deadline=time.monotonic()+timeout
            while members() and time.monotonic()<deadline:
                child.poll();time.sleep(.1)
        child.wait(timeout=2.)
        report.update(exit_code=child.returncode,remaining_group_pids=members())
        (args.output/'gazebo_cleanup.json').write_text(json.dumps(report,indent=2))
    return 0 if cancelled[0] else child.returncode


if __name__=='__main__':raise SystemExit(main())
