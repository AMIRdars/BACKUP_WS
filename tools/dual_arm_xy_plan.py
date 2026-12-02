"""Phase 1 preflight from unchanged native URDFs; no ROS or GT motion input."""
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from amir_compliance_control.wrench import LocalModel
from amir_compliance_control.arm_xy import solve_xy_pose,xy_pose_velocity,xy_reference,world_to_local_xy
from amir_compliance_control.arm_translation import duration
from amir_compliance_control.admittance import rotation_error
from amir_native_arm_support import SCENE


def plan(root, displacement, speed=.005, acceleration=.0012, *, max_distance_m=.05):
    d=np.asarray(displacement,dtype=float)
    if not np.isfinite(max_distance_m) or not .05<=max_distance_m<=.5:raise ValueError('bounded explicit geometry proof required')
    if d.shape!=(2,) or not np.all(np.isfinite(d)) or not 0<np.linalg.norm(d)<=max_distance_m:
        raise ValueError('Phase 1 XY requires nonzero finite world displacement <=50mm')
    if not np.isfinite(speed) or not 0<speed<=.01:
        raise ValueError('Phase 1 XY peak speed must be <=0.01m/s')
    if not np.isfinite(acceleration) or not 0<acceleration<=.0012:
        raise ValueError('Phase 1 XY acceleration must be <=0.0012m/s2')
    total=duration(float(np.linalg.norm(d)),speed,acceleration)
    result={'phase':1,'world_displacement_m':d.tolist(),'speed_m_s':speed,'acceleration_m_s2':acceleration,
        'duration_s':total,'base_fixture':False,'base_assist':False,'arms':{},
        'scope':'URDF kinematics only; native friction grip and actual force following require Gazebo qualification',
        'pose_task':'XY primary DLS, Z/controllable roll-pitch secondary; full SO(3) residual monitored below inherited .01rad guard',
        'initial_world_heading_source':'compliance_round_trip_scene.launch.py: leader 0, follower pi'}
    for robot,yaw in [('leader',0.),('follower',np.pi)]:
        file=Path(root)/SCENE/(robot+'.urdf');model=LocalModel(file.read_text());tree=ET.parse(file)
        q=np.array([float(tree.find(f"ros2_control/joint[@name='{n}']/state_interface[@name='position']/param").text) for n in model.names])
        home,sensor=model.frames(q);rotation=sensor[:3,:3]
        local=world_to_local_xy(d,yaw);samples=[];velocities=[]
        for t in np.linspace(0,total,501):
            offset,v,_=xy_reference(t,local,speed,acceleration)
            q=solve_xy_pose(model,q,home+offset,rotation)
            qdot=xy_pose_velocity(model,q,v)
            velocities.append(qdot)
            samples.append({'time_s':float(t),'q_rad':q.tolist(),
                'joint_margin_rad':float(np.min(np.minimum(q-model.lower,model.upper-q))),
                'sigma_xy_m':float(np.linalg.svd(model.jacobian(q)[:2],compute_uv=False)[-1]),
                'orientation_residual_rad':float(np.linalg.norm(rotation_error(rotation,model.frames(q)[1][:3,:3])))})
        velocities=np.array(velocities)
        peak=float(np.max(abs(velocities)));acc=float(np.max(abs(np.diff(velocities,axis=0)/(total/500))))
        if peak>.03*.95 or acc>.15*.95:
            raise ValueError('Phase 1 XY exceeds conservative existing joint speed/acceleration policy')
        result['arms'][robot]={'local_displacement_m':local.tolist(),'peak_joint_speed_rad_s':peak,
            'peak_joint_acceleration_rad_s2':acc,'samples':samples}
    result['speed_policy']={'joint_speed_rad_s':.03,'joint_acceleration_rad_s2':.15,
        'tcp_acceleration_m_s2':acceleration,'selected_speed_m_s':speed,'requested_speed_m_s':speed,
        'return_speed_m_s':speed,'reverse_distance_limit_m':float(np.linalg.norm(d)),
        'trajectory_start_delay_s':0.,'follower_acceleration_limit_m_s2':[.02,.02],
        'servo_streaming_model_enabled':False}
    return result
