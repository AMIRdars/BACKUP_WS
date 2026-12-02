"""Pure Phase 2 own-odometry kinematics; no ROS, leader/GT input to follower."""
import hashlib
from pathlib import Path
import numpy as np
from .wrench import finite
from .arm_xy import world_to_local_xy


ARTIFACTS=('leader.urdf','leader_controllers.yaml','leader_base_controller.yaml','world.sdf')


def validate_xy_calibration(cert, folder, robot='leader'):
    if robot not in ('leader','follower'):raise ValueError('known local robot required')
    artifacts=tuple(name.replace('leader',robot) for name in ARTIFACTS)
    if robot=='follower' and cert.get('robot')!='follower':raise ValueError('own follower calibration required')
    if (cert.get('schema')!=1 or cert.get('scope')!='simulation_ungrasped_xy_own_odom'
            or cert.get('passed') is not True):
        raise ValueError('completed ungrasped XY odometry calibration required')
    if set(cert.get('artifact_sha256',{}))!=set(artifacts):
        raise ValueError('XY calibration artifact coverage')
    for name in artifacts:
        if hashlib.sha256((Path(folder)/name).read_bytes()).hexdigest()!=cert['artifact_sha256'][name]:
            raise ValueError('XY odometry model/controller/world mismatch: '+name)
    scale=finite(cert['metres_per_raw_odom_metre_xy'],(2,))
    if np.any(scale<=0) or cert.get('raw_speed_cap_m_s')!=.005:
        raise ValueError('positive measured XY scale and audited cap required')
    for axis in range(2):
        samples=[s for s in cert['samples'] if s['axis']==axis]
        if len(samples)!=2 or {s['sign'] for s in samples}!={-1,1} or not all(s['passed'] for s in samples):
            raise ValueError('both signs required for each odometry axis')
        for sample in samples:
            raw=finite(sample['raw_odom_delta_m'],(2,));actual=finite(sample['body_gt_delta_m'],(2,))
            if (sample['sign']*raw[axis]<.009 or sample['sign']*actual[axis]<.008
                    or abs(actual[1-axis])>=.0002 or not np.isfinite(sample['yaw_delta_rad'])
                    or abs(sample['yaw_delta_rad'])>=.002):
                raise ValueError('XY metrology sign/cross/yaw outside unloaded qualification')
        ratios=[s['body_gt_delta_m'][axis]/s['raw_odom_delta_m'][axis] for s in samples]
        if not np.all(np.isfinite(ratios)) or min(ratios)<=0 or max(ratios)/min(ratios)>1.05:
            raise ValueError('inconsistent XY odometry metrology')
        if not np.isclose(scale[axis],np.mean(ratios),rtol=1e-12,atol=1e-12):
            raise ValueError('XY scale differs from measurements')
    return scale


def split_target(home, ee_offset, ee_velocity, base_delta_initial, base_velocity_body, yaw_delta, yaw_rate):
    """One EE target in initial-base axes -> current-base arm residual.

    Positions and velocities are measured own odometry, never base commands.
    Include the yaw lever-arm term even though Phase 2 commands wz=0.
    """
    position=finite(home,(3,))+finite(ee_offset,(3,))-np.r_[finite(base_delta_initial,(2,)),0.]
    target=np.r_[world_to_local_xy(position[:2],yaw_delta),position[2]]
    velocity=np.r_[world_to_local_xy(finite(ee_velocity,(3,))[:2],yaw_delta),ee_velocity[2]]
    velocity-=np.r_[finite(base_velocity_body,(2,)),0.]
    velocity-=np.cross([0.,0.,float(yaw_rate)],target)
    return target,velocity
