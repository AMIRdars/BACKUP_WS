"""URDF proof of the leader residual and follower local recentering corridor."""
import numpy as np
from dual_arm_xy_plan import plan as arm_plan
from amir_compliance_control.arm_translation import duration
from amir_compliance_control.phase3_envelope import travel_envelope


def plan(root,ee,base,speed=.003,acceleration=.0012,*,extended_travel=False):
    envelope=travel_envelope(extended_travel)
    ee=np.asarray(ee,dtype=float);base=np.asarray(base,dtype=float)
    if ee.shape!=(2,) or base.shape!=(2,) or not np.all(np.isfinite(np.r_[ee,base])):
        raise ValueError('finite Phase 3 world XY vectors required')
    length=float(np.linalg.norm(ee));base_length=float(np.linalg.norm(base));residual=ee-base
    if not 0<length<=envelope['world_norm_m'] or not 0<base_length<=envelope['leader_base_norm_m'] or not .0<speed<=.003 or base_length/length*speed>.005:
        raise ValueError('Phase 3 selected travel envelope exceeded, EE speed <=3mm/s, measured base speed <=5mm/s')
    if abs(ee[1])*speed/length>.001+1e-12:
        raise ValueError('Phase 3 lateral speed <=1mm/s until grip requalification')
    if base@ee<=0 or np.linalg.norm(residual)>length:
        raise ValueError('Phase 3 starts with a same-direction leader base share')
    if abs(ee[0])>envelope['world_x_m'] or abs(ee[1])>envelope['world_y_m'] or abs(base[1])>envelope['world_y_m']:
        raise ValueError('Phase 3 selected world XY travel bounds exceeded; local arm corridor remains unchanged')
    if abs(residual[1])>1e-9:
        raise ValueError('Phase 3 leader base Y must match world EE Y to preserve uncontrollable arm yaw')
    if np.linalg.norm(residual)<1e-9:raise ValueError('Phase 3 leader must retain an arm share')
    from dual_arm_workspace import common_reach
    reach=common_reach(root)['maximum_common_verified_m']
    proof=arm_plan(root,residual,min(speed,.003),acceleration,max_distance_m=max(.05,reach))
    # This is the bounded LOCAL arm corridor, not the world payload stroke.
    # Opposed X corners are proved on both unchanged arm models; Y signs use
    # the mirrored yaw branches. Runtime rejects measured X>=50/Y>=1.5mm.
    corners=[arm_plan(root,[sign*.05,.0015],speed,acceleration,max_distance_m=float(np.hypot(.05,.0015))) for sign in [1.,-1.]]
    corridor=corners[0]
    total=duration(length,speed,acceleration)
    proof.update(phase=3,extended_travel=extended_travel,travel_envelope=envelope,world_displacement_m=ee.tolist(),duration_s=total,
        leader_base_world_xy_m=base.tolist(),leader_arm_initial_frame_displacement_m=residual.tolist(),
        follower_corridor_proof=corridor,follower_opposite_corridor_proof=corners[1],
        local_arm_stop_xy_m=[.05,.0015],base_assist=True,follower_base_assist=True,
        follower_allocation='X arm-first / Y base-primary from own local F/T admittance',
        follower_Y_base_speed_cap_m_s=.001,
        follower_lateral_corridor_proof=arm_plan(root,[0.,.003],speed,acceleration),
        hysteresis={'on_m':.04,'off_m':.02,'persistence_s':.2},
        scope='URDF local corridor proof only; native grasp and local force following need measured tests')
    proof['speed_policy'].update(selected_speed_m_s=speed,requested_speed_m_s=speed,return_speed_m_s=speed,reverse_distance_limit_m=length)
    return proof
