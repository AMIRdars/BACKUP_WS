"""Phase 2 opt-in reach and speed proof, with the fixed follower unchanged."""
import numpy as np
from dual_arm_xy_plan import plan as arm_plan


def plan(root,ee,base,speed=.005,acceleration=.0012):
    base=np.asarray(base,dtype=float);ee=np.asarray(ee,dtype=float)
    proof=arm_plan(root,ee,speed,acceleration)
    if base.shape!=(2,) or not np.all(np.isfinite(base)) or not 0<np.linalg.norm(base)<=.03:
        raise ValueError('Phase 2 leader base displacement must be finite, nonzero and <=30mm')
    if speed>.005 or np.linalg.norm(base)/np.linalg.norm(ee)*speed>.005:
        raise ValueError('Phase 2 EE/base reference speed <=0.005m/s required')
    residual=ee-base
    # Conservative extra two-arm proof; runtime leader rechecks its own branch.
    ratio=float(np.linalg.norm(residual)/np.linalg.norm(ee))
    residual_proof=arm_plan(root,residual,min(.01,speed*ratio),min(.0012,acceleration*ratio)) if ratio>1e-12 else None
    actual_leader_rates={}
    if residual_proof:
        # Geometry is independent of the quintic time scale. Counter-moving
        # bases may increase arm speed above EE speed, so evaluate that arm
        # at the single EE trajectory's duration, not the slower helper proof.
        factor=residual_proof['duration_s']/proof['duration_s']
        arm=residual_proof['arms']['leader']
        peak=arm['peak_joint_speed_rad_s']*factor
        acc=arm['peak_joint_acceleration_rad_s2']*factor**2
        if peak>.03*.95 or acc>.15*.95:raise ValueError('Phase 2 actual residual joint speed/acceleration envelope')
        actual_leader_rates={'peak_joint_speed_rad_s':peak,'peak_joint_acceleration_rad_s2':acc,
            'geometry_proof_to_actual_time_scale':factor,'actual_duration_s':proof['duration_s']}
    proof.update(phase=2,leader_base_world_xy_m=base.tolist(),leader_arm_initial_frame_displacement_m=residual.tolist(),
        leader_residual_proof=residual_proof,leader_actual_residual_rates=actual_leader_rates,follower_base_assist=False,
        odometry_policy='per-run unloaded +/-X,Y calibration; own measured velocity subtraction',
        unloaded_comparison_required=True)
    return proof
