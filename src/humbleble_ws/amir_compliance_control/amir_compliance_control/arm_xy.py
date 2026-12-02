"""Phase 1 local XY paths, with explicit five-DoF orientation residuals.

XY is primary (2x5 DLS). Z and the controllable orientation components are
secondary. The native horizontal gripper cannot keep yaw exactly constant
when Joint_1 turns; reject rather than hide the full SO(3) residual.
"""
import numpy as np
from .wrench import finite
from .arm_translation import reference
from .arm_only_dls import xy_velocity_dls
from .admittance import rotation_error

ORIENTATION_PREFLIGHT_RAD = .009  # margin inside unchanged 0.01 rad runtime guard


def world_to_local_xy(vector, yaw):
    if not np.isfinite(yaw):
        raise ValueError('finite own-base world heading required')
    c,s=np.cos(yaw),np.sin(yaw)
    return np.array([[c,s],[-s,c]])@finite(vector,(2,))


def xy_reference(t, displacement, speed, acceleration):
    d = finite(displacement, (2,))
    length = float(np.linalg.norm(d))
    if length <= 0:
        raise ValueError('nonzero finite XY displacement required')
    s, v, total = reference(t, length, speed, acceleration)
    return np.r_[d*s/length, 0.], np.r_[d*v/length, 0.], total


def xy_pose_velocity(model, q, velocity):
    """Differentiate XYZ + controllable roll/pitch, without inventing yaw control."""
    v = finite(velocity, (3,))
    j = model.jacobian(q)
    task = j[:5]  # xyz and angular x/y; angular z is monitored independently
    if np.linalg.svd(task, compute_uv=False)[-1] < .001:
        raise ValueError('XY path controllable pose task singularity')
    return np.linalg.solve(task, np.r_[v, 0., 0.])


def solve_xy_pose(model, seed, target, rotation):
    q, target = finite(seed, (5,)).copy(), finite(target, (3,))
    for _ in range(80):
        p, sensor = model.frames(q)
        ep = target-p
        er = rotation_error(rotation, sensor[:3,:3])
        # Retain measured yaw residual, never assume a six-axis pose solution.
        if np.linalg.norm(ep) < 1e-6 and np.linalg.norm(er[:2]) < 1e-5:
            if np.linalg.norm(er) >= ORIENTATION_PREFLIGHT_RAD:
                raise ValueError('XY path exceeds inherited orientation envelope; reduce Y distance')
            return q
        primary, _, _, damping = xy_velocity_dls(model,q,ep[:2],damping=.001,
            singular_stop=.001,margin=.01,speed=1.)
        # Yaw is not controllable at this grasp. Constrain only roll/pitch in
        # the secondary solve so its residual cannot distort XY/Z targets.
        j=model.jacobian(q)
        _,_,vt=np.linalg.svd(j[:2],full_matrices=True)
        basis=vt[2:].T
        a=j[2:5]@basis
        rhs=np.r_[ep[2],er[:2]]-j[2:5]@primary
        correction=primary+basis@np.linalg.solve(a.T@a+1e-8*np.eye(3),a.T@rhs)
        correction*=min(1.,.01/max(float(np.max(abs(correction))),1e-15))
        q=np.clip(q+correction,model.lower+.010000001,model.upper-.010000001)
    raise ValueError('XY IK residual outside numerical acceptance')


def verify_xy_branch(model, seed, origin, rotation, displacement):
    q=finite(seed,(5,)).copy()
    for u in np.linspace(0,1,31):
        q=solve_xy_pose(model,q,origin+np.r_[finite(displacement,(2,))*u,0.],rotation)
