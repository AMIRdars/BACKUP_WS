"""Three-position-task DLS and conservative orientation-checked Z probes."""
import numpy as np
from .wrench import finite
from .admittance import rotation_error
from .stroke_kinematics import solve_stroke_pose


def orientation_deviation(actual,reference):
    """Measured-minus-home SO(3) error; -gain*error is negative feedback."""
    return rotation_error(actual,reference)


def xyz_velocity_dls(model,q,velocity,*,damping=.001,singular_stop=.001,margin=.01,speed=.03,
                     angular_velocity=None):
    q=finite(q,(5,));velocity=finite(velocity,(3,))
    if any(not np.isfinite(v) or v<=0 for v in [damping,singular_stop,margin,speed]):
        raise ValueError('positive XYZ DLS policies required')
    joint_margin=float(np.min(np.minimum(q-model.lower,model.upper-q)))
    if joint_margin<=margin:raise ValueError('XYZ joint software margin')
    full=finite(model.jacobian(q),(6,5));j=full[:3]
    _,sv,vt=np.linalg.svd(j,full_matrices=True);sigma=float(sv[-1])
    if sigma<=singular_stop:raise ValueError('XYZ position task singularity')
    lam=damping*max(1.,4*singular_stop/sigma)
    qdot=j.T@np.linalg.solve(j@j.T+lam**2*np.eye(3),velocity)
    # Only two nullspace freedoms remain. Monitor the full orientation residual
    # externally; never assert arbitrary six-axis pose controllability.
    if angular_velocity is not None:
        target=finite(angular_velocity,(3,));basis=vt[3:].T;a=full[3:]@basis
        qdot+=basis@np.linalg.solve(a.T@a+lam**2*np.eye(2),a.T@(target-full[3:]@qdot))
    limits=np.minimum(model.velocity,speed)
    scale=min(1.,float(np.min(limits/np.maximum(abs(qdot),1e-15))))
    qdot*=scale
    return qdot,{'sigma_xyz_m':sigma,'joint_margin_rad':joint_margin,'damping_m':lam,
                  'velocity_scale':scale,'residual_xyz_m_s':(j@qdot-velocity).tolist()}


def compensated_arm_velocity(rotation,world_velocity,body_twist,point_body):
    rotation=finite(rotation,(3,3));velocity=finite(world_velocity,(3,))
    twist=finite(body_twist,(3,));point=finite(point_body,(3,))
    if not np.allclose(rotation.T@rotation,np.eye(3),atol=1e-8) or np.linalg.det(rotation)<.99:
        raise ValueError('orthonormal body-to-odom rotation required')
    base=np.array([twist[0]-twist[2]*point[1],twist[1]+twist[2]*point[0],0.])
    return rotation.T@velocity-base


def vertical_margin(model,q,target,orientation,*,step=.005,max_height=.06,refinement=.001):
    if (not all(np.isfinite(v) and v>0 for v in [step,max_height,refinement])
            or max_height<step or refinement>step):
        raise ValueError('positive finite reach probe bounds required')
    target=finite(target,(3,));q=finite(q,(5,))
    seed=solve_stroke_pose(model,q,target,orientation)
    result={}
    for direction,key in [(1,'h_up_m'),(-1,'h_down_m')]:
        current=seed.copy();last=0.
        def probe(height):
            candidate=solve_stroke_pose(model,current,target+[0.,0.,direction*height],orientation)
            actual,frame=model.frames(candidate)
            if (np.linalg.norm(actual-(target+[0.,0.,direction*height]))>1e-6
                    or np.linalg.norm(rotation_error(orientation,frame[:3,:3]))>1e-5):
                raise ValueError('vertical reach pose residual')
            xyz_velocity_dls(model,candidate,np.zeros(3))
            return candidate
        failed=None
        for height in np.arange(step,max_height+step*.01,step):
            try:
                candidate=probe(height)
                current=candidate;last=float(height)
            except (ValueError,np.linalg.LinAlgError):
                failed=float(height);break
        # Refine only the first failing coarse interval. Equal 5mm bins can
        # otherwise hide a real improvement from a 5mm horizontal candidate.
        # Keep the original coarse-step reserve, irrespective of refinement.
        if failed is not None:
            for height in np.arange(last+refinement,failed-refinement*.01,refinement):
                try:current=probe(height);last=float(height)
                except (ValueError,np.linalg.LinAlgError):break
        result[key]=max(0.,last-step)
    result.update(q_at_target=seed.tolist(),joint_normalized_margin=float(np.min(
        np.minimum(seed-model.lower,model.upper-seed)/(model.upper-model.lower))),
        reach_resolution_m=refinement,reach_reserve_m=step,
        scope='local URDF IK and fixed grasp orientation; external collision/grasp monitoring still required')
    return result


def reach_candidates(model,q,target,orientation,*,step=.005,max_height=.06,base_step=.005):
    """Worker-only IK: preserve the same odom grasp target for all candidates."""
    if not np.isfinite(base_step) or not 0<base_step<=.01:raise ValueError('base candidate <=10mm required')
    result=[]
    for dx in [0.,-base_step,base_step]:
        local=finite(target,(3,)).copy();local[0]-=dx
        try:
            evidence=vertical_margin(model,q,local,orientation,step=step,max_height=max_height)
            result.append({'dx_body_m':dx,'valid':True,**evidence})
        except (ValueError,np.linalg.LinAlgError) as exc:
            result.append({'dx_body_m':dx,'valid':False,'reason':str(exc)})
    return result


def reach_candidates_from_xml(xml,q,target,orientation,**kwargs):
    """Worker owns its FK cache; never pickle a changing live-node cache."""
    from .wrench import LocalModel
    model=LocalModel(xml);model.enable_cache(True)
    return reach_candidates(model,q,target,orientation,**kwargs)
