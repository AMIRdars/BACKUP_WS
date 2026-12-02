"""Rigid-grasp evaluation geometry. No ROS input or controller output."""
import numpy as np


def quaternion_matrix(q):
    q=np.asarray(q,dtype=float)
    if q.shape!=(4,) or not np.all(np.isfinite(q)) or not .99<np.linalg.norm(q)<1.01:
        raise ValueError('fresh finite unit payload quaternion required')
    x,y,z,w=q/np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
        [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
        [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])


def relative_translation(tcp_world,payload_world,q):
    offset=np.asarray(tcp_world,dtype=float)-np.asarray(payload_world,dtype=float)
    if offset.shape!=(3,) or not np.all(np.isfinite(offset)):
        raise ValueError('finite measured world grasp positions required')
    return quaternion_matrix(q).T@offset
