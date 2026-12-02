"""Offline lower/return envelope for the existing native grasp scene.

No target or peer data are sent to the follower. Stop short of the first
fixed-orientation IK / joint / singularity failure, with a 20 mm Z reserve.
"""
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from amir_compliance_control.wrench import LocalModel
from amir_compliance_control.stroke_kinematics import solve_stroke_pose
from amir_compliance_control.xyz_kinematics import xyz_velocity_dls
from amir_native_arm_support import SCENE


def lower_envelope(root):
    arms = {}
    for robot in ('leader', 'follower'):
        path = Path(root)/SCENE/(robot+'.urdf')
        model = LocalModel(path.read_text()); model.enable_cache(True)
        tree = ET.parse(path)
        q = np.array([float(tree.find(f"ros2_control/joint[@name='{name}']/state_interface[@name='position']/param").text)
                      for name in model.names])
        home, frame = model.frames(q)
        last = 0.; reason = 'bounded 0.4 m search cap'
        for depth in np.arange(.001, .40001, .001):
            try:
                q = solve_stroke_pose(model, q, home+[0.,0.,-depth], frame[:3,:3])
                xyz_velocity_dls(model, q, np.zeros(3))
            except (ValueError, np.linalg.LinAlgError) as exc:
                reason = str(exc); break
            last = float(depth)
        arms[robot] = {'last_valid_depth_m':last, 'limiting_reason':reason,
                       'home_TCP_m':home.tolist()}
    # 10mm tracking allowance + 5mm reach-probe reserve + 5mm extra reserve.
    reserve = .020
    chosen = np.floor((min(a['last_valid_depth_m'] for a in arms.values())-reserve)*1000+1e-9)/1000
    if chosen < .005:raise ValueError('no qualified downward envelope with 20mm reserve')
    return {'arms':arms, 'selected_depth_m':float(chosen), 'endpoint_reserve_m':reserve,
            'resolution_m':.001, 'scope':'native fixed-orientation local IK; physical grasp/collision guards still required'}


def is_downward(c):
    return c.get('motion_order') == 'down_up'


def return_phases(c):
    return ('z_raising','z_raise_settle','z_raise_hold') if is_downward(c) else ('z_lowering','z_lower_settle','z_lower_hold')


MOTION_PHASES = ('leader_translation','HOLD','z_lowering','z_lower_settle','z_lower_hold',
                 'z_raising','z_raise_settle','z_raise_hold')


class DownwardFloorGuard:
    """Evaluation-only native-scene floor clearance; never a follower input."""
    def __init__(self,world):
        tree=ET.parse(world)
        floor=tree.find("world/model[@name='ground_plane']")
        if floor is None or floor.find('link/collision/geometry/plane') is None:
            raise ValueError('downward trial requires the audited native floor plane')
        if floor.findtext('pose','0 0 0 0 0 0')!='0 0 0 0 0 0':
            raise ValueError('downward floor pose must match the native scene')
        payload=tree.find("world/model[@name='cooperative_payload']/link/collision/geometry/box/size")
        if payload is None:raise ValueError('native payload collision box required')
        self.half=np.array(payload.text.split(),float)/2

    def lowest(self,row):
        from amir_compliance_control.grasp_geometry import quaternion_matrix
        p=np.array([row['payload_model_gt_position_'+str(i)] for i in range(3)])
        q=np.array([row['payload_model_gt_orientation_xyzw_'+str(i)] for i in range(4)])
        if not np.all(np.isfinite(np.r_[p,q])) or abs(q@q-1)>1e-3:
            raise ValueError('invalid measured payload floor guard pose')
        return float(p[2]-abs(quaternion_matrix(q)[2])@self.half)
