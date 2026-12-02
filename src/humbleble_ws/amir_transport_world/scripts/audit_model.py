#!/usr/bin/env python3
"""Audit actual URDF collision geometry/home FK without changing the model."""
import argparse
import itertools
import json
import math
from pathlib import Path
import re
import xml.etree.ElementTree as E
import numpy as np
import xacro
import yaml
from ament_index_python.packages import get_package_share_directory as share
from amir_compliance_control.wrench import LocalModel, origin, rotation
from amir_compliance_control.stroke_kinematics import solve_stroke_pose
from generate_worlds import load_config, package_root, payload_half_height


def mesh_vertices(uri, scale):
    if uri.startswith('package://'):
        package,relative=uri[len('package://'):].split('/',1)
        path=Path(share(package))/relative
    else:path=Path(uri.removeprefix('file://'))
    data=path.read_bytes();count=int.from_bytes(data[80:84],'little') if len(data)>=84 else 0
    if len(data)==84+50*count:
        dtype=np.dtype([('normal','<f4',(3,)),('vertices','<f4',(3,3)),('attribute','<u2')])
        points=np.frombuffer(data,offset=84,dtype=dtype,count=count)['vertices'].reshape(-1,3)
    else:
        points=np.array([[float(v) for v in match] for match in re.findall(
            rb'vertex\s+([-+\d.eE]+)\s+([-+\d.eE]+)\s+([-+\d.eE]+)',data)])
    if not len(points):raise ValueError('empty collision mesh: '+str(path))
    return points*np.array(scale,dtype=float)


def collision_points(node):
    shape=node.find('geometry');box=shape.find('box');mesh=shape.find('mesh');cylinder=shape.find('cylinder')
    if box is not None:
        half=np.array(box.get('size').split(),float)/2
        return np.array(list(itertools.product((-1,1),repeat=3)))*half
    if mesh is not None:return mesh_vertices(mesh.get('filename'),mesh.get('scale','1 1 1').split())
    if cylinder is not None:
        # Conservative circumscribed cylinder bound, not an inscribed polygon.
        r,h=float(cylinder.get('radius')),float(cylinder.get('length'))/2
        return np.array(list(itertools.product((-r,r),(-r,r),(-h,h))))
    raise ValueError('unsupported robot collision shape')


def robot_geometry(xml):
    root=E.fromstring(xml);parents={j.find('child').get('link'):j for j in root.findall('joint')}
    q={j.get('name'):float(j.find("state_interface[@name='position']/param").text)
       for j in root.findall('ros2_control/joint') if j.find("state_interface[@name='position']/param") is not None}
    cache={'base_footprint':np.eye(4)}
    def transform(link):
        if link in cache:return cache[link]
        j=parents[link];t=transform(j.find('parent').get('link'))@origin(j.find('origin'))
        if j.get('type')!='fixed':
            mimic=j.find('mimic');angle=q.get(j.get('name'),0.) if mimic is None else q[mimic.get('joint')]*float(mimic.get('multiplier','1'))+float(mimic.get('offset','0'))
            step=np.eye(4);step[:3,:3]=rotation(j.find('axis').get('xyz').split(),angle);t=t@step
        cache[link]=t;return t
    result=[]
    for link in root.findall('link'):
        for index,collision in enumerate(link.findall('collision')):
            t=transform(link.get('name'))@origin(collision.find('origin'))
            points=collision_points(collision)@t[:3,:3].T+t[:3,3]
            result.append({'link':link.get('name'),'index':index,'points':points})
    return result,q


def bounds(points):return np.min(points,axis=0),np.max(points,axis=0)


def distance(a,b):
    lower=np.maximum(a[0],b[0]);upper=np.minimum(a[1],b[1])
    gap=np.maximum(lower-upper,0.)
    return float(np.linalg.norm(gap)),bool(np.all(upper-lower>1e-7))


def audit(config_file,output):
    config=load_config(config_file);out=Path(output);out.mkdir(parents=True,exist_ok=True)
    models={}
    for robot in ('leader','follower'):
        xml=xacro.process_file(str(Path(share('amir_description'))/'urdf/amir_mecanum3_sim.xacro'),mappings={
            'namespace':robot,'enable_d435':'false','enable_lidar':'false','enable_wrist_ft':'true','finger_collision_boxes':'9'}).toxml()
        (out/(robot+'.urdf')).write_text(xml);models[robot]=xml
    geometry,q=robot_geometry(models['leader']);model=LocalModel(models['leader']);home=np.array([q[n] for n in model.names])
    tcp,frame=model.frames(home);base_links={'base_link','front_left_wheel','front_right_wheel','back_left_wheel','back_right_wheel'}
    tree=E.fromstring(models['leader'])
    base_links={'base_link',*[tree.find(f"joint[@name='{side}_joint']/child").get('link') for side in ('front_left','front_right','back_left','back_right')]}
    chassis=np.concatenate([v['points'] for v in geometry if v['link'] in base_links])
    base_min,base_max=bounds(chassis);width=float(base_max[1]-base_min[1]);radius=float(np.max(np.linalg.norm(chassis[:,:2],axis=1)))
    fixed_ik=[]
    for z in sorted({config['common']['support_height']+payload_half_height(config['common']),
              max(config['common']['support_height'],config['over']['obstacle_size'][2]+config['common']['clearance'])+payload_half_height(config['common'])}):
        try:
            solved=solve_stroke_pose(model,home,np.array([tcp[0],tcp[1],z]),frame[:3,:3])
            fixed_ik.append({'target_height_m':z,'local_solve_succeeded':True,'q':solved.tolist()})
        except ValueError as exc:fixed_ik.append({'target_height_m':z,'local_solve_succeeded':False,'reason':str(exc)})
    gap_points={side:next(v['points'] for v in geometry if v['link']=='finger_'+side+'_1' and v['index']==0) for side in ('left','right')}
    direction=gap_points['right'].mean(axis=0)-gap_points['left'].mean(axis=0);direction/=np.linalg.norm(direction)
    intervals=[bounds(v@direction[:,None]) for v in gap_points.values()]
    pad_gap=max(0.,max(float(v[0][0]) for v in intervals)-min(float(v[1][0]) for v in intervals))
    scenes={}
    for mode in ('avoid','over','regrasp'):
        # Use generated SDF, including actual yaw/height, for scene bounds.
        path=Path(config_file).resolve().parents[1]/'worlds'/(mode+'.sdf')
        world=E.parse(path).getroot().find('world');obstacles=[]
        for entity in world.findall('model'):
            if entity.get('name')=='floor':continue
            pose=np.array(entity.findtext('pose').split(),float)
            r=rotation([0,0,1],pose[5])@rotation([0,1,0],pose[4])@rotation([1,0,0],pose[3])
            size=np.array(entity.find('link/collision/geometry/box/size').text.split(),float)
            pts=np.array(list(itertools.product((-1,1),repeat=3)))*size/2@r.T+pose[:3]
            obstacles.append((entity.get('name'),bounds(pts)))
        robots={};collisions=[];near=[];floor_margins={}
        for robot,pose in config[mode]['spawn'].items():
            r=rotation([0,0,1],pose[2]);shift=np.r_[pose[:2],config['common']['robot_spawn_z']]
            robots[robot]=[(v['link'],bounds(v['points']@r.T+shift)) for v in geometry]
            base_world=chassis@r.T+shift
            floor_margins[robot]=float(min(config['common']['floor'][0]/2-np.max(abs(base_world[:,0])),
                config['common']['floor'][1]/2-np.max(abs(base_world[:,1]))))
            for link,box_a in robots[robot]:
                for name,box_b in obstacles:
                    d,overlap=distance(box_a,box_b)
                    if overlap:collisions.append({'robot':robot,'link':link,'obstacle':name,'kind':'conservative_AABB_overlap'})
                    near.append(d)
        for link_a,a in robots['leader']:
            for link_b,b in robots['follower']:
                d,overlap=distance(a,b)
                if overlap:collisions.append({'robot':'both','links':[link_a,link_b],'kind':'conservative_AABB_overlap'})
                near.append(d)
        scenes[mode]={'initial_conservative_collision_free':not collisions,'overlaps':collisions,
            'minimum_initial_AABB_clearance_m':min(near),'chassis_floor_edge_margin_m':floor_margins,
            'all_chassis_on_floor_with_requested_clearance':min(floor_margins.values())>=config['common']['clearance'],
            'scope':'initial home posture only; not swept-volume, self-collision or trajectory validation'}
    roll,pitch,yaw=config['common'].get('payload_rpy',[0.,0.,0.])
    payload_rotation=rotation([0,0,1],yaw)@rotation([0,1,0],pitch)@rotation([1,0,0],roll)
    report={'robot_model_source':'amir_description/urdf/amir_mecanum3_sim.xacro',
        'joint_names':list(model.names),'q_home_rad':home.tolist(),'tcp_home_in_base_m':tcp.tolist(),
        'base_collision_width_m':width,'base_collision_XY_radius_m':radius,
        'robot_width_assumed_m':config['common']['robot_width_assumed'],
        'monitored_pad_open_gap_along_opposition_m':pad_gap,'pad_opposition_in_base':direction.tolist(),
        'payload_extent_along_home_pad_opposition_m':float(abs(direction@payload_rotation)@np.array(config['common']['payload_size'])),
        'reference_support_height_m':config['common']['support_height'],
        'support_height_aligning_home_TCP_to_payload_center_m':float(tcp[2]-payload_half_height(config['common'])),
        'fixed_orientation_local_IK_trials':fixed_ik,
        'IK_scope':'local existing solver from home; failure is not a proof of global reachability/nonreachability',
        'scene_placements':scenes,'grasp_transport_qualified':False,
        'assumption_changes':{'robot_width_for_checks':'use measured collision geometry instead of 0.45 m assumption',
            'support_height':f"support top {config['common']['support_height']:.3f} m; payload center matches native Z-trial 0.650 m for the default configuration"},
        'remaining':['native payload grasp approach and in-world qualification',
                     'continuous collision checks and all three transport trials',
                     'support reaction frame and unload-before-transport interlock']}
    (out/'model_audit.json').write_text(json.dumps(report,indent=2));return report


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--config',type=Path,default=package_root()/'config/obstacle_parameters.yaml')
    p.add_argument('--output',type=Path,required=True);a=p.parse_args();print(json.dumps(audit(a.config,a.output),indent=2))
