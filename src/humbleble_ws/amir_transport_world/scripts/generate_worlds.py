#!/usr/bin/env python3
"""Generate only the new independent SDF 1.8 scenes; no existing world edits."""
import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as E
import yaml

MODES = ('avoid', 'over', 'regrasp')


def package_root():
    source = Path(__file__).resolve().parents[1]
    if (source / 'config/obstacle_parameters.yaml').is_file():
        return source
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('amir_transport_world'))


def sub(parent, tag, value=None, **attrs):
    node = E.SubElement(parent, tag, attrs)
    if value is not None:
        node.text = str(value)
    return node


def vector(values):
    return ' '.join(format(float(v), '.12g') for v in values)


def payload_half_height(common):
    roll,pitch,_=common.get('payload_rpy',[0.,0.,0.])
    row=(-math.sin(pitch),math.cos(pitch)*math.sin(roll),math.cos(pitch)*math.cos(roll))
    return sum(abs(v)*s/2 for v,s in zip(row,common['payload_size']))


def load_config(path):
    c = yaml.safe_load(Path(path).read_text())
    common = c['common']
    positive = [*common['floor'], *common['payload_size'], common['payload_mass'],
                common['gravity'], common['max_step_size'], common['support_height'], common['clearance']]
    if not all(math.isfinite(v) and v > 0 for v in positive):
        raise ValueError('positive finite scene dimensions/mass/physics required')
    if common['support_height'] <= .05 or common['payload_initial_gap'] < 0:
        raise ValueError('support must exceed tabletop thickness; nonnegative initial gap required')
    if not math.isclose(common['transport_bottom'],common['support_height'],abs_tol=1e-9):
        raise ValueError('reference transport_bottom and support_height must agree')
    rpy=common.get('payload_rpy',[0.,0.,0.])
    if len(rpy)!=3 or not all(math.isfinite(v) for v in rpy):raise ValueError('finite payload RPY required')
    inertia=common.get('payload_inertia')
    if inertia is not None:
        keys={'ixx','iyy','izz','ixy','ixz','iyz'}
        if set(inertia)!=keys or not all(math.isfinite(v) for v in inertia.values()):
            raise ValueError('finite full payload inertia required')
        diag=[inertia[k] for k in ('ixx','iyy','izz')]
        if min(diag)<=0 or max(diag)>sum(diag)-max(diag):raise ValueError('physical payload inertia required')
        if any(inertia[k]!=0 for k in ('ixy','ixz','iyz')):raise ValueError('native diagonal payload inertia required')
    for field in ('payload_friction','payload_contact'):
        if field in common and not all(math.isfinite(v) and v>=0 for v in common[field].values()):
            raise ValueError('finite nonnegative payload contact parameters required')
    lane=c['over']['robot_lane_y'];start=common['start_center']
    if not math.isfinite(lane) or lane<=0:
        raise ValueError('positive finite robot_lane_y required')
    initial_x=start[0]+c['over'].get('initial_spawn_x_offset_m',0.)
    c['over']['spawn']={'leader':[initial_x,-lane,math.pi/2],
                        'follower':[initial_x,lane,-math.pi/2]}
    c['avoid']['bypass_lane_y']=-c['avoid']['aisle_width']/2+c['avoid']['bypass_width']/2
    if not 0 < c['avoid']['bypass_width'] < c['avoid']['aisle_width']:
        raise ValueError('bypass must fit inside aisle')
    if not 0 < c['regrasp']['gap'] < c['regrasp']['aisle_width']:
        raise ValueError('gate gap must fit inside aisle')
    for mode in MODES:
        if c[mode]['aisle_width'] + .4 > common['floor'][1]:
            raise ValueError('walls must fit on floor')
        for pose in c[mode]['spawn'].values():
            if len(pose) != 3 or not all(math.isfinite(v) for v in pose):
                raise ValueError('finite x/y/yaw spawn required')
    over = c['over']
    if any(not math.isfinite(v) or v <= 0 for v in over['obstacle_size']):
        raise ValueError('positive obstacle box dimensions required')
    return c


def box(world, name, center, size, color, *, mass=None, yaw=0., mu=1., rpy=None, inertia_values=None, contact=None, mu2=None):
    if any(not math.isfinite(v) or v <= 0 for v in size):
        raise ValueError('positive finite box dimensions required: ' + name)
    model = sub(world, 'model', name=name)
    sub(model, 'static', 'true' if mass is None else 'false')
    sub(model, 'pose', vector([*center, *(rpy if rpy is not None else [0.,0.,yaw])]))
    link = sub(model, 'link', name='link')
    if mass is not None:
        sub(model, 'allow_auto_disable', 'false'); sub(model, 'self_collide', 'false')
        inertia = sub(link, 'inertial'); sub(inertia, 'mass', mass)
        values = sub(inertia, 'inertia'); a, b, d = size
        for key, value in [('ixx', mass*(b*b+d*d)/12), ('iyy', mass*(a*a+d*d)/12),
                           ('izz', mass*(a*a+b*b)/12), ('ixy', 0), ('ixz', 0), ('iyz', 0)]:
            sub(values, key, format(inertia_values[key] if inertia_values is not None else value, '.16g'))
    for tag in ('collision', 'visual'):
        node = sub(link, tag, name=tag)
        sub(sub(sub(node, 'geometry'), 'box'), 'size', vector(size))
        if tag == 'visual':
            material = sub(node, 'material'); sub(material, 'ambient', '.16 .42 .68 1' if mass is not None else color); sub(material, 'diffuse', color)
        else:
            surface=sub(node,'surface');ode = sub(sub(surface, 'friction'), 'ode')
            sub(ode, 'mu', mu); sub(ode, 'mu2', mu if mu2 is None else mu2)
            if contact is not None:
                ode=sub(sub(surface,'contact'),'ode')
                for key,value in contact.items():sub(ode,key,value)
    return model


def support(world, name, x, y, height, mu):
    # Same narrow pedestal as the supplied design; top and pedestal are
    # separate static models, with an actual contact sensor on the top.
    top = box(world, name + '_top', [x, y, height-.025], [.42, .32, .05],
              '.22 .48 .72 1', mu=mu)
    sensor = sub(top.find('link'), 'sensor', name='support_contact', type='contact')
    sub(sensor, 'always_on', 'true'); sub(sensor, 'update_rate', 30)
    sub(sensor, 'topic', '/validation/' + world.get('name') + '/' + name + '/contacts')
    sub(sub(sensor, 'contact'), 'collision', 'collision')
    box(world, name + '_pedestal', [x, y, (height-.05)/2], [.22, .22, height-.05], '.22 .48 .72 1', mu=mu)


def make(mode, config):
    c, p = config['common'], config[mode]
    root = E.Element('sdf', version='1.8'); world = sub(root, 'world', name=mode)
    sub(world, 'gravity', vector([0, 0, -c['gravity']]))
    physics = sub(world, 'physics', name='validation_1ms', type='ignored')
    sub(physics, 'max_step_size', c['max_step_size']); sub(physics, 'real_time_factor', 1)
    sub(physics, 'real_time_update_rate', 1/c['max_step_size'])
    for name, library in [('Physics', 'physics'), ('UserCommands', 'user-commands'),
                          ('SceneBroadcaster', 'scene-broadcaster'), ('Contact', 'contact'),
                          ('ForceTorque', 'forcetorque')]:
        sub(world, 'plugin', filename='ignition-gazebo-'+library+'-system',
            name='ignition::gazebo::systems::'+name)
    # No camera/LiDAR sensors are needed; Contact/ForceTorque run without a
    # rendering Sensors system. This does not alter physical contact models.
    light = sub(world, 'light', name='sun', type='directional')
    sub(light, 'pose', '0 0 8 0 0 0'); sub(light, 'direction', '-.4 .2 -1')
    sub(light, 'diffuse', '.85 .85 .85 1'); sub(light, 'cast_shadows', 'false')
    length, width = c['floor']; mu = c['contact_mu']
    box(world, 'floor', [0, 0, -.05], [length, width, .1], '.78 .79 .80 1', mu=mu)
    aisle = p['aisle_width']
    for sign, side in [(-1, 'south'), (1, 'north')]:
        box(world, side+'_wall', [0, sign*(aisle/2+.1), .8], [length, .2, 1.6], '.55 .58 .62 1', mu=mu)
    for name, point in [('start_support', c['start_center']), ('goal_support', c['goal_center'])]:
        support(world, name, *point, c['support_height'], mu)
    size = c['payload_size']; z = c['support_height']+payload_half_height(c)+c['payload_initial_gap']
    rpy=list(c.get('payload_rpy',[0.,0.,0.]));rpy[2]+=math.pi/2 if mode=='over' else 0.
    friction=c.get('payload_friction',{'mu':mu,'mu2':mu})
    box(world, 'cooperative_payload', [*c['start_center'], z], size, '.20 .52 .82 1',
        mass=c['payload_mass'], rpy=rpy, mu=friction['mu'], mu2=friction['mu2'],
        inertia_values=c.get('payload_inertia'),contact=c.get('payload_contact'))
    if mode == 'avoid':
        b = aisle-p['bypass_width']
        box(world, 'obstacle', [p['obstacle_x'], aisle/2-b/2, p['obstacle_height']/2],
            [p['obstacle_length'], b, p['obstacle_height']], '.85 .42 .10 1', mu=mu)
    elif mode == 'over':
        a, b, h = p['obstacle_size']
        box(world, 'low_obstacle', [p['obstacle_x'], 0, h/2], [a, b, h], '.85 .42 .10 1', mu=mu)
    else:
        b = (aisle-p['gap'])/2
        for sign, side in [(-1, 'south'), (1, 'north')]:
            box(world, side+'_gate', [p['gate_x'], sign*(p['gap']/2+b/2), p['gate_height']/2],
                [p['gate_length'], b, p['gate_height']], '.85 .42 .10 1', mu=mu)
        support(world, 'regrasp_support', p['support_x'], 0, c['support_height'], mu)
    # GUI camera only; no state or command topics are created by this block.
    gui = sub(world, 'gui', fullscreen='false')
    view = sub(gui, 'plugin', filename='MinimalScene', name='3D View')
    sub(view, 'ignition-gui')  # Standard Fortress GUI plugin.
    sub(view, 'engine', 'ogre2'); sub(view, 'scene', 'scene')
    sub(view, 'ambient_light', '.4 .4 .4'); sub(view, 'background_color', '.85 .88 .92')
    sub(view, 'camera_pose', '0 -2 9 0 1.35 1.57079632679')
    for filename, name in [('GzSceneManager', 'Scene Manager'),
                           ('InteractiveViewControl', 'Interactive view control')]:
        plugin = sub(gui, 'plugin', filename=filename, name=name)
        settings = sub(plugin, 'ignition-gui')
        sub(settings, 'property', 'floating', key='state', type='string')
        sub(settings, 'property', 'false', key='showTitleBar', type='bool')
        sub(settings, 'property', '5', key='width', type='double')
        sub(settings, 'property', '5', key='height', type='double')
    E.indent(root)
    return root


def generate(config_file, output):
    config = load_config(config_file); output = Path(output); output.mkdir(parents=True, exist_ok=True)
    for mode in MODES:
        E.ElementTree(make(mode, config)).write(output/(mode+'.sdf'), encoding='utf-8', xml_declaration=True)
    manifest = {'scenarios': list(MODES), 'payload_mass_kg': config['common']['payload_mass'],
                'payload_initial_center_z_m':config['common']['support_height']+payload_half_height(config['common'])+config['common']['payload_initial_gap'],
                'assumed_not_calibrated': ['robot_width_assumed', 'support_height', 'transport_bottom', 'contact_mu'],
                'automatic_transport': False,
                'over_required_bottom_m':config['over']['obstacle_size'][2]+config['common']['clearance'],
                'over_reference_lift_m':max(0.,config['over']['obstacle_size'][2]+config['common']['clearance']-config['common']['transport_bottom']),
                'configuration': config}
    (output/'generation_manifest.json').write_text(json.dumps(manifest, indent=2))
    return manifest


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', type=Path, default=package_root()/'config/obstacle_parameters.yaml')
    parser.add_argument('--output', type=Path, default=package_root()/'worlds')
    args = parser.parse_args(); print(json.dumps(generate(args.config, args.output), indent=2))
