"""Scene invariants and actual lowest-point evaluation, not success-by-command."""
import copy
import importlib.util
import math
from pathlib import Path
from types import SimpleNamespace as NS
import xml.etree.ElementTree as E
import pytest
import yaml

ROOT=Path(__file__).resolve().parents[1]


def module(name):
    spec=importlib.util.spec_from_file_location(name,ROOT/'scripts'/(name+'.py'))
    result=importlib.util.module_from_spec(spec);spec.loader.exec_module(result);return result


generator=module('generate_worlds')


@pytest.fixture
def worlds(tmp_path):
    generator.generate(ROOT/'config/obstacle_parameters.yaml',tmp_path)
    return {mode:E.parse(tmp_path/(mode+'.sdf')).getroot() for mode in generator.MODES}


@pytest.mark.parametrize('mode',generator.MODES)
def test_mass_inertia_gravity_and_native_plugins(worlds,mode):
    root=worlds[mode];world=root.find('world');payload=world.find("model[@name='cooperative_payload']")
    assert root.get('version')=='1.8'
    assert world.findtext('gravity')=='0 0 -9.81'
    assert float(world.findtext('physics/max_step_size'))==.001
    assert payload.findtext('static')=='false'
    reference=E.parse(ROOT/'test/fixtures/native_payload.sdf').getroot()
    for tag in ['static','self_collide','allow_auto_disable']:
        assert payload.findtext(tag)==reference.findtext(tag)
    for tag in ['collision','visual']:
        assert [float(v) for v in payload.findtext(f'link/{tag}/geometry/box/size').split()]==[float(v) for v in reference.findtext(f'link/{tag}/geometry/box/size').split()]
    for tag in ['mass',*[f'inertia/{key}' for key in ('ixx','iyy','izz','ixy','ixz','iyz')]]:
        assert float(payload.findtext('link/inertial/'+tag))==float(reference.findtext('link/inertial/'+tag))
    for tag in ['friction/ode/mu','friction/ode/mu2',*[f'contact/ode/{key}' for key in ('kp','kd','max_vel','min_depth')]]:
        assert float(payload.findtext('link/collision/surface/'+tag))==float(reference.findtext('link/collision/surface/'+tag))
    plugins={p.get('name') for p in world.findall('plugin')}
    assert 'ignition::gazebo::systems::ForceTorque' in plugins
    assert 'ignition::gazebo::systems::Contact' in plugins
    assert not any('Detachable' in v or 'FrictionGrip' in v for v in plugins)


def test_actual_aisle_and_obstacle_gaps(worlds):
    avoid=worlds['avoid'].find('world');obstacle=avoid.find("model[@name='obstacle']")
    p=[float(v) for v in obstacle.findtext('pose').split()]
    size=[float(v) for v in obstacle.findtext('link/collision/geometry/box/size').split()]
    assert p[:3]==[0.,.625,.4] and size==[.6,2.25,.8]
    assert p[1]-size[1]/2-(-3.5/2)==pytest.approx(1.25)
    gate=worlds['regrasp'].find('world')
    north=gate.find("model[@name='north_gate']");south=gate.find("model[@name='south_gate']")
    b=float(north.findtext('link/collision/geometry/box/size').split()[1])
    gap=float(north.findtext('pose').split()[1])-b/2-(float(south.findtext('pose').split()[1])+b/2)
    assert gap==pytest.approx(.7)


def test_payload_axis_support_contacts_and_initial_height(worlds):
    for mode,root in worlds.items():
        world=root.find('world');payload=world.find("model[@name='cooperative_payload']")
        pose=[float(v) for v in payload.findtext('pose').split()]
        assert pose[:3]==pytest.approx([-3.5,0,.650])
        assert pose[3:5]==pytest.approx([math.pi/2,0])
        assert pose[5]==pytest.approx(math.pi/2 if mode=='over' else 0)
        assert len(world.findall("model/link/sensor[@type='contact']"))==(3 if mode=='regrasp' else 2)
        for top in [m for m in world.findall('model') if m.get('name').endswith('_support_top')]:
            height=float(top.findtext('pose').split()[2])+float(top.findtext('link/collision/geometry/box/size').split()[2])/2
            assert height==pytest.approx(.635)
            assert height+.03/2==pytest.approx(pose[2])


@pytest.mark.parametrize('bad',['negative_mass','nan_spawn','oversize_bypass','unequal_support'])
def test_invalid_configuration_rejected_before_generation(tmp_path,bad):
    c=yaml.safe_load((ROOT/'config/obstacle_parameters.yaml').read_text())
    if bad=='negative_mass':c['common']['payload_mass']=-1
    if bad=='nan_spawn':c['avoid']['spawn']['leader'][0]=float('nan')
    if bad=='oversize_bypass':c['avoid']['bypass_width']=4
    if bad=='unequal_support':c['common']['support_height']=.4
    f=tmp_path/'config.yaml';f.write_text(yaml.safe_dump(c))
    with pytest.raises(ValueError):generator.generate(f,tmp_path/'worlds')
    assert not (tmp_path/'worlds').exists()


def test_lane_and_lift_parameters_are_not_ignored(tmp_path):
    c=yaml.safe_load((ROOT/'config/obstacle_parameters.yaml').read_text());c['over']['robot_lane_y']=1.1
    c['over']['obstacle_size'][2]=.785;c['avoid']['bypass_width']=1.5
    c['over']['initial_spawn_x_offset_m']=-.3
    f=tmp_path/'config.yaml';f.write_text(yaml.safe_dump(c));m=generator.generate(f,tmp_path/'worlds')
    assert m['configuration']['over']['spawn']['leader'][1]==-1.1
    assert m['configuration']['over']['spawn']['leader'][0]==pytest.approx(-3.8)
    assert m['configuration']['avoid']['bypass_lane_y']==-1.
    assert m['over_required_bottom_m']==pytest.approx(.835)
    assert m['over_reference_lift_m']==pytest.approx(.20)


def test_tilted_payload_lowest_point_is_used_instead_of_center():
    observer=module('observe_world');p=NS(z=.5)
    assert observer.payload_lowest_z(p,NS(x=0,y=0,z=0,w=1),[1.5,.2,.1])==pytest.approx(.45)
    assert observer.payload_lowest_z(p,NS(x=0,y=math.sqrt(.5),z=0,w=math.sqrt(.5)),[1.5,.2,.1])==pytest.approx(-.25)
    with pytest.raises(ValueError):observer.payload_lowest_z(p,NS(x=0,y=0,z=0,w=0),[1.5,.2,.1])


def test_supplied_models_cannot_duplicate_controller_namespaces(tmp_path):
    spec=importlib.util.spec_from_file_location('validation_launch',ROOT/'launch/validation_world.launch.py')
    launch=importlib.util.module_from_spec(spec);spec.loader.exec_module(launch)
    model=E.Element('robot');plugin=E.SubElement(E.SubElement(model,'gazebo'),'plugin')
    E.SubElement(E.SubElement(plugin,'ros'),'namespace').text='/leader'
    for i in range(1,6):E.SubElement(model,'joint',name=f'Joint_{i}')
    path=tmp_path/'leader.urdf';E.ElementTree(model).write(path)
    assert launch.validated_model_file(path,'leader')==str(path)
    with pytest.raises(ValueError,match='namespace'):launch.validated_model_file(path,'follower')
