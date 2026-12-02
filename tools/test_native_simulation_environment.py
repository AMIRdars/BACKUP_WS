"""Preserve complete physical XML and native sensing in the lighter scene."""
import json
from pathlib import Path
import runpy
import shutil
import xml.etree.ElementTree as ET
import pytest
from native_simulation_environment import SCENE, prepare_native_environment, validate_native_environment

ROOT=Path(__file__).resolve().parents[1]
BRINGUP=ROOT/'src/humbleble_ws/cooperative_transport_bringup'

@pytest.fixture
def scene(tmp_path):
    for name in ['world.sdf','display_only_equivalence.json','scene_staging.json',
                 *[r+s for r in ['leader','follower'] for s in ['.urdf','_controllers.yaml','_base_controller.yaml']]]:
        shutil.copyfile(SCENE/name,tmp_path/name)
    return tmp_path


def test_complete_world_equivalence_and_identical_robot_sensors(scene):
    proof=prepare_native_environment(scene)
    assert validate_native_environment(scene)==proof
    assert not ET.parse(scene/'world.sdf').findall("world/plugin[@name='ignition::gazebo::systems::Sensors']")
    for name in ['Physics','ForceTorque','Contact']:
        assert ET.parse(scene/'world.sdf').find("world/plugin[@name='ignition::gazebo::systems::"+name+"']") is not None
    for robot in ['leader','follower']:
        assert (scene/(robot+'.urdf')).read_bytes()==(SCENE/(robot+'.urdf')).read_bytes()
        sensors=ET.parse(scene/(robot+'.urdf')).findall('.//sensor')
        assert len(sensors)==25
        assert {s.findtext('update_rate') for s in sensors if s.get('type')=='force_torque'}=={'100'}
        assert {s.findtext('update_rate') for s in sensors if s.get('type')=='contact'}=={'30'}
    assert ET.parse(scene/'world.sdf').findtext('world/physics/max_step_size')=='0.004'


@pytest.mark.parametrize('xpath,value',[
    ('world/physics/max_step_size','0.008'),('world/gravity','0 0 -1'),
    ("world/plugin[@name='cooperative_transport::DartContactParameters']/constraint_force_mixing",'.01'),
    ("world/model[@name='cooperative_payload']/link/inertial/mass",'100'),
    ('world/light/cast_shadows','true'),
])
def test_rejects_physical_or_render_profile_tampering(scene,xpath,value):
    prepare_native_environment(scene);world=ET.parse(scene/'world.sdf');element=world.find(xpath)
    assert element is not None
    element.text=value;world.write(scene/'world.sdf')
    with pytest.raises(ValueError):validate_native_environment(scene)


def test_rejects_removed_contact_system_and_changed_urdf(scene):
    prepare_native_environment(scene);tree=ET.parse(scene/'world.sdf');world=tree.find('world')
    world.remove(world.find("plugin[@name='ignition::gazebo::systems::Contact']"));tree.write(scene/'world.sdf')
    with pytest.raises(ValueError,match='unexpected physical/world'):validate_native_environment(scene)
    (scene/'follower.urdf').write_text((scene/'follower.urdf').read_text().replace('<update_rate>100</update_rate>','<update_rate>50</update_rate>'))
    with pytest.raises(ValueError,match='URDF/controller'):validate_native_environment(scene)


def test_future_rendering_sensor_cannot_silently_lose_its_system(scene,monkeypatch,tmp_path_factory):
    import native_simulation_environment as module
    source=tmp_path_factory.mktemp('with_camera')
    for item in scene.iterdir():shutil.copyfile(item,source/item.name)
    for folder in [source,scene]:
        tree=ET.parse(folder/'follower.urdf');ET.SubElement(tree.getroot(),'sensor',type='camera',name='future_camera');tree.write(folder/'follower.urdf')
    monkeypatch.setattr(module,'SCENE',source)
    with pytest.raises(ValueError,match='only force/contact'):prepare_native_environment(scene)


@pytest.mark.parametrize('kwargs',[{'base_fixture':True},{'contact_cfm':.025}])
def test_cannot_mix_in_unqualified_fixture_or_contact_solver(tmp_path,kwargs):
    from amir_native_arm_support import copy_native
    with pytest.raises(ValueError,match='does not combine'):
        copy_native(ROOT,tmp_path,simulation_profile='lightweight',**kwargs)
    assert list(tmp_path.iterdir())==[]


def test_copy_derives_safety_world_hash_for_the_actual_render_only_world(tmp_path):
    from amir_native_arm_support import copy_native
    from native_simulation_environment import digest
    copy_native(ROOT,tmp_path,simulation_profile='lightweight')
    validate_native_environment(tmp_path)
    for robot in ['leader','follower']:
        safety=json.loads((tmp_path/(robot+'_safety.json')).read_text())
        assert safety['world_sha256']==digest(tmp_path/'world.sdf')
        assert safety['urdf_sha256']==digest(tmp_path/(robot+'.urdf'))


def test_native_scene_disables_only_the_duplicate_contact_bridges(scene):
    from launch import LaunchContext
    from launch.actions import TimerAction
    prepare_native_environment(scene)
    module=runpy.run_path(str(BRINGUP/'launch/compliance_round_trip_scene.launch.py'))
    ctx=LaunchContext();ctx.launch_configurations.update(run_directory=str(scene),
        simulation_profile='lightweight',allow_contact_solver_comparison='false')
    actions=module['setup'](ctx)
    spawn=[a for a in actions if isinstance(a,TimerAction)]
    assert len(spawn)==2
    for timer in spawn:
        include=timer.actions[0];args=dict(include.launch_arguments)
        assert args['aggregate_contacts']=='true' and args['contact_input_transport']=='gazebo'
        assert args['enable_d435']==args['enable_lidar']=='false'
        assert args['bridge_ground_truth']=='false'
    ctx.launch_configurations['simulation_profile']='baseline'
    with pytest.raises(ValueError,match='certified display-only'):module['setup'](ctx)


@pytest.mark.parametrize('profile',['lightweight','baseline'])
def test_public_z_launch_passes_profile_without_changing_control(profile,tmp_path):
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument,ExecuteProcess
    from launch.utilities import perform_substitutions
    module=runpy.run_path(str(BRINGUP/'launch/compliance_z_admittance.launch.py'))
    ctx=LaunchContext()
    for action in module['generate_launch_description']().entities:
        if isinstance(action,DeclareLaunchArgument):action.execute(ctx)
    assert ctx.launch_configurations['simulation_profile']=='lightweight'
    ctx.launch_configurations.update(simulation_profile=profile,headless='true',
        output_directory=str(tmp_path/'run'))
    proc=next(a for a in module['setup'](ctx) if isinstance(a,ExecuteProcess))
    argv=[perform_substitutions(ctx,s) for s in proc.cmd]
    assert json.loads((tmp_path/'run/z_config.json').read_text())['simulation_profile']==profile
    assert argv[argv.index('--simulation-profile')+1]==profile
    assert argv[argv.index('--follower-control-rate-hz')+1]=='50'
    assert argv[argv.index('--dual-arm-follow-tolerance')+1]=='.01'
