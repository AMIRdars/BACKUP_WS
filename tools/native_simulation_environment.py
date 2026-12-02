"""Render/transport-only native Gazebo profile; no physical model changes."""
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
SCENE = ROOT/'audits/whole_body_compliance_20261019/cp12_speed_release/generated_gui20'
SENSORS = 'ignition::gazebo::systems::Sensors'


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def normalized(element):
    element.text = (element.text or '').strip()
    element.tail = ''
    for child in element:
        normalized(child)
    return ET.tostring(element)


def validate_native_environment(folder):
    """Prove the complete world differs only in renderer and light shadows."""
    folder = Path(folder)
    proof = json.loads((folder/'simulation_environment.json').read_text())
    if proof.get('profile') != 'lightweight' or Path(proof['source_world']).resolve() != (SCENE/'world.sdf').resolve():
        raise ValueError('expected native lightweight environment source')
    if digest(SCENE/'world.sdf') != proof['source_world_sha256']:
        raise ValueError('native environment source world changed')
    for robot in ('leader', 'follower'):
        for suffix in ('.urdf', '_controllers.yaml', '_base_controller.yaml'):
            name = robot+suffix
            if digest(folder/name) != digest(SCENE/name) or digest(folder/name) != proof['unchanged_assets'][name]:
                raise ValueError('native environment URDF/controller changed: '+name)
        # Rendering cameras/lidars require the removed Sensors system. Refuse
        # new sensor types rather than silently starting a broken experiment.
        if any(s.get('type') not in ('force_torque', 'contact')
               for s in ET.parse(folder/(robot+'.urdf')).findall('.//sensor')):
            raise ValueError('lightweight environment requires only force/contact sensors')
    original = ET.parse(SCENE/'world.sdf').getroot()
    actual = ET.parse(folder/'world.sdf').getroot()
    world, baseline = actual.find('world'), original.find('world')
    if any(s.get('type') not in ('force_torque', 'contact') for s in actual.findall('.//sensor')):
        raise ValueError('rendering sensor requires baseline environment')
    sensors = baseline.findall("plugin[@name='"+SENSORS+"']")
    if len(sensors) != 1 or world.findall("plugin[@name='"+SENSORS+"']"):
        raise ValueError('only the unused rendering Sensors system may be removed')
    for light in baseline.findall('light'):
        shadow = light.find('cast_shadows')
        other = world.find("light[@name='"+light.get('name')+"']/cast_shadows")
        if shadow is not None:
            if other is None or other.text != 'false':
                raise ValueError('lightweight GUI shadows must be disabled')
            other.text = shadow.text
    # Restore the single omitted renderer at its exact original position.
    world.insert(list(baseline).index(sensors[0]), sensors[0])
    if normalized(actual) != normalized(original):
        raise ValueError('unexpected physical/world change in lightweight environment')
    return proof


def prepare_native_environment(folder):
    """Transform a fresh certified copy; never edit a source world or URDF."""
    folder = Path(folder)
    if digest(folder/'world.sdf') != digest(SCENE/'world.sdf'):
        raise ValueError('lightweight environment needs an unmodified certified native world')
    world = ET.parse(folder/'world.sdf')
    for sensor in world.findall('.//sensor'):
        if sensor.get('type') not in ('force_torque', 'contact'):
            raise ValueError('rendering sensor requires baseline environment')
    element = world.find("world/plugin[@name='"+SENSORS+"']")
    if element is None:
        raise ValueError('expected native rendering Sensors system')
    world.find('world').remove(element)
    for shadow in world.findall('world/light/cast_shadows'):
        shadow.text = 'false'
    world.write(folder/'world.sdf', encoding='unicode', xml_declaration=True)
    assets = {r+s: digest(folder/(r+s)) for r in ('leader', 'follower')
              for s in ('.urdf', '_controllers.yaml', '_base_controller.yaml')}
    proof = {'profile': 'lightweight', 'source_world': str(SCENE/'world.sdf'),
             'source_world_sha256': digest(SCENE/'world.sdf'), 'unchanged_assets': assets,
             'removed_world_plugin': SENSORS, 'light_shadows': False,
             'contact_transport': 'existing Gazebo aggregator; no duplicate ROS Contacts bridges',
             'scope': 'rendering/unused transport only; physics, all sensors and actuator APIs unchanged'}
    (folder/'simulation_environment.json').write_text(json.dumps(proof, indent=2))
    validate_native_environment(folder)
    display = json.loads((folder/'display_only_equivalence.json').read_text())
    display.update(all_other_world_xml_equal=False, render_only_environment_difference=True)
    (folder/'display_only_equivalence.json').write_text(json.dumps(display, indent=2))
    return proof
