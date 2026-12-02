"""Supplied URDF bypasses unused Xacro; template-only launch stays identical."""
from pathlib import Path
import runpy
import pytest

ROOT = Path(__file__).resolve().parents[1]
LAUNCH = ROOT/'src/humbleble_ws/amir740_ros/amir_gazebo/launch/robot_bringup.launch.py'
SCENE = ROOT/'audits/whole_body_compliance_20261019/cp12_speed_release/generated_gui20'


@pytest.mark.parametrize('robot', ['leader', 'follower'])
def test_supplied_robot_is_exact_and_never_expands_xacro(robot, monkeypatch):
    module = runpy.run_path(str(LAUNCH))
    loader = module['_robot_description']
    def forbidden(*args, **kwargs):
        raise AssertionError('supplied URDF must not load or expand the template')
    monkeypatch.setattr(module['xacro'], 'process_file', forbidden)
    monkeypatch.setitem(loader.__globals__, 'get_package_share_directory', forbidden)
    path = SCENE/(robot+'.urdf')
    assert loader(str(path), {'namespace': 'unused_template_namespace'}) == path.read_text()


def test_missing_supplied_file_raises_instead_of_spawning_a_different_model(tmp_path, monkeypatch):
    module = runpy.run_path(str(LAUNCH))
    def forbidden(*args, **kwargs):raise AssertionError('no fallback for a missing override')
    monkeypatch.setattr(module['xacro'], 'process_file', forbidden)
    with pytest.raises(FileNotFoundError):module['_robot_description'](str(tmp_path/'missing.urdf'), {})


@pytest.mark.parametrize('namespace', ['', 'leader', 'follower'])
@pytest.mark.parametrize('boxes', [3, 9])
def test_template_mode_retains_actual_xacro_output_and_options(namespace, boxes):
    module = runpy.run_path(str(LAUNCH))
    package = module['get_package_share_directory']('amir_description')
    file = str(Path(package)/'urdf/amir_mecanum3_sim.xacro')
    mappings = {'namespace': namespace, 'finger_collision_boxes': str(boxes),
                'enable_d435': 'false', 'enable_lidar': 'false', 'enable_wrist_ft': 'true'}
    expected = module['xacro'].process_file(file, mappings=mappings).toxml()
    assert module['_robot_description']('', mappings) == expected
