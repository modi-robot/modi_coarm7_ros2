"""Inspect the CoArm7 Fake launch without starting processes or touching hardware."""
from pathlib import Path
import runpy
import tempfile
import xml.etree.ElementTree as ET

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
import pytest
import yaml


@pytest.fixture
def configure(tmp_path, monkeypatch):
    module = runpy.run_path(str(Path(__file__).resolve().parents[1] / 'launch/vr_fake.launch.py'))
    monkeypatch.setattr(tempfile, 'tempdir', str(tmp_path))

    def generate(**overrides):
        ctx = LaunchContext()
        ctx.launch_configurations.update({'server': 'false', **overrides})
        for action in module['generate_launch_description']().entities:
            if isinstance(action, DeclareLaunchArgument):
                action.execute(ctx)
        # Keep the cleanup handler alive while reading its session files.
        actions = module['setup'](ctx)
        assert actions
        cfg, = tmp_path.glob('coarm7-vr-fake-*/controllers.yaml')
        return yaml.safe_load(cfg.read_text()), yaml.safe_load(cfg.with_name('teleop.yaml').read_text())

    return generate


@pytest.mark.parametrize('wrist', ['true', 'false'])
def test_streamed_ik(configure, wrist):
    config, _ = configure(model='coarm7', fake_profile='os', wrist_control=wrist)
    manager = config['controller_manager']['ros__parameters']
    vr = config['coarm7_vr_controller']['ros__parameters']
    assert vr['tracking_mode'] == 'relative_pose'
    assert vr['os_profile'] is True and vr['pose_format'] == 81
    assert vr['wrist_control'] is (wrist == 'true')
    assert manager['update_rate'] == vr['update_rate'] == 200
    assert manager['coarm7_vr_controller']['type'] == 'coarm7_vr_controller/Controller'
    assert 'left_arm_controller' in manager
    assert 'right_arm_controller' in manager
    xml = ET.fromstring(vr['model_xml'])
    control = xml.find("ros2_control[@name='CoArm7HardwareOffline']")
    assert control is not None
    assert control.find("gpio[@name='coarm7_vr']/command_interface[@name='os_limits']") is not None
    assert control.findtext("hardware/param[@name='config_file']").endswith('/config/offline.yaml')


@pytest.mark.parametrize(('key', 'value'), [
    ('tracking_mode', 'velocity'),
    ('model', 'dm3'),
    ('fake_profile', 'responsive'),
])
def test_unsupported_modes(configure, key, value):
    with pytest.raises(RuntimeError, match=key):
        configure(**{key: value})


def test_real_session_environment_is_rejected(configure, monkeypatch):
    monkeypatch.setenv('VR_TELEOP_REAL', '1')
    with pytest.raises(RuntimeError, match='outside a real teleoperation session'):
        configure()


def test_lan_frontend_parameters(configure):
    _, profile = configure(server='true', lan='true', port='18443')
    assert profile['fake']['hardware'] == 'CoArm7HardwareOffline'


def test_coarm7_fake_home_is_session_local(configure):
    original = Path(__file__).resolve().parents[1] / 'config/teleop.yaml'
    contents = original.read_bytes()
    _, profile = configure(model='coarm7')
    assert {arm['hand']: arm['home_deg'] for arm in profile['arms']} == {
        'left': [0, -10, 0, -95, 90, 0, 0],
        'right': [0, 10, 0, 95, -90, 0, 0],
    }
    assert original.read_bytes() == contents
