"""Calibration reuse must not bypass artifact, feedback or grasp checks."""
import json
from pathlib import Path
import shutil
from types import SimpleNamespace as NS
import pytest
from native_preparation_cache import validate_bundle,stationary_ready,reuse

ROOT=Path(__file__).resolve().parents[1]
SOURCE=ROOT/'src/humbleble_ws/cooperative_transport_bringup/config/native_preparation_cache'
TRIAL=ROOT/'audits/z_down_return_20261202/full376/trial'


@pytest.fixture
def bundle(tmp_path):
    cache=tmp_path/'cache';shutil.copytree(SOURCE,cache)
    folder=tmp_path/'generated';folder.mkdir()
    manifest=json.loads((cache/'manifest.json').read_text())
    for name in manifest['artifacts']:shutil.copy2(TRIAL/'generated'/name,folder/name)
    controller=json.loads((TRIAL/'controller_isolation.json').read_text())
    return cache,folder,controller


def test_matching_measured_calibration_is_validated_without_actuators(bundle):
    cache,folder,controller=bundle
    manifest,certs=validate_bundle(cache,folder,ROOT,controller)
    assert manifest['source_trial_passed'] and certs['follower_xy_odometry_calibration.json']['passed']


@pytest.mark.parametrize('name',['world.sdf','leader.urdf','follower.urdf','scene_staging.json',
    'leader_controllers.yaml','follower_base_controller.yaml'])
def test_any_relevant_scene_or_controller_change_requires_full_qualification(bundle,name):
    cache,folder,controller=bundle
    with (folder/name).open('a') as stream:stream.write('\nchanged\n')
    with pytest.raises(ValueError,match='mismatch'):validate_bundle(cache,folder,ROOT,controller)


def test_corrupt_response_or_different_loaded_JTC_is_rejected(bundle):
    cache,folder,controller=bundle
    with pytest.raises(ValueError,match='JTC'):validate_bundle(cache,folder,ROOT,{**controller,'library_sha256':'different'})
    (cache/'follower_servo_response.json').write_text('{}')
    with pytest.raises(ValueError,match='integrity'):validate_bundle(cache,folder,ROOT,controller)


def measured():
    homes={r:{'Joint_'+str(i):0.1*i for i in range(1,6)} for r in ('leader','follower')};latest={}
    def header():return NS(stamp=NS(sec=1,nanosec=0))
    for r,home in homes.items():
        latest[r,'q']=NS(header=header(),name=list(home),position=list(home.values()),velocity=[0.]*5)
        latest[r,'ft']=NS(header=header())
        latest[r,'odom']=NS(header=header(),twist=NS(twist=NS(linear=NS(x=0.,y=0.),angular=NS(z=0.))))
    return latest,homes


@pytest.mark.parametrize('fault',[None,'stale','future','nonfinite_q','moving_base','wrong_home','moving_arm'])
def test_live_stationary_confirmation_requires_actual_home_and_fresh_sensors(fault):
    latest,homes=measured()
    if fault=='stale':latest['follower','ft'].header.stamp.sec=0
    if fault=='future':latest['follower','q'].header.stamp.nanosec=100_000_000
    if fault=='nonfinite_q':latest['leader','q'].position[0]=float('nan')
    if fault=='moving_base':latest['leader','odom'].twist.twist.linear.x=.001
    if fault=='wrong_home':latest['follower','q'].position[0]+=.04
    if fault=='moving_arm':latest['follower','q'].velocity[0]=.01
    assert stationary_ready(latest,1.008,homes)==(fault is None)


def test_native_startup_sag_does_not_require_a_repeated_servo_excursion():
    latest,homes=measured();latest['follower','q'].position[1]-=.009
    assert stationary_ready(latest,1.008,homes)


def test_missing_cache_falls_back_before_any_ROS_or_actuator_call(tmp_path):
    report={};events=[]
    ok=reuse(cache=tmp_path/'missing',folder=tmp_path,out=tmp_path,workspace=ROOT,
        node=object(),latest={},sim=[1.],phase=['startup'],wait=object(),controller={},report=report,
        event=lambda *value:events.append(value))
    assert not ok and report['preparation_calibration_reuse']['fallback_to_full']
    assert events[0][0]=='preparation_cache_fallback'


def test_default_round_trip_stays_full_while_lower_return_exposes_fast_mode(tmp_path):
    from test_z_round_trip_launch import configuration
    from z_admittance_runtime import setup
    setup(configuration(output_directory=str(tmp_path/'old'),headless='true'))
    old=json.loads((tmp_path/'old/z_config.json').read_text())
    assert 'preparation_profile' not in old
    setup(configuration(output_directory=str(tmp_path/'new'),headless='true',preparation_profile='fast'))
    new=json.loads((tmp_path/'new/z_config.json').read_text())
    assert new['preparation_profile']=='fast'
    assert {k:v for k,v in new.items() if k not in ('preparation_profile','preparation_cache_directory')}==old
