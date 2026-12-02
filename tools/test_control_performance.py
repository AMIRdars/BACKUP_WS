"""Exact kinematics reuse, sensor-clock decimation and live safety at 50 Hz."""
from pathlib import Path
import numpy as np
import pytest
from amir_compliance_control.wrench import LocalModel
from amir_compliance_control.control_schedule import ControlSchedule
from amir_native_arm_support import SCENE

ROOT = Path(__file__).resolve().parents[1]


def test_50hz_keeps_force_impulse_between_joint_command_updates(tmp_path):
    from test_strict_arm_only import AFRig
    from std_srvs.srv import Trigger
    rig=AFRig(tmp_path,control_on_wrench=True,control_rate=50.,cache=False)
    try:
        rig.start();end=rig.ends['follower']
        assert end.enable(Trigger.Request(),Trigger.Response()).success
        rig.pump(.1)
        previous=end.last_step_stamp
        end.control_schedule.reset(previous)
        end.admittance_last_stamp=previous
        end.core.x[:]=0.;end.core.v[:]=0.
        end.last_control_displacement=end.core.x.copy()
        commands=end.control_update_count;updates=end.admittance_update_count
        end.force=np.array([.01,0.]);end.force_stamp=previous+.008
        end.tick()
        assert end.control_update_count==commands
        assert end.admittance_update_count==updates+1 and end.core.v[0]>0
        velocity=end.core.v.copy();end.tick()
        np.testing.assert_array_equal(end.core.v,velocity)
        assert end.admittance_update_count==updates+1
        end.force=np.zeros(2);end.force_stamp=previous+.020
        end.tick()
        assert end.control_update_count==commands+1
        assert end.admittance_update_count==updates+2 and end.core.x[0]>0
        np.testing.assert_allclose(end.control_reference_velocity,end.core.x/.020,rtol=1e-10)
    finally:rig.close()


@pytest.mark.parametrize('rate',[50.,100.])
def test_native_force_updates_continue_at_both_command_rates(tmp_path,rate):
    from test_strict_arm_only import AFRig
    from std_srvs.srv import Trigger
    rig=AFRig(tmp_path,control_on_wrench=True,control_rate=rate,cache=False)
    try:
        rig.start();end=rig.ends['follower']
        assert end.enable(Trigger.Request(),Trigger.Response()).success
        rig.pump(.2)
        assert end.control_update_count>0
        if rate==50.:assert end.admittance_update_count>end.control_update_count
        else:assert end.admittance_update_count==end.control_update_count
    finally:rig.close()


def test_guard_checks_measured_task_without_solving_zero_velocity(monkeypatch):
    from amir_compliance_control.arm_only_dls import xy_task_guard
    model=LocalModel((ROOT/SCENE/'follower.urdf').read_text())
    q=np.array([0.,1.4,-1.6,.2,1.570796])
    def forbidden(*args,**kwargs):raise AssertionError('guard must not compute an inverse')
    monkeypatch.setattr(np.linalg,'solve',forbidden)
    _,sigma,margin,_=xy_task_guard(model,q,damping=.001,singular_stop=.001,margin=.01,speed=.03)
    assert sigma>.001 and margin>.01
    model.jacobian=lambda q:np.zeros((6,5))
    with pytest.raises(ValueError,match='singularity'):
        xy_task_guard(model,q,damping=.001,singular_stop=.001,margin=.01,speed=.03)


@pytest.mark.parametrize('trial,override,expected',[
    ('dual_arm_xy',None,'true'),('dual_arm',None,'false'),
    ('dual_arm_xy','false','false'),('dual_arm','true','true')])
def test_cache_default_is_scoped_to_xy_and_explicit_switch_wins(trial,override,expected):
    import runpy
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    mod=runpy.run_path(str(ROOT/'src/humbleble_ws/cooperative_transport_bringup/launch/compliance_round_trip.launch.py'))
    context=LaunchContext();context.launch_configurations['arm_only_trial']=trial
    if override is not None:context.launch_configurations['kinematics_cache_enabled']=override
    for action in mod['generate_launch_description']().entities:
        if isinstance(action,DeclareLaunchArgument):action.execute(context)
    assert context.launch_configurations['kinematics_cache_enabled']==expected


@pytest.mark.parametrize('robot', ['leader', 'follower'])
def test_exact_cache_matches_uncached_urdf_and_isolated_outputs(robot):
    xml = (ROOT/SCENE/(robot+'.urdf')).read_text()
    raw, cached = LocalModel(xml), LocalModel(xml)
    cached.enable_cache()
    rng = np.random.default_rng(20261119)
    for q in rng.uniform(raw.lower+.02, raw.upper-.02, (120, 5)):
        for _ in range(3):
            for a, b in zip(raw.frames(q), cached.frames(q)):
                np.testing.assert_array_equal(a, b)
            np.testing.assert_array_equal(raw.jacobian(q), cached.jacobian(q))
        p, sensor = cached.frames(q)
        p[:] = 999.; sensor[:] = 999.
        cached.jacobian(q)[:] = 999.
        np.testing.assert_array_equal(raw.frames(q)[0], cached.frames(q)[0])
        np.testing.assert_array_equal(raw.jacobian(q), cached.jacobian(q))
        q[0] += 1e-12  # exact-key invalidation, including mutated input arrays
        np.testing.assert_array_equal(raw.jacobian(q), cached.jacobian(q))
    for q in (np.full(5, np.nan), raw.upper+1., np.zeros(4)):
        for call in (cached.frames, cached.jacobian):
            with pytest.raises(ValueError):call(q)


@pytest.mark.parametrize('rate', [50., 100.])
def test_source_jitter_and_duplicate_callbacks_preserve_rate_and_dt(rate):
    schedule = ControlSchedule(rate); previous = 1000.004
    schedule.reset(previous); updates = []
    # Actual native 4-ms physics / 100-Hz F/T produces 8/12-ms intervals.
    for ns in np.cumsum([8_000_000, 12_000_000]*500):
        stamp = 1000.004 + ns/1e9
        if schedule.due(stamp, previous):
            updates.append(stamp-previous); previous=stamp
            assert not schedule.due(stamp, previous)
    assert len(updates) == int(10*rate)
    assert sum(updates) == pytest.approx(10.)
    assert max(updates) <= .024+1e-9


@pytest.mark.parametrize('stamp', [.99, 1.051, float('nan'), float('inf')])
def test_invalid_dt_stops_before_skipped_update(stamp):
    schedule=ControlSchedule(50.)
    schedule.reset(1.)
    with pytest.raises(ValueError):schedule.due(stamp,1.)


@pytest.mark.parametrize('fault', ['force','singularity','joint_limit','grasp','dropout','drift'])
@pytest.mark.parametrize('cache', [False, True])
def test_50hz_real_callback_guards_stop_both(tmp_path,fault,cache):
    from test_strict_arm_only import AFRig
    from std_srvs.srv import Trigger
    rig=AFRig(tmp_path,pose_hold=True,control_on_wrench=True,control_rate=50.,cache=cache)
    try:
        rig.start();end=rig.ends['follower']
        assert end.enable(Trigger.Request(),Trigger.Response()).success
        rig.pump(.2)
        assert end.control_update_count > 0 and end.control_skip_count > 0
        if fault=='force':rig.force=[.6,0.]
        if fault=='singularity':end.model.jacobian=lambda q:np.zeros((6,5))
        if fault=='joint_limit':end.model.lower[:]=-.001
        if fault=='grasp':end.grasp_wall=0.;end.tick()
        if fault=='dropout':rig.dropout=True
        if fault=='drift':rig.pose['follower']+=.002
        rig.pump(.3)
        assert end.core is None and end.state=='SAFE_STOP'
        assert rig.stop_calls>0
        assert all(e.state=='SAFE_STOP' for e in rig.ends.values())
        assert all(v==0. for v in rig.output.values())
    finally:rig.close()


def test_public_launch_propagates_explicit_rate_cache_and_follow_guard(tmp_path):
    from test_dual_arm_only import public_context
    from launch.actions import ExecuteProcess
    from launch.utilities import perform_substitutions
    import runpy
    mod=runpy.run_path(str(ROOT/'src/humbleble_ws/cooperative_transport_bringup/launch/compliance_round_trip.launch.py'))
    _,ctx=public_context();ctx.launch_configurations.update(phase='3',enable_base_assist='true',
        arm_only_trial='dual_arm_xy',phase3_extended_travel='true',follower_control_rate_hz='50',
        kinematics_cache_enabled='true',arm_xy_world_x_m='.1',arm_xy_world_y_m='.05',
        arm_xy_speed_m_s='.002',
        leader_base_world_x_m='.08',leader_base_world_y_m='.05',output_directory=str(tmp_path/'run'))
    proc=next(a for a in mod['setup'](ctx) if isinstance(a,ExecuteProcess))
    cmd=[perform_substitutions(ctx,s) for s in proc.cmd]
    assert cmd[cmd.index('--follower-control-rate-hz')+1]=='50.0'
    assert '--kinematics-cache-enabled' in cmd
    assert float(cmd[cmd.index('--dual-arm-follow-tolerance')+1])==.01


@pytest.mark.parametrize('fault',['singularity','joint_limit'])
def test_joint_guard_still_runs_on_deliberately_skipped_ft_sample(tmp_path,fault):
    from test_strict_arm_only import AFRig
    from std_srvs.srv import Trigger
    rig=AFRig(tmp_path,control_on_wrench=True,control_rate=50.,cache=True)
    try:
        rig.start();end=rig.ends['follower']
        assert end.enable(Trigger.Request(),Trigger.Response()).success
        rig.pump(.1)
        previous=end.last_step_stamp;end.control_schedule.reset(previous)
        # The native integrator may already have seen a skipped sample after
        # the last command. Inject a NEW sensor sample before the next command,
        # rather than moving that sensor's source clock backwards.
        deadline=previous+.02
        assert end.admittance_last_stamp<deadline
        end.force_stamp=(end.admittance_last_stamp+deadline)/2
        count=end.control_update_count
        if fault=='singularity':end.model.jacobian=lambda q:np.zeros((6,5))
        if fault=='joint_limit':end.model.lower[:]=-.001
        end.tick()
        assert end.control_update_count==count
        assert end.core is None and end.state=='SAFE_STOP'
        assert ('singularity' if fault=='singularity' else 'margin') in end.reason
        rig.pump(.2)
        assert all(e.state=='SAFE_STOP' for e in rig.ends.values())
    finally:rig.close()


@pytest.mark.parametrize('phase,extended',[('1','false'),('2','false'),('3','true')])
@pytest.mark.parametrize('rate', [None, '100'])
def test_xy_default_50hz_and_explicit_100hz_reach_trial_command(tmp_path,phase,extended,rate):
    import runpy
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    from launch.actions import ExecuteProcess
    from launch.utilities import perform_substitutions
    mod=runpy.run_path(str(ROOT/'src/humbleble_ws/cooperative_transport_bringup/launch/compliance_round_trip.launch.py'))
    context=LaunchContext();context.launch_configurations.update(phase=phase,phase3_extended_travel=extended)
    context.launch_configurations.update(arm_only_trial='dual_arm_xy',
        enable_base_assist='true' if phase=='3' else 'false',
        arm_xy_world_x_m='.01',arm_xy_world_y_m='.002',arm_xy_speed_m_s='.002',
        leader_base_world_x_m='.005',leader_base_world_y_m='.002' if phase=='3' else '0',
        output_directory=str(tmp_path/'run'))
    if rate is not None:context.launch_configurations['follower_control_rate_hz']=rate
    for action in mod['generate_launch_description']().entities:
        if isinstance(action,DeclareLaunchArgument):action.execute(context)
    assert context.launch_configurations['follower_control_rate_hz']==(rate or '50')
    assert context.launch_configurations['kinematics_cache_enabled']=='true'
    proc=next(a for a in mod['setup'](context) if isinstance(a,ExecuteProcess))
    cmd=[perform_substitutions(context,s) for s in proc.cmd]
    assert cmd[cmd.index('--follower-control-rate-hz')+1]==str(float(rate or '50'))
    assert '--control-on-wrench' in cmd
    assert '--kinematics-cache-enabled' in cmd
    assert float(cmd[cmd.index('--dual-arm-follow-tolerance')+1])==.01
