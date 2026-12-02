"""10-mm physical tolerance, launch propagation and shared-stop boundaries."""
import json
from pathlib import Path
import runpy
import numpy as np
import pytest
from launch import LaunchContext
from launch.actions import ExecuteProcess
from launch.utilities import perform_substitutions
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters
from std_srvs.srv import Trigger
from amir_compliance_control.tracking_tolerance import position_error_exceeded
from test_strict_arm_only import AFRig
from test_dual_arm_only import public_context
from test_phase3_xy import phase3_measurements

ROOT=Path(__file__).resolve().parents[1]


@pytest.mark.parametrize('error,stops',[(.002001,False),(.005,False),(.01,False),(.0101,True),(float('nan'),True)])
def test_grasp_guard_boundary_and_missing_measurement_fail_closed(error,stops):
    assert position_error_exceeded(error,.01) is stops


@pytest.mark.parametrize('axis',[0,2])
@pytest.mark.parametrize('error,stops',[(.005,False),(.0099,False),(.0101,True)])
def test_local_tracking_and_height_boundary_still_share_stop(tmp_path,axis,error,stops):
    rig=AFRig(tmp_path,control_on_wrench=True,control_rate=50.)
    try:
        rig.start();end=rig.ends['follower']
        assert end.enable(Trigger.Request(),Trigger.Response()).success
        if axis==0:
            end.core.x[0]=error  # Mock plant stays still: actual FK error equals reference error.
        else:
            actual,sensor=end.model.frames(end.measured_q())
            end.model.frames=lambda q:(actual+np.array([0.,0.,error]),sensor)
        rig.pump(.15)
        assert (end.state=='SAFE_STOP') is stops
        if stops:
            assert all(e.state=='SAFE_STOP' for e in rig.ends.values())
            assert rig.stop_calls>0 and all(v==0. for v in rig.output.values())
        else:
            assert end.core is not None and end.control_update_count>0
            assert end.p('position_tracking_tolerance_m')==end.p('height_error_stop_m')==.01
    finally:rig.close()


@pytest.mark.parametrize('phase',['1','2','3'])
def test_public_xy_records_and_forwards_same_position_and_grasp_limit(tmp_path,phase):
    mod,ctx=public_context();out=tmp_path/'run'
    ctx.launch_configurations.update(phase=phase,arm_only_trial='dual_arm_xy',
        enable_base_assist='true' if phase=='3' else 'false',
        arm_xy_world_x_m='.01',arm_xy_world_y_m='0',
        leader_base_world_x_m='.005',leader_base_world_y_m='0',
        arm_xy_speed_m_s='.002',output_directory=str(out))
    proc=next(a for a in mod['setup'](ctx) if isinstance(a,ExecuteProcess))
    cmd=[perform_substitutions(ctx,s) for s in proc.cmd]
    assert float(cmd[cmd.index('--dual-arm-follow-tolerance')+1])==.01
    policy=json.loads((out/'launch_policy.json').read_text())
    assert policy['position_tracking_tolerance_m']==policy['native_grasp_translation_guard_m']==.01


def test_af_launch_forwards_same_limit_to_leader_and_follower(tmp_path):
    policy={'scope':'simulation_native_stroke_only_not_hardware_ratings',
        'native_arm_stroke':True,'dual_arm_only':True,
        'position_tracking_tolerance_m':.01,'leader_goal_tolerance_m':.01,
        'leader_servo_response_file':'existing-servo.json',
        'controller_parameters':{'enable_base_assist':False,'position_tracking_tolerance_m':.01,
            'height_error_stop_m':.01,'wrench_source_mode':'sensor'}}
    path=tmp_path/'policy.json';path.write_text(json.dumps(policy))
    ctx=LaunchContext();ctx.launch_configurations.update(control_mode='ARM_ONLY',
        rotation_tracking_enabled='false',enable_base_assist='false',run_directory=str(tmp_path),
        experiment_policy=str(path),leader_speed='.003',leader_distance_limit='.03',
        ungrasped_test='false',calibration_file='existing-calibration.json')
    mod=runpy.run_path(str(ROOT/'src/humbleble_ws/amir_compliance_control/launch/arm_only_af.launch.py'))
    nodes=[n for n in mod['setup'](ctx) if isinstance(n,Node)]
    parameters=[evaluate_parameters(ctx,n._Node__parameters)[0] for n in nodes[:2]]
    assert all(p['position_tracking_tolerance_m']==.01 for p in parameters)
    assert parameters[0]['goal_tolerance_m']==parameters[1]['height_error_stop_m']==.01


@pytest.mark.parametrize('error,accepted',[(.005,True),(.0099,True),(.0101,False)])
def test_evaluation_grasp_and_base_path_use_same_limit(error,accepted):
    from phase3_xy_evidence import motion_evidence
    rows=phase3_measurements()
    rows[-1]['follower_tcp_world_evaluation_1']+=error
    rows[-1]['leader_comp_base_reference_initial_m_0']+=error
    result=motion_evidence(rows,[.06,0.],[.03,0.])
    assert result['checks']['follower_grasp_translation_within_position_tolerance'] is accepted
    assert result['checks']['leader_base_path_tracking_within_position_tolerance'] is accepted


@pytest.mark.parametrize('error,accepted',[(.005,True),(.0099,True),(.01,True),(.0101,False)])
def test_real_model_leader_terminal_base_zero_and_arrival_share_10mm(error,accepted):
    from types import SimpleNamespace
    from nav_msgs.msg import Odometry
    from amir_compliance_control.arm_xy import xy_reference, solve_xy_pose
    from amir_compliance_control.leader_xy_split import LeaderXYSplit
    from test_arm_preflight import local_endpoint
    node,q=local_endpoint();home,sensor=node.model.frames(q)
    base_actual=.01-error
    q_measured=solve_xy_pose(node.model,q,home+[.02-base_actual,0.,0.],sensor[:3,:3])
    parameters={'arm_acceleration_m_s2':.0012,'arm_world_odom_yaw_offset_rad':0.,
        'position_tracking_tolerance_m':.01,'arm_joint_speed_rad_s':.03,
        'arm_joint_acceleration_rad_s2':.15,'arm_trajectory_start_delay_s':0.,
        'position_gain_s_inv':4.,'leader_base_speed_m_s':.005,
        'acceleration_m_s2':.001,'arm_hold_after_s':2.}
    node.p=parameters.__getitem__;node.motion=(0.,np.array([.02,0.]))
    node.motion_speed=.003;node.sim=xy_reference(0,[.02,0.],.003,.0012)[2]+2.01
    node.origin=home;node.rotation_home=sensor[:3,:3];node.base_home=np.zeros(3)
    node.base_pose=lambda:np.array([base_actual,0.,0.]);node.odom_scale=np.ones(2)
    node.base_displacement=np.array([.01,0.]);node.encoder=Odometry()
    node.base_velocity_stamp=None;node.base_velocity_filtered=np.zeros(2)
    node.q_actual=lambda:q_measured.copy();node.finish_preflight=lambda:None
    node.previous_stamp=None;node.tau=np.zeros(5);node.last_base_request=np.zeros(3)
    node.arm_pub=None;node.publish_command=lambda *args:None
    node.preflight_wall_s=0.;node.arm_debug=SimpleNamespace(publish=lambda msg:None)
    node.completed=0;faults=[];node.trip=faults.append
    command=LeaderXYSplit.base_request(node,0.)
    np.testing.assert_array_equal(command,np.zeros(3))
    assert node.motion_done is accepted
    assert bool(faults) is (not accepted)
