"""Public opt-in propagation and gain boundary for the long XY simulation."""
import runpy
from pathlib import Path
import pytest
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument,ExecuteProcess
from launch.utilities import perform_substitutions
ROOT=Path(__file__).resolve().parents[1]

@pytest.mark.parametrize('damping,allowed',[('0.05',True),('0.049',False),('nan',False)])
def test_extended_public_launch_accepts_only_reviewed_positive_gain_interval(tmp_path,damping,allowed):
    module=runpy.run_path(str(ROOT/'src/humbleble_ws/cooperative_transport_bringup/launch/compliance_round_trip.launch.py'))
    ctx=LaunchContext();ctx.launch_configurations.update(phase='3',enable_base_assist='true',phase3_extended_travel='true')
    for action in module['generate_launch_description']().entities:
        if isinstance(action,DeclareLaunchArgument):action.execute(ctx)
    ctx.launch_configurations.update(arm_only_trial='dual_arm_xy',arm_xy_world_x_m='.03',arm_xy_world_y_m='.002',leader_base_world_x_m='.02',leader_base_world_y_m='.002',arm_xy_speed_m_s='.003',phase3_y_damping_ns_m=damping,output_directory=str(tmp_path/'run'))
    if not allowed:
        with pytest.raises(ValueError):module['setup'](ctx)
    else:
        proc=next(a for a in module['setup'](ctx) if isinstance(a,ExecuteProcess))
        cmd=[perform_substitutions(ctx,s) for s in proc.cmd]
        assert '--phase3-extended-travel' in cmd and '--xy-phase3' in cmd
        assert float(cmd[cmd.index('--phase3-y-damping-ns-m')+1])==.05
