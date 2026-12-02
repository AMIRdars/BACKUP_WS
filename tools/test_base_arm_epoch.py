"""A queued zero cannot authorize motion; stale/live requests remain guarded."""
from types import SimpleNamespace
import numpy as np
import pytest
from geometry_msgs.msg import TwistStamped
from rclpy.time import Time
from amir_compliance_control.safety import RobotSafetyGate

@pytest.mark.parametrize('zero_only',[False,True])
@pytest.mark.parametrize('fault',['none','motion','stale','frame','nan'])
def test_prearm_zero_epoch_does_not_relax_active_request_checks(zero_only,fault):
    faults=[]
    rig=SimpleNamespace(enabled=lambda:True,robot='follower',sim=2.,armed_sim=1.,
        base_zero_only=zero_only,profile={},max_base=np.array([.005,.005,0.]),
        p=lambda key:{'max_skew_s':.02,'command_timeout_s':.15}[key],trip=faults.append)
    msg=TwistStamped();msg.header.frame_id='follower/base_footprint';msg.header.stamp=Time(seconds=1.).to_msg()
    if fault=='motion':msg.twist.linear.x=1e-6
    elif fault=='stale':msg.header.stamp=Time(seconds=1.1).to_msg()
    elif fault=='frame':msg.header.frame_id='world'
    elif fault=='nan':msg.twist.angular.x=float('nan')
    RobotSafetyGate.base_command(rig,msg)
    assert bool(faults)==(fault!='none')
    assert not hasattr(rig,'command')


def test_fresh_mobile_request_passes_the_same_speed_envelope():
    faults=[]
    rig=SimpleNamespace(enabled=lambda:True,robot='follower',sim=2.,armed_sim=1.,
        base_zero_only=False,profile={},max_base=np.array([.005,.005,0.]),
        p=lambda key:{'max_skew_s':.02,'command_timeout_s':.15}[key],trip=faults.append)
    msg=TwistStamped();msg.header.frame_id='follower/base_footprint';msg.header.stamp=Time(seconds=1.99).to_msg()
    msg.twist.linear.x=.005;RobotSafetyGate.base_command(rig,msg)
    assert not faults and rig.command[0]==.005
    msg.twist.linear.x=.0051;RobotSafetyGate.base_command(rig,msg)
    assert len(faults)==1
