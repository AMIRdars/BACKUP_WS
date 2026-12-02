"""Reproduce 24 ms early DDS delivery through real local health checks."""
from copy import deepcopy
import time

from rclpy.time import Time
from sensor_msgs.msg import JointState

from test_cp7_safety import GuardRig
from test_leader_only import Rig as EndpointRig
from test_shared_safety import Rig as SafetyRig


def test_final_interlock_defers_early_joint_but_expires_old_source(tmp_path):
    rig=GuardRig(tmp_path)
    try:
        rig.start();guard=rig.guards['follower'];guard.source_watchdog=True
        sim=guard.sim
        def sample(s,q):
            msg=JointState(name=list(guard.model.names),position=[q]*5)
            msg.header.stamp=Time(seconds=s).to_msg();guard.joints(msg)
        sample(sim,0.);sample(sim+.024,.001)
        assert guard.healthy()==(True,'')
        assert (guard.q==0.).all()
        guard.sim=sim+.024
        assert guard.healthy()==(True,'') and (guard.q==.001).all()
        guard.sim=sim+.075
        assert guard.healthy()==(False,'local joint source timestamp stale/future')
        guard.tick()
        assert guard.fault and not guard.active
    finally:rig.close()


def test_endpoint_uses_eligible_measured_messages_and_rejects_expiry(tmp_path):
    rig=EndpointRig(tmp_path)
    try:
        rig.pump(.3);end=rig.ends['follower'];end.source_watchdog=True
        sim=end.sim;old_q,old_o=deepcopy(end.joints),deepcopy(end.encoder)
        old_q.header.stamp=old_o.header.stamp=Time(seconds=sim).to_msg()
        end.joint_state(old_q);end.odometry(old_o)
        early_q,early_o=deepcopy(old_q),deepcopy(old_o)
        early_q.header.stamp=early_o.header.stamp=Time(seconds=sim+.024).to_msg()
        early_q.position[0]=.001;early_o.pose.pose.position.x=.001
        end.joint_state(early_q);end.odometry(early_o)
        assert end.local_health()==(True,'')
        assert end.joints is old_q and end.encoder is old_o
        end.sim=sim+.024
        assert end.local_health()==(True,'')
        assert end.joints is early_q and end.encoder is early_o
        end.sim=sim+.075
        assert end.local_health()==(False,'stale/future local state')
        end.sim=sim+.024;end.clock_wall=time.monotonic()-1
        assert end.local_health()==(False,'local clock/state heartbeat missing')
    finally:rig.close()


def test_gate_defers_early_timing_but_immediately_detects_reaction_overload(tmp_path):
    rig=SafetyRig(tmp_path,coherent=True,source_watchdog=True)
    try:
        rig.pump(.5);gate=rig.gates['follower'];sim=gate.sim
        assert gate.healthy()==(True,'')
        for key,msg in list(gate.samples.items()):
            early=deepcopy(msg);early.header.stamp=Time(seconds=sim+.024).to_msg()
            gate.receive(key,early)
        assert gate.healthy()==(True,'')
        assert max(gate.coherent_sample_stamps.values())<=sim+.020
        # Future timing never masks a raw load fault.
        gate.armed_once=True
        overload=deepcopy(gate.samples['Joint_2'])
        overload.header.stamp=Time(seconds=sim+.028).to_msg()
        overload.wrench.torque.z=22.1
        gate.receive('Joint_2',overload)
        assert 'measured reaction torque' in gate.fault
        gate.sim=sim+.08
        assert gate.healthy()==(False,'local sensors stale, future or skewed')
    finally:rig.close()
