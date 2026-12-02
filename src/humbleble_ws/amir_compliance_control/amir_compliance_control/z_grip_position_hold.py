"""Simulation-only diagnostic: retain CP9's gripper position during Z motion.

The independent native monitor and original gripper controller remain active.
No arm/base command or gripper goal is sent. The default maintenance class is
unchanged; this node replaces it only in the explicitly selected experiment.
"""
import hashlib
import json
from pathlib import Path
import time

import rclpy
from std_msgs.msg import Bool, String
from .grip_maintenance import GripMaintenance, closing_target


class ZGripPositionHold(GripMaintenance):
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        if not self.hold_safe_force_imbalance:
            raise ValueError('explicit simulation imbalance hold policy required')
        self.source_hash=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()

    def tick(self):
        now,wall=self.now(),time.monotonic()
        if now>self.last_sim:
            self.last_sim,self.clock_wall=now,wall
        if self.state in ('READY','ACTIVE'):
            if not self.fresh():
                self.trip('local monitor/clock freshness lost')
            elif self.ever_permitted and (not self.permitted or wall-self.permit_wall>.15):
                self.trip('shared permit heartbeat lost')
            elif self.pending is not None or self.sent or self.accepted:
                self.trip('position-hold diagnostic unexpectedly sent a gripper goal')
            elif self.permitted:
                self.state='ACTIVE'
                try:
                    # Reuse the original envelope validation, but suppress
                    # its optional correction. Loss confirmation stays in the
                    # independent monitor; no attempt to regrasp is made.
                    closing_target(self.sample['positions']['Gripper'],
                        [self.sample['own_forces_N'][s] for s in ('left','right')],
                        [self.sample['own_contacts'][s] for s in ('left','right')],
                        self.limits,previous=self.command,
                        hold_safe_force_imbalance=self.hold_safe_force_imbalance)
                except (ValueError,KeyError,TypeError) as error:
                    self.trip(str(error))
        if self.state=='FAULT':self.stop_pub.publish(Bool(data=True))
        self.debug_pub.publish(String(data=json.dumps({
            'state':self.state,'reason':self.reason,'sim_time':now,
            'tick_gap_wall_s':wall-getattr(self,'last_tick_wall',wall),
            'enabled':self.state in ('READY','ACTIVE'),
            'sent_goals':self.sent,'accepted_goals':self.accepted,
            'last_command_rad':self.command,'last_command_sim_s':None,
            'initial_held_position_rad':self.initial_hold,'low_force_since_sim_s':None,
            'hold_safe_force_imbalance':self.hold_safe_force_imbalance,
            'position_hold_only':True,'first_fault_context':self.fault_context,
            'source_sha256':self.source_hash,'simulation_only':True})))
        self.last_tick_wall=wall


def main(args=None):
    rclpy.init(args=args)
    node=ZGripPositionHold()
    try:rclpy.spin(node)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
