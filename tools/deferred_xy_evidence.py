"""Immutable nominal window; expensive validation requires verified stop.

Trace items are append-only and never modified by the recorder after capture.
Only the sequence is frozen; no second multi-gigabyte deep copy is required.
"""
def allow_stopped_review(report,extended_travel=False):
    """A stopped extended experiment can be inspected without claiming a pass."""
    return bool(report.get('passed') or (extended_travel and all(report.get(k) is True
        for k in ['safe_stop_verified','grasp_held_after_stop','gripper_hold_verified'])))


class DeferredXYEvidence:
    def __init__(self,rows,events):
        self.rows=tuple(rows);self.events=tuple(events)

    def evaluate_after_stop(self,report,evaluate):
        if not all(report.get(k) is True for k in ['safe_stop_verified','grasp_held_after_stop','gripper_hold_verified']):
            raise RuntimeError('XY validation requires verified physical stop and held grip')
        report['xy_validation_after_verified_stop']=True
        evidence=evaluate(self.rows,self.events)
        report['xy_motion_evidence']=evidence
        if not evidence['passed']:
            report['passed']=False
            report.setdefault('error','measured XY motion acceptance failed: '+str([k for k,v in evidence['checks'].items() if not v]))
        return evidence
