"""Local stationary F/T noise estimate, frozen before arm motion.

An optional simulation dead-zone estimate, never a force safety rating. It
uses no peer, commanded trajectory, object state, or post-motion retaring.
"""
from collections import deque
import numpy as np
from .wrench import finite


class StationaryForceDeadband:
    def __init__(self,*,both_axes=False):
        if type(both_axes) is not bool:raise ValueError('explicit measured planar deadband selection required')
        self.both_axes=both_axes
        self.samples=deque(maxlen=101)

    def record(self,stamp,force,stationary):
        force=finite(force,(2,))
        if not np.isfinite(stamp):raise ValueError('finite force source time required')
        if not stationary:
            self.samples.clear();return
        if self.samples and (stamp<=self.samples[-1][0] or stamp-self.samples[-1][0]>.05):
            self.samples.clear()
        self.samples.append((float(stamp),force.copy()))

    def freeze(self,now,maximum):
        if not np.isfinite(maximum) or maximum<0:raise ValueError('finite inherited deadband ceiling required')
        if len(self.samples)<100 or self.samples[-1][0]-self.samples[0][0]<.8:
            raise ValueError('100 fresh stationary own-F/T samples over >=0.8s required')
        if not np.isfinite(now) or not -.02<=now-self.samples[-1][0]<=.05:
            raise ValueError('stationary force calibration stale')
        peak=np.max(abs(np.array([v for _,v in self.samples])),axis=0)
        # Ten times observed absolute residual about the already-tared zero.
        # No guessed force threshold or correction using the leader is added.
        band=float(10*max(peak))
        if band>maximum:raise ValueError('stationary force noise exceeds inherited deadband envelope')
        # Preserve the qualified X dead zone. Only the small lateral force
        # needs a new noise estimate; no leader goal/axis information is used.
        return {'effective_force_deadband_xy_N':[float(10*peak[0]) if self.both_axes else float(maximum),float(10*peak[1])],
            'deadband_scope':'measured_XY' if self.both_axes else 'legacy_X_measured_Y',
            'stationary_noise_peak_xy_N':peak.tolist(),
            'deadband_calibration_start_s':self.samples[0][0],
            'deadband_calibration_end_s':self.samples[-1][0],
            'deadband_calibration_samples':len(self.samples),'deadband_noise_multiplier':10.}
