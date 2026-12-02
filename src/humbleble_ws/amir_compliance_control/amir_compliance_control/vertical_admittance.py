"""Opt-in Kz=0 mechanics. Input is a fixed-reference, tared local force."""
import math
import numpy as np


class VerticalAdmittance:
    def __init__(self, mass=2., damping=50., deadband=.5, speed=.02,
                 acceleration=.05, offset_limit=.03, *, force_rate_limit=0., confirm_direction=False):
        values=(mass,damping,speed,acceleration,offset_limit)
        if any(not math.isfinite(v) or v<=0 for v in values) or not math.isfinite(deadband) or deadband<0:
            raise ValueError('positive finite Z mechanics and nonnegative deadband required')
        self.mass,self.damping,self.deadband=mass,damping,deadband
        self.vmax,self.amax,self.limit=speed,acceleration,offset_limit
        self.lower,self.upper=-offset_limit,offset_limit
        self.x=self.v=0.;self.saturated=False
        if not math.isfinite(force_rate_limit) or force_rate_limit<0:
            raise ValueError('finite nonnegative force reference slew required')
        self.force_rate_limit=force_rate_limit
        self.drive_force=0.
        # At this force the full permitted steady velocity is already
        # requested. Avoid storing larger forces in the optional shaper.
        self.drive_limit=self.deadband+self.damping*self.vmax
        if type(confirm_direction) is not bool or (confirm_direction and not force_rate_limit):
            raise ValueError('direction confirmation requires explicit force shaping')
        self.confirm_direction=confirm_direction
        self.direction=0;self.reversal_time=0.
        self.reversal_confirmation_s=5.*self.mass/self.damping
        self.established_direction=0;self.reversal_anchor=0.
        self.direction_commit_distance=self.vmax*self.reversal_confirmation_s

    def step(self, force, dt):
        if not math.isfinite(force) or not math.isfinite(dt) or not 0<dt<=.05:
            raise ValueError('Z force/dt invalid; state not advanced')
        measured_force=force
        # A newly permitted reversal is provisional until it has travelled
        # one confirmation horizon. Returning to the established direction
        # before then must not incur a second confirmation delay.
        if (self.confirm_direction and self.established_direction
                and self.direction!=self.established_direction
                and force*self.established_direction>self.deadband):
            self.direction=self.established_direction;self.reversal_time=0.
        if self.force_rate_limit:
            desired=float(np.clip(force,-self.drive_limit,self.drive_limit))
            change=self.force_rate_limit*dt
            # A force returning to the established local motion direction
            # must not wait behind a stored opposing disturbance. Zero force
            # also releases immediately, preserving Kz=0 height retention.
            recovering=self.confirm_direction and (abs(force)<=self.deadband or force*self.direction>0)
            self.drive_force=desired if recovering else float(np.clip(desired,self.drive_force-change,self.drive_force+change))
            force=self.drive_force
        else:self.drive_force=force
        if self.confirm_direction and self.direction:
            reversing=(measured_force*self.direction < -self.deadband
                       and force*self.direction < -self.deadband)
            self.reversal_time=self.reversal_time+dt if reversing else 0.
            if self.reversal_time>=self.reversal_confirmation_s:
                self.direction=-self.direction;self.reversal_time=0.;self.reversal_anchor=self.x
        force=math.copysign(max(0.,abs(force)-self.deadband),force)
        count=max(1,math.ceil(dt/.005));h=dt/count
        self.saturated=False
        for _ in range(count):
            requested=(self.mass*self.v+h*force)/(self.mass+h*self.damping)
            velocity=float(np.clip(requested,max(-self.vmax,self.v-self.amax*h),min(self.vmax,self.v+self.amax*h)))
            if self.confirm_direction and self.direction and velocity*self.direction<0:
                velocity=0.
            proposed=self.x+h*velocity
            self.x=float(np.clip(proposed,self.lower,self.upper))
            if self.x!=proposed:
                velocity=0.;self.saturated=True
            self.v=velocity
        if self.confirm_direction and not self.direction and measured_force*self.v>0 and abs(measured_force)>self.deadband:
            self.direction=1 if self.v>0 else -1
            self.established_direction=self.direction
        if (self.confirm_direction and self.direction!=self.established_direction
                and (self.x-self.reversal_anchor)*self.direction>=self.direction_commit_distance):
            self.established_direction=self.direction
        return self.x

    def freeze(self):
        """Stop integration after failure; preserve the reached height."""
        self.v=0.

    def set_reachable_bounds(self,lower,upper):
        """Move the reachable envelope without rebasing the height integral."""
        if (not all(math.isfinite(v) for v in [lower,upper]) or lower>=upper
                or self.x<lower-1e-9 or self.x>upper+1e-9):
            raise ValueError('reachable bounds must retain the current Z reference')
        self.lower,self.upper=lower,upper
