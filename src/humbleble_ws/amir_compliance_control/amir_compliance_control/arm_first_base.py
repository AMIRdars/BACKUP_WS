"""Phase 3 local arm-first hysteresis and bounded base ramp (no ROS/GT)."""
import numpy as np
from .wrench import finite


class BaseAssist:
    def __init__(self,on=.04,off=.02,persistence=.2,gain=.4,speed=.005,acceleration=.01,lateral_gain=2.,lateral_primary=False):
        values=[on,off,persistence,gain,speed,acceleration]
        if not np.isfinite(lateral_gain) or not 0<lateral_gain<=2.:raise ValueError('bounded lateral gain <=2/s required')
        self.lateral_gain=float(lateral_gain)
        self.lateral_primary=bool(lateral_primary)
        # Allocation/performance deadbands, NOT force safety thresholds.
        # Y is driven by the local F/T admittance task velocity, without
        # waiting for a lateral arm excursion. X retains arm-first hysteresis.
        self.lateral_speed=.001
        self.lateral_settle_speed=.000005
        self.lateral_settle_error=.00001
        if not all(np.isfinite(v) and v>0 for v in values) or not off<on<=.05:
            raise ValueError('positive Phase 3 policy and 0 < off < on <= 50mm required')
        if speed>.005 or acceleration>.01 or persistence<.1:
            raise ValueError('Phase 3 exceeds existing low-speed metrology/ramp envelope')
        self.on,self.off,self.persistence,self.gain,self.speed,self.acceleration=values
        self.lateral_speed=min(self.lateral_speed,self.speed)
        # Actual five-joint URDF lateral pose corridor is much narrower than X.
        self.lateral_on=.0005;self.lateral_off=.0001
        self.reset()

    def reset(self):
        self.state='ARM_PRIORITY';self.pending=0.;self.stopping=False
        self.command=np.zeros(2);self.transitions=0

    def step(self,error,dt,lateral_task_velocity=0.):
        error=finite(error,(2,))
        if not np.isfinite(dt) or not 0<dt<=.05:raise ValueError('Phase 3 timestep outside watchdog')
        if not np.isfinite(lateral_task_velocity):raise ValueError('finite own lateral task velocity required')
        d=float(abs(error[0]) if self.lateral_primary else np.linalg.norm(error));before=self.state
        if self.state=='ARM_PRIORITY':
            self.pending=self.pending+dt if d>=self.on or (not self.lateral_primary and abs(error[1])>=self.lateral_on) else 0.
            if self.pending+1e-12>=self.persistence:
                self.state='BASE_ASSIST';self.pending=0.;self.stopping=False
        elif not self.stopping:
            self.pending=self.pending+dt if d<=self.off and (self.lateral_primary or abs(error[1])<=self.lateral_off) else 0.
            if self.pending+1e-12>=self.persistence:self.stopping=True;self.pending=0.
        desired=np.array([self.gain,self.lateral_gain])*error if self.state=='BASE_ASSIST' and not self.stopping else np.zeros(2)
        if self.lateral_primary:
            value=lateral_task_velocity+self.lateral_gain*error[1]
            if abs(lateral_task_velocity)<self.lateral_settle_speed and abs(error[1])<self.lateral_settle_error:
                value=0.
            desired[1]=np.clip(value,-self.lateral_speed,self.lateral_speed)
        if self.lateral_primary:
            # Reserve Y before capping X. Scaling the whole vector would
            # starve Y whenever X recenters at the combined speed ceiling.
            x_limit=np.sqrt(max(0.,self.speed**2-desired[1]**2))
            desired[0]=np.clip(desired[0],-x_limit,x_limit)
        else:
            desired*=min(1.,self.speed/max(np.linalg.norm(desired),1e-15))
        change=desired-self.command
        self.command+=change*min(1.,self.acceleration*dt/max(np.linalg.norm(change),1e-15))
        stopped=abs(self.command[0])<1e-12 if self.lateral_primary else np.linalg.norm(self.command)<1e-12
        if self.stopping and stopped:
            if self.lateral_primary:self.command[0]=0.
            else:self.command[:]=0.
            self.state='ARM_PRIORITY';self.stopping=False
        if before!=self.state:self.transitions+=1
        return self.command.copy()
