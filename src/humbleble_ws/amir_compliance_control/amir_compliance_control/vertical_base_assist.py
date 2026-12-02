"""Directional-reach hysteresis. No peer position, leader goal or GT input."""
import math
import numpy as np


class VerticalBaseAssist:
    def __init__(self,on=.015,off=.030,persistence=.3,speed=.001,acceleration=.005,improvement=.001):
        if any(not math.isfinite(v) or v<=0 for v in [on,off,persistence,speed,acceleration,improvement]) or off<=on:
            raise ValueError('Z margin hysteresis requires off > on > 0 and positive finite bounds')
        self.on,self.off,self.persistence=on,off,persistence
        self.speed,self.acceleration,self.improvement=speed,acceleration,improvement
        self.state='ARM_ONLY';self.pending=0.;self.velocity=0.;self.direction=0
        self.activation_margin=None
        self.recovery_margin=None
        self.activation_direction=None
        self.recovery_direction=None
        self.travel_braking=False

    def step(self,candidates,direction,dt,*,enabled=False,collision_permit=False,
             travel_remaining_m=None,measured_speed_m_s=0.):
        if direction not in [-1,0,1] or not math.isfinite(dt) or not 0<dt<=.05:
            raise ValueError('invalid Z assist direction/dt')
        if (not math.isfinite(measured_speed_m_s) or measured_speed_m_s<0
                or (travel_remaining_m is not None and
                    (not math.isfinite(travel_remaining_m) or travel_remaining_m<0))):
            raise ValueError('invalid measured base travel budget/speed')
        # A recentering cycle keeps the direction that caused its shortage.
        # Tiny force reversals during settling must not replace an upward
        # recovery by an unrelated, probe-capped downward margin.
        if direction and self.state=='ARM_ONLY':self.direction=direction
        key='h_up_m' if self.direction>=0 else 'h_down_m'
        zero=next((c for c in candidates if c['dx_body_m']==0 and c['valid']),None)
        if zero is None:
            return {'state':'SAFE_STOP','command_m_s':0.,'proposal_m_s':0.,'stop_reason':'current grasp target has no bounded IK'}
        h=zero[key]
        if not math.isfinite(h) or h<0:raise ValueError('invalid reach estimate')
        if self.state=='ARM_ONLY':
            self.pending=self.pending+dt if self.direction and h<self.on else 0.
            if self.pending>=self.persistence:
                self.state='BASE_ASSIST';self.pending=0.;self.activation_margin=h
                self.activation_direction=self.direction
        else:
            self.pending=self.pending+dt if h>self.off else 0.
            if self.pending>=self.persistence:
                self.state='ARM_ONLY';self.pending=0.;self.recovery_margin=h
                self.recovery_direction=self.direction
        valid=[c for c in candidates if c['valid'] and c['dx_body_m']!=0
               and math.isfinite(c[key]) and c[key]>=h+self.improvement]
        best=max(valid,key=lambda c:(c[key],-abs(c['dx_body_m'])),default=None)
        # Reserve a braking ramp and the existing 50ms F/T freshness window
        # plus two control periods before the unchanged measured travel guard.
        # Keep braking latched during this recovery: recomputing a smaller
        # stopping distance as velocity falls must not cause repeated creep.
        speed=max(abs(self.velocity),measured_speed_m_s)
        reserve=speed*speed/(2*self.acceleration)+speed*(.05+2*dt)
        if self.state=='ARM_ONLY' and self.velocity==0.:self.travel_braking=False
        if travel_remaining_m is not None and travel_remaining_m<=reserve:
            self.travel_braking=True
        recovering=self.state=='BASE_ASSIST' and h>self.off
        # Brake as soon as the measured conservative margin is adequate,
        # including when a still better candidate exists. The recovery dwell
        # confirms the state transition, not permission to travel farther.
        # Keeping full speed throughout the dwell can exhaust the unchanged
        # travel guard before the subsequent braking ramp finishes.
        raw=math.copysign(self.speed,best['dx_body_m']) if self.state=='BASE_ASSIST' and best and not recovering and not self.travel_braking else 0.
        blocked=self.state=='BASE_ASSIST' and ((best is None and not recovering) or (enabled and not collision_permit))
        if blocked:raw=0.
        self.velocity=float(np.clip(raw,self.velocity-self.acceleration*dt,self.velocity+self.acceleration*dt))
        reason=('external collision monitor not available' if enabled and not collision_permit else 'no candidate improves vertical reach') if blocked else ''
        return {'state':self.state,'h_dir_m':h,'h_on_m':self.on,'h_off_m':self.off,
                'assist_direction':self.direction,'requested_direction':direction,
                'direction_at_activation':self.activation_direction,'direction_at_recovery':self.recovery_direction,
                'recovery_braking':recovering or (self.state=='ARM_ONLY' and abs(self.velocity)>0.),
                'travel_budget_braking':self.travel_braking,
                'travel_remaining_m':travel_remaining_m,'braking_reserve_m':reserve,
                'margin_at_activation_m':self.activation_margin,
                'margin_at_recovery_m':self.recovery_margin,
                'selected_candidate':best,'proposal_m_s':self.velocity,
                'command_m_s':self.velocity if enabled and not blocked else 0.,
                'stop_reason':reason if enabled else '',
                **({'assist_fault_direction':self.direction,'assist_fault_requested_direction':direction,
                    'assist_fault_margin_m':h} if blocked else {}),
                'dry_run':not enabled,'predicted_state':self.state}
