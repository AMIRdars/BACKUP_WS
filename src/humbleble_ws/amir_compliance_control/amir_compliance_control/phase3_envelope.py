"""Explicit simulation travel envelopes; independent of any leader motion goal.

Only position/travel bounds change. Local arm corridor, velocities, force,
contact, freshness and stop guards remain identical. Not a hardware rating.
"""

def travel_envelope(extended=False):
    if type(extended) is not bool:
        raise ValueError('explicit boolean Phase 3 extended travel selection required')
    return ({'world_norm_m':1.2,'leader_base_norm_m':1.2,'world_x_m':1.,
             'world_y_m':.5,'base_travel_stop_m':1.3,'admittance_limit_xy_m':[1.3,.65]}
            if extended else
            {'world_norm_m':.5,'leader_base_norm_m':.5,'world_x_m':.5,
             'world_y_m':.01,'base_travel_stop_m':.55,'admittance_limit_xy_m':[.55,.012]})
