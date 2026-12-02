"""Evaluation only: distinguish motion completion from exercising base assist.

No ROS interfaces, goals, force references or controller settings are changed.
Omitting an assist exercise is allowed only with explicit permission and a
complete record proving that the upward reserve stayed above the threshold.
"""
import math


def number(row,key,default=math.nan):
    try:return float(row.get(key,default))
    except (TypeError,ValueError):return math.nan


def valid_recovery_braking(row,previous_command):
    """Verify logged stopping in adequate reach, rather than a new proposal."""
    flag=row.get('adm_recovery_braking')
    h=number(row,'adm_h_dir_m');off=number(row,'adm_h_off_m')
    command=number(row,'follower_base_cmd_0')
    return bool((flag is True or flag=='True') and all(math.isfinite(v) for v in
        [h,off,command,previous_command]) and h>off>0
        and command*previous_command>=0 and abs(command)<=abs(previous_command)+1e-12)


def review_assistance(rows,*,required,direction=1):
    evidence=AssistanceEvidence(required=required,direction=direction)
    for row in rows:evidence.observe(row)
    return evidence.result()


class AssistanceEvidence:
    """Constant-memory equivalent of the historical assist qualification.

    No ROS or targets. Every selected row contributes, including invalid data.
    This permits measured acceptance without an armed full-history scan.
    """
    def __init__(self,*,required,direction=1):
        if type(required) is not bool:raise ValueError('explicit assist observation boolean required')
        if direction not in (-1,1):raise ValueError('signed assist evidence direction required')
        self.direction=direction
        self.required=required;self.count=0;self.first=None;self.last={}
        self.speed_finite=True;self.speed_peak=0.
        self.margins_valid=True;self.commands_zero=True

    def observe(self,row):
        self.count+=1;self.last=row
        h=number(row,'adm_h_up_m' if self.direction>0 else 'adm_h_down_m');on=number(row,'adm_h_on_m')
        self.margins_valid &= math.isfinite(h) and math.isfinite(on) and on>0 and h>on
        for i in range(3):
            v=number(row,'follower_base_cmd_'+str(i))
            self.commands_zero &= math.isfinite(v) and abs(v)<=1e-6
        if abs(number(row,'follower_base_cmd_0',0.))>1e-6:
            if self.first is None:self.first=row
            speed=math.hypot(number(row,'follower_odom_twist_0'),number(row,'follower_odom_twist_1'))
            self.speed_finite &= math.isfinite(speed)
            self.speed_peak=max(self.speed_peak,speed)

    def result(self):
        moving=self.first is not None;first=self.first or {};last=self.last
        qualification={
            'base_assistance_actually_triggered':moving,
            'base_motion_measured_in_own_odometry':moving and self.speed_finite and self.speed_peak>.0001,
            'arm_moved_before_first_base_assist':moving and abs(number(first,'adm_e_arm_m_2',0.))>.01,
            'first_assist_only_after_low_margin':moving and number(first,'adm_margin_at_activation_m',math.inf)<=number(first,'adm_h_on_m',0.),
            'assistance_recovered_and_stopped':last.get('adm_predicted_state')=='ARM_ONLY' and abs(number(last,'follower_base_cmd_0',1.))<1e-6,
            'measured_margin_recovered_above_off':number(last,'adm_margin_at_recovery_m',0.)>number(last,'adm_h_off_m',math.inf)}
        mandatory=qualification.copy() if self.required or moving else {
            ('unused_assist_upward_margin_always_above_on' if self.direction>0 else 'unused_assist_downward_margin_always_above_on'):bool(self.count) and self.margins_valid,
            'unused_assist_commands_recorded_zero':bool(self.count) and self.commands_zero}
        return {'required':self.required,'observed':moving,'mandatory_checks':mandatory,
            'qualification_checks':qualification,
            'assist_exercise_passed':moving and all(qualification.values())}
