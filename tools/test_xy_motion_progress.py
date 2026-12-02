import json,math
import pytest
from xy_motion_progress import MotionProgress


def sample(t,x=0.,y=0.,phase='leader_translation'):
    row=dict(sim_time=t,phase=phase,admittance_enabled=True)
    for name,prefix,stamp in [('leader','leader_tcp_world_evaluation','leader_gt_receipt_sim_time'),
            ('follower','follower_tcp_world_evaluation','follower_gt_receipt_sim_time'),
            ('object','payload_model_gt_position','payload_model_gt_receipt_sim_time')]:
        row[stamp]=t
        for i,v in enumerate([x,y,.6]):row[prefix+'_'+str(i)]=v
        if name!='object':row[name+'_joint_stamp_s']=t
    return row


def test_actual_displacement_never_uses_commanded_goal(tmp_path):
    p=MotionProgress(tmp_path,[1.,.5],1048.,emit=lambda *_:None)
    p.update(sample(19,phase='DUAL_GRASP'),0);assert p.baseline is None
    p.update(sample(20),1);p.update(sample(120),251)
    assert p.last['measured_displacement_m']['object']==[0.,0.,0.]
    assert p.last['measured_object_progress_fraction']==0
    assert p.last['measured_object_xy_speed_m_s']==0
    assert p.last['real_time_factor']==pytest.approx(.88)
    p.update(sample(121,.024,.012),253.5)
    assert p.last['measured_object_progress_fraction']==pytest.approx(.024)
    assert p.last['measured_displacement_m']['leader']==pytest.approx([.024,.012,0])


@pytest.mark.parametrize('key,value',[
    ('payload_model_gt_receipt_sim_time',0.),('leader_joint_stamp_s',0.),
    ('follower_tcp_world_evaluation_0',float('nan')),
    ('payload_model_gt_position_1',float('inf'))])
def test_missing_or_stale_measurements_do_not_initialize_a_false_baseline(tmp_path,key,value):
    p=MotionProgress(tmp_path,[1.,.5],100.,emit=lambda *_:None);row=sample(20);row[key]=value;p.update(row,0.)
    assert p.baseline is None and not p.last['measurement_fresh']
    assert p.last['measured_object_progress_fraction'] is None
    json.loads((tmp_path/'motion_progress.json').read_text())


def test_latched_baseline_and_actual_progress_survive_hold(tmp_path):
    p=MotionProgress(tmp_path,[1.,.5],100.,emit=lambda *_:None);p.update(sample(10,3,4),0)
    p.update(sample(20,3.5,4.25),25);p.update(sample(30,4,4.5,phase='HOLD'),50)
    assert p.last['measured_displacement_m']['object']==[1.,.5,0.]
    assert p.last['measured_object_progress_fraction']==1.
    assert p.last['motion_elapsed_sim_s']==20.
    expected=max(0,100-20)/p.last['real_time_factor']
    assert p.last['remaining_motion_wall_s']==pytest.approx(expected)
    original=p.last['measured_displacement_m'];p.status('SAFE_STOP_GUI_PAUSED_REVIEW',evaluation_passed=False)
    assert p.last['measured_displacement_m']==original and p.last['evaluation_passed'] is False


def test_display_history_is_bounded_and_has_real_endpoints(tmp_path):
    p=MotionProgress(tmp_path,[1.,.5],10000.,emit=lambda *_:None)
    for t in range(1300):p.update(sample(t,t*.001,t*.0005),t)
    assert len(p.history)<=600 and len(p.recent)<=31
    assert p.history[0]['object']==[0.,0.] and p.history[-1]['object']==[1.299,.6495]
    assert not (tmp_path/'motion_progress.tmp').exists()
    assert (tmp_path/'motion_progress.json').stat().st_size<200000


def test_stopped_clock_is_distinguished_from_moving_with_fresh_file_writes(tmp_path):
    p=MotionProgress(tmp_path,[1.,.5],100.,emit=lambda *_:None)
    p.update(sample(20),0);p.update(sample(20),6)
    assert not p.last['clock_running'] and not p.last['measurement_fresh']


def test_real_stop_reason_and_unknown_force_are_not_hidden(tmp_path):
    messages=[];p=MotionProgress(tmp_path,[1.,.5],100.,emit=messages.append)
    row=sample(20);row.update(stop_reason='force lost',leader_native_left_force_N=float('nan'))
    p.update(row,0)
    assert p.last['display_state']=='STOPPED' and p.last['stop_reason']=='force lost'
    assert p.last['force_N']['leader']['left'] is None
    assert p.last['contacts']['leader']['left'] is None
    assert 'state=STOPPED' in messages[-1]


def test_expected_prepare_interlock_is_preparation_but_force_fault_still_shows_stop(tmp_path):
    p=MotionProgress(tmp_path,[1.,.5],100.,emit=lambda *_:None)
    row=sample(20,phase='home');row.update(admittance_enabled=False,adm_state='SAFE_STOP',follower_reason='prepare and arm required')
    p.update(row,0);assert p.last['display_state']=='PREPARATION'
    row.update(sim_time=21.,follower_reason='local force lost')
    p.update(row,1);assert p.last['display_state']=='STOPPED' and p.last['stop_reason']=='local force lost'
