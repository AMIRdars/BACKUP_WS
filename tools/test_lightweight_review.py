"""Receive-log fidelity through the actual recorder callbacks and stop path."""
import ast
import io
import json
from pathlib import Path
from types import SimpleNamespace
from collections import deque
import numpy as np
import pytest
from amir_af_local_trace import received_json_line
from amir_compliance_control.wrench import interpolate

ROOT=Path(__file__).resolve().parents[1]


@pytest.mark.parametrize('pretty',[False,True])
@pytest.mark.parametrize('value',[
    {'state':'HOLDING','forces':[8.,26.,.51],'contacts':[True,False],'optional':None},
    {'state':'FAULT','reason':'監視\n停止','first_fault_context':{'force':.52}},
    [1.,0.,-1.],0.,None])
def test_received_event_keeps_payload_clocks_and_single_line(pretty,value):
    row={'sim_time':10.004,'wall_time':200.,'kind':'sample','robot':'follower','value':value}
    raw=json.dumps(value,ensure_ascii=False,indent=2 if pretty else None)
    line=received_json_line(row,raw)
    assert len(line.splitlines())==1 and json.loads(line)==row
    assert received_json_line(row)==json.dumps(row)+'\n'


def callbacks():
    tree=ast.parse((ROOT/'tools/amir_af_trial.py').read_text())
    functions={n.name:n for n in ast.walk(tree) if isinstance(n,ast.FunctionDef)}
    namespace={'gui_holding':[False],'sim':[10.004],'phase':['leader_translation'],
        'time':SimpleNamespace(monotonic=lambda:200.),'first_guard_stop':[None],
        'grasp_translation_tolerance':.01,'events':[],'trace':io.StringIO(),
        'received_json_line':received_json_line,'json':json,'native_monitor':{},
        'z_config':None,
        'native_monitor_wall':{},'a':SimpleNamespace(phase3_extended_travel=True),
        'robot':'follower','suffix':'grasp/monitor_debug'}
    namespace['dest']=namespace['native_monitor']
    for name in ('event','receive_native'):
        exec(compile(ast.Module(body=[functions[name]],type_ignores=[]),
            str(ROOT/'tools/amir_af_trial.py'),'exec'),namespace)
    return namespace


def test_actual_monitor_callback_preserves_fault_context_and_complete_history():
    ns=callbacks()
    value={'state':'FAULT','own_contacts':{'left':False,'right':True},
        'first_fault_context':{'force_N':.52,'reason':'接触監視'}}
    ns['receive_native'](SimpleNamespace(data=json.dumps(value)))
    assert ns['native_monitor']['follower']==value
    assert ns['native_monitor_wall']['follower']==200.
    events=ns['events']
    assert [e['kind'] for e in events]==['native_grasp_component_fault','native_grasp_monitor_sample']
    assert events[-1]['value']==value
    assert [json.loads(line) for line in ns['trace'].getvalue().splitlines()]==events


def test_actual_guard_retains_first_cause_and_gui_hold_remains_read_only():
    ns=callbacks()
    ns['event']('native_grasp_translation_guard_stop','recorder',{'robot':'follower','residual_m':.0101})
    first=ns['first_guard_stop'][0]
    assert first['reason']=='follower grasp offset 10.100 mm exceeds 10 mm'
    ns['event']('constraint_guard_stop','recorder',.02)
    assert ns['first_guard_stop'][0] is first
    assert len(ns['events'])==2
    ns['gui_holding'][0]=True
    ns['event']('native_grasp_monitor_sample','follower',{})
    assert len(ns['events'])==2 and len(ns['trace'].getvalue().splitlines())==2


@pytest.mark.parametrize('container',[list,deque])
def test_joint_brackets_keep_first_match_duplicates_and_gap_guard(container):
    history=container([(1.,np.zeros(5)),(1.,np.full(5,100.)),
                       (1.01,np.ones(5)),(1.02,np.full(5,2.))])
    np.testing.assert_allclose(interpolate(history,1.005,.02),50.5)
    # Inclusive 1-ns tolerance must keep the original first matching interval.
    stamp=1.01+5e-10
    expected=np.full(5,100.)+(np.ones(5)-100.)*(stamp-1.)/(1.01-1.)
    np.testing.assert_array_equal(interpolate(history,stamp,.02),expected)
    with pytest.raises(ValueError,match='missing joint bracket'):
        interpolate(history,1.005,.001)
    with pytest.raises(ValueError,match='missing joint bracket'):
        interpolate(container([]),1.,.02)
