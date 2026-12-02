"""Ensure the evaluator does not alias F/T peaks into its slower CSV timer."""
import csv
import io
import json
import pytest
from amir_af_local_trace import LocalControlTrace


def test_every_received_sample_and_distinct_clock_are_retained(tmp_path):
    trace = LocalControlTrace(tmp_path)
    for i, force in enumerate([.1, .51, .1]):
        trace.wrench(kind='filtered', robot='follower', phase='leader_translation',
            source_stamp_s=10 + i * .01, receipt_sim_time_s=10.004 + i * .01,
            receipt_wall_time_s=200 + i * .01, frame_id='follower/grasp_aligned',
            admittance_enabled=True, values=[force, 0, 0, 0, 0, 0])
    trace.close()
    rows = list(csv.DictReader((tmp_path / 'wrench_samples.csv').open()))
    assert len(rows) == 3
    assert max(float(r['wrench_0']) for r in rows) == .51
    assert float(rows[1]['source_stamp_s']) == 10.01
    assert float(rows[1]['receipt_sim_time_s']) == pytest.approx(10.014)
    assert float(rows[1]['receipt_wall_time_s']) == 200.01


def test_fault_peak_and_latched_step_are_not_dropped(tmp_path):
    trace = LocalControlTrace(tmp_path)
    trace.control({'source_stamp_s': 10., 'state': 'TRANSPORT',
                   'e_track_xy_m': [1e-6, 2e-6]},
                  phase='leader_translation', receipt_sim_time_s=10.004,
                  receipt_wall_time_s=200.)
    value = {'source_stamp_s': 10., 'state': 'SAFE_STOP',
             'sample_is_last_control_step': True,
             'wrench_at_fault': [.52, 0, 0, 0, 0, 0]}
    trace.control(value, phase='leader_translation', receipt_sim_time_s=10.014,
                  receipt_wall_time_s=200.01)
    trace.close()
    rows = list(csv.DictReader((tmp_path / 'control_samples.csv').open()))
    assert rows[1]['sample_is_last_control_step'] == 'True'
    assert rows[1]['wrench_at_fault_0'] == '0.52'
    assert rows[0]['e_track_xy_m_1'] == '2e-06'
    saved = [json.loads(s) for s in (tmp_path / 'control_samples.jsonl').read_text().splitlines()]
    assert saved[1]['value'] == value


def test_empty_trace_has_headers_and_closes(tmp_path):
    trace = LocalControlTrace(tmp_path)
    with pytest.raises(ValueError, match='six wrench'):
        trace.wrench(kind='raw', robot='leader', phase='startup', source_stamp_s=1.,
            receipt_sim_time_s=1., receipt_wall_time_s=2., frame_id='sensor',
            admittance_enabled=False, values=[])
    trace.close()
    assert list(csv.DictReader((tmp_path / 'wrench_samples.csv').open())) == []


def test_already_parsed_ros_json_keeps_every_row_and_late_fault_schema(tmp_path):
    trace=LocalControlTrace(tmp_path)
    values=[]
    for i in range(40):
        value={'source_stamp_s':i*.01,'state':'TRANSPORT','p_actual_m':[.1,.2,.3]}
        if i==39:value.update(state='SAFE_STOP',wrench_at_fault=[.52,0,0,0,0,0],reason='監視停止')
        serialized=json.dumps(value,ensure_ascii=False)
        values.append(json.loads(serialized))
        trace.control(value,phase='leader_translation',receipt_sim_time_s=i*.01+.004,
            receipt_wall_time_s=200+i*.01,serialized_value=serialized)
        value['p_actual_m'][0]=999.  # preserve receive-time values after mutation
    # Every received record is already visible before conversion/close.
    received=[json.loads(s) for s in (tmp_path/'control_samples.jsonl').read_text().splitlines()]
    assert [r['value'] for r in received]==values
    trace.close();trace.close()
    with (tmp_path/'control_samples.csv').open() as f:rows=list(csv.DictReader(f))
    assert len(rows)==40
    assert rows[-1]['wrench_at_fault_0']=='0.52' and rows[-1]['reason']=='監視停止'
    assert all(float(r['p_actual_m_0'])==.1 for r in rows)
    assert rows[0]['wrench_at_fault_0']==''


def test_pretty_json_still_produces_one_complete_jsonl_record(tmp_path):
    trace=LocalControlTrace(tmp_path);value={'state':'SAFE_STOP','reason':'line\nbreak'}
    trace.control(value,phase='HOLD',receipt_sim_time_s=1.,receipt_wall_time_s=2.,
        serialized_value=json.dumps(value,indent=2))
    trace.close()
    lines=(tmp_path/'control_samples.jsonl').read_text().splitlines()
    assert len(lines)==1 and json.loads(lines[0])['value']==value


def test_shared_record_column_names_preserve_shapes_and_values():
    from amir_af_local_trace import RecordFieldNames
    names=RecordFieldNames();rows=[]
    for i in range(20):
        prefix=''.join(['adm_','q_actual_rad'])
        values=[i*.001+j for j in range(5)]
        row={k:float(v) for k,v in zip(names.array(prefix,len(values)),values)}
        row[names.scalar(''.join(['adm_','state']))]='TRANSPORT'
        assert row=={**{prefix+'_'+str(j):float(v) for j,v in enumerate(values)},'adm_state':'TRANSPORT'}
        rows.append(row)
    for row in rows:
        assert list(row)[0] is list(rows[0])[0]
        assert list(row)[-1] is list(rows[0])[-1]
    assert names.array('q',0)==() and names.array('q',2)==('q_0','q_1')
    assert names.array('q',3)==('q_0','q_1','q_2')


def test_changing_fault_schema_matches_original_two_pass_export(tmp_path, monkeypatch):
    """New arrays/scalars, shrinking arrays and collisions retain old CSV bytes."""
    trace = LocalControlTrace(tmp_path)
    values = [
        {'state': 'TRANSPORT', 'q': [1., 2.], 'optional': None},
        {'state': 'TRANSPORT', 'q': [], 'optional': [3.]},
        {'state': 'SAFE_STOP', 'q': [4., 5., 6.],
         'wrench_at_fault': [.52, 0, 0, 0, 0, 0],
         'reason': '停止,\n"force"', 'nested': {'threshold': .5}},
        # Preserve the original ordered overwrite behavior for flattened keys.
        {'q': [7.], 'q_0': 8., 'phase': 'payload_phase', 'optional': False},
        {'q': 'unavailable', 'state': 'SAFE_STOP'},
    ]
    for i, value in enumerate(values):
        trace.control(value, phase='leader_translation',
                      receipt_sim_time_s=i*.01, receipt_wall_time_s=20+i*.01)
    path = tmp_path/'control_samples.jsonl'
    raw = [json.loads(line) for line in path.read_text().splitlines()]
    # The original exporter discovers all flattened columns, then writes them.
    flattened = [LocalControlTrace.flatten(item) for item in raw]
    fields = set().union(*(row.keys() for row in flattened))
    # First-pass schema discovery also retains overwritten array columns.
    for item in raw:
        for key, value in item['value'].items():
            fields.update((key+'_'+str(i) for i in range(len(value)))
                          if isinstance(value, list) else [key])
    expected = io.StringIO(newline='')
    writer = csv.DictWriter(expected, fieldnames=sorted(fields))
    writer.writeheader(); writer.writerows(flattened)
    original_loads = json.loads
    decoded = []
    def counted_loads(line):
        decoded.append(None)
        return original_loads(line)
    monkeypatch.setattr(json, 'loads', counted_loads)
    trace.close()
    assert len(decoded) == len(values)  # one decode per record, including faults
    assert (tmp_path/'control_samples.csv').read_bytes() == expected.getvalue().encode()


@pytest.mark.parametrize('values', [[.1, -0., 1e-12, 2, None, 'unknown'],
                                   (.1, .51, .1, 0., 0., 0.)])
def test_fixed_wrench_writer_is_byte_identical_to_dictionary_writer(tmp_path, values):
    trace = LocalControlTrace(tmp_path)
    kwargs = dict(kind='raw', robot='leader', phase='停止,\ncheck',
        source_stamp_s=1000.004, receipt_sim_time_s=1000.008,
        receipt_wall_time_s=12345.67, frame_id='sensor', admittance_enabled=True)
    trace.wrench(**kwargs, values=values)
    trace.close()
    expected = io.StringIO(newline='')
    writer = csv.DictWriter(expected, fieldnames=[*kwargs, *('wrench_'+str(i) for i in range(6))])
    writer.writeheader()
    writer.writerow({**kwargs, **{'wrench_'+str(i): x for i, x in enumerate(values)}})
    assert (tmp_path/'wrench_samples.csv').read_bytes() == expected.getvalue().encode()
