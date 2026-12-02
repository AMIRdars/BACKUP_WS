import csv
import io
import pytest

from compact_history import CompactHistory
from deferred_xy_evidence import DeferredXYEvidence


def export(rows, keys):
    file = io.StringIO(newline='')
    writer = csv.DictWriter(file, keys)
    writer.writeheader()
    writer.writerows(rows)
    return file.getvalue()


def test_schema_changes_and_original_order_preserve_every_value_and_csv_byte():
    records = [dict(sim_time=0., phase='startup', force=None),
               dict(sim_time=.02, phase='leader_translation', force=10.123456789,
                    stop_reason='', x=-.0),
               dict(sim_time=.02, phase='leader_translation', force=float('nan'),
                    stop_reason='接触破綻', x=float('inf')),
               dict(phase='HOLD', sim_time=.05, force=0., late_field=True)]
    history = CompactHistory()
    for record in records:
        history.append(record)
    assert len(history) == 4 and history.schema_count == 3
    keys = sorted(set().union(*(record.keys() for record in records)))
    assert history.fieldnames() == keys
    assert export(history, keys) == export(records, keys)
    file = io.StringIO(newline='')
    history.write_csv(file)
    assert file.getvalue() == export(records, keys)
    assert list(history[0]) == list(records[0])
    assert list(history[-1].items()) == list(records[-1].items())
    assert history[1].get('sim_time', 'bad') == .02  # index zero
    assert history[0].get('absent', 'default') == 'default'
    assert 'absent' not in history[0] and 'force' in history[0]
    assert history[0]['force'] is None
    with pytest.raises(KeyError):
        history[0]['absent']
    with pytest.raises(TypeError):
        history[0]['force'] = 1
    assert len(history[:2]) == 2


def test_append_snapshots_flat_dictionary_and_keeps_existing_payload_ownership():
    history = CompactHistory()
    row = {'a': 1., 'b': None}
    history.append(row)
    row['a'] = 2.
    row['new'] = 'never appended'
    assert dict(history[0]) == {'a': 1., 'b': None}
    payload = [1., 2., 3.]
    history.append({'kind': 'base_cmd', 'value': payload})
    assert history[-1]['value'] is payload


def test_first_fault_and_late_columns_are_retained_without_deduplication():
    history = CompactHistory()
    for i in range(1000):
        history.append({'t': float(i), 'ok': True})
    history.append({'t': 1000., 'ok': False, 'fault': 'missing F/T'})
    history.append({'t': 1000., 'ok': False, 'fault': 'missing F/T'})
    assert len(history) == 1002
    assert history[-1] == history[-2]
    assert [r['t'] for r in history] == [float(i) for i in range(1001)] + [1000.]
    assert history[-1]['fault'] == 'missing F/T'
    assert history.fieldnames() == ['fault', 'ok', 't']


@pytest.mark.parametrize('records', [[], [{}], [{}, {}], [{'x': None}],
    [{}, {'x': 'comma,quote"\nline'}, {'x': False}], [{'x': 0.}, {'x': -0.}]])
def test_csv_zero_or_single_column_special_cases(records):
    history = CompactHistory()
    for record in records: history.append(record)
    file = io.StringIO(newline='')
    history.write_csv(file)
    assert file.getvalue() == export(records, history.fieldnames())


def test_nominal_snapshot_and_existing_stop_gate_are_preserved():
    rows, events = CompactHistory(), CompactHistory()
    rows.append({'sim_time': 1., 'phase': 'HOLD'})
    events.append({'sim_time': 1., 'kind': 'base_cmd', 'value': [0., 0., 0.]})
    window = DeferredXYEvidence(rows, events)
    rows.append({'sim_time': 2., 'stop_reason': 'requested stop'})
    events.append({'sim_time': 2., 'kind': 'service', 'value': {'success': True}})
    report = dict(passed=True, safe_stop_verified=True, grasp_held_after_stop=True,
                  gripper_hold_verified=True)
    def evaluate(nominal, nominal_events):
        assert len(nominal) == len(nominal_events) == 1
        assert nominal[0]['sim_time'] == 1.
        assert nominal_events[0]['value'] == [0., 0., 0.]
        return {'passed': False, 'checks': {'actual_contact': False}}
    window.evaluate_after_stop(report, evaluate)
    assert not report['passed'] and 'actual_contact' in report['error']
