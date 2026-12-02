"""Evaluation-only, lossless-at-receipt local F/T and controller traces."""
import csv
import json


def received_json_line(record, serialized_value=None):
    """Reuse an already parsed receive payload, preserving the JSONL schema."""
    if serialized_value is None or '\n' in serialized_value or '\r' in serialized_value:
        return json.dumps(record)+'\n'
    metadata={k:v for k,v in record.items() if k!='value'}
    return json.dumps(metadata)[:-1]+', "value": '+serialized_value+'}\n'


class RecordFieldNames:
    """Share bounded diagnostic column names across all retained observer rows."""
    def __init__(self):
        self.arrays = {}
        self.scalars = {}

    def array(self, prefix, size):
        key = (prefix, size)
        if key not in self.arrays:
            self.arrays[key] = tuple(prefix+'_'+str(i) for i in range(size))
        return self.arrays[key]

    def scalar(self, prefix):
        return self.scalars.setdefault(prefix, prefix)


class LocalControlTrace:
    def __init__(self, folder):
        self.wrench_file = (folder / 'wrench_samples.csv').open('w', buffering=1)
        self.wrench_writer = csv.writer(self.wrench_file)
        self.wrench_writer.writerow([
            'kind', 'robot', 'phase', 'source_stamp_s', 'receipt_sim_time_s',
            'receipt_wall_time_s', 'frame_id', 'admittance_enabled',
            *['wrench_' + str(i) for i in range(6)]])
        self.control_file = (folder / 'control_samples.jsonl').open('w', buffering=1)
        self.control_count = 0
        # The receiver already has the parsed payload. Keep only its column
        # names here, avoiding a second read/JSON decode of the entire raw log
        # at close. Late fault fields and changing array lengths still grow
        # the union; no payload values or samples are retained by this index.
        self.control_fields = {'phase', 'receipt_sim_time_s', 'receipt_wall_time_s'}
        self.control_field_names = RecordFieldNames()
        self.closed = False
        self.folder = folder

    def wrench(self, *, kind, robot, phase, source_stamp_s, receipt_sim_time_s,
               receipt_wall_time_s, frame_id, admittance_enabled, values):
        if len(values) != 6:
            raise ValueError('six wrench components required')
        # This CSV has a fixed schema. Avoid constructing and checking two
        # dictionaries for every raw/filtered sensor message.
        self.wrench_writer.writerow([kind, robot, phase, source_stamp_s,
            receipt_sim_time_s, receipt_wall_time_s, frame_id,
            admittance_enabled, *values])

    def control(self, value, *, phase, receipt_sim_time_s, receipt_wall_time_s,
                serialized_value=None):
        # Keep source and receipt times separate. Preserve SAFE_STOP messages,
        # whose wrench_at_fault may contain a peak absent from the 50 Hz CSV.
        item = dict(phase=phase, receipt_sim_time_s=receipt_sim_time_s,
                    receipt_wall_time_s=receipt_wall_time_s)
        # The ROS receiver already parsed this exact text. Reuse it instead of
        # serializing the large diagnostic object again on the receive path.
        payload = json.dumps(value) if serialized_value is None else serialized_value
        if '\n' in payload or '\r' in payload:
            payload = json.dumps(value)  # keep the JSONL one-record-per-line contract
        self.control_file.write(json.dumps(item)[:-1] + ', "value": ' + payload + '}\n')
        for key, component in value.items():
            if isinstance(component, (list, tuple)):
                self.control_fields.update(self.control_field_names.array(key, len(component)))
            else:
                self.control_fields.add(key)
        self.control_count += 1

    @staticmethod
    def flatten(item, field_names=None):
        value = item['value']
        row = {k: v for k, v in item.items() if k != 'value'}
        for key, v in value.items():
            if isinstance(v, (list, tuple)):
                names=(field_names.array(key,len(v)) if field_names is not None
                       else tuple(key+'_'+str(i) for i in range(len(v))))
                row.update(zip(names,v))
            else:
                row[key] = v
        return row

    def close(self):
        if self.closed:return
        self.closed = True
        self.wrench_file.close()
        self.control_file.close()
        # After verified stop, stream every raw record through a single JSON
        # decode pass. The receive-time schema union includes late fault fields.
        if self.control_count:
            path = self.folder / 'control_samples.jsonl'
            with (self.folder / 'control_samples.csv').open('w') as f:
                # All fields are already indexed; avoid DictWriter's repeated
                # per-record set difference against the complete header.
                writer = csv.DictWriter(f, fieldnames=sorted(self.control_fields),
                                        extrasaction='ignore')
                writer.writeheader()
                with path.open() as source:
                    for line in source:
                        writer.writerow(self.flatten(json.loads(line), self.control_field_names))
