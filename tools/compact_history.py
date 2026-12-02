"""Lossless append-only recorder history with shared mapping schemas.

The live safety calculations still use ordinary dictionaries. Once a sample is
complete its keys are shared with other samples having the same schema, and
only its values are retained. No timestamp, sample, precision or field is
discarded. Payload objects have the same shallow ownership as the old list of
dictionaries; the recorder must not mutate an appended payload.
"""
from collections.abc import Mapping, Sequence
import csv
from operator import itemgetter


class _Schema:
    __slots__ = ('columns', 'indices')

    def __init__(self, columns):
        self.columns = columns
        self.indices = dict(zip(columns, range(len(columns))))


class CompactRecord(Mapping):
    __slots__ = ('_schema', '_values')

    def __init__(self, schema, values):
        self._schema = schema
        self._values = values

    def __getitem__(self, key):
        return self._values[self._schema.indices[key]]

    def get(self, key, default=None):
        index = self._schema.indices.get(key)
        return default if index is None else self._values[index]

    def __contains__(self, key):
        return key in self._schema.indices

    def __iter__(self):
        return iter(self._schema.columns)

    def __len__(self):
        return len(self._values)

    def keys(self):
        # csv.DictWriter uses the set subtraction supported by dict_keys.
        return self._schema.indices.keys()

    def values(self):
        return iter(self._values)

    def items(self):
        return zip(self._schema.columns, self._values)


class CompactHistory(Sequence):
    def __init__(self):
        self._records = []
        self._schemas = {}
        self._last = None
        self._columns = set()

    def append(self, record):
        columns = tuple(record)
        schema = self._last
        if schema is None or columns != schema.columns:
            schema = self._schemas.get(columns)
            if schema is None:
                schema = _Schema(columns)
                self._schemas[columns] = schema
                self._columns.update(columns)
            self._last = schema
        self._records.append(CompactRecord(schema, tuple(record.values())))

    def __getitem__(self, index):
        return self._records[index]

    def __len__(self):
        return len(self._records)

    def __iter__(self):
        return iter(self._records)

    def fieldnames(self):
        return sorted(self._columns)

    def write_csv(self, file):
        """Export all columns/rows in original order with shared column plans.

        DictWriter performs a Python mapping lookup for every cell. Build each
        schema's sorted-column permutation once and apply it in C instead.
        The appended empty cell represents fields absent from that schema,
        exactly matching DictWriter's default restval=''.
        """
        columns = self.fieldnames()
        writer = csv.writer(file)
        writer.writerow(columns)
        getters = {}
        for record in self._records:
            schema = record._schema
            getter = getters.get(schema)
            if getter is None:
                indices = [schema.indices.get(key, len(schema.columns)) for key in columns]
                if len(indices) > 1:
                    getter = itemgetter(*indices)
                elif indices:
                    index = indices[0]
                    getter = lambda values, index=index: (values[index],)
                else:
                    getter = lambda values: ()
                getters[schema] = getter
            writer.writerow(getter(record._values + ('',)))

    @property
    def schema_count(self):
        return len(self._schemas)
